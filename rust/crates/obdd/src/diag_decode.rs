//! What the Carrot Web OBD tool shows: the rest of obd/diag.py (the DIDs each ECU answered, ident DIDs, Mode 01
//! formulas, DTC status bits, `decode`). Pure functions shared by obdd's file queue and the web server.
use crate::decode::{cells, tires, Part, CELL_DIDS, DECODERS};
use serde_json::{json, Map, Value};

/// obdd <-> Carrot Web file queue (obd/obdd.py docstring).
pub const DIAG_DIR: &str = "/dev/shm/obd_diag";

/// 0x22 DIDs that answered on the car (ioniq5_diag_map.md §2, §4).
const DIDS: [(u16, &[u16]); 12] = [
    (
        0x7E4,
        &[
            0x0101, 0x0102, 0x0103, 0x0104, 0x0105, 0x0106, 0x0107, 0x0108, 0x010A, 0x010B, 0x010C,
            0x0111, 0x0114, 0x0130, 0x0131, 0x0132, 0x0133, 0x0134, 0x0135, 0x0136, 0x0137, 0x0138,
            0x01F2,
        ],
    ),
    (
        0x7D0,
        &[
            0x0121, 0x0123, 0x0125, 0x0126, 0x0127, 0x0128, 0x0129, 0x0131, 0x0171,
        ],
    ),
    (
        0x7B3,
        &[
            0x0100, 0x0101, 0x0102, 0x0103, 0x01A0, 0x01A1, 0x01A2, 0x01A3,
        ],
    ),
    (
        0x7C6,
        &[0x0100, 0x0101, 0x0102, 0x0103, 0x010A, 0x0110, 0x01A0],
    ),
    (0x7D1, &[0x0100, 0x0104, 0x0105, 0x0106, 0x0109]),
    (0x7C4, &[0x0100, 0x0101, 0x0102, 0x0103]),
    (0x7D4, &[0x0101, 0x0102, 0x0112]),
    (0x7D2, &[0x0149, 0x01D0]),
    (0x7E6, &[0x01A0]),
    (0x7E3, &[0xE001]),
    (0x7E5, &[0xE011]),
    (0x7A0, &[0xC00B]),
];

/// The DIDs the ECU-data tab reads for `ecu`; none for an ECU without a list.
pub fn dids(ecu: u16) -> &'static [u16] {
    DIDS.iter()
        .find(|(address, _)| *address == ecu)
        .map_or(&[], |(_, dids)| dids)
}

/// The only Mode 01 responder in the owner's 10-12 read (7EB).
pub const MODE01_ECU: u16 = 0x7E3;

pub const IDENT_DIDS: [(u16, &str); 20] = [
    (0xF180, "부트 SW 식별"),
    (0xF181, "앱 SW 식별"),
    (0xF182, "앱 데이터 식별"),
    (0xF186, "현재 진단 세션"),
    (0xF187, "부품번호"),
    (0xF188, "ECU SW 번호"),
    (0xF189, "ECU SW 버전"),
    (0xF18A, "공급사"),
    (0xF18B, "제조일"),
    (0xF18C, "시리얼 번호"),
    (0xF190, "차대번호"),
    (0xF191, "ECU HW 번호"),
    (0xF192, "공급사 HW 번호"),
    (0xF193, "공급사 HW 버전"),
    (0xF194, "공급사 SW 번호"),
    (0xF195, "공급사 SW 버전"),
    (0xF197, "시스템 이름"),
    (0xF199, "프로그래밍 날짜"),
    (0xF19D, "장착 날짜"),
    (0xF19E, "ODX 파일"),
];
pub const QUICK_DIDS: [u16; 5] = [0xF187, 0xF189, 0xF18B, 0xF190, 0xF191];

const STATUS_BITS: [(u8, &str); 8] = [
    (0x01, "지금 고장"),
    (0x02, "이번 운행 중 고장"),
    (0x04, "대기(미확정)"),
    (0x08, "확정"),
    (0x10, "지운 뒤 아직 검사 안 함"),
    (0x20, "지운 뒤 고장 있었음"),
    (0x40, "이번 운행 중 검사 안 함"),
    (0x80, "경고등 요청"),
];

/// Python `round(value, digits)` for display.
pub fn round(value: f64, digits: usize) -> f64 {
    format!("{value:.digits$}").parse().unwrap_or(value)
}

/// Upper-case hex of the whole payload.
pub fn hex(data: &[u8]) -> String {
    data.iter().map(|b| format!("{b:02X}")).collect()
}

fn u16_of(b: &[u8]) -> Option<f64> {
    Some(f64::from(u16::from_be_bytes([*b.first()?, *b.get(1)?])))
}

fn byte(b: &[u8]) -> Option<f64> {
    b.first().map(|x| f64::from(*x))
}

fn minus(b: &[u8], offset: f64) -> Option<f64> {
    Some(byte(b)? - offset)
}

fn pct(b: &[u8]) -> Option<f64> {
    Some(round(byte(b)? * 100. / 255., 1))
}

type Formula = fn(&[u8]) -> Option<f64>;
/// PID -> (name, unit, formula): SAE J1979 public definitions, owner's diag.py MODE01. None: the reply is too short.
const MODE01: [(u16, &str, &str, Formula); 28] = [
    (0x0C, "엔진 회전수", "rpm", |b| Some(u16_of(b)? / 4.)),
    (0x04, "계산 부하", "%", pct),
    (0x05, "냉각수 온도", "°C", |b| minus(b, 40.)),
    (0x0D, "차속", "km/h", byte),
    (0x0F, "흡기 온도", "°C", |b| minus(b, 40.)),
    (0x11, "스로틀 위치", "%", pct),
    (0x1C, "OBD 규격", "", byte),
    (0x1F, "시동 후 시간", "s", u16_of),
    (0x21, "경고등 켜진 뒤 주행거리", "km", u16_of),
    (0x2F, "연료 잔량", "%", pct),
    (0x30, "코드 지운 뒤 워밍업 횟수", "", byte),
    (0x31, "코드 지운 뒤 주행거리", "km", u16_of),
    (0x33, "대기압", "kPa", byte),
    (0x42, "제어 모듈 전압", "V", |b| {
        Some(round(u16_of(b)? / 1000., 2))
    }),
    (0x43, "절대 부하", "%", |b| {
        Some(round(u16_of(b)? * 100. / 255., 1))
    }),
    (0x45, "상대 스로틀 위치", "%", pct),
    (0x46, "외기 온도", "°C", |b| minus(b, 40.)),
    (0x49, "가속 페달 위치 D", "%", pct),
    (0x4A, "가속 페달 위치 E", "%", pct),
    (0x4D, "경고등 켜진 시간", "min", u16_of),
    (0x4E, "코드 지운 뒤 시간", "min", u16_of),
    (0x51, "연료 종류", "", byte),
    (0x5A, "상대 가속 페달 위치", "%", pct),
    (0x5B, "하이브리드 배터리 잔량", "%", pct),
    (0x61, "운전자 요구 토크", "%", |b| minus(b, 125.)),
    (0x62, "실제 토크", "%", |b| minus(b, 125.)),
    (0x63, "기준 토크", "N·m", u16_of),
    // int.from_bytes(b[:4], 'big'): a shorter reply reads the bytes it has
    (0xA6, "총 주행거리", "km", |b| {
        let km = b.iter().take(4).fold(0., |n, x| n * 256. + f64::from(*x));
        Some(round(km / 10., 1))
    }),
];

fn dtc_code(b0: u8, b1: u8) -> String {
    let system = ['P', 'C', 'B', 'U'][usize::from(b0 >> 6)];
    format!(
        "{system}{}{:X}{:X}{:X}",
        (b0 >> 4) & 3,
        b0 & 0xF,
        b1 >> 4,
        b1 & 0xF
    )
}

/// 59 02 payload: [availability mask] + (DTC 3 bytes + status 1 byte)*.
fn decode_dtcs(data: &[u8]) -> Vec<Value> {
    let records = data.get(1..).unwrap_or_default().chunks_exact(4);
    let present = records.filter(|r| r[..3] != [0, 0, 0]);
    present
        .map(|r| {
            let (b0, b1, ftb, status) = (r[0], r[1], r[2], r[3]);
            let flags: Vec<&str> = STATUS_BITS
                .iter()
                .filter(|(mask, _)| status & mask != 0)
                .map(|(_, text)| *text)
                .collect();
            json!({"code": dtc_code(b0, b1), "ftb": format!("{ftb:02X}"), "raw": hex(&r[..3]),
                "status": format!("{status:02X}"), "flags": flags})
        })
        .collect()
}

fn text_or_hex(b: &[u8]) -> String {
    let pad = |c: &u8| matches!(c, 0x00 | 0xFF | b' ');
    let start = b.iter().position(|c| !pad(c)).unwrap_or(b.len());
    let end = b.iter().rposition(|c| !pad(c)).map_or(start, |i| i + 1);
    let text = &b[start..end];
    if !text.is_empty() && text.iter().all(|c| (32..127).contains(c)) {
        String::from_utf8_lossy(text).into_owned()
    } else {
        hex(b)
    }
}

fn bcd_date(b: &[u8]) -> Option<String> {
    let h: String = b.iter().map(|x| format!("{x:02x}")).collect();
    if !h.bytes().all(|c| c.is_ascii_digit()) {
        return None;
    }
    match h.len() {
        6 => Some(format!("20{}-{}-{}", &h[..2], &h[2..4], &h[4..])),
        8 => Some(format!("{}-{}-{}", &h[..4], &h[4..6], &h[6..])),
        _ => None,
    }
}

fn fmt_ident(did: u16, b: &[u8]) -> String {
    match (did, b.first().copied()) {
        (0xF190, _) => {
            let vin = text_or_hex(b);
            let allowed =
                |c: u8| c.is_ascii_digit() || (c.is_ascii_uppercase() && !b"IOQ".contains(&c));
            let first = vin.bytes().next();
            if vin.len() == 17 && vin.bytes().all(allowed) && vin.bytes().any(|c| Some(c) != first)
            {
                vin
            } else {
                "유효한 17자리 VIN 아님".into()
            }
        }
        (0xF186, Some(session)) => match session {
            1 => "기본".into(),
            2 => "프로그래밍".into(),
            3 => "확장".into(),
            4 => "안전 시스템".into(),
            other => format!("{other:02X}"),
        },
        (0xF18B | 0xF199 | 0xF19D, _) => bcd_date(b).unwrap_or_else(|| text_or_hex(b)),
        _ => text_or_hex(b),
    }
}

/// A decoders.rs result as decode.py's dict: bms_0101 / bms_0105 carry their module temperatures as
/// moduleTemps / moduleTempsHigh; a payload too short gives {}.
fn part(did: u16, part: Part) -> Value {
    let (name, after) = if did == 0x0101 {
        ("moduleTemps", "battTempMin")
    } else {
        ("moduleTempsHigh", "socDisplay")
    };
    let mut out = Map::new();
    for (field, value) in part.numbers {
        out.insert(field.into(), json!(value));
        if field == after && !part.temps.is_empty() {
            out.insert(name.into(), json!(part.temps));
        }
    }
    Value::Object(out)
}

/// Positive payload -> something the dialog can show directly; None when there is no decoder (raw hex only).
pub fn decode(ecu: u16, req: &str, data: &[u8]) -> Option<Value> {
    let number = |at: std::ops::Range<usize>| u16::from_str_radix(req.get(at)?, 16).ok();
    match req.get(..2)? {
        "19" if req.get(2..4) == Some("02") => Some(json!({"dtcs": decode_dtcs(data)})),
        "01" => {
            let pid = number(2..4)?;
            if pid % 0x20 == 0 {
                // supported-PID bitmap, short replies padded with zero bytes
                let mut word = [0_u8; 4];
                word.iter_mut().zip(data).for_each(|(slot, x)| *slot = *x);
                let mask = u32::from_be_bytes(word);
                let supported: Vec<u16> = (0..32)
                    .filter(|i| mask & (1 << (31 - i)) != 0)
                    .map(|i| pid + i + 1)
                    .collect();
                return Some(json!({"supported": supported}));
            }
            let (_, name, unit, formula) = MODE01.iter().find(|entry| entry.0 == pid)?;
            if data.is_empty() {
                return None;
            }
            Some(json!({"name": name, "unit": unit, "value": formula(data)?}))
        }
        "22" => {
            let did = number(2..6)?;
            if let Some((_, name)) = IDENT_DIDS.iter().find(|(ident, _)| *ident == did) {
                return Some(json!({"name": name, "value": fmt_ident(did, data)}));
            }
            if let Some((_, decoder)) = DECODERS.iter().find(|(key, _)| *key == (ecu, did)) {
                return Some(part(did, decoder(data)));
            }
            match (ecu, did) {
                (0x7E4, _) if CELL_DIDS.contains(&did) => {
                    Some(json!({"cellVoltages": cells(data)}))
                }
                (0x7A0, 0xC00B) => Some(json!({"tires": tires(data)})),
                // ioniq5_diag_map.md §4
                (0x7E5, 0xE011) if data.len() > 20 => Some(json!({"auxBatterySoc": data[20]})),
                _ => None,
            }
        }
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    //! obd/tests/test_diag.py test_dtc_decode_and_negative_reply, and the other decoders.
    use super::*;
    use crate::diag::parse;

    const DTC_REPLY: &str = "00B 0:5902FFC10100 1:2FD18A0108AAAA"; // mask FF, U0101-00 status 2F, U118A-01 status 08

    #[test]
    fn dtc_decode_and_supported_pids_and_dates() {
        let dtcs = decode(0x7E4, "1902FF", &parse(DTC_REPLY, "1902FF").unwrap()).unwrap();
        let codes: Vec<_> = dtcs["dtcs"]
            .as_array()
            .unwrap()
            .iter()
            .map(|d| {
                (
                    d["code"].as_str().unwrap(),
                    d["ftb"].as_str().unwrap(),
                    d["status"].as_str().unwrap(),
                )
            })
            .collect();
        assert_eq!(codes, [("U0101", "00", "2F"), ("U118A", "01", "08")]);
        let flags = json!([
            "지금 고장",
            "이번 운행 중 고장",
            "대기(미확정)",
            "확정",
            "지운 뒤 고장 있었음"
        ]);
        assert_eq!(dtcs["dtcs"][0]["flags"], flags);
        assert_eq!(dtcs["dtcs"][0]["raw"], "C10100");
        let supported = decode(0x7E3, "0100", &parse("4100BE1FA813", "0100").unwrap()).unwrap();
        assert_eq!(
            supported["supported"].as_array().unwrap()[..3],
            [json!(1), json!(3), json!(4)]
        );
        let date = decode(0x7E2, "22F18B", &parse("62F18B20241029", "22F18B").unwrap()).unwrap();
        assert_eq!(date["value"], "2024-10-29");
        assert_eq!(
            decode(0x7E2, "22F18B", &[0x24, 0x10, 0x29]).unwrap()["value"],
            "2024-10-29"
        );
    }

    #[test]
    fn ident_values() {
        let vin = |text: &[u8]| decode(0x7E4, "22F190", text).unwrap()["value"].clone();
        assert_eq!(vin(b"KMHKM81AFRU123456\0"), "KMHKM81AFRU123456");
        assert_eq!(vin(b"KMHKM81AFRU12345I"), "유효한 17자리 VIN 아님"); // I, O, Q never appear in a VIN
        assert_eq!(vin(b"00000000000000000"), "유효한 17자리 VIN 아님");
        assert_eq!(decode(0x7E4, "22F186", &[3]).unwrap()["value"], "확장");
        assert_eq!(decode(0x7E4, "22F186", &[0x61]).unwrap()["value"], "61");
        let part_number = decode(0x7E4, "22F187", b" 37510-GI100\xff\xff").unwrap();
        assert_eq!(
            part_number,
            json!({"name": "부품번호", "value": "37510-GI100"})
        );
        assert_eq!(
            decode(0x7E4, "22F18C", &[0x01, 0x9F]).unwrap()["value"],
            "019F"
        );
    }

    #[test]
    fn mode01_values_and_short_replies() {
        let rpm = decode(0x7E0, "010C", &[0x0C, 0x80]).unwrap();
        assert_eq!(
            rpm,
            json!({"name": "엔진 회전수", "unit": "rpm", "value": 800.0})
        );
        assert_eq!(decode(0x7E0, "0104", &[0x80]).unwrap()["value"], 50.2);
        assert_eq!(decode(0x7E0, "0142", &[0x3A, 0x98]).unwrap()["value"], 15.0);
        assert_eq!(
            decode(0x7E0, "01A6", &[0, 0x01, 0xE2, 0x40]).unwrap()["value"],
            12345.6
        );
        assert_eq!(decode(0x7E0, "010C", &[0x0C]), None); // too short: no value
        assert_eq!(decode(0x7E0, "010C", &[]), None);
        assert_eq!(decode(0x7E0, "0103", &[1, 2]), None); // no formula
        assert_eq!(decode(0x7E4, "190A", &[1]), None);
    }

    #[test]
    fn data_identifiers_of_this_car() {
        let soc = decode(0x7E4, "220105", &[0; 10]).unwrap();
        assert_eq!(soc, json!({})); // too short, like bms_0105's {}
        let fatc = decode(0x7B3, "220100", &[0, 0, 0, 0, 0, 0x6E, 0x64]).unwrap();
        assert_eq!(fatc, json!({"indoorTemp": 15.0, "outdoorTemp": 10.0}));
        let cells = decode(0x7E4, "220102", &[vec![0; 4], vec![200; 32]].concat()).unwrap();
        assert_eq!(cells["cellVoltages"].as_array().unwrap().len(), 32);
        let aux = [vec![0; 20], vec![87]].concat();
        assert_eq!(
            decode(0x7E5, "22E011", &aux).unwrap(),
            json!({"auxBatterySoc": 87})
        );
        assert_eq!(decode(0x7E5, "22E011", &aux[..20]), None);
        assert_eq!(decode(0x7D1, "220100", &[1, 2]), None);
        assert_eq!(dids(0x7E4).len(), 23);
        assert_eq!(dids(0x7D1), [0x0100, 0x0104, 0x0105, 0x0106, 0x0109]);
        assert!(dids(0x7E0).is_empty());
    }
}
