//! Request policy and reply parsing shared by obdd and the Carrot Web OBD tool (obd/diag.py check() and parse()).
//!
//! The web may only send what `check` allows: 0x22 one-DID reads, 0x19 ReadDTCInformation, OBD Mode 01 reads, and
//! 0x14 FF FF FF (clear all DTCs) only while parked. Never 0x2E/0x2F/0x31/0x11/0x27/0x10.

/// Request address -> (name, description); replies come from address + 8. Owner's measured ECU map.
pub const ECUS: [(u16, &str, &str); 15] = [
    (0x7E0, "ECM", "엔진 제어 (내연기관·하이브리드)"), // Mode 01 responder on non-EV Hyundai/Kia (obdd profile ICE)
    (0x7E2, "VCU", "차량 제어"),
    (0x7E3, "MCU", "구동 모터 · 인버터"),
    (0x7E4, "BMS", "고전압 배터리"),
    (0x7E5, "ICCU", "충전기 · 저전압 변환"),
    (0x7E6, "SCU", "전자식 변속"),
    (0x7A0, "BDC", "바디 · 타이어 압력"),
    (0x7B3, "HVAC", "에어컨 · 히터"),
    (0x7C4, "SVM", "카메라 · 서라운드 뷰"),
    (0x7C6, "CLU", "계기반"),
    (0x7D0, "FR_RDR", "전방 레이더"),
    (0x7D1, "ESC", "ABS · 자세 제어"),
    (0x7D2, "SRS", "에어백"),
    (0x7D4, "MDPS", "전동 조향"),
    (0x730, "ADAS", "주행 보조 제어기"),
];
/// Owner 12-08: airbag (7D2) clear allowed too; same park gate as every ECU.
pub const NO_CLEAR: [u16; 0] = [];
pub const CLEAR: &str = "14FFFFFF";

const NRC: [(u8, &str); 19] = [
    (0x10, "일반 거부"),
    (0x11, "지원하지 않는 서비스"),
    (0x12, "지원하지 않는 하위 기능"),
    (0x13, "요청 길이/형식 오류"),
    (0x14, "응답이 너무 김"),
    (0x21, "바쁨 - 다시 시도"),
    (0x22, "지금 조건에서는 안 됨"),
    (0x24, "요청 순서 오류"),
    (0x31, "범위 밖 요청"),
    (0x33, "보안 접근 필요"),
    (0x72, "기록 실패"),
    (0x78, "처리 중 (응답 대기)"),
    (0x7E, "이 세션에서 지원 안 함 (하위 기능)"),
    (0x7F, "이 세션에서 지원 안 함"),
    (0x81, "회전수 너무 높음"),
    (0x83, "엔진/모터 작동 중"),
    (0x88, "차속 너무 높음"),
    (0x8F, "브레이크 스위치 미작동"),
    (0x90, "변속 레버가 P/N 아님"),
];

/// `22[0-9A-F]{4}|19[0-9A-F]{2}(?:[0-9A-F]{2}){0,5}|01[0-9A-F]{2}`, whole string.
fn is_read(req: &str) -> bool {
    let upper_hex = |b: u8| b.is_ascii_digit() || (b'A'..=b'F').contains(&b);
    req.bytes().all(upper_hex)
        && match (req.get(..2), req.len()) {
            (Some("22"), 6) | (Some("01"), 4) => true,
            (Some("19"), len) => (4..=14).contains(&len) && len % 2 == 0,
            _ => false,
        }
}

/// `22[0-9A-F]{4}`, whole string: the only request obdd's own schedule sends with service 0x22.
pub(crate) fn is_did_read(req: &str) -> bool {
    req.len() == 6 && req.starts_with("22") && is_read(req)
}

/// Err unless the web may send `req` to `ecu`. `parked`: carState says P and standstill (clear only).
pub fn check(ecu: u16, req: &str, parked: bool) -> Result<(), String> {
    let Some((_, name, _)) = ECUS.iter().find(|(address, _, _)| *address == ecu) else {
        return Err(format!("unknown ECU {ecu}"));
    };
    if req == CLEAR {
        if NO_CLEAR.contains(&ecu) {
            return Err(format!("{name}: 고장코드 지우기 금지"));
        }
        if !parked {
            return Err("P단 정차 상태에서만 지울 수 있습니다".into());
        }
        return Ok(());
    }
    if !is_read(req) {
        let head: String = req.chars().take(16).collect();
        return Err(format!("허용되지 않는 요청 '{}'", head.escape_debug()));
    }
    Ok(())
}

/// ELM327 reply text -> (total length of a multi-frame reply, hex digits of the body in upper case).
///
/// Multi-frame replies look like '024 0:62C00BFFFFFF 1:F8CA41010000C9 ...': a 3-hex-digit total length, then
/// 'n:' frame indices that are stripped. Character for character what the Python regexes do, so that odd replies
/// (NO DATA, CAN ERROR, STOPPED) reduce to the same hex text.
pub(crate) fn hex_body(reply: &str) -> (Option<usize>, String) {
    let chars: Vec<char> = reply.trim().chars().collect();
    let hex = |c: char| c.is_ascii_hexdigit();
    // ^([0-9A-Fa-f]{3})\s
    let has_total =
        chars.len() >= 4 && chars[..3].iter().all(|c| hex(*c)) && chars[3].is_whitespace();
    let total = has_total
        .then(|| usize::from_str_radix(&chars[..3].iter().collect::<String>(), 16).ok())
        .flatten();
    let rest = &chars[if has_total { 4 } else { 0 }..];
    // re.sub(r'(^|\s)[0-9A-F]+:', '', rest, flags=re.I): a frame index is a hex run that ends in ':' and starts
    // the text or follows one whitespace character, which goes with it.
    let index_end = |from: usize| {
        let run = rest[from..].iter().take_while(|c| hex(**c)).count();
        (run > 0 && rest.get(from + run) == Some(&':')).then_some(from + run + 1)
    };
    let mut body = Vec::with_capacity(rest.len());
    let mut i = 0;
    while i < rest.len() {
        let at_start = if i == 0 { index_end(0) } else { None };
        let after_space = || rest[i].is_whitespace().then(|| index_end(i + 1)).flatten();
        match at_start.or_else(after_space) {
            Some(next) => i = next,
            None => {
                body.push(rest[i]);
                i += 1;
            }
        }
    }
    // ''.join(re.findall(r'[0-9A-Fa-f]{2}', body.replace(' ', ''))).upper()
    body.retain(|c| *c != ' ');
    let mut text = String::with_capacity(body.len());
    let mut i = 0;
    while i + 1 < body.len() {
        if hex(body[i]) && hex(body[i + 1]) {
            text.extend(body[i..i + 2].iter().map(char::to_ascii_uppercase));
            i += 2;
        } else {
            i += 1;
        }
    }
    (total, text)
}

/// Whole bytes of upper-case hex text; an odd last digit is dropped.
pub fn unhex(text: &str) -> Vec<u8> {
    text.as_bytes()
        .chunks_exact(2)
        .filter_map(|pair| u8::from_str_radix(std::str::from_utf8(pair).ok()?, 16).ok())
        .collect()
}

/// ELM327 reply text -> bytes after the positive echo, or the error text.
pub fn parse(reply: &str, req: &str) -> Result<Vec<u8>, String> {
    let (total, text) = hex_body(reply);
    let slice =
        |from: usize, to: usize| -> String { req.chars().skip(from).take(to - from).collect() };
    let sid = u16::from_str_radix(&slice(0, 2), 16)
        .map_err(|_| format!("request must be hex text: '{}'", req.escape_debug()))?;
    let positive = format!("{:02X}", sid + 0x40);
    let echo = match sid {
        0x22 => positive + &slice(2, 6),
        0x19 | 0x01 => positive + &slice(2, 4),
        _ => positive,
    };
    if let Some(i) = text.find(&echo) {
        let mut bytes = unhex(&text[i + echo.len()..]);
        if let Some(total) = total.filter(|total| *total != 0) {
            bytes.truncate(total.saturating_sub(echo.len() / 2));
        }
        return Ok(bytes);
    }
    let negative = format!("7F{sid:02X}");
    let code = text
        .find(&negative)
        .and_then(|i| text.get(i + negative.len()..i + negative.len() + 2));
    if let Some(code) = code.and_then(|code| u8::from_str_radix(code, 16).ok()) {
        let why = NRC
            .iter()
            .find(|(nrc, _)| *nrc == code)
            .map_or("알 수 없음", |(_, why)| why);
        return Err(format!("거부 {code:02X}: {why}"));
    }
    let reply = reply.trim();
    if reply.to_uppercase().contains("NO DATA") || text.is_empty() {
        return Err("응답 없음".into());
    }
    Err(format!(
        "알 수 없는 응답: {}",
        reply.chars().take(60).collect::<String>()
    ))
}

#[cfg(test)]
mod tests {
    //! Request policy and reply parsing: obd/tests/test_diag.py.
    use super::*;

    const DTC_REPLY: &str = "00B 0:5902FFC10100 1:2FD18A0108AAAA"; // mask FF, U0101-00 status 2F, U118A-01 status 08

    #[test]
    fn reads_allowed() {
        for (ecu, req) in [
            (0x7E4, "220101"),
            (0x7D0, "22F187"),
            (0x7E4, "1902FF"),
            (0x7E4, "190A"),
            (0x7E3, "0100"),
            (0x7E3, "01A6"),
        ] {
            assert_eq!(check(ecu, req, false), Ok(()), "{ecu:X} {req}");
        }
    }

    #[test]
    fn everything_else_rejected() {
        for (ecu, req) in [
            (0x7E4, "2E0101AA"),
            (0x7E4, "2F010003"),
            (0x7E4, "31010203"),
            (0x7E4, "1101"),
            (0x7E4, "2701"),
            (0x7E4, "1003"),
            (0x7E4, "14FFFF00"),
            (0x7E4, "22C00B\rATMA"),
            (0x7E4, "0101FF"),
            (0x7E4, "22c00b"), // lower case never reaches the dongle either
            (0x7E4, ""),
            (0x123, "220101"),
        ] {
            assert!(check(ecu, req, true).is_err(), "{ecu:X} {req:?}");
        }
        assert_eq!(
            check(0x7E4, "22C00B\rATMA", false),
            Err("허용되지 않는 요청 '22C00B\\rATMA'".into())
        );
    }

    #[test]
    fn clear_needs_park_airbag_included() {
        assert!(check(0x7E4, CLEAR, false).is_err());
        assert_eq!(check(0x7E4, CLEAR, true), Ok(()));
        assert!(check(0x7D2, CLEAR, false).is_err());
        assert_eq!(check(0x7D2, CLEAR, true), Ok(()));
    }

    #[test]
    fn dtc_reply_and_negative_reply() {
        let data = parse(DTC_REPLY, "1902FF").unwrap();
        assert_eq!(data, [0xFF, 0xC1, 0x01, 0x00, 0x2F, 0xD1, 0x8A, 0x01, 0x08]); // total 0x00B trims the AA padding
        assert_eq!(
            parse("7F1422", CLEAR),
            Err("거부 22: 지금 조건에서는 안 됨".into())
        );
        assert_eq!(
            parse("7F2231", "22C00B"),
            Err("거부 31: 범위 밖 요청".into())
        );
        assert_eq!(parse("7F22AB", "22C00B"), Err("거부 AB: 알 수 없음".into()));
        assert_eq!(parse("54", CLEAR), Ok(vec![]));
        assert_eq!(
            parse("4100BE1FA813", "0100"),
            Ok(vec![0xBE, 0x1F, 0xA8, 0x13])
        );
        assert_eq!(
            parse("62F18B20241029", "22F18B"),
            Ok(vec![0x20, 0x24, 0x10, 0x29])
        );
        assert_eq!(parse("NO DATA", "010C"), Err("응답 없음".into()));
        assert_eq!(parse("", "010C"), Err("응답 없음".into()));
        assert_eq!(
            parse("CAN ERROR", "010C"),
            Err("알 수 없는 응답: CAN ERROR".into())
        );
    }

    #[test]
    fn hex_text_as_the_python_regexes_give_it() {
        assert_eq!(hex_body("NO DATA"), (None, "DA".into()));
        assert_eq!(hex_body("CAN ERROR"), (None, "CA".into()));
        assert_eq!(hex_body("STOPPED"), (None, "ED".into()));
        assert_eq!(hex_body("?"), (None, String::new()));
        assert_eq!(hex_body(" 6201007f9407 "), (None, "6201007F9407".into()));
        assert_eq!(
            hex_body("024 0:62C00BFF 1:F8CA A:41 x1:22"),
            (Some(0x24), "62C00BFFF8CA4122".into())
        );
    }
}
