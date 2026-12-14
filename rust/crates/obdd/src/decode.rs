//! Pure decoders (obd/decode.py): UDS 0x22 payloads (bytes after the 62 xx xx echo) -> obdData field values.
//! Ioniq 5 PE (E-GMP, 192S); every Hyundai/Kia EV uses this set as is. Non-EV cars: Mode 01 `PIDS` below.
//!
//! Index 0 is the first byte after the echo. A decoder returns nothing when its payload is too short, so a
//! truncated reply leaves the fields unknown (NaN on the wire) instead of guessing.
use std::collections::BTreeMap;

/// (request header, data identifier).
pub type Key = (u16, u16);

pub const TIRES: Key = (0x7A0, 0xC00B); // BDC/TPMS
/// 32 cells each, cells 1..192 in this order.
pub const CELL_DIDS: [u16; 6] = [0x0102, 0x0103, 0x0104, 0x010A, 0x010B, 0x010C];
/// 16 modules each, modules 1..32 in this order (6 cells per module).
pub const DET_DIDS: [u16; 2] = [0x0135, 0x0136];
/// Non-EV Hyundai/Kia: SAE J1979 Mode 01 from the engine ECU. A PID is stored as the pseudo-DID 0xF400 | pid so
/// `latest`/`raw` keep one (ecu, did) shape for both kinds of read.
pub const ENGINE_ECU: u16 = 0x7E0;
pub const PID_BASE: u16 = 0xF400;
const BMS: u16 = 0x7E4;

/// What the fresh payloads say. A name missing from `numbers` is unknown; a list is empty until it is read.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Values {
    /// obdData field name -> value: the Float32 fields and the four UInt8 cell numbers.
    pub numbers: BTreeMap<&'static str, f64>,
    /// B01..B16; NaN for the half not read.
    pub module_temps: Vec<f64>,
    pub cell_voltages: Vec<f64>,
    pub module_deterioration: Vec<f64>,
    /// FL, FR, RL, RR as (psi, degC).
    pub tires: Vec<(f64, f64)>,
}

/// One decoder's result; empty when the payload is too short.
#[derive(Debug, Default, PartialEq)]
pub struct Part {
    pub numbers: Vec<(&'static str, f64)>,
    /// Module temperatures this payload carries (0101: B01..B05, 0105: B06..B16).
    pub temps: Vec<f64>,
}

fn s8(x: u8) -> f64 {
    f64::from(x as i8)
}

fn u16_at(b: &[u8], o: usize) -> u16 {
    u16::from_be_bytes([b[o], b[o + 1]])
}

fn s16_at(b: &[u8], o: usize) -> i16 {
    i16::from_be_bytes([b[o], b[o + 1]])
}

fn u32_at(b: &[u8], o: usize) -> f64 {
    f64::from(u32::from_be_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]))
}

/// 7E4 220101: SOC, pack V/A, temperatures, cell extremes, cumulative counters, motor rpm.
pub fn bms_0101(b: &[u8]) -> Part {
    if b.len() < 59 {
        return Part::default();
    }
    let volts = f64::from(u16_at(b, 12)) / 10.0;
    let amps = f64::from(s16_at(b, 10)) / 10.0;
    Part {
        numbers: vec![
            ("socBms", f64::from(b[4]) / 2.0),
            ("requestedChargeCurrent", f64::from(u16_at(b, 7)) / 10.0),
            ("packCurrent", amps), // + discharge
            ("packVoltage", volts),
            ("packPower", volts * amps / 1000.0),
            ("battTempMax", s8(b[14])),
            ("battTempMin", s8(b[15])),
            ("cellVoltageMax", f64::from(b[23]) / 50.0),
            ("cellVoltageMaxNo", f64::from(b[24])),
            ("cellVoltageMin", f64::from(b[25]) / 50.0),
            ("cellVoltageMinNo", f64::from(b[26])),
            ("auxBatteryVoltage", f64::from(b[29]) / 10.0),
            ("cumChargeAh", u32_at(b, 30) / 10.0),
            ("cumDischargeAh", u32_at(b, 34) / 10.0),
            ("cumEnergyCharged", u32_at(b, 38) / 10.0),
            ("cumEnergyDischarged", u32_at(b, 42) / 10.0),
            ("operatingHours", u32_at(b, 46) / 3600.0),
            ("inverterCapVoltage", f64::from(u16_at(b, 51))),
            ("motorRpmRear", f64::from(s16_at(b, 53))),
            ("motorRpmFront", f64::from(s16_at(b, 55))), // RWD car: front is always 0
            ("isolationKohm", f64::from(u16_at(b, 57))),
        ],
        temps: b[16..21].iter().map(|x| s8(*x)).collect(), // B01..B05; B06..B16 are in 220105
    }
}

/// 7E4 220105: SOH, display SOC, power limits, remaining energy, heater and module B06..B16 temperatures.
pub fn bms_0105(b: &[u8]) -> Part {
    if b.len() < 43 {
        return Part::default();
    }
    Part {
        numbers: vec![
            ("availChargePower", f64::from(u16_at(b, 16)) / 100.0),
            ("availDischargePower", f64::from(u16_at(b, 18)) / 100.0),
            ("battHeaterTemp", s8(b[23])),
            ("soh", f64::from(u16_at(b, 25)) / 10.0),
            // Wh*2 -> kWh
            (
                "remainingEnergy",
                f64::from(u32::from(u16_at(b, 28)) * 2) / 1000.0,
            ),
            ("socDisplay", f64::from(b[31]) / 2.0),
            // Torque map ab / ae: "Maximum / Minimum Deterioration Cell No". 09-24: ab = 84 sits in module 14
            // (cells 79..84), one of the two lowest modules, so ab pairs with the lowest % (deteriorationMin).
            ("deteriorationMinCellNo", f64::from(b[27])),
            ("deteriorationMaxCellNo", f64::from(b[30])),
        ],
        // B06..B12, B13..B16
        temps: b[9..16].iter().chain(&b[39..43]).map(|x| s8(*x)).collect(),
    }
}

/// 7E3 22E001, little-endian (owner's own decode of 09-17/18 drives, not in the Torque map).
pub fn mcu_e001(b: &[u8]) -> Part {
    if b.len() < 26 {
        return Part::default();
    }
    let le = |o: usize| u16::from_le_bytes([b[o], b[o + 1]]);
    Part {
        numbers: vec![
            ("dcLinkVoltage", f64::from(le(6)) * 0.02),
            ("motorTorque", f64::from(le(18) as i16) * 0.1),
            // Bytes 24-25 / 100: listed as motor temperature; the 09-23 logger still marked it unconfirmed.
            ("mcuTemp", f64::from(le(24)) / 100.0),
        ],
        temps: Vec::new(),
    }
}

/// 7B3 220100 (FATC): Torque map letters F/G.
pub fn hvac_0100(b: &[u8]) -> Part {
    if b.len() < 7 {
        return Part::default();
    }
    Part {
        numbers: vec![
            ("indoorTemp", f64::from(b[5]) / 2.0 - 40.0),
            ("outdoorTemp", f64::from(b[6]) / 2.0 - 40.0),
        ],
        temps: Vec::new(),
    }
}

/// 7A0 22C00B: per wheel FL, FR, RL, RR a 5-byte block; pressure psi*5 at 4+5i, temperature degC+50 at 5+5i.
pub fn tires(b: &[u8]) -> Vec<(f64, f64)> {
    if b.len() < 21 {
        return Vec::new();
    }
    (0..4)
        .map(|i| {
            (
                f64::from(b[4 + 5 * i]) / 5.0,
                f64::from(b[5 + 5 * i]) - 50.0,
            )
        })
        .collect()
}

/// 7E4 220135/220136: 32 u16 at bytes 4..67, 0.1 %. The odd slots hold the 16 module values, the even slots read
/// 100.0. 100.0 = new, lower = more worn.
pub fn deterioration(b: &[u8]) -> Vec<f64> {
    if b.len() < 68 {
        return Vec::new();
    }
    (0..16)
        .map(|i| f64::from(u16_at(b, 6 + 4 * i)) / 10.0)
        .collect()
}

/// 7E4 220102..22010C: 32 cell voltages at bytes 4..35, V*50.
pub fn cells(b: &[u8]) -> Vec<f64> {
    if b.len() < 36 {
        return Vec::new();
    }
    b[4..36].iter().map(|x| f64::from(*x) / 50.0).collect()
}

fn percent(b: &[u8]) -> f64 {
    f64::from(u16::from(b[0]) * 100) / 255.0
}

fn minus_40(b: &[u8]) -> f64 {
    f64::from(b[0]) - 40.0
}

type Formula = fn(&[u8]) -> f64;
/// (PID, obdData field, bytes needed, SAE J1979 formula).
pub const PIDS: [(u8, &str, usize, Formula); 7] = [
    (0x0C, "engineRpm", 2, |b| f64::from(u16_at(b, 0)) / 4.0),
    (0x05, "coolantTemp", 1, minus_40),
    (0x04, "engineLoad", 1, percent),
    (0x0F, "intakeAirTemp", 1, minus_40),
    (0x2F, "fuelLevel", 1, percent),
    (0x42, "controlModuleVoltage", 2, |b| {
        f64::from(u16_at(b, 0)) / 1000.0
    }),
    (0x46, "ambientAirTemp", 1, minus_40),
];

type Decoder = fn(&[u8]) -> Part;
pub const DECODERS: [(Key, Decoder); 4] = [
    ((BMS, 0x0101), bms_0101),
    ((BMS, 0x0105), bms_0105),
    ((0x7E3, 0xE001), mcu_e001),
    ((0x7B3, 0x0100), hvac_0100),
];

fn or_nan(block: Vec<f64>, width: usize) -> Vec<f64> {
    if block.is_empty() {
        vec![f64::NAN; width]
    } else {
        block
    }
}

/// Each block as read, `width` NaN for a block not read; nothing at all when no block was read.
fn joined(blocks: Vec<Vec<f64>>, width: usize) -> Vec<f64> {
    if blocks.iter().all(Vec::is_empty) {
        return Vec::new();
    }
    blocks
        .into_iter()
        .flat_map(|block| or_nan(block, width))
        .collect()
}

/// {(ecu, did): payload} -> obdData values. Absent names mean unknown (NaN / empty list / 0 for the cell numbers).
pub fn decode_all(latest: &BTreeMap<Key, &[u8]>) -> Values {
    let mut out = Values::default();
    let (mut low, mut high) = (Vec::new(), Vec::new());
    for (key, decoder) in DECODERS {
        if let Some(payload) = latest.get(&key) {
            let part = decoder(payload);
            out.numbers.extend(part.numbers);
            match key.1 {
                0x0101 => low = part.temps,
                0x0105 => high = part.temps,
                _ => {}
            }
        }
    }
    if !low.is_empty() || !high.is_empty() {
        out.module_temps = or_nan(low, 5);
        out.module_temps.extend(or_nan(high, 11));
    }
    let blocks = |dids: &[u16], decoder: fn(&[u8]) -> Vec<f64>| -> Vec<Vec<f64>> {
        dids.iter()
            .map(|did| {
                latest
                    .get(&(BMS, *did))
                    .map(|p| decoder(p))
                    .unwrap_or_default()
            })
            .collect()
    };
    out.cell_voltages = joined(blocks(&CELL_DIDS, cells), 32);
    out.module_deterioration = joined(blocks(&DET_DIDS, deterioration), 16);
    let known = out
        .module_deterioration
        .iter()
        .copied()
        .filter(|v| !v.is_nan());
    if let (Some(min), Some(max)) = (known.clone().reduce(f64::min), known.reduce(f64::max)) {
        out.numbers.insert("deteriorationMin", min);
        out.numbers.insert("deteriorationMax", max);
    }
    if let Some(payload) = latest.get(&TIRES) {
        out.tires = tires(payload);
    }
    for (pid, name, need, formula) in PIDS {
        if let Some(data) = latest.get(&(ENGINE_ECU, PID_BASE | u16::from(pid))) {
            if data.len() >= need {
                out.numbers.insert(name, formula(data));
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    //! Decoders against real ELM327 replies from this car (Ioniq 5 PE): obd/tests/test_decode.py.
    use super::*;
    use crate::{
        elm327::payload,
        fixtures::{latest, r0924, C00B_1208, DET_M_0924},
    };

    // Same record, decoded by the owner's logger (Torque map formulas + own MCU decode).
    const CSV_0924: [(&str, f64); 36] = [
        ("socBms", 91.5),
        ("socDisplay", 94.0),
        ("soh", 97.8),
        ("packVoltage", 782.4),
        ("packCurrent", 1.4),
        ("packPower", 1.0954),
        ("battTempMax", 29.0),
        ("battTempMin", 29.0),
        ("battHeaterTemp", 33.0),
        ("availChargePower", 180.76),
        ("availDischargePower", 277.0),
        ("cellVoltageMax", 4.06),
        ("cellVoltageMaxNo", 178.0),
        ("cellVoltageMin", 4.06),
        ("cellVoltageMinNo", 13.0),
        ("cumEnergyCharged", 2450.0),
        ("cumEnergyDischarged", 2380.2),
        ("cumChargeAh", 3245.8),
        ("cumDischargeAh", 3216.5),
        ("operatingHours", 1484.6058),
        ("isolationKohm", 3000.0),
        ("auxBatteryVoltage", 13.4),
        ("motorRpmRear", 0.0),
        ("motorRpmFront", 0.0),
        ("inverterCapVoltage", 780.0),
        ("remainingEnergy", 74.826),
        ("indoorTemp", 22.0),
        ("outdoorTemp", 33.0),
        ("requestedChargeCurrent", 0.0),
        ("dcLinkVoltage", 780.38),
        ("motorTorque", 0.0),
        ("mcuTemp", 31.84),
        ("deteriorationMin", 96.8),
        ("deteriorationMax", 100.0), // det_min; det_m01 is the only 100.0
        ("deteriorationMinCellNo", 84.0),
        ("deteriorationMaxCellNo", 0.0),
    ];

    fn close(got: &[f64], want: &[f64]) -> bool {
        got.len() == want.len() && got.iter().zip(want).all(|(g, w)| (g - w).abs() < 1e-6)
    }

    fn decoded(replies: &[(Key, Vec<u8>)]) -> Values {
        decode_all(&replies.iter().map(|(k, p)| (*k, p.as_slice())).collect())
    }

    /// decode_all of the one 7E4 payload `did`, cut to `keep` bytes.
    fn only(did: u16, keep: usize) -> Values {
        let mut all = latest(&r0924());
        all.retain(|(key, _)| *key == (BMS, did));
        all[0].1.truncate(keep);
        decoded(&all)
    }

    #[test]
    fn tires_from_the_1208_comma_read() {
        let b = payload(C00B_1208, "22C00B");
        assert_eq!(b.len(), 0x24 - 3); // length header trims the AA padding
        let want = [(40.4, 15.0), (40.2, 15.0), (40.2, 16.0), (40.0, 16.0)]; // FL FR RL RR
        assert_eq!(tires(&b), want);
    }

    #[test]
    fn full_cycle_matches_owner_decoded_log() {
        let out = decoded(&latest(&r0924()));
        for (name, want) in CSV_0924 {
            assert!((out.numbers[name] - want).abs() < 1e-3, "{name}");
        }
        let want = [(34.8, 32.0), (34.6, 32.0), (38.6, 29.0), (38.2, 29.0)];
        assert_eq!(out.tires, want);
        let mut temps = vec![29.0; 16]; // B01..B16, B07 = 28
        temps[6] = 28.0;
        assert_eq!(out.module_temps, temps);
        assert_eq!(out.cell_voltages, vec![4.06; 192]);
        assert!(close(&out.module_deterioration, &DET_M_0924)); // det_n = 32
                                                                // 6 cells per module: the "max deterioration" cell 84 is in module 14, one of the two lowest
        assert!((out.module_deterioration[(84 - 1) / 6] - 96.8).abs() < 1e-6);
    }

    #[test]
    fn unknown_stays_absent_or_nan() {
        assert_eq!(decode_all(&BTreeMap::new()), Values::default());
        // Truncated reply: decoder refuses instead of reading past the end
        let full = &latest(&r0924())[0];
        assert_eq!(full.0, (BMS, 0x0101));
        assert_eq!(bms_0101(&full.1[..40]), Part::default());
        let only_0105 = only(0x0105, usize::MAX);
        assert!(!only_0105.numbers.contains_key("socBms"));
        assert!((only_0105.numbers["soh"] - 97.8).abs() < 1e-6);
        assert!(only_0105.module_temps[..5].iter().all(|t| t.is_nan()));
        let mut high = vec![29.0; 11];
        high[1] = 28.0;
        assert_eq!(only_0105.module_temps[5..], high);
        let one_block = only(0x0103, usize::MAX);
        assert!(one_block.cell_voltages[..32].iter().all(|v| v.is_nan()));
        assert_eq!(one_block.cell_voltages[32..64], [4.06; 32]);
        assert!(one_block.tires.is_empty());
        let half = only(0x0136, usize::MAX);
        assert!(half.module_deterioration[..16].iter().all(|v| v.is_nan()));
        assert!(close(&half.module_deterioration[16..], &DET_M_0924[16..]));
        assert!((half.numbers["deteriorationMin"] - 96.8).abs() < 1e-6);
        assert!((half.numbers["deteriorationMax"] - 99.8).abs() < 1e-6);
        assert!(only(0x0135, 60).module_deterioration.is_empty()); // truncated
    }

    #[test]
    fn mode01_formulas() {
        let replies = [
            ((ENGINE_ECU, 0xF40C), vec![0x0C, 0x80]),
            ((ENGINE_ECU, 0xF405), vec![0x7B]),
            ((ENGINE_ECU, 0xF42F), vec![0xFF]),
            ((ENGINE_ECU, 0xF442), vec![0x3A, 0x98]),
            ((ENGINE_ECU, 0xF446), vec![0x32]),
            ((ENGINE_ECU, 0xF404), vec![]), // too short: stays unknown
        ];
        let out = decoded(&replies).numbers;
        assert_eq!(out["engineRpm"], 800.0);
        assert_eq!(out["coolantTemp"], 83.0);
        assert_eq!(out["fuelLevel"], 100.0);
        assert_eq!(out["controlModuleVoltage"], 15.0);
        assert_eq!(out["ambientAirTemp"], 10.0);
        assert!(!out.contains_key("engineLoad") && !out.contains_key("socBms"));
    }
}
