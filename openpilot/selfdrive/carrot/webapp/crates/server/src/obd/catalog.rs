//! Read-only subset used by the diagnostic dialog. Keep the catalog order
//! and watched DIDs in sync with carrot/obd/diag.py.
use super::Failure;
use carrot_protocol::obd::{ObdDid, ObdEcu};
use serde_json::Value;

const ECM: u16 = 0x7E0;
const MCU: u16 = 0x7E3;

type Entry = (u16, &'static str, &'static [u16]);

const ECUS: &[Entry] = &[
    (ECM, "ECM", &[]),
    (0x7E2, "VCU", &[]),
    (MCU, "MCU", &[0xE001]),
    (
        0x7E4,
        "BMS",
        &[
            0x0101, 0x0102, 0x0103, 0x0104, 0x0105, 0x0106, 0x0107, 0x0108, 0x010A, 0x010B, 0x010C,
            0x0111, 0x0114, 0x0130, 0x0131, 0x0132, 0x0133, 0x0134, 0x0135, 0x0136, 0x0137, 0x0138,
            0x01F2,
        ],
    ),
    (0x7E5, "ICCU", &[0xE011]),
    (0x7E6, "SCU", &[0x01A0]),
    (0x7A0, "BDC", &[0xC00B]),
    (
        0x7B3,
        "HVAC",
        &[
            0x0100, 0x0101, 0x0102, 0x0103, 0x01A0, 0x01A1, 0x01A2, 0x01A3,
        ],
    ),
    (0x7C4, "SVM", &[0x0100, 0x0101, 0x0102, 0x0103]),
    (
        0x7C6,
        "CLU",
        &[0x0100, 0x0101, 0x0102, 0x0103, 0x010A, 0x0110, 0x01A0],
    ),
    (
        0x7D0,
        "FR_RDR",
        &[
            0x0121, 0x0123, 0x0125, 0x0126, 0x0127, 0x0128, 0x0129, 0x0131, 0x0171,
        ],
    ),
    (0x7D1, "ESC", &[0x0100, 0x0104, 0x0105, 0x0106, 0x0109]),
    (0x7D2, "SRS", &[0x0149, 0x01D0]),
    (0x7D4, "MDPS", &[0x0101, 0x0102, 0x0112]),
    (0x730, "ADAS", &[]),
];

// The quick module-info scan selects only the flagged identification DIDs.
const IDENT: &[(u16, bool)] = &[
    (0xF180, false),
    (0xF181, false),
    (0xF182, false),
    (0xF186, false),
    (0xF187, true),
    (0xF188, false),
    (0xF189, true),
    (0xF18A, false),
    (0xF18B, true),
    (0xF18C, false),
    (0xF190, true),
    (0xF191, true),
    (0xF192, false),
    (0xF193, false),
    (0xF194, false),
    (0xF195, false),
    (0xF197, false),
    (0xF199, false),
    (0xF19D, false),
    (0xF19E, false),
];

pub(super) fn catalog() -> Vec<ObdEcu> {
    ECUS.iter()
        .map(|&(address, name, dids)| ObdEcu {
            ecu: format!("{address:03X}"),
            name: name.into(),
            dids: dids.iter().map(|did| format!("{did:04X}")).collect(),
        })
        .collect()
}

pub(super) fn ident() -> Vec<String> {
    IDENT.iter().map(|(did, _)| format!("{did:04X}")).collect()
}

pub(super) fn quick_ident() -> Vec<String> {
    IDENT
        .iter()
        .filter(|(_, quick)| *quick)
        .map(|(did, _)| format!("{did:04X}"))
        .collect()
}

fn responder(profile: &str) -> Option<u16> {
    match profile {
        "ice" => Some(ECM),
        "ev" => Some(MCU),
        _ => None,
    }
}

pub(super) fn mode01(profile: &str) -> String {
    responder(profile)
        .map(|address| format!("{address:03X}"))
        .unwrap_or_default()
}

fn canonical_hex(text: &str) -> bool {
    text.bytes().all(|b| matches!(b, b'0'..=b'9' | b'A'..=b'F'))
}

fn number(text: &str, width: usize) -> Result<u16, Failure> {
    if text.len() != width || !canonical_hex(text) {
        return Err(Failure::Invalid);
    }
    u16::from_str_radix(text, 16).map_err(|_| Failure::Invalid)
}

fn entry(ecu: &str) -> Result<Entry, Failure> {
    let address = number(ecu, 3)?;
    ECUS.iter()
        .copied()
        .find(|&(id, _, _)| id == address)
        .ok_or(Failure::Invalid)
}

pub(super) fn watch(ecu: &str) -> Result<u16, Failure> {
    let (address, _, dids) = entry(ecu)?;
    if dids.is_empty() {
        return Err(Failure::Invalid);
    }
    Ok(address)
}

pub(super) fn request(ecu: &str, req: &str, profile: &str) -> Result<u16, Failure> {
    let (address, _, dids) = entry(ecu)?;
    let allowed = if let Some(pid) = req.strip_prefix("01") {
        // The dialog follows supported-PID bitmaps, including PIDs without formulas.
        responder(profile) == Some(address) && pid.len() == 2 && canonical_hex(pid)
    } else if let Some(did) = req.strip_prefix("22") {
        let did = number(did, 4)?;
        dids.contains(&did) || IDENT.iter().any(|&(ident, _)| ident == did)
    } else {
        req == "1902FF"
    };
    allowed.then_some(address).ok_or(Failure::Invalid)
}

fn reading(pair: &Value) -> Option<(&str, f64)> {
    let [payload, age] = pair.as_array()?.as_slice() else {
        return None;
    };
    let hex = payload.as_str()?;
    let age = age.as_f64()?;
    if hex.is_empty()
        || hex.len() > 8192
        || !hex.len().is_multiple_of(2)
        || !hex.bytes().all(|b| b.is_ascii_hexdigit())
        || age < 0.0
        || !age.is_finite()
    {
        return None;
    }
    Some((hex, age))
}

pub(super) fn watched_rows(ecu: &str, live: &Value) -> Vec<ObdDid> {
    let Ok((_, _, dids)) = entry(ecu) else {
        return Vec::new();
    };
    dids.iter()
        .map(|id| {
            let did = format!("{id:04X}");
            let sample = live["dids"].get(format!("{ecu}:{did}")).and_then(reading);
            ObdDid {
                did,
                hex: sample.map_or_else(String::new, |(hex, _)| hex.to_ascii_uppercase()),
                age: sample.map(|(_, age)| age),
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn catalog_and_request_policy_agree() {
        let ecus = catalog();
        assert_eq!(ecus.len(), 15);
        assert_eq!(ecus.iter().filter(|e| !e.dids.is_empty()).count(), 12);
        assert_eq!(ident().len(), 20);
        assert_eq!(quick_ident(), ["F187", "F189", "F18B", "F190", "F191"]);
        for e in ecus {
            assert_eq!(e.ecu.len(), 3);
            assert_eq!(watch(&e.ecu).is_ok(), !e.dids.is_empty());
            assert!(request(&e.ecu, "1902FF", "ev").is_ok());
            for did in e.dids.into_iter().chain(ident()) {
                assert_eq!(did.len(), 4);
                assert!(request(&e.ecu, &format!("22{did}"), "ev").is_ok());
            }
        }
    }

    #[test]
    fn only_profile_matched_mode01_and_exact_named_reads_pass() {
        assert_eq!(mode01("ice"), "7E0");
        assert_eq!(mode01("ev"), "7E3");
        assert!(matches!(request("7E0", "010C", "ice"), Ok(ECM)));
        assert!(matches!(request("7E3", "01E0", "ev"), Ok(MCU)));
        assert!(request("7E3", "0100", "").is_err());
        assert!(request("7E3", "0100", "ice").is_err());
        for ecu in ["7e4", "07E4", "7DF", "7FF", "7E4 ", "+E4"] {
            assert!(watch(ecu).is_err());
            assert!(request(ecu, "1902FF", "ev").is_err());
        }
        for req in [
            "0100",
            "14FFFFFF",
            "2E010100",
            "1902",
            "1902FF00",
            "1902ff",
            "22C00B",
            "220109",
            "22F183",
            "22f190",
            "22F190\n",
            "2201010102",
        ] {
            assert!(matches!(request("7E4", req, "ev"), Err(Failure::Invalid)));
        }
        for req in ["01", "01+1", "010a", "01FF00", "01GG", "01é"] {
            assert!(request("7E0", req, "ice").is_err());
        }
    }

    #[test]
    fn watch_projects_only_the_selected_catalog_and_complete_pairs() {
        let live = json!({"dids": {
            "7E4:0101": ["00af", 0.5], "7E4:0102": ["123", 1], "7E4:0103": ["ZZ", 1],
            "7E4:0104": ["FF", -1], "7E4:0105": ["AB", null], "7E4:0106": ["FF", 1, 2],
            "7E4:0107": ["", 1], "7E4:0109": ["FF", 1], "7B3:0108": ["FF", 1]
        }});
        let rows = watched_rows("7E4", &live);
        assert_eq!(rows.len(), 23);
        assert_eq!(rows[0].did, "0101");
        assert_eq!(rows[0].hex, "00AF");
        assert_eq!(rows[0].age, Some(0.5));
        assert!(
            rows[1..]
                .iter()
                .all(|r| r.hex.is_empty() && r.age.is_none())
        );
        assert!(watched_rows("7FF", &live).is_empty());
        assert!(watched_rows("7E0", &live).is_empty());
    }
}
