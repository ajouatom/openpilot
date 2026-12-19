//! Real ELM327 replies from the owner's Ioniq 5 PE (obd/tests/test_decode.py). Expected values are the owner's own
//! decoded log (ioniq5_log_20260924_170610.csv, first row; parked, charged) and the 12-08 comma read.
//! Generated from the Python test data; do not retype.
use crate::{
    decode::{Key, CELL_DIDS},
    elm327::payload,
};

/// 2026-12-08, comma four -> infocar180, 7A0 22C00B
pub const C00B_1208: &str = concat!(
    "024 0:62C00BFFFFFF 1:F8CA41010000C9 2:41010000C94201 3:0000C842010000 ",
    "4:39A3B5A3B5A4B6 5:A4B6AAAAAAAAAA",
);

/// 2026-09-24 17:06:30, same car, raw replies of one cycle: ((request header, request), reply).
const R0924: [((u16, &str), &str); 7] = [
    (
        (0x7E4, "220101"),
        concat!(
            "03E 0:620101EFFBE7 1:EFB70000000000 2:000E1E901D1D1D 3:1D1D1D1D0049CB ",
            "4:B2CB0D00008600 5:007ECA00007DA5 6:00005FB400005C 7:FA00518D450003 8:0C000000000BB8",
        ),
    ),
    (
        (0x7E4, "220105"),
        concat!(
            "02E 0:6201051FFB74 1:0F141E0D021B1D 2:1C1D1D1D1D1D46 3:9C6C3400005021 ",
            "4:0003D254922500 5:BC000000000000 6:001D1D1D1DAAAA",
        ),
    ),
    (
        (0x7E3, "22E001"),
        concat!(
            "0CB 0:62E001FFFFFF 1:FF06906B986534 2:00000000D63400 3:00000000001C00 ",
            "4:700C470F0000FB 5:FFFAFFFEFFCDAB 6:0D0905A605080B 7:4704C2CD020065 8:F306009AFB680E ",
            "9:C1CDEB03CD01C1 A:CDE8035E000000 B:00000000000000 C:00000000000000 D:00000000000000 ",
            "E:00000000000000 F:00000000000000 0:00000000000000 1:00000000000000 2:00000000000000 ",
            "3:00000000000066 4:0000000000003E 5:00000000000000 6:00000000000000 7:00000000000000 ",
            "8:00000000000000 9:00000000000000 A:00000000000000 B:00000000000000 C:00000000000000 ",
            "D:00AAAAAAAAAAAA",
        ),
    ),
    (
        (0x7A0, "22C00B"),
        concat!(
            "024 0:62C00BFFFFFF 1:F8AE52010000AD 2:52010000C14F01 3:0000BF4F010000 ",
            "4:FF9EB09EB09EB0 5:9EB0AAAAAAAAAA",
        ),
    ),
    (
        (0x7B3, "220100"),
        concat!(
            "027 0:6201007F9407 1:C8FF7C92570010 2:5A0010FFFFF0FF 3:0FFFFFFFFFFFFF ",
            "4:FF20545D6100FF 5:FF01FFFFFFAAAA",
        ),
    ),
    (
        (0x7E4, "220135"),
        concat!(
            "047 0:620135FFFFFF 1:FF03E803E803E8 2:03DC03E803E203 3:E803D603E803DE ",
            "4:03E803D603E803 5:DE03E803E203E8 6:03E603E803D403 7:E803E403E803D6 8:03E803E403E803 ",
            "9:C803E803E403E8 A:03DEAAAAAAAAAA",
        ),
    ),
    (
        (0x7E4, "220136"),
        concat!(
            "047 0:620136FFFFFF 1:FF03E803E403E8 2:03DA03E803E403 3:E803DC03E803DA ",
            "4:03E803D803E803 5:E203E803DE03E6 6:03DE03E803D403 7:E803E003E803C8 8:03E803E603E803 ",
            "9:D603E803E403E8 A:03E2AAAAAAAAAA",
        ),
    ),
];

pub type Replies = Vec<((u16, String), String)>;

pub fn r0924() -> Replies {
    let mut all: Replies = R0924
        .iter()
        .map(|((ecu, req), text)| ((*ecu, (*req).to_owned()), (*text).to_owned()))
        .collect();
    for did in CELL_DIDS {
        // all 192 cells read 0xCB = 4.06 V in that record
        let text = format!(
            "027 0:62{did:04X}FFFFFF 1:FFCBCBCBCBCBCB 2:CBCBCBCBCBCBCB 3:CBCBCBCBCBCBCB 4:CBCBCBCBCBCBCB 5:CBCBCBCBCBAAAA"
        );
        all.push(((0x7E4, format!("22{did:04X}")), text));
    }
    all
}

/// det_m01..32 of the same record, decoded by the owner's logger.
pub const DET_M_0924: [f64; 32] = [
    100.0, 98.8, 99.4, 98.2, 99.0, 98.2, 99.0, 99.4, 99.8, 98.0, 99.6, 98.2, 99.6, 96.8, 99.6,
    99.0, 99.6, 98.6, 99.6, 98.8, 98.6, 98.4, 99.4, 99.0, 99.0, 98.0, 99.2, 96.8, 99.8, 98.2, 99.6,
    99.4,
];

/// {(ecu, did): payload} of the replies, in their order.
pub fn latest(replies: &Replies) -> Vec<(Key, Vec<u8>)> {
    replies
        .iter()
        .map(|((ecu, req), text)| {
            let did = u16::from_str_radix(&req[2..], 16).expect("0x22 request");
            ((*ecu, did), payload(text, req))
        })
        .collect()
}
