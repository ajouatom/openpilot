//! The GV80's SPAS2 echo: port of joongyu01/carrot-wip-dev
//! `hyundaicanfd.create_spas_messages` with `spas2_template` (658496bd8).
//!
//! The GV80's own SPAS2 carries constant fields its body controller may
//! validate (bytes 3/4 = 01, 10..13 = 80, 15 = 03, 20 = 10; 10-26 rlog
//! 00000331), and the parking ECU's own lamp frames carry byte 18 = 0x40
//! together with BLINKER_CONTROL 3/4 (11-20 auto-parking logs; its idle
//! frames have 0). A zero-filled copy never lit the GV80 lamps (10-27), so
//! ours is the car's frame with only the request changed. Every other car
//! keeps the zero-filled frame that lit the lamp on the Ioniq 5 and EV4.
//!
//! panda lets these bytes out only with a firmware built from the safety
//! code that has the SPAS2 stock-field exception.
use super::spas;
use openpilot_can::Frame;

const SPAS2: u32 = 0x16a;
/// The stock fields the DBC names: BYTE3, BYTE4, BYTE10..BYTE15, BYTE20.
const FIELDS: [usize; 9] = [3, 4, 10, 11, 12, 13, 14, 15, 20];

fn valid(frame: &Frame) -> bool {
    frame.address == SPAS2
        && frame.data.len() == 32
        && u16::from_le_bytes([frame.data[0], frame.data[1]]) == spas::checksum(SPAS2, &frame.data)
}

/// Keeps the car's latest valid SPAS2 in `stock`.
pub fn remember(stock: &mut [u8; 32], frame: &Frame) {
    if valid(frame) {
        stock.copy_from_slice(&frame.data);
    }
}

/// Our SPAS2 with the car's constant fields and, on a side request, byte 18
/// = 0x40. Without `stock` (every car but the GV80) and for any other frame:
/// unchanged.
pub fn echo(mut frame: Frame, stock: Option<&[u8; 32]>) -> Frame {
    let Some(stock) = stock else {
        return frame;
    };
    if frame.address != SPAS2 || frame.data.len() != 32 {
        return frame;
    }
    for i in FIELDS {
        frame.data[i] = stock[i];
    }
    if matches!(frame.data[16] >> 5, 3 | 4) {
        frame.data[18] = 0x40;
    }
    let crc = spas::checksum(SPAS2, &frame.data).to_le_bytes();
    frame.data[..2].copy_from_slice(&crc);
    frame
}

/// GV80 stock 0x16A, 10-26 rlog 00000331 (the only body it sent).
#[cfg(test)]
pub(super) fn gv80_stock(counter: u8) -> Frame {
    let mut frame = spas::frame(SPAS2, counter, None, 0);
    frame.data[3] = 0x01;
    frame.data[4] = 0x01;
    frame.data[10..14].fill(0x80);
    frame.data[15] = 0x03;
    frame.data[20] = 0x10;
    let crc = spas::checksum(SPAS2, &frame.data).to_le_bytes();
    frame.data[..2].copy_from_slice(&crc);
    frame
}

#[cfg(test)]
mod tests {
    //! `opendbc/car/hyundai/tests/test_spas_echo.py`.
    use super::*;
    use spas::Direction;

    fn stock() -> [u8; 32] {
        gv80_stock(0).data.try_into().unwrap()
    }

    #[test]
    fn the_gv80_echo_keeps_the_stock_bytes() {
        let stock = stock();
        for (blink, direction) in [
            (3, Some(Direction::Left)),
            (4, Some(Direction::Right)),
            (0, None),
        ] {
            let ours = echo(spas::frame(SPAS2, 7, direction, 0), Some(&stock));
            assert_eq!(ours.data[3..16], stock[3..16]);
            assert_eq!(ours.data[16], blink << 5);
            // byte 18 = 0x40 with a side request, as the parking ECU's own
            // lamp frames; idle stays 0
            assert_eq!(ours.data[18], if blink == 0 { 0 } else { 0x40 });
            assert_eq!(ours.data[17], stock[17]);
            assert_eq!(ours.data[19..], stock[19..]);
            assert_eq!(ours.data[2], 7, "our counter stays");
            assert!(valid(&ours), "checksum redone");
        }
    }

    #[test]
    fn before_the_cars_first_frame_only_byte_18_is_set() {
        let ours = echo(
            spas::frame(SPAS2, 7, Some(Direction::Right), 0),
            Some(&[0; 32]),
        );
        assert!(ours.data[3..16].iter().all(|b| *b == 0));
        assert_eq!((ours.data[16], ours.data[18]), (4 << 5, 0x40));
        assert!(ours.data[19..].iter().all(|b| *b == 0));
    }

    #[test]
    fn other_cars_and_other_frames_stay_as_they_are() {
        let left = spas::frame(SPAS2, 7, Some(Direction::Left), 0);
        assert_eq!(echo(left.clone(), None).data, left.data);
        let spas1 = spas::frame(0x165, 7, None, 0);
        assert_eq!(echo(spas1.clone(), Some(&stock())).data, spas1.data);
    }

    #[test]
    fn only_a_valid_spas2_is_remembered() {
        let mut kept = [0; 32];
        let mut broken = gv80_stock(3);
        broken.data[10] = 0x81;
        remember(&mut kept, &broken);
        assert_eq!(kept, [0; 32], "wrong checksum");
        remember(&mut kept, &spas::frame(0x165, 3, None, 0));
        assert_eq!(kept, [0; 32], "SPAS1");
        remember(&mut kept, &gv80_stock(3));
        assert_eq!(kept[..], gv80_stock(3).data[..]);
    }
}
