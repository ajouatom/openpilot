//! Hyundai CAN-FD blind-spot view monitor (BVM) cluster camera display (`0x400`).
//!
//! Ported from `joongyu01/carrot-wip-dev` (`CarController.bvm_view_msg`):
//! spoofs `SVM_STATUS_400` byte 4 at the stock 5 Hz rate (every 20 frames at 100 Hz).

use openpilot_can::{Frame, Packet};

pub const BVM_ADDR: u32 = 0x400;

/// Stock 0x400 sends at 5 Hz, so 1 s = 5 missed frames before our view comes back.
const STOCK_HOLD_NANOS: u64 = 1_000_000_000;

/// The car is showing its own blind-spot view: our 0x400 steps aside. Port of
/// joongyu01/carrot-wip-dev carstate `bvm_stock_nanos` (`_update_aprk`) and
/// carcontroller `stock_bvm_active` (431b6b432).
///
/// The same id from two senders makes the cluster flip between both windows
/// (I5 PE 12-09 route 17 seg13, CanfdBvmReverse 1 in R with the right blinker:
/// stock went 0 -> 4 -> 6 while we kept 3 at 5 Hz). The stock value is used,
/// not the blinker, because the car opens the view from several paths.
#[derive(Default)]
pub struct StockView {
    /// Time of the last CAN batch (carstate `can_nanos`).
    can_nanos: u64,
    /// Last batch with a stock frame whose view (byte 4, 3 bits) was on.
    stock_nanos: u64,
}

impl StockView {
    /// One CAN batch. Only the 8-byte frame on ECAN counts: 0x400 is also a
    /// radar track id (32/64 bytes) on some buses, and our own 0x400 comes
    /// back as TX (bus 128+).
    pub fn observe(&mut self, packets: &[Packet], ecan: u8) {
        let mut seen = false;
        for packet in packets {
            self.can_nanos = packet.mono_time;
            seen |= packet.frames.iter().any(|frame| {
                frame.bus == ecan
                    && frame.address == BVM_ADDR
                    && frame.data.len() == 8
                    && frame.data[4] & 0x07 != 0
            });
        }
        if seen {
            self.stock_nanos = self.can_nanos;
        }
    }

    /// Stock view on within the last second: ours is not sent.
    pub fn active(&self) -> bool {
        self.stock_nanos != 0
            && self.can_nanos >= self.stock_nanos
            && self.can_nanos - self.stock_nanos < STOCK_HOLD_NANOS
    }

    /// The last step before the frames go out: while the stock view is on,
    /// none of our 0x400 leaves, whichever asked for it (CanfdBvmView,
    /// CanfdBvmReverse or the Bluetooth remote's view).
    pub fn yield_ours(&self, can: &mut Vec<Frame>, ecan: u8) {
        if self.active() {
            can.retain(|frame| !(frame.address == BVM_ADDR && frame.bus == ecan));
        }
    }
}

/// Normalize `CanfdBvmView` setting: 1..=4 views, 11..=16 raw byte4 = 1..=6, anything else off.
pub const fn sanitize_view(raw: i32) -> i32 {
    if matches!(raw, 1..=4 | 11..=16) {
        raw
    } else {
        0
    }
}

/// Build the `0x400` BVM frame at 5 Hz when `CanfdBvmReverse` (in R) or `CanfdBvmView` is active.
pub fn view_frame(
    frame: u32,
    ecan_bus: u8,
    bvm_view: i32,
    bvm_alt_time: i32,
    bvm_reverse: i32,
    in_reverse: bool,
) -> Option<Frame> {
    let reverse_active = matches!(bvm_reverse, 1 | 2) && in_reverse;
    if !reverse_active && bvm_view == 0 {
        return None;
    }
    if !frame.is_multiple_of(20) {
        return None;
    }
    let val = if reverse_active {
        if bvm_reverse == 1 {
            3
        } else {
            6
        }
    } else if bvm_view == 4 {
        // Floor 20 frames (0.2 s) = one 5 Hz frame per side; bvm_alt_time is in 0.1 s (10 frames).
        let period = u32::try_from(bvm_alt_time.max(2))
            .unwrap_or(2)
            .saturating_mul(10)
            .max(20);
        if (frame / period).is_multiple_of(2) {
            3
        } else {
            6
        }
    } else if (11..=16).contains(&bvm_view) {
        u8::try_from(bvm_view - 10).unwrap_or(0)
    } else {
        match bvm_view {
            1 => 3,
            2 => 6,
            3 => 7,
            _ => 0,
        }
    };
    Some(Frame {
        address: BVM_ADDR,
        data: vec![0, 0, 0, 0, val, 0, 0, 0],
        bus: ecan_bus,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn views(mode: i32, tenths: i32, frames: u32, reverse_side: i32) -> Vec<(u32, u8)> {
        let mut out = Vec::new();
        for f in 0..frames {
            if let Some(pkt) = view_frame(
                f,
                0,
                sanitize_view(mode),
                tenths,
                reverse_side,
                reverse_side != 0,
            ) {
                assert_eq!((pkt.address, pkt.bus), (0x400, 0));
                assert_eq!(&pkt.data[..4], &[0, 0, 0, 0]);
                assert_eq!(&pkt.data[5..], &[0, 0, 0]);
                out.push((f, pkt.data[4]));
            }
        }
        out
    }

    #[test]
    fn single_side_at_stock_5hz() {
        let expected: Vec<(u32, u8)> = (0..100).step_by(20).map(|f| (f, 3)).collect();
        assert_eq!(views(1, 10, 100, 0), expected);
        let right = views(2, 10, 100, 0);
        assert_eq!(right.len(), 5);
        assert!(right.iter().all(|&(_, v)| v == 6));
    }

    #[test]
    fn alternate_uses_set_interval() {
        for tenths in [2, 5, 10, 30] {
            let period = u32::try_from(tenths * 10).unwrap();
            let got = views(4, tenths, 4 * period, 0);
            assert!(!got.is_empty());
            for (f, v) in got {
                let want = if (f / period).is_multiple_of(2) { 3 } else { 6 };
                assert_eq!(v, want);
            }
        }
    }

    #[test]
    fn fastest_is_every_5hz_frame() {
        for tenths in [0, 1, 2] {
            let vals: Vec<u8> = views(4, tenths, 200, 0)
                .into_iter()
                .map(|(_, v)| v)
                .collect();
            assert_eq!(vals, vec![3, 6, 3, 6, 3, 6, 3, 6, 3, 6]);
        }
    }

    #[test]
    fn direct_values_11_to_16_send_byte4_1_to_6() {
        for mode in 11..=16 {
            let want = u8::try_from(mode - 10).unwrap();
            let expected: Vec<(u32, u8)> = (0..100).step_by(20).map(|f| (f, want)).collect();
            assert_eq!(views(mode, 10, 100, 0), expected);
        }
    }

    #[test]
    fn reverse_owns_view_at_stock_5hz() {
        let left_expected: Vec<(u32, u8)> = (0..100).step_by(20).map(|f| (f, 3)).collect();
        for mode in [0, 1, 4, 12] {
            assert_eq!(views(mode, 10, 100, 1), left_expected);
            let right = views(mode, 10, 100, 2);
            assert_eq!(right.len(), 5);
            assert!(right.iter().all(|&(_, v)| v == 6));
        }
    }

    #[test]
    fn reverse_setting_does_not_send_outside_reverse() {
        for f in 0..100 {
            assert!(view_frame(f, 0, 0, 10, 1, false).is_none());
            assert!(view_frame(f, 0, 0, 10, 2, false).is_none());
        }
    }

    const S: u64 = 1_000_000_000; // CAN nanos per second

    fn batch(mono_time: u64, data: Option<Vec<u8>>, bus: u8) -> [Packet; 1] {
        let frames = data
            .map(|data| Frame {
                address: BVM_ADDR,
                data,
                bus,
            })
            .into_iter()
            .collect();
        [Packet { mono_time, frames }]
    }

    fn view(value: u8) -> Vec<u8> {
        vec![0, 0, 0, 0, value, 0, 0, 0]
    }

    #[test]
    fn stock_view_is_read_and_other_0x400_frames_are_ignored() {
        let mut stock = StockView::default();
        stock.observe(&batch(S, None, 0), 0);
        stock.observe(&batch(2 * S, Some(view(0)), 0), 0); // stock idle frame (5 Hz, byte 4 = 0)
        let mut wide = vec![0; 32];
        wide[4] = 4;
        stock.observe(&batch(3 * S, Some(wide), 0), 0); // a 32-byte frame on the same id is not BVM_VIEW
        assert_eq!(stock.stock_nanos, 0);
        stock.observe(&batch(4 * S, Some(view(4)), 0), 0); // logged right view, 12-09 route 17 seg13
        assert_eq!(stock.stock_nanos, 4 * S);
        stock.observe(&batch(5 * S, Some(view(0)), 0), 0);
        assert_eq!(stock.stock_nanos, 4 * S);
        // our own frame comes back as TX, and another bus is not ECAN
        stock.observe(&batch(6 * S, Some(view(3)), 128), 0);
        stock.observe(&batch(7 * S, Some(view(3)), 1), 0);
        assert_eq!((stock.stock_nanos, stock.can_nanos), (4 * S, 7 * S));
    }

    #[test]
    fn stock_view_holds_ours_off_for_one_second() {
        let at = |can_nanos, stock_nanos| {
            StockView {
                can_nanos,
                stock_nanos,
            }
            .active()
        };
        assert!(!at(10 * S, 0));
        assert!(at(10 * S, 10 * S));
        assert!(at(10 * S + STOCK_HOLD_NANOS - 1, 10 * S));
        assert!(!at(10 * S + STOCK_HOLD_NANOS, 10 * S));
    }

    #[test]
    fn yielding_drops_only_our_0x400_on_ecan() {
        let frame = |address, bus| Frame {
            address,
            data: view(3),
            bus,
        };
        let sends = || vec![frame(0x400, 0), frame(0x400, 1), frame(0x12a, 0)];
        let kept = |stock: StockView| {
            let mut can = sends();
            stock.yield_ours(&mut can, 0);
            can.iter().map(|f| (f.address, f.bus)).collect::<Vec<_>>()
        };
        let on = StockView {
            can_nanos: 10 * S,
            stock_nanos: 10 * S,
        };
        assert_eq!(kept(on), [(0x400, 1), (0x12a, 0)]);
        assert_eq!(kept(StockView::default()).len(), 3);
    }

    #[test]
    fn reverse_left_steps_aside_for_the_right_blinker_view() {
        // 12-09 route 17 seg13, CanfdBvmReverse 1 in R: stock 0x400 byte 4 was 0 at 5 Hz, then 4 from 812.344 s
        // and 6 from 814.211 s while the right blinker ran, back to 0 after 815.781 s. We used to send 3 throughout.
        let stock_value = |t: f64| {
            if (812.344..814.211).contains(&t) {
                4
            } else if (814.211..=815.781).contains(&t) {
                6
            } else {
                0
            }
        };
        let mut stock = StockView::default();
        let (mut ours, mut seen) = (Vec::new(), Vec::new());
        for frame in 80_400..82_500_u32 {
            let t = f64::from(frame) / 100.;
            // stock frame at 5 Hz on its own phase
            let value = Some(stock_value(t)).filter(|value| frame % 20 == 5 && *value != 0);
            if value.is_some() {
                seen.push(t);
            }
            stock.observe(&batch(u64::from(frame) * 10_000_000, value.map(view), 0), 0);
            let mut can: Vec<Frame> = view_frame(frame, 0, 0, 10, 1, true).into_iter().collect();
            stock.yield_ours(&mut can, 0);
            ours.extend(can.iter().map(|pkt| (t, pkt.data[4])));
        }
        assert!(ours.iter().all(|&(_, value)| value == 3));
        // from the first stock right-view frame we can see until 1 s after its last one: none of ours next to it
        let (first, last) = (seen[0], seen[seen.len() - 1]);
        assert!(!ours.iter().any(|&(t, _)| first <= t && t < last + 1.0));
        // R-left before and after
        assert!(ours.iter().any(|&(t, _)| t < 812.3) && ours.iter().any(|&(t, _)| t > 817.0));
    }

    #[test]
    fn every_sent_view_is_inside_the_panda_whitelist() {
        // Panda accepts byte 4 = 1..=7 only (safety_hyundai_canfd.h).
        for mode in -2..=20 {
            for reverse_side in 0..=3 {
                for f in 0..400 {
                    if let Some(pkt) = view_frame(
                        f,
                        0,
                        sanitize_view(mode),
                        3,
                        reverse_side,
                        reverse_side != 0,
                    ) {
                        assert!(
                            (1..=7).contains(&pkt.data[4]),
                            "mode {mode} side {reverse_side}"
                        );
                    }
                }
            }
        }
    }
}
