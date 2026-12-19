//! Hyundai CAN-FD blind-spot view monitor (BVM) cluster camera display (`0x400`).
//!
//! Ported from `joongyu01/carrot-wip-dev` (`CarController.bvm_view_msg`):
//! sends `SVM_STATUS_400` byte 4 at 5 Hz. On NX4 in reverse, follow the
//! stock idle message instead of racing it on an independent 20-tick phase.

use openpilot_can::{Frame, Packet};

pub const BVM_ADDR: u32 = 0x400;

/// The stock idle frame seen on the author's NX4. Only byte 4 (the view
/// request) decides idle, so a car whose other bytes differ still syncs.
#[cfg(test)]
const NX4_IDLE: [u8; 8] = [0, 0, 0, 0x70, 0, 0, 0, 0];
// Allow scheduling jitter around the observed 200 ms period. Never catch
// up on a late batch or respond twice to closely spaced copies.
const MAX_AGE_NS: u64 = 50_000_000;
const MIN_GAP_NS: u64 = 150_000_000;

#[derive(Default)]
pub(super) struct ReverseSync {
    /// Newest CAN timestamp seen (pandad's clock). Every time in this struct
    /// is on that clock, never on card's own monotonic `now`.
    clock: u64,
    last_oem: Option<u64>,
    outside_reverse: u64,
    pending: Option<u64>,
    quiet_until: u64,
    resume_periodic_at: u64,
}

impl ReverseSync {
    pub(super) fn for_car(candidate: &str, ecan: u8) -> Option<Self> {
        (candidate == "HYUNDAI_TUCSON_4TH_GEN" && ecan == 0).then(Self::default)
    }

    /// The time to schedule with, on the same clock as the CAN timestamps.
    pub(super) fn clock(&self) -> u64 {
        self.clock
    }

    /// card's entry point: advance the clock to the newest packet, then observe.
    pub(super) fn observe_packets(&mut self, packets: &[Packet], in_reverse: bool) {
        let newest = packets.iter().map(|packet| packet.mono_time).max();
        self.clock = self.clock.max(newest.unwrap_or(0));
        self.observe(packets, self.clock, in_reverse);
    }

    pub(super) fn observe(&mut self, packets: &[Packet], now: u64, in_reverse: bool) {
        if !in_reverse {
            self.outside_reverse = self.outside_reverse.max(now);
            self.pending = None;
        }
        for packet in packets {
            let at = packet.mono_time;
            if at == 0 || at > now || self.last_oem.is_some_and(|last| at < last) {
                continue;
            }
            for frame in &packet.frames {
                // Match the physical ECAN source exactly. Panda returns our
                // own TX on 128 and the forwarded copy on 130.
                if frame.bus != 0 || frame.address != BVM_ADDR || frame.data.len() != 8 {
                    continue;
                }
                // A different OEM screen (a view in byte 4) wins even at the
                // same timestamp.
                if frame.data[4] != 0 {
                    self.pending = None;
                    self.quiet_until = self.quiet_until.max(at.saturating_add(MIN_GAP_NS));
                } else if self.last_oem != Some(at) {
                    self.pending = (at > self.outside_reverse).then_some(at);
                }
                self.last_oem = Some(at);
            }
        }
    }
}

pub(super) fn scheduled_view(
    sync: Option<&mut ReverseSync>,
    now: u64,
    frame: u32,
    ecan_bus: u8,
    (view, tenths, reverse): (i32, i32, i32),
    in_reverse: bool,
) -> Option<Frame> {
    let periodic = || view_frame(frame, ecan_bus, view, tenths, reverse, in_reverse);
    let Some(sync) = sync else {
        return periodic();
    };
    let pending = sync.pending.take();
    // Once a sender is known, silence means wait for a new idle frame.
    // Cars without a sender retain the original periodic schedule.
    let result = if in_reverse && matches!(reverse, 1 | 2) && sync.last_oem.is_some() {
        if now.checked_sub(pending?)? > MAX_AGE_NS || now < sync.quiet_until {
            return None;
        }
        // A synchronized send can fall just before a periodic slot. Guard
        // that transition without rescheduling normal views on OEM traffic.
        sync.resume_periodic_at = now.saturating_add(MIN_GAP_NS);
        request(ecan_bus, reverse_value(reverse))
    } else {
        if now < sync.resume_periodic_at {
            return None;
        }
        periodic()?
    };
    // Include sends before the first observed OEM frame in the gap guard.
    sync.quiet_until = now.saturating_add(MIN_GAP_NS);
    Some(result)
}

fn reverse_value(side: i32) -> u8 {
    if side == 1 {
        3
    } else {
        6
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
        reverse_value(bvm_reverse)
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
    Some(request(ecan_bus, val))
}

fn request(ecan_bus: u8, val: u8) -> Frame {
    Frame {
        address: BVM_ADDR,
        data: vec![0, 0, 0, 0, val, 0, 0, 0],
        bus: ecan_bus,
    }
}

#[cfg(test)]
mod reverse_tests;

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
