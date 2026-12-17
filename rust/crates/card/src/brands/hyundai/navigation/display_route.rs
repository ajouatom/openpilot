//! Route lifetime for the web map, from non-padding NX4 PT-bus segments.
use openpilot_can::Packet;

const RECALCULATION_NS: u64 = 10_000_000_000;
const INVALID_CAN_NS: u64 = 3_000_000_000;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Route {
    #[default]
    Idle,
    Active(u64),
    Recalculating(u64),
}

#[derive(Default)]
pub struct Tracker {
    route: Route,
    invalid_interval: Option<(u64, u64)>,
}

impl Tracker {
    pub fn update(&mut self, packets: &[Packet], now: u64, valid: bool) {
        let invalid_interval = if valid {
            self.invalid_interval.take()
        } else {
            let interval = self.invalid_interval.get_or_insert((now, now));
            interval.1 = now;
            Some(*interval)
        };
        let confirm_after = invalid_interval.and_then(|(since, last)| {
            let deadline = since.saturating_add(INVALID_CAN_NS);
            (now >= deadline).then_some(deadline.max(last.saturating_add(1)))
        });
        if confirm_after.is_some() {
            self.route = Route::Idle;
            if !valid {
                return;
            }
        }
        // Route changes are sparse. A frame can still be significant after a card stall.
        for packet in packets
            .iter()
            .filter(|p| confirm_after.is_none_or(|deadline| p.mono_time >= deadline))
        {
            for frame in packet
                .frames
                .iter()
                .filter(|f| f.bus == 0 && f.address == 0x4B9)
            {
                let Ok(bytes) = <[u8; 8]>::try_from(frame.data.as_slice()) else {
                    continue;
                };
                let raw = u64::from_le_bytes(bytes);
                if raw == u64::MAX {
                    continue;
                }
                self.expire(packet.mono_time);
                match (raw >> 22 & 3, self.route) {
                    (1, Route::Idle | Route::Recalculating(_)) => {
                        self.route = Route::Active(packet.mono_time);
                    }
                    (0 | 2, Route::Active(_)) => {
                        self.route = Route::Recalculating(packet.mono_time);
                    }
                    _ => {}
                }
            }
        }
        self.expire(now);
    }

    fn expire(&mut self, now: u64) {
        if matches!(self.route, Route::Recalculating(at) if now.saturating_sub(at) >= RECALCULATION_NS)
        {
            self.route = Route::Idle;
        }
    }

    pub fn route(&self) -> Route {
        self.route
    }
}

impl Route {
    pub fn includes(self, stamp: u64) -> bool {
        matches!(self, Self::Active(start) if stamp > start)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_can::Frame;

    fn tick(route: &mut Tracker, ms: u64, states: &[(u8, u64)]) {
        route.update(&[packet(ms, states)], ms * 1_000_000, true);
    }

    fn packet(ms: u64, states: &[(u8, u64)]) -> Packet {
        let mono_time = ms * 1_000_000;
        let frames = states
            .iter()
            .map(|&(bus, raw)| Frame {
                address: 0x4B9,
                bus,
                data: raw.to_le_bytes().to_vec(),
            })
            .collect();
        Packet { mono_time, frames }
    }

    const PATH: u64 = 8 << 13;
    const ACTIVE: u64 = 1 << 22 | PATH;
    const RESET: u64 = 2 << 22 | PATH;

    #[test]
    fn same_path_id_reroute_needs_fresh_turn_inputs() {
        let mut route = Tracker::default();
        tick(&mut route, 1000, &[(1, ACTIVE), (0, u64::MAX)]);
        assert_eq!(route.route(), Route::Idle);
        tick(&mut route, 1200, &[(0, ACTIVE), (0, u64::MAX)]);
        tick(&mut route, 2000, &[(0, ACTIVE)]);
        assert_eq!(route.route(), Route::Active(1_200_000_000));
        assert!(route.route().includes(1_250_000_000));
        tick(&mut route, 3000, &[(0, RESET), (0, u64::MAX)]);
        assert_eq!(route.route(), Route::Recalculating(3_000_000_000));
        tick(&mut route, 5000, &[(0, PATH), (0, RESET)]);
        // 12/12 destination change: 1 → 2 → 0 → 2 → 1 with path 8.
        tick(&mut route, 8100, &[(0, ACTIVE)]);
        assert_eq!(route.route(), Route::Active(8_100_000_000));
        assert!(!route.route().includes(1_250_000_000));
        assert!(!route.route().includes(8_100_000_000));
        assert!(route.route().includes(8_150_000_000));
    }

    #[test]
    fn cancel_and_long_recalculation_do_not_rearm_on_later_blips() {
        let mut route = Tracker::default();
        tick(&mut route, 1000, &[(0, ACTIVE)]);
        tick(&mut route, 2000, &[(0, RESET)]);
        tick(&mut route, 2500, &[(0, PATH)]);
        tick(&mut route, 11_999, &[(0, RESET)]);
        assert_eq!(route.route(), Route::Recalculating(2_000_000_000));
        tick(&mut route, 12_000, &[]);
        assert_eq!(route.route(), Route::Idle);
        for ms in [312_000, 1_020_000, 4_020_000] {
            tick(&mut route, ms, &[(0, RESET), (0, PATH), (0, u64::MAX)]);
            assert_eq!(route.route(), Route::Idle);
        }
        tick(&mut route, 5_000_000, &[(0, ACTIVE)]);
        tick(&mut route, 5_010_000, &[(0, PATH)]);
        assert_eq!(route.route(), Route::Recalculating(5_010_000_000_000));
        tick(&mut route, 5_370_000, &[(0, RESET)]);
        assert_eq!(route.route(), Route::Idle);
    }

    #[test]
    fn delayed_route_changes_are_processed_in_packet_order() {
        let mut route = Tracker::default();
        tick(&mut route, 1000, &[(0, ACTIVE)]);
        route.update(
            &[packet(2000, &[(0, RESET)]), packet(2100, &[(0, PATH)])],
            8_000_000_000,
            true,
        );
        assert_eq!(route.route(), Route::Recalculating(2_000_000_000));
        route.update(&[packet(8100, &[(0, ACTIVE)])], 9_000_000_000, true);
        assert_eq!(route.route(), Route::Active(8_100_000_000));
        tick(&mut route, 500_000, &[]);
        assert_eq!(route.route(), Route::Active(8_100_000_000));
    }

    #[test]
    fn sustained_invalid_can_requires_new_route_confirmation() {
        let mut route = Tracker::default();
        tick(&mut route, 1000, &[(0, ACTIVE)]);
        route.update(&[], 2_000_000_000, false);
        route.update(&[], 4_999_000_000, false);
        assert_eq!(route.route(), Route::Active(1_000_000_000));
        tick(&mut route, 4999, &[]);
        route.update(&[], 5_000_000_000, false);
        route.update(&[], 7_999_000_000, false);
        assert_eq!(route.route(), Route::Active(1_000_000_000));
        route.update(&[], 8_000_000_000, false);
        assert_eq!(route.route(), Route::Idle);
        route.update(&[], 8_500_000_000, false);
        route.update(&[packet(8400, &[(0, ACTIVE)])], 8_510_000_000, true);
        assert_eq!(route.route(), Route::Idle);
        tick(&mut route, 8520, &[(0, ACTIVE)]);
        assert_eq!(route.route(), Route::Active(8_520_000_000));
    }
}
