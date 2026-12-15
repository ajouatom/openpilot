//! NX4 selected-route ADASIS city turns for mapsd. Independent of the
//! camera, cruise, and ATC navigation state.
use openpilot_can::Packet;

const SECOND: u64 = 1_000_000_000;
pub(super) const ROUTE_AGE: u64 = 45 * SECOND;

#[derive(Clone, Copy)]
struct Point {
    target: f64,
    angle: f64,
    stamp: u64,
    ambiguous: bool,
}

#[derive(Default)]
pub struct SelectedTurn {
    tick: u64,
    odometer: f64,
    selection: Option<(u8, u64)>,
    road: Option<(u8, u64)>,
    position: Option<u64>,
    points: Vec<Point>,
}

fn fresh(now: u64, stamp: u64, limit: u64) -> bool {
    now.checked_sub(stamp).is_some_and(|age| age <= limit)
}

impl SelectedTurn {
    pub fn candidate_stamp(&self) -> u64 {
        self.points.first().map_or(0, |point| point.stamp)
    }

    pub fn update(
        &mut self,
        packets: &[Packet],
        bus: u8,
        now: u64,
        speed: f64,
        valid: bool,
    ) -> Option<(u8, f64)> {
        if !valid || !speed.is_finite() {
            *self = Self::default();
            return None;
        }
        if self.tick != 0 && !fresh(now, self.tick, SECOND / 2) {
            *self = Self::default();
        }
        if self.tick != 0 {
            self.odometer += speed.max(0.) * (now - self.tick) as f64 / SECOND as f64;
        }
        self.tick = now;
        if !self
            .selection
            .is_some_and(|(_, stamp)| fresh(now, stamp, ROUTE_AGE))
        {
            self.selection = None;
            self.points.clear();
        }
        for packet in packets
            .iter()
            .filter(|p| fresh(now, p.mono_time, SECOND / 2))
        {
            for frame in packet
                .frames
                .iter()
                .filter(|f| f.bus == bus && f.data.len() == 8)
            {
                self.consume(frame.address, frame.data.as_slice(), packet.mono_time);
            }
        }
        if !self.live(now) {
            self.points.clear();
            return None;
        }
        // Keep a just-passed/ambiguous turn as a blocker while traversing it.
        self.points
            .retain(|p| fresh(now, p.stamp, ROUTE_AGE) && p.target >= self.odometer - 20.);
        let p = self.points.first()?;
        let remaining = p.target - self.odometer;
        (!p.ambiguous
            && fresh(now, p.stamp, ROUTE_AGE)
            && now.saturating_sub(p.stamp) >= SECOND
            && (1. ..=225.).contains(&remaining))
        .then_some((if p.angle < 0. { 1 } else { 2 }, remaining))
    }

    fn live(&self, now: u64) -> bool {
        self.road
            .is_some_and(|(kind, stamp)| matches!(kind, 0 | 5) && fresh(now, stamp, SECOND))
            && self.position.is_some_and(|stamp| fresh(now, stamp, SECOND))
    }

    fn consume(&mut self, address: u32, data: &[u8], stamp: u64) {
        let Ok(bytes) = <[u8; 8]>::try_from(data) else {
            return;
        };
        let raw = u64::from_le_bytes(bytes);
        let offset = (raw & 8191) as u16;
        let path = ((raw >> 13) & 63) as u8;
        match address {
            0x4A3 => self.road = Some((bytes[0] & 7, stamp)),
            0x4B4 => self.position = (offset != 8191 && (raw >> 21) & 511 < 510).then_some(stamp),
            0x4B9 if raw != u64::MAX => {
                let route = (raw >> 22) & 3;
                let selected =
                    (route == 1 && !matches!(path, 0 | 63) && offset != 8191).then_some(path);
                if self.selection.map(|p| p.0) != selected || selected.is_none() {
                    self.points.clear();
                }
                self.selection = selected.map(|path| (path, stamp));
            }
            0x4BF
                if self.live(stamp)
                    && self.selection.is_some_and(|(selected, at)| {
                        selected == path && fresh(stamp, at, ROUTE_AGE)
                    })
                    && bytes[3] == 0xA9
                    && (raw >> 21) & 7 == 0 =>
            {
                if bytes[4] & 8 == 0 {
                    self.selection = None;
                    self.points.clear();
                    return;
                }
                let angle = f64::from(bytes[5] as i8) * 1.40625;
                if !(1..=2000).contains(&offset) || !(45. ..=135.).contains(&angle.abs()) {
                    return;
                }
                let target = self.odometer + f64::from(offset);
                if let Some(point) = self
                    .points
                    .iter_mut()
                    .find(|p| (p.target - target).abs() < 15.)
                {
                    point.ambiguous |= point.angle.signum() != angle.signum();
                    return;
                }
                let mut point = Point {
                    target,
                    angle,
                    stamp,
                    ambiguous: false,
                };
                for other in &mut self.points {
                    if (other.target - target).abs() < 60. && (other.angle + angle).abs() > 135. {
                        other.ambiguous = true;
                        point.ambiguous = true;
                    }
                }
                self.points.push(point);
                self.points
                    .sort_unstable_by(|a, b| a.target.total_cmp(&b.target));
                self.points.truncate(32);
            }
            _ => (),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_can::Frame;

    fn frame(address: u32, raw: u64) -> Frame {
        Frame {
            address,
            bus: 0,
            data: raw.to_le_bytes().to_vec(),
        }
    }

    fn tick(decoder: &mut SelectedTurn, ms: u64, frames: Vec<Frame>) -> Option<(u8, f64)> {
        let t = ms * 1_000_000;
        decoder.update(
            &[Packet {
                mono_time: t,
                frames,
            }],
            0,
            t,
            10.,
            true,
        )
    }

    fn active_turn() -> SelectedTurn {
        let mut decoder = SelectedTurn::default();
        assert!(tick(
            &mut decoder,
            1000,
            vec![
                frame(0x4A3, 0),
                frame(0x4B4, 1),
                frame(0x4B9, 1 << 22 | 8 << 13),
                frame(0x4B9, u64::MAX),
                frame(0x4BF, 64 << 40 | 8 << 32 | 0xA9 << 24 | 8 << 13 | 100),
            ]
        )
        .is_none());
        for ms in [1250, 1500, 1750] {
            assert!(tick(&mut decoder, ms, vec![frame(0x4B4, 1)]).is_none());
        }
        assert_eq!(
            tick(&mut decoder, 2000, vec![frame(0x4A3, 0)]),
            Some((2, 90.))
        );
        decoder
    }

    #[test]
    fn selected_turn_counts_down_ignores_padding_and_clears_on_reroute() {
        let mut decoder = active_turn();
        assert_eq!(
            tick(&mut decoder, 2250, vec![frame(0x4B9, u64::MAX)]),
            Some((2, 87.5))
        );
        assert_eq!(
            tick(&mut decoder, 2500, vec![frame(0x4B9, 2 << 22 | 8 << 13)]),
            None
        );
    }

    #[test]
    fn loses_turn_when_position_or_odometry_is_stale() {
        let mut decoder = active_turn();
        assert_eq!(
            tick(&mut decoder, 2500, vec![frame(0x4A3, 0)]),
            Some((2, 85.))
        );
        assert_eq!(tick(&mut decoder, 2751, vec![frame(0x4A3, 0)]), None);
        let mut decoder = active_turn();
        assert_eq!(
            tick(&mut decoder, 2501, vec![frame(0x4A3, 0), frame(0x4B4, 1)]),
            None
        );
    }
}
