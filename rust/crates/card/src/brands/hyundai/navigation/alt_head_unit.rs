//! Stock navigation of head units that send POSITION on 0x4DE and SEGMENT on 0x4B5 instead of a
//! 0x4B9 (GV80 family), known by the received frames and not by the vehicle (carrot
//! `_is_alt_legacy_navi_arch`). Their 0x4B4 carries the road class where the others have the
//! section average, a kind-7 profile only a change of the limit, and a camera or bump profile
//! without a warning was never a real one.
use super::{
    curve::decode_stub, profile::Segment, Event, EventType, Input, Navigation, Profile, Values,
};
use std::collections::VecDeque;

const INVALID_OFFSET: u32 = 8191;
const INVALID_AVERAGE: u64 = 511;
const POSITION_TIMEOUT_NS: i128 = 1_000_000_000;
/// 0x4B5 can pause for minutes during guidance (415 s logged).
const SEGMENT_TIMEOUT_NS: u64 = 600_000_000_000;
const STEER_FRAMES: usize = 300;
const TURN_STEER_DEG: f64 = 60.;
const KEEP_NEAR_M: f64 = 120.;
const KEEP_PAIR_GAP_M: f64 = 60.;
const KEEP_PAIR_MAX_M: f64 = 180.;

/// The last 8-byte frame of each address and its receipt time.
#[derive(Clone, Copy, Debug, Default)]
pub struct AltInput {
    pub position_4de: Option<(u64, u64)>,
    pub segment_4b5: Option<(u64, u64)>,
    pub position_4b4: Option<(u64, u64)>,
    pub steering_angle: f64,
}

#[derive(Debug, Default)]
pub struct AltHeadUnit {
    /// A 0x4B9 segment came: this is not such a head unit.
    pub standard_seen: bool,
    seen: bool,
    segment_timestamp: u64,
    /// Guidance runs on 0x4B5, which owns the route then.
    pub guidance: bool,
    horizon_timestamp: u64,
    /// (start odometer m, road class), sorted.
    horizon: Vec<(f64, u8)>,
    steering: VecDeque<f64>,
}

impl AltHeadUnit {
    pub fn active(&self) -> bool {
        self.seen && !self.standard_seen
    }

    fn add_road(&mut self, total: f64, offset: u32, road: u8) {
        if road == 0 {
            return;
        }
        let start = total + f64::from(offset);
        // The entry that covers the car stays the current road until the new one starts.
        let cover = self.horizon.iter().rfind(|entry| entry.0 <= total).copied();
        self.horizon.retain(|entry| entry.0 < start - 15.);
        self.horizon
            .extend(cover.filter(|cover| !self.horizon.contains(cover)));
        self.horizon.push((start, road));
        self.horizon.sort_by(|a, b| a.0.total_cmp(&b.0));
        if let Some(behind) = self.horizon.iter().rposition(|entry| entry.0 <= total) {
            self.horizon.drain(..behind);
        }
        self.horizon.truncate(32);
    }

    fn road(&self, total: f64) -> Option<u8> {
        self.horizon
            .iter()
            .rfind(|entry| entry.0 <= total)
            .map(|entry| entry.1)
    }
}

fn bits(raw: u64, start: u32, size: u32) -> u32 {
    ((raw >> start) & ((1 << size) - 1)) as u32
}

fn segment(route: u8, raw: u64) -> Segment {
    Segment {
        route,
        path: bits(raw, 13, 6) as u8,
        road: 7,
        offset: INVALID_OFFSET,
    }
}

impl Navigation {
    /// Whether 0x4DE reports a running section; None when it says nothing now.
    pub(super) fn update_alt_position(&mut self, input: &Input<'_>) -> Option<bool> {
        if self.wrapped || self.ev4 {
            return None;
        }
        let steering = &mut self.alt.steering;
        if steering.len() == STEER_FRAMES {
            steering.pop_front();
        }
        steering.push_back(input.alt.steering_angle.abs());
        let (timestamp, raw) = input.alt.position_4de?;
        let (offset, path) = (bits(raw, 0, 13), bits(raw, 13, 6));
        let average = u64::from(bits(raw, 21, 9));
        let valid =
            offset != INVALID_OFFSET && !matches!(path, 0 | 63) && average != INVALID_AVERAGE;
        let waiting = offset == INVALID_OFFSET && path == 0 && average == INVALID_AVERAGE;
        self.alt.seen |= valid || waiting;
        let age = i128::from(input.last_update) - i128::from(timestamp);
        (valid && (0..=POSITION_TIMEOUT_NS).contains(&age)).then_some(average > 0)
    }

    pub(super) fn update_alt_route(&mut self, input: &Input<'_>) {
        if self.wrapped || self.ev4 || self.alt.standard_seen {
            return;
        }
        let total = self.total_distance;
        let now = input.last_update;
        match input.alt.segment_4b5 {
            Some((timestamp, raw)) if timestamp > self.alt.segment_timestamp => {
                self.alt.segment_timestamp = timestamp;
                let (offset, path) = (bits(raw, 0, 13), bits(raw, 13, 6));
                let road = bits(raw, 32, 3) as u8;
                if !matches!(path, 0 | 63) && offset != INVALID_OFFSET && road != 7 {
                    self.alt.seen = true;
                    self.alt.add_road(total, offset, road);
                    self.follow_alt_segment(timestamp, raw);
                }
            }
            _ => {}
        }
        // Invalid frames may go on for ever: they do not renew the guidance.
        if self.alt.guidance && now.saturating_sub(self.segment_timestamp) > SEGMENT_TIMEOUT_NS {
            self.end_alt_route(now);
        }
        let Some((timestamp, raw)) = input
            .alt
            .position_4b4
            .filter(|(timestamp, _)| *timestamp > self.alt.horizon_timestamp)
            .filter(|_| self.alt.active())
        else {
            return;
        };
        self.alt.horizon_timestamp = timestamp;
        let road = bits(raw, 24, 3) as u8;
        match bits(raw, 13, 6) {
            0 => {
                self.alt.horizon.clear();
                self.alt.add_road(total, 0, road);
                self.prune_alt_bumps(road);
                self.route_reset_timestamp = timestamp;
                self.curve.clear();
            }
            8 => {
                self.alt.add_road(total, bits(raw, 0, 13), road);
                if !matches!(self.curve.route_state, 0 | 1) {
                    self.curve.apply_segment(&segment(0, raw), timestamp, total);
                }
            }
            _ => {}
        }
    }

    fn follow_alt_segment(&mut self, timestamp: u64, raw: u64) {
        let total = self.total_distance;
        let guidance = bits(raw, 35, 1) != 0;
        self.curve
            .apply_segment(&segment(u8::from(guidance), raw), timestamp, total);
        // The same frame carries a diverge or merge in byte 3 and its angle in byte 5.
        if timestamp > self.route_reset_timestamp {
            let angle = f64::from(raw.to_le_bytes()[5] as i8) * 1.40625;
            let stub: Values = [
                ("STUB_OFFSET", f64::from(bits(raw, 0, 13))),
                ("STUB_PATH_INDEX", f64::from(bits(raw, 13, 6))),
                ("STUB_BRANCH_TYPE", f64::from(bits(raw, 24, 8))),
                ("STUB_TURN_ANGLE", angle),
            ]
            .into_iter()
            .map(|(name, value)| (name.into(), value))
            .collect();
            if let Some(stub) = decode_stub(&stub) {
                if self
                    .curve
                    .path_index
                    .is_none_or(|path| path == stub.path_index)
                {
                    self.curve.add_junction(total, stub);
                }
            }
        }
        if guidance {
            self.segment_timestamp = timestamp;
            let previous = (self.route_state, self.route_path);
            self.route_state = 1;
            self.route_path = Some(bits(raw, 13, 6) as u8);
            self.alt.guidance = true;
            if self.mode >= 2 && previous.0 == 1 && previous.1 != self.route_path {
                self.clear_route_filtered();
            }
        } else if self.alt.guidance {
            self.end_alt_route(timestamp);
        }
    }

    pub(super) fn end_alt_route(&mut self, timestamp: u64) {
        self.route_reset_timestamp = timestamp;
        self.route_state = 2;
        self.route_path = None;
        self.alt.guidance = false;
        self.clear_events();
        self.curve.clear();
        self.clear_speed_zone();
        self.clear_school();
    }

    /// 0x4B4 path 0 while driving straight is a resynchronisation: the bumps stay. After a turn
    /// or onto a main road only the near one and the pair behind it do.
    fn prune_alt_bumps(&mut self, road: u8) {
        let turned = self
            .alt
            .steering
            .iter()
            .any(|angle| *angle >= TURN_STEER_DEG);
        if !turned && !(1..=4).contains(&road) {
            return;
        }
        let total = self.total_distance;
        let mut last_kept: Option<f64> = None;
        self.events.retain(|event| {
            if event.kind != EventType::Bump {
                return true;
            }
            let distance = event.target - total;
            let keep = distance <= KEEP_NEAR_M
                || last_kept.is_some_and(|last| {
                    event.target - last <= KEEP_PAIR_GAP_M && distance <= KEEP_PAIR_MAX_M
                });
            if keep {
                last_kept = Some(event.target);
            }
            keep
        });
    }

    /// Real bumps came on class-6 roads and in school zones; on class 5 only one announced again
    /// from nearer, at low speed (217 segments with the bump measured by the IMU).
    pub(super) fn bump_allowed(&self, event: &Event, v_ego: f64, speed_limit: f64) -> bool {
        if !self.alt.active() || self.school_active {
            return true;
        }
        match self.alt.road(self.total_distance) {
            Some(6) => true,
            Some(5) => {
                !self.on_controlled_access
                    && speed_limit < 60.
                    && event.reconfirmed
                    && v_ego <= 55. / 3.6
                    && event.min_offset <= 250.
            }
            _ => false,
        }
    }

    /// The start of a school zone (profile value 9) within 150 m.
    pub(super) fn alt_school_zone_ahead(&self) -> bool {
        self.alt.active()
            && self
                .events
                .iter()
                .find(|event| event.kind == EventType::School && event.target > self.total_distance)
                .is_some_and(|event| event.target - self.total_distance <= 150.)
    }
}

impl Profile {
    /// Value 9: a school zone starts at the offset.
    pub fn school_zone(self) -> bool {
        self.profile_type == 16 && self.value == 9 && (1..=2500).contains(&self.offset)
    }
}
