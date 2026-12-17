//! NX4 only. A repeated long main-road profile can outlive the ordinary
//! two-second segment only as an inert observation. Never restore the route,
//! ramp or junction queues. Require a later selection and live corroboration.
use super::{
    curve::{
        decode_curve, decode_junction_zone, decode_stub, reference_speed, CurveConfig, DecodedCurve,
    },
    profile::Segment,
    Values,
};
use openpilot_can::{dbc::Dbc, Packet};
use openpilot_cereal::car_capnp::car_state::{self, GearShifter};

const SECOND: u64 = 1_000_000_000;
// A recent signal disqualifies a mainline recovery near a potential exit.
const BLINKER_BLOCK_NS: u64 = 12 * SECOND;
const MAX_AGE: u64 = 120 * SECOND;
const MAX_POINTS: usize = 128;
const MAIN: u8 = 8;
const PATH_EVIDENCE_NS: u64 = 20 * SECOND;
const PROFILE_ANCHOR_NS: u64 = 10 * SECOND;
const MAX_SELECTION_GAP_NS: u64 = 60 * SECOND;

fn fresh(now: u64, stamp: u64, limit: u64) -> bool {
    stamp != 0 && now.checked_sub(stamp).is_some_and(|age| age <= limit)
}

struct Point {
    target: f64,
    stamp: u64,
    repeated: bool,
    // None is a branch or ramp exclusion, never a speed candidate.
    profile: Option<DecodedCurve>,
}

#[derive(Default)]
pub(crate) struct Tracker {
    tick: u64,
    distance: f64,
    position: u64,
    road: u64,
    // Last actual 4B9 selection, including one received near a junction.
    anchor: u64,
    selected: u64,
    confirmed: u64,
    blocked: u64,
    published: Option<u64>,
    points: Vec<Point>,
}

impl Tracker {
    pub(crate) fn update(
        &mut self,
        packets: &[Packet],
        bus: u8,
        dbc: &Dbc,
        now: u64,
        config: CurveConfig,
        mut car: car_state::Builder<'_>,
    ) {
        let ego = car.reborrow_as_reader();
        let speed = f64::from(ego.get_v_ego());
        if !ego.get_can_valid()
            || ego.get_can_timeout()
            || ego.get_gear_shifter() != Ok(GearShifter::Drive)
            || !ego.get_vehicle_navi_curve_road_allowed()
            || !speed.is_finite()
            || speed < 0.
        {
            *self = Self::default();
            return;
        }
        if !fresh(now, self.tick, SECOND / 2) {
            *self = Self::default();
        } else {
            self.distance += speed * (now - self.tick) as f64 * 1e-9;
        }
        self.tick = now;
        let previous = self.published.take();
        self.points
            .retain(|p| fresh(now, p.stamp, MAX_AGE) && p.target >= self.distance - 120.);
        // Read in packet order: a reset followed by padding or a reselection
        // in a single card tick must invalidate every earlier observation.
        for packet in packets {
            for frame in packet.frames.iter().filter(|f| {
                f.bus == bus
                    && matches!(
                        f.address,
                        0x4A3 | 0x4B4 | 0x4B9 | 0x4BA | 0x4B7 | 0x4BF | 0x4DC | 0x4B0
                    )
            }) {
                if !fresh(now, packet.mono_time, SECOND / 2) || frame.data.len() != 8 {
                    *self = Self::default();
                    return;
                }
                if frame.data == [255; 8] && frame.address != 0x4B4 && frame.address != 0x4A3 {
                    continue;
                }
                let Some(message) = dbc.messages.get(&frame.address) else {
                    *self = Self::default();
                    return;
                };
                let values: Option<Values> = message
                    .signals
                    .iter()
                    .map(|s| {
                        Some((
                            s.name.as_str().into(),
                            s.physical(&s.raw(&frame.data).ok()?).ok()?,
                        ))
                    })
                    .collect();
                if !values.is_some_and(|v| self.consume(frame.address, &v, packet.mono_time)) {
                    *self = Self::default();
                    return;
                }
            }
        }
        if !fresh(now, self.position, SECOND)
            || !fresh(now, self.road, SECOND)
            || (self.anchor != 0 && !fresh(now, self.anchor, MAX_SELECTION_GAP_NS))
        {
            self.reset_selection();
            return;
        }
        if ego.get_left_blinker() || ego.get_right_blinker() {
            self.blocked = now;
        }
        if ego.get_vehicle_navi_frw_info() != 0
            || ego.get_vehicle_navi_junction_type() != 0
            || ego.get_left_blinker()
            || ego.get_right_blinker()
        {
            self.confirmed = 0;
            self.selected = 0;
            return;
        }
        if ego.get_vehicle_navi_curve_route_state() != 3
            || ego.get_vehicle_navi_curve_route_active()
            || ego.get_vehicle_navi_curve_speed() != 0.
            || ego.get_vehicle_navi_curve_is_ramp()
            || fresh(now, self.blocked, BLINKER_BLOCK_NS)
            || speed < 3.
        {
            return;
        }
        let Some((distance, curvature, stamp)) =
            self.candidate(now, f64::from(ego.get_steering_angle_deg()))
        else {
            return;
        };
        let reference = reference_speed(curvature);
        let target = config.target_speed(reference);
        // Do not introduce an already overdue slowdown. A new approach
        // requires current path traffic and sufficient braking distance.
        if reference >= 250.
            || (previous != Some(stamp)
                && (!fresh(now, self.confirmed, 2 * SECOND)
                    || distance < speed * config.control_end
                    || config.preview_speed(distance, target) < speed * 3.6))
        {
            return;
        }
        self.published = Some(stamp);
        // Publish only this independently verified main-road point. No
        // change to the underlying 4B9 timeout or camera route authority.
        car.set_vehicle_navi_curve_route_state(1);
        car.set_vehicle_navi_curve_route_active(true);
        car.set_vehicle_navi_curve_distance(distance as f32);
        car.set_vehicle_navi_curve_curvature(curvature as f32);
        car.set_vehicle_navi_curve_speed(reference as f32);
        car.set_vehicle_navi_curve_target_speed(target as f32);
    }

    fn reset_selection(&mut self) {
        self.anchor = 0;
        self.selected = 0;
        self.confirmed = 0;
        self.points.clear();
    }

    fn consume(&mut self, id: u32, values: &Values, stamp: u64) -> bool {
        match id {
            0x4A3 => {
                if !matches!(values.get("LinkClass").copied(), Some(1. | 2.)) {
                    return false;
                }
                self.road = stamp;
            }
            0x4B4 => {
                if !values
                    .get("POS_OFFSET")
                    .is_some_and(|v| (0. ..8191.).contains(v))
                    || !values
                        .get("POS_RANGE_AVG_SPEED")
                        .is_some_and(|v| (0. ..510.).contains(v))
                {
                    return false;
                }
                self.position = stamp;
            }
            0x4B9 => {
                let Ok(segment) = Segment::decode(values) else {
                    return false;
                };
                if segment.route != 1
                    || segment.path != MAIN
                    || (values.get("BYTE_1") == Some(&255.)
                        && values.get("BYTE_2").is_some_and(|b| *b as u8 & 31 == 31))
                {
                    self.reset_selection();
                } else {
                    if !fresh(stamp, self.anchor, MAX_SELECTION_GAP_NS) {
                        self.reset_selection();
                    }
                    self.anchor = stamp;
                    self.selected = stamp;
                    self.confirmed = 0;
                }
            }
            0x4BF => {
                if let Some(j) = decode_stub(values) {
                    self.observe(j.offset, None, stamp);
                }
            }
            _ => {
                if let Some(j) = decode_junction_zone(values) {
                    self.observe(j.offset, None, stamp);
                } else if let Some(c) = decode_curve(values) {
                    if id == 0x4BA && c.path_index == MAIN {
                        // This confirms traffic on the reselected path,
                        // not the direction or location of an older bend.
                        if fresh(stamp, self.selected, PATH_EVIDENCE_NS)
                            && stamp > self.selected
                            && c.offset > 0.
                            && c.span > 0.
                        {
                            self.confirmed = stamp;
                        }
                        self.observe(c.offset, Some(c), stamp);
                    } else if id == 0x4BA {
                        self.reset_selection();
                    } else {
                        self.observe(c.offset, None, stamp);
                    }
                }
            }
        }
        true
    }

    fn observe(&mut self, offset: f64, profile: Option<DecodedCurve>, stamp: u64) {
        let target = self.distance + offset;
        if let Some(p) = self.points.iter_mut().rev().find(|p| {
            (p.target - target).abs() <= 4.
                && fresh(stamp, p.stamp, SECOND / 2)
                && match (p.profile, profile) {
                    (Some(a), Some(b)) => {
                        a.curvature == b.curvature && a.span == b.span && a.offset == b.offset
                    }
                    (None, None) => true,
                    _ => false,
                }
        }) {
            // Unselected fragments still provide evidence of an opposing
            // bend. Only a profile anchored at first receipt can qualify.
            p.repeated |=
                fresh(p.stamp, self.anchor, PROFILE_ANCHOR_NS) && stamp - p.stamp >= 50_000_000;
            return;
        }
        if self.points.len() >= MAX_POINTS {
            self.reset_selection();
            return;
        }
        self.points.push(Point {
            target,
            stamp,
            repeated: false,
            profile,
        });
    }

    fn candidate(&self, now: u64, steering: f64) -> Option<(f64, f64, u64)> {
        if !fresh(now, self.selected, PATH_EVIDENCE_NS)
            || !fresh(now, self.confirmed, 6 * SECOND)
            || self.confirmed <= self.selected
            || !steering.is_finite()
        {
            return None;
        }
        let mut candidates = self.points.iter().filter_map(|p| {
            let c = p.profile?;
            let remaining = p.target - self.distance;
            (p.repeated
                && self.selected.saturating_sub(p.stamp) > 2 * SECOND
                && c.span >= 60.
                && (500. ..=2000.).contains(&c.offset)
                && (1. ..=120.).contains(&remaining)
                && steering * c.curvature.signum() >= 3.)
                .then_some((p, c))
        });
        let (point, curve) = candidates.next()?;
        if candidates.next().is_some()
            || self.points.iter().any(|other| {
                let gap = other.target - point.target;
                match other.profile {
                    None => (-120. ..=curve.span.max(120.)).contains(&gap),
                    Some(c) => {
                        (-60. ..=curve.span).contains(&gap)
                            && (c.curvature.signum() != curve.curvature.signum()
                                || (gap.abs() <= 4.
                                    && c.span >= 60.
                                    && c.curvature != curve.curvature))
                    }
                }
            })
        {
            return None;
        }
        // Repeated frames from one burst do not corroborate geometry.
        // Require an independent matching profile at the projected end.
        let continuation = self.points.iter().any(|other| {
            other.repeated
                && other.stamp.saturating_sub(point.stamp) >= SECOND / 2
                && other.stamp < self.selected
                && (other.target - point.target - curve.span).abs() <= 10.
                && other.profile.is_some_and(|c| {
                    c.span > 0. && c.curvature.signum() == curve.curvature.signum()
                })
        });
        continuation.then_some((point.target - self.distance, curve.curvature, point.stamp))
    }
}

#[cfg(test)]
mod tests;
