//! NX4 selected-route ADASIS city turns for mapsd. Independent of the
//! camera, cruise, and ATC navigation state.
use super::{
    curve::{STUB_EXIT_BRANCH_TYPE, STUB_MERGE_BRANCH_TYPE},
    display_route::Route,
};
use openpilot_can::Packet;

const SECOND: u64 = 1_000_000_000;
pub(super) const ROUTE_AGE: u64 = 45 * SECOND;
const APPROACH_AGE: u64 = 90 * SECOND;
const MIN_APPROACH_REPEAT: u64 = 50_000_000;
const MIN_SELECTION_RECONFIRMATION: u64 = 10 * SECOND;
const SAME_TURN_DISTANCE: f64 = 15.;
const NEARBY_BRANCH_DISTANCE: f64 = 60.;
const APPROACH_ANGLE_TOLERANCE: f64 = 10.;

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct ApproachEvidence {
    pub(crate) path: u8,
    pub(crate) selection_epoch: u64,
    pub(crate) side: u8,
    pub(crate) distance: f64,
    pub(crate) first_seen: u64,
    pub(crate) last_seen: u64,
    pub(crate) selection_stamp: u64,
    pub(crate) initial_distance: u16,
}

struct ApproachPoint {
    target: f64,
    angle: f64,
    initial_distance: u16,
    first_seen: u64,
    last_seen: u64,
}

#[derive(Default)]
enum ApproachProgress {
    #[default]
    Waiting,
    First(ApproachPoint),
    // A later maneuver may not take the place of the first one in this route epoch.
    Rejected,
}

#[derive(Default)]
struct Approach {
    route: Route,
    selection_epoch: u64,
    first_branch: Option<f64>,
    progress: ApproachProgress,
}

impl Approach {
    fn reject(&mut self) {
        self.progress = ApproachProgress::Rejected;
    }

    fn observe_branch(&mut self, target: f64) {
        self.first_branch = Some(self.first_branch.map_or(target, |first| first.min(target)));
        if let ApproachProgress::First(point) = &self.progress {
            if target - point.target < NEARBY_BRANCH_DISTANCE {
                self.reject();
            }
        }
    }

    fn observe_turn(&mut self, target: f64, angle: f64, offset: u16, stamp: u64) {
        if self.selection_epoch == 0 || stamp < self.selection_epoch {
            return;
        }
        let in_initial_range =
            (451..=1200).contains(&offset) && (60. ..=120.).contains(&angle.abs());
        match &mut self.progress {
            ApproachProgress::Waiting => {
                if !self.route.includes(stamp)
                    || !in_initial_range
                    || self
                        .first_branch
                        .is_some_and(|branch| branch - target < NEARBY_BRANCH_DISTANCE)
                {
                    self.reject();
                    return;
                }
                self.progress = ApproachProgress::First(ApproachPoint {
                    target,
                    angle,
                    initial_distance: offset,
                    first_seen: stamp,
                    last_seen: stamp,
                });
            }
            ApproachProgress::First(point) => {
                let gap = target - point.target;
                if gap.abs() < SAME_TURN_DISTANCE {
                    if (point.angle - angle).abs() > APPROACH_ANGLE_TOLERANCE
                        || !(60. ..=120.).contains(&angle.abs())
                    {
                        self.reject();
                    } else if in_initial_range
                        && f64::from(point.initial_distance.abs_diff(offset)) < SAME_TURN_DISTANCE
                        && stamp > point.last_seen
                        && fresh(stamp, point.first_seen, ROUTE_AGE)
                    {
                        point.last_seen = stamp;
                    }
                } else if gap < NEARBY_BRANCH_DISTANCE
                    || (point.angle.signum() != angle.signum()
                        && gap <= 0.06 * f64::from(point.initial_distance.max(offset)))
                {
                    self.reject();
                }
            }
            ApproachProgress::Rejected => {}
        }
    }
}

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
    approach: Approach,
}

fn fresh(now: u64, stamp: u64, limit: u64) -> bool {
    now.checked_sub(stamp).is_some_and(|age| age <= limit)
}

impl SelectedTurn {
    pub(crate) fn set_approach_route(&mut self, route: Route) {
        if self.approach.route != route {
            self.approach = Approach {
                route,
                ..Approach::default()
            };
        }
    }

    pub(crate) fn approach_evidence(&self, control_side: u8) -> Option<ApproachEvidence> {
        let ApproachProgress::First(point) = &self.approach.progress else {
            return None;
        };
        let (path, selection_stamp) = self.selection?;
        let distance = point.target - self.odometer;
        (control_side == 0
            && self.tick.checked_sub(point.last_seen)? > ROUTE_AGE
            && fresh(self.tick, point.first_seen, APPROACH_AGE)
            && (1. ..=225.).contains(&distance)
            && point.last_seen - point.first_seen >= MIN_APPROACH_REPEAT
            && selection_stamp.checked_sub(point.first_seen)? >= MIN_SELECTION_RECONFIRMATION
            && fresh(self.tick, selection_stamp, ROUTE_AGE))
        .then_some(ApproachEvidence {
            path,
            selection_epoch: self.approach.selection_epoch,
            side: if point.angle < 0. { 1 } else { 2 },
            distance,
            first_seen: point.first_seen,
            last_seen: point.last_seen,
            selection_stamp,
            initial_distance: point.initial_distance,
        })
    }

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
            self.reset();
            return None;
        }
        if self.tick != 0 && !fresh(now, self.tick, SECOND / 2) {
            self.reset();
        }
        if self.tick != 0 {
            self.odometer += speed.max(0.) * (now - self.tick) as f64 / SECOND as f64;
        }
        self.tick = now;
        if !self
            .selection
            .is_some_and(|(_, stamp)| fresh(now, stamp, ROUTE_AGE))
        {
            if self.selection.is_some() {
                self.approach.reject();
            }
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
            if self.approach.selection_epoch != 0 {
                self.approach.reject();
            }
            self.points.clear();
            return None;
        }
        if let ApproachProgress::First(point) = &self.approach.progress {
            let unconfirmed = point.last_seen - point.first_seen < MIN_APPROACH_REPEAT;
            if !fresh(now, point.first_seen, APPROACH_AGE)
                || (unconfirmed && !fresh(now, point.first_seen, ROUTE_AGE))
                || point.target - self.odometer < 1.
            {
                self.approach.reject();
            }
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

    fn reset(&mut self) {
        let route = self.approach.route;
        *self = Self::default();
        self.approach.route = route;
        if matches!(route, Route::Active(_)) {
            self.approach.reject();
        }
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
            0x4A3 => {
                let kind = bytes[0] & 7;
                self.road = Some((kind, stamp));
                if self.approach.selection_epoch != 0 && !matches!(kind, 0 | 5) {
                    self.approach.reject();
                }
            }
            0x4B4 => {
                self.position = (offset != 8191 && (raw >> 21) & 511 < 510).then_some(stamp);
                if self.approach.selection_epoch != 0 && self.position.is_none() {
                    self.approach.reject();
                }
            }
            0x4B9 if raw != u64::MAX => {
                let route = (raw >> 22) & 3;
                let selected =
                    (route == 1 && !matches!(path, 0 | 63) && offset != 8191).then_some(path);
                if let Route::Active(epoch) = self.approach.route {
                    if stamp >= epoch {
                        if selected.is_none()
                            || (self.approach.selection_epoch != 0
                                && self.selection.map(|p| p.0) != selected)
                        {
                            self.approach.reject();
                        } else if self.approach.selection_epoch == 0 {
                            self.approach.selection_epoch = stamp;
                        }
                    }
                }
                if self.selection.map(|p| p.0) != selected || selected.is_none() {
                    self.points.clear();
                }
                self.selection = selected.map(|path| (path, stamp));
            }
            0x4BF
                if matches!(
                    u32::from(bytes[3]),
                    STUB_EXIT_BRANCH_TYPE | STUB_MERGE_BRANCH_TYPE
                ) && self.approach.selection_epoch != 0
                    && stamp >= self.approach.selection_epoch
                    && (1..=2000).contains(&offset)
                    && self.selection.is_some_and(|(selected, at)| {
                        selected == path && fresh(stamp, at, ROUTE_AGE)
                    }) =>
            {
                self.approach
                    .observe_branch(self.odometer + f64::from(offset));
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
                    self.approach.reject();
                    self.selection = None;
                    self.points.clear();
                    return;
                }
                let angle = f64::from(bytes[5] as i8) * 1.40625;
                // An unsigned tight turn can block the extra approach even
                // though the original junction queue never selects it.
                if (1..=2000).contains(&offset) && angle.abs() > 135. {
                    self.approach
                        .observe_branch(self.odometer + f64::from(offset));
                }
                if !(1..=2000).contains(&offset) || !(45. ..=135.).contains(&angle.abs()) {
                    return;
                }
                let target = self.odometer + f64::from(offset);
                if self
                    .points
                    .first()
                    .is_some_and(|point| point.stamp < self.approach.selection_epoch)
                {
                    self.approach.reject();
                }
                self.approach.observe_turn(target, angle, offset, stamp);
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

    const MS: u64 = 1_000_000;
    const PATH: u64 = 8 << 13;
    const ACTIVE: u64 = PATH | 1 << 22;
    const FIRST: u64 = 1550;
    const LAST: u64 = 1637;

    fn city(angle: i8, offset: u16) -> Frame {
        frame(
            0x4BF,
            (u64::from(angle as u8) << 40) | 8 << 32 | 0xA9 << 24 | PATH | u64::from(offset),
        )
    }

    fn drive(decoder: &mut SelectedTurn, ms: u64, speed: f64, frames: Vec<Frame>) -> Option<u8> {
        let mut live = vec![frame(0x4A3, 0), frame(0x4B4, 1)];
        live.extend(frames);
        decoder
            .update(
                &[Packet {
                    mono_time: ms * MS,
                    frames: live,
                }],
                0,
                ms * MS,
                speed,
                true,
            )
            .map(|(side, _)| side)
    }

    fn start(first: Frame, repeat: Frame, delay: u64) -> SelectedTurn {
        let mut decoder = SelectedTurn::default();
        decoder.set_approach_route(Route::Active(1100 * MS));
        drive(&mut decoder, 1100, 0., vec![frame(0x4B9, ACTIVE)]);
        drive(&mut decoder, FIRST, 0., vec![first]);
        drive(&mut decoder, FIRST + delay, 0., vec![repeat]);
        decoder
    }

    fn continue_driving(decoder: &mut SelectedTurn, to: u64, speed: f64, confirm: bool) {
        while decoder.tick < to * MS {
            let ms = (decoder.tick / MS + 250).min(to);
            let selection = if confirm {
                vec![frame(0x4B9, ACTIVE)]
            } else {
                vec![]
            };
            drive(decoder, ms, speed, selection);
        }
    }

    #[test]
    fn approach_keeps_only_the_original_first_turn_past_legacy_expiry() {
        let mut decoder = start(city(-65, 1058), city(-65, 1058), 39);
        drive(&mut decoder, LAST, 0., vec![city(-65, 1058)]);
        drive(&mut decoder, 2000, 16., vec![city(-58, 1226)]);
        continue_driving(&mut decoder, 42_500, 16., true);
        // A distant turn can still be in the legacy queue when the first turn ages out.
        drive(&mut decoder, 42_750, 16., vec![city(65, 1998)]);
        continue_driving(&mut decoder, FIRST + 45_000, 20., false);
        assert_eq!(decoder.candidate_stamp(), FIRST * MS);
        assert!(decoder.approach_evidence(0).is_none());
        assert_eq!(drive(&mut decoder, FIRST + 45_001, 20., vec![]), None);
        assert_eq!(decoder.candidate_stamp(), 2000 * MS);
        continue_driving(&mut decoder, 54_000, 20., false);
        assert_eq!(decoder.candidate_stamp(), 42_750 * MS);
        assert!(decoder.approach_evidence(1).is_none());
        let evidence = decoder.approach_evidence(0).unwrap();
        assert_eq!(evidence.side, 1);
        assert_eq!(evidence.first_seen, FIRST * MS);
        assert_eq!(evidence.last_seen, LAST * MS);
        assert_eq!(evidence.initial_distance, 1058);
        assert_eq!(evidence.selection_stamp, 42_500 * MS);
        assert!((1. ..=225.).contains(&evidence.distance));
        continue_driving(&mut decoder, 65_000, 20., false);
        assert!(matches!(
            decoder.approach.progress,
            ApproachProgress::Rejected
        ));
        assert!(decoder.approach_evidence(0).is_none());
    }

    #[test]
    fn approach_needs_matching_far_observations_and_a_later_selection() {
        for (first, repeat, delay) in [
            (city(-65, 1058), city(-65, 1058), 0),
            (city(-65, 1058), city(-65, 1058), 49),
            (city(-65, 1058), city(-65, 1073), 87),
            (city(-65, 1058), city(-51, 1058), 87),
            (city(-65, 1058), city(65, 1058), 87),
            (city(-65, 450), city(-65, 450), 87),
            (city(-65, 1201), city(-65, 1201), 87),
            (city(-42, 1058), city(-42, 1058), 87),
        ] {
            let mut decoder = start(first, repeat, delay);
            continue_driving(&mut decoder, 55_000, 16., true);
            assert!(decoder.approach_evidence(0).is_none());
        }

        let mut decoder = start(city(-65, 1058), city(-65, 1058), LAST - FIRST);
        continue_driving(&mut decoder, FIRST + 9999, 16., true);
        continue_driving(&mut decoder, 55_000, 16., false);
        assert!(decoder.approach_evidence(0).is_none());
    }

    #[test]
    fn approach_age_window_starts_at_last_observation_expiry_and_ends_at_first_plus_90s() {
        let mut decoder = start(city(-65, 1058), city(-65, 1058), LAST - FIRST);
        continue_driving(&mut decoder, LAST + 45_000, 20., true);
        assert_eq!(decoder.candidate_stamp(), 0);
        assert!(decoder.approach_evidence(0).is_none());
        continue_driving(&mut decoder, LAST + 45_001, 20., true);
        assert!(decoder.approach_evidence(0).is_some());
        continue_driving(&mut decoder, FIRST + 90_000, 0., true);
        assert!(decoder.approach_evidence(0).is_some());
        continue_driving(&mut decoder, FIRST + 90_001, 0., true);
        assert!(decoder.approach_evidence(0).is_none());
    }

    #[test]
    fn a_branch_before_or_near_the_first_turn_permanently_disqualifies_the_approach() {
        for (branch, before_first) in [
            (city(-65, 425), true),
            (city(65, 980), false),
            (city(-65, 1110), false),
            (city(120, 810), true),
            (city(-120, 1080), false),
            (frame(0x4BF, 0x49 << 24 | PATH | 900), true),
            (frame(0x4BF, 1 << 24 | PATH | 1100), false),
        ] {
            let mut decoder = SelectedTurn::default();
            decoder.set_approach_route(Route::Active(1100 * MS));
            drive(&mut decoder, 1100, 0., vec![frame(0x4B9, ACTIVE)]);
            let branch_time = if before_first { 1400 } else { 1800 };
            let mut frames = [
                (FIRST, city(-65, 1058)),
                (LAST, city(-65, 1058)),
                (branch_time, branch),
            ];
            frames.sort_by_key(|(at, _)| *at);
            for (at, frame) in frames {
                drive(&mut decoder, at, 0., vec![frame]);
            }
            continue_driving(&mut decoder, 55_000, 16., true);
            assert!(decoder.approach_evidence(0).is_none());
        }
    }

    #[test]
    fn same_epoch_cannot_rearm_after_invalidity_path_change_or_selection_expiry() {
        for interruption in [
            vec![frame(0x4B4, 8191), frame(0x4B4, 1)],
            vec![frame(0x4A3, 2), frame(0x4A3, 0)],
            vec![frame(0x4BF, 0xA9 << 24 | PATH | 1058)],
            vec![frame(0x4B9, (9 << 13) | 1 << 22)],
        ] {
            let mut decoder = start(city(-65, 1058), city(-65, 1058), LAST - FIRST);
            drive(&mut decoder, 1800, 0., interruption);
            drive(&mut decoder, 1850, 0., vec![frame(0x4B9, ACTIVE)]);
            drive(&mut decoder, 1900, 0., vec![city(-65, 1058)]);
            drive(&mut decoder, 2000, 0., vec![city(-65, 1058)]);
            continue_driving(&mut decoder, 55_000, 16., true);
            assert!(decoder.approach_evidence(0).is_none());
        }

        let mut decoder = start(city(-65, 1058), city(-65, 1058), LAST - FIRST);
        continue_driving(&mut decoder, 46_101, 0., false);
        drive(&mut decoder, 46_300, 0., vec![frame(0x4B9, ACTIVE)]);
        drive(&mut decoder, 46_400, 0., vec![city(-65, 1058)]);
        drive(&mut decoder, 46_500, 0., vec![city(-65, 1058)]);
        continue_driving(&mut decoder, 100_000, 16., true);
        assert!(decoder.approach_evidence(0).is_none());
    }
}
