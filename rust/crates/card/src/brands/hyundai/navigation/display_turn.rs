//! NX4 display-only route preview from the selected path's 4BF stubs.
use super::{
    curve::{STUB_EXIT_BRANCH_TYPE, STUB_MERGE_BRANCH_TYPE},
    display_route::Route,
    selected_turn::{ApproachEvidence, ROUTE_AGE},
};
use openpilot_can::Packet;
use openpilot_cereal::car_capnp::car_state::vehicle_navi_display_route;

const SECOND: u64 = 1_000_000_000;
const MAX_GAP: u64 = SECOND / 2;
const STUB_GRACE: u64 = 2 * SECOND;
const MAX_OFFSET: u16 = 2000;
const MAX_POINTS: usize = 4;
const PASS_DISTANCE: f64 = 3.;
const RETAIN_PAST: f64 = 20.;
const NEARBY_TURN: f64 = 60.;
const MIN_LOOKAHEAD_GAP: f64 = 120.;
const MAX_LOOKAHEAD_OFFSET: u16 = 250;
const MAX_LOOKAHEAD_INITIAL_OFFSET: u16 = 450;
const MIN_EARLY_LOOKAHEAD_OBSERVATION: u64 = 50_000_000;
const EARLY_LOOKAHEAD_PASS_AGE: u64 = 12 * SECOND;
const EXPIRED_APPROACH_AGE: u64 = 12 * SECOND;
const MAX_MERGE_OFFSET: u16 = 500;
const MERGE_AGE: u64 = 2 * SECOND;
const MERGE_AGREEMENT_METERS: f64 = 15.;

#[derive(Clone, Copy)]
struct Selection {
    path: u8,
    epoch: u64,
    stamp: u64,
}

#[derive(Clone, Copy)]
struct Point {
    target: f64,
    first_seen: u64,
    last_seen: u64,
    first_offset: u16,
    last_offset: u16,
    side: u8,
    city: bool,
    passed: bool,
}

impl Point {
    fn confirmed_near_city_turn(&self) -> bool {
        self.city
            && self.side != 0
            && self.last_seen > self.first_seen
            && self.first_offset <= MAX_LOOKAHEAD_OFFSET
            && self.last_offset <= MAX_LOOKAHEAD_OFFSET
    }

    fn repeated_city_turn(&self) -> bool {
        self.city
            && self.side != 0
            && self.first_offset <= MAX_LOOKAHEAD_INITIAL_OFFSET
            && self.last_offset <= MAX_LOOKAHEAD_INITIAL_OFFSET
            && self.last_seen.saturating_sub(self.first_seen) >= MIN_EARLY_LOOKAHEAD_OBSERVATION
    }
}

struct Turn {
    first_seen: u64,
    last_seen: u64,
    distance: f64,
    side: u8,
    city: bool,
    connectable: bool,
}

struct MergePoint {
    target: f64,
    first_seen: u64,
    last_seen: u64,
}

pub(crate) struct Preview {
    status: u8,
    epoch: u64,
    turn: Option<Turn>,
    continuity_lost: bool,
    merge: Option<(f64, u64)>,
}

impl Preview {
    pub(crate) fn write(self, mut display: vehicle_navi_display_route::Builder<'_>) {
        display.set_display_status(self.status);
        display.set_display_start_mono_time(self.epoch);
        display.set_display_continuity_lost(self.continuity_lost);
        if let Some((distance, observed_at)) = self.merge {
            display.set_display_merge_distance(distance as f32);
            display.set_display_merge_mono_time(observed_at);
        }
        if let Some(turn) = self.turn {
            display.set_display_turn_side(turn.side);
            display.set_display_turn_distance(turn.distance as f32);
            display.set_display_city_turn(turn.city);
            display.set_display_turn_mono_time(turn.first_seen);
            display.set_display_turn_last_mono_time(turn.last_seen);
            display.set_turn_connectable(turn.connectable);
        }
    }
}

#[derive(Default)]
pub(crate) struct DisplayTurns {
    tick: Option<u64>,
    odometer: f64,
    selection: Option<Selection>,
    road: Option<(u8, u64)>,
    position: Option<u64>,
    waiting_for_selection: bool,
    // Keep the identity and selection time. The expired points are discarded.
    interrupted_selection: Option<Selection>,
    invalid_stub: Option<u64>,
    passed_turn: Option<(Point, u64)>,
    points: Vec<Point>,
    merges: Vec<MergePoint>,
}

fn fresh(now: u64, stamp: u64, limit: u64) -> bool {
    now.checked_sub(stamp).is_some_and(|age| age <= limit)
}

impl DisplayTurns {
    pub(crate) fn update(
        &mut self,
        packets: &[Packet],
        bus: u8,
        now: u64,
        speed: f64,
        valid: bool,
    ) {
        if !valid || !speed.is_finite() {
            *self = Self {
                tick: Some(now),
                waiting_for_selection: true,
                ..Self::default()
            };
            return;
        }
        if let Some(tick) = self.tick {
            if fresh(now, tick, MAX_GAP) {
                self.odometer += speed.max(0.) * (now - tick) as f64 / SECOND as f64;
            } else {
                *self = Self {
                    waiting_for_selection: true,
                    ..Self::default()
                };
            }
        }
        self.tick = Some(now);

        // Mark a point passed at +3 m, then keep its identity until +20 m
        // so repeats of that stub cannot reconnect the branch.
        for point in &mut self.points {
            if !point.passed && point.target + PASS_DISTANCE < self.odometer {
                point.passed = true;
                self.passed_turn = Some((*point, now));
            }
        }
        for packet in packets.iter().filter(|p| fresh(now, p.mono_time, MAX_GAP)) {
            self.expire(packet.mono_time);
            for frame in packet.frames.iter().filter(|f| {
                f.bus == bus
                    && matches!(
                        f.address,
                        0x4A3 | 0x4B4 | 0x4B9 | 0x4BF | 0x4B0 | 0x4B7 | 0x4BA | 0x4DC
                    )
            }) {
                if let Ok(bytes) = <[u8; 8]>::try_from(frame.data.as_slice()) {
                    self.consume(frame.address, bytes, packet.mono_time);
                }
            }
        }
        self.expire(now);
        self.points
            .retain(|point| point.target + RETAIN_PAST >= self.odometer);
    }

    fn reset_selection(&mut self) {
        self.selection = None;
        self.points.clear();
        self.merges.clear();
        self.invalid_stub = None;
        self.passed_turn = None;
    }

    fn expire(&mut self, now: u64) {
        self.merges
            .retain(|p| fresh(now, p.last_seen, MERGE_AGE) && p.target >= self.odometer);
        if !self.live(now) {
            self.points.clear();
            self.merges.clear();
            self.interrupted_selection = None;
        }
        if self
            .invalid_stub
            .is_some_and(|at| now.saturating_sub(at) >= STUB_GRACE)
        {
            self.invalid_stub = None;
            self.points.clear();
        }
        if let Some(selection) = self.selection {
            match now.checked_sub(selection.stamp) {
                Some(age) if age > ROUTE_AGE => {
                    self.interrupted_selection = self
                        .points
                        .iter()
                        .any(|point| !point.passed)
                        .then_some(selection);
                    self.reset_selection();
                }
                None => {
                    self.interrupted_selection = None;
                    self.reset_selection();
                }
                _ => {}
            }
        }
    }

    fn live(&self, now: u64) -> bool {
        self.road.is_some_and(|(_, at)| fresh(now, at, SECOND))
            && self.position.is_some_and(|at| fresh(now, at, SECOND))
    }

    fn consume(&mut self, address: u32, bytes: [u8; 8], stamp: u64) {
        let raw = u64::from_le_bytes(bytes);
        if raw == u64::MAX {
            return;
        }
        let offset = (raw & 8191) as u16;
        let path = ((raw >> 13) & 63) as u8;
        match address {
            0x4A3 => self.road = Some((bytes[0] & 7, stamp)),
            0x4B4 => {
                self.position = (offset != 8191 && (raw >> 21) & 511 < 510).then_some(stamp);
                if self.position.is_none() {
                    self.points.clear();
                    self.merges.clear();
                    self.interrupted_selection = None;
                }
            }
            0x4B9 => match (raw >> 22) & 3 {
                0 | 2 => {
                    self.interrupted_selection = None;
                    self.reset_selection();
                }
                1 if !matches!(path, 0 | 63) && offset != 8191 => {
                    if self
                        .interrupted_selection
                        .is_some_and(|previous| previous.path != path)
                    {
                        self.interrupted_selection = None;
                    }
                    if self.selection.is_none_or(|s| s.path != path) {
                        self.reset_selection();
                    }
                    let epoch = self.selection.map_or(stamp, |s| s.epoch);
                    self.selection = Some(Selection { path, epoch, stamp });
                    self.waiting_for_selection = false;
                }
                _ => {}
            },
            0x4BF | 0x4B0 | 0x4B7 | 0x4BA | 0x4DC
                if self.live(stamp) && self.selection.is_some_and(|s| s.path == path) =>
            {
                if (address == 0x4BF && u32::from(bytes[3]) == STUB_MERGE_BRANCH_TYPE)
                    || (address != 0x4BF && (raw >> 53) & 31 == 16 && (raw >> 33) & 1023 == 2)
                {
                    self.observe_merge(offset, stamp);
                } else if address == 0x4BF {
                    self.consume_stub(bytes, raw, offset, stamp);
                }
            }
            _ => {}
        }
    }

    fn observe_merge(&mut self, offset: u16, stamp: u64) {
        if !(1..=MAX_MERGE_OFFSET).contains(&offset)
            || !self.road.is_some_and(|(class, _)| matches!(class, 1 | 2))
        {
            return;
        }
        let target = self.odometer + f64::from(offset);
        if let Some(point) = self
            .merges
            .iter_mut()
            .find(|p| (p.target - target).abs() <= MERGE_AGREEMENT_METERS)
        {
            if stamp > point.last_seen {
                point.last_seen = stamp;
                point.target = target;
            }
        } else if self.merges.len() < MAX_POINTS {
            self.merges.push(MergePoint {
                target,
                first_seen: stamp,
                last_seen: stamp,
            });
        }
    }

    fn consume_stub(&mut self, bytes: [u8; 8], raw: u64, offset: u16, stamp: u64) {
        let city = bytes[3] == 0xA9;
        let angle = f64::from(bytes[5] as i8) * 1.40625;
        if city {
            if (raw >> 21) & 7 != 0 || !self.road.is_some_and(|(kind, _)| matches!(kind, 0 | 5)) {
                return;
            }
            if bytes[4] & 8 == 0 {
                self.invalid_stub.get_or_insert(stamp);
                return;
            }
            if angle.abs() < 45. {
                return;
            }
        } else if u32::from(bytes[3]) != STUB_EXIT_BRANCH_TYPE {
            return;
        }
        if !(1..=MAX_OFFSET).contains(&offset) {
            return;
        }
        if city {
            self.invalid_stub = None;
        }
        let side = if (city && angle.abs() > 135.) || angle == 0. {
            0
        } else if angle < 0. {
            1
        } else {
            2
        };
        let target = self.odometer + f64::from(offset);
        let merge_window = merge_window(city, offset);
        let same_turn = self
            .points
            .iter_mut()
            .filter(|p| {
                p.city == city && p.side == side && (p.target - target).abs() <= merge_window
            })
            .min_by(|a, b| {
                (a.target - target)
                    .abs()
                    .total_cmp(&(b.target - target).abs())
            });
        if let Some(point) = same_turn {
            if !point.passed {
                point.target = target;
                point.last_offset = offset;
                point.last_seen = stamp;
            }
        } else {
            self.points.push(Point {
                target,
                first_seen: stamp,
                last_seen: stamp,
                first_offset: offset,
                last_offset: offset,
                side,
                city,
                passed: false,
            });
        }
        self.points.sort_by(|a, b| a.target.total_cmp(&b.target));
        self.points.truncate(MAX_POINTS);
    }

    pub(crate) fn preview(
        &self,
        route: Route,
        control_side: u8,
        control_distance: f32,
        approach: Option<&ApproachEvidence>,
    ) -> Preview {
        let now = self.tick.unwrap_or_default();
        let expired = self.interrupted_selection.filter(|s| {
            self.selection.is_none()
                && self.live(now)
                && fresh(now, s.stamp, ROUTE_AGE + EXPIRED_APPROACH_AGE)
        });
        let (status, epoch) = match (route, self.selection) {
            (Route::Recalculating(_), _) => (3, 0),
            (Route::Idle, _) => (1, 0),
            (Route::Active(_), Some(s)) if self.live(now) => (2, s.epoch),
            (Route::Active(_), Some(s)) => (4, s.epoch),
            (Route::Active(_), None) if self.waiting_for_selection => (4, 0),
            (Route::Active(_), None) => (1, expired.map_or(0, |s| s.epoch)),
        };
        let turn = (status == 2)
            .then(|| self.closest_turn(now, control_side, control_distance, approach))
            .flatten();
        Preview {
            status,
            epoch,
            turn,
            continuity_lost: (status == 1 && epoch != 0)
                || (status == 2 && self.interrupted_selection.is_some()),
            merge: match self.merges.as_slice() {
                [point]
                    if status == 2
                        && self.road.is_some_and(|(class, _)| matches!(class, 1 | 2))
                        && point.last_seen > point.first_seen =>
                {
                    Some((point.target - self.odometer, point.last_seen))
                }
                _ => None,
            },
        }
    }

    fn closest_turn(
        &self,
        now: u64,
        control_side: u8,
        control_distance: f32,
        approach: Option<&ApproachEvidence>,
    ) -> Option<Turn> {
        let mut upcoming = self.points.iter().filter(|p| !p.passed);
        let point = upcoming.next()?;
        let distance = point.target - self.odometer;
        if distance > f64::from(MAX_OFFSET) {
            return None;
        }
        let mut ambiguous = false;
        let mut opposite = false;
        for other in upcoming {
            let gap = (other.target - point.target).abs();
            ambiguous |= gap < NEARBY_TURN;
            if other.side != point.side {
                let merge_window =
                    merge_window(point.city, other.last_offset.max(point.last_offset));
                opposite |= gap < NEARBY_TURN || gap <= merge_window;
            }
        }
        let matches_control = !point.city
            || control_side == 0
            || (point.side == control_side
                && (distance - f64::from(control_distance)).abs() <= 15.);
        let in_range = if point.city {
            let verified_approach = approach.is_some_and(|evidence| {
                control_side == 0
                    && self.passed_turn.is_none()
                    && self.interrupted_selection.is_none()
                    && self.selection.is_some_and(|selection| {
                        selection.path == evidence.path
                            && selection.epoch == evidence.selection_epoch
                            && selection.stamp == evidence.selection_stamp
                    })
                    && point.side == evidence.side
                    && point.first_seen == evidence.first_seen
                    && point.last_seen >= evidence.last_seen
                    && point.first_offset == evidence.initial_distance
                    && (distance - evidence.distance).abs() <= 15.
            });
            distance <= 225.
                && (point.last_offset <= 450 || verified_approach)
                && self.road.is_some_and(|(kind, _)| matches!(kind, 0 | 5))
        } else {
            // mapsd applies the smaller window if the current graph is short.
            distance <= 1000.
        };
        let confirmed_after_pass = self.passed_turn.is_none_or(|(passed, at)| {
            let gap = point.target - passed.target;
            point.last_seen > at
                // A distinct next junction can finish its A9 burst before the
                // preceding junction is passed. Require both near turns to
                // have separate CAN observations and well-separated targets.
                || (point.confirmed_near_city_turn()
                    && passed.confirmed_near_city_turn()
                    && point.first_seen > passed.first_seen
                    && gap >= MIN_LOOKAHEAD_GAP)
                // A brief burst may record an opposite-direction turn well
                // before the previous turn. Only offer it near that passage.
                // mapsd also requires observed passage on the matched road
                // and verifies the next turn at the first mapped junction.
                || (point.repeated_city_turn()
                    && passed.repeated_city_turn()
                    && f64::from(passed.first_offset) >= NEARBY_TURN
                    && point.side != passed.side
                    && point.first_seen > passed.last_seen
                    && gap >= NEARBY_TURN
                    && (point.first_offset > MAX_LOOKAHEAD_OFFSET
                        || passed.first_offset > MAX_LOOKAHEAD_OFFSET)
                    && fresh(now, at, EARLY_LOOKAHEAD_PASS_AGE))
        });
        Some(Turn {
            first_seen: point.first_seen,
            last_seen: point.last_seen,
            // Keep a cutoff at the car until the just-passed point is retired.
            distance: distance.max(1.),
            side: if opposite { 0 } else { point.side },
            city: point.city,
            connectable: point.side != 0
                && !ambiguous
                && !opposite
                && matches_control
                && in_range
                && distance >= 1.
                && now.saturating_sub(point.first_seen) >= SECOND
                && self.invalid_stub.is_none()
                && confirmed_after_pass,
        })
    }
}

fn merge_window(city: bool, offset: u16) -> f64 {
    if city {
        (0.06 * f64::from(offset)).max(15.)
    } else {
        15.
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_can::Frame;

    const MS: u64 = 1_000_000;
    const PATH: u64 = 8 << 13;
    const ACTIVE: u64 = PATH | 1 << 22;
    const RECALCULATING: u64 = PATH | 2 << 22;

    fn frame(address: u32, raw: u64) -> Frame {
        Frame {
            address,
            bus: 0,
            data: raw.to_le_bytes().to_vec(),
        }
    }

    fn stub(branch: u8, angle: i8, offset: u16, valid: bool) -> Frame {
        let flags = u64::from(branch == 0x49) << 21;
        let attr = u64::from(valid) << 35;
        let raw = (u64::from(angle as u8) << 40)
            | attr
            | (u64::from(branch) << 24)
            | flags
            | PATH
            | u64::from(offset);
        frame(0x4BF, raw)
    }

    fn city(angle: i8, offset: u16) -> Frame {
        stub(0xA9, angle, offset, true)
    }

    #[derive(Default)]
    struct Driver {
        route: super::super::display_route::Tracker,
        turns: DisplayTurns,
        ms: u64,
    }

    impl Driver {
        fn tick(&mut self, ms: u64, speed: f64, mut frames: Vec<Frame>) -> Preview {
            frames.splice(0..0, [frame(0x4A3, 0), frame(0x4B4, 1)]);
            self.feed(ms, speed, frames, true)
        }

        fn feed(&mut self, ms: u64, speed: f64, frames: Vec<Frame>, valid: bool) -> Preview {
            self.ms = ms;
            let now = ms * MS;
            let packets = [Packet {
                mono_time: now,
                frames,
            }];
            self.route.update(&packets, now, valid);
            self.turns.update(&packets, 0, now, speed, valid);
            self.turns.preview(self.route.route(), 0, 0., None)
        }

        fn drive(&mut self, ticks: u64, speed: f64) -> Preview {
            let mut preview = self.turns.preview(self.route.route(), 0, 0., None);
            for _ in 0..ticks {
                preview = self.tick(self.ms + 500, speed, vec![frame(0x4B9, ACTIVE)]);
            }
            preview
        }
    }

    #[test]
    fn merge_needs_two_fresh_agreeing_observations_on_the_selected_path() {
        let mut driver = Driver::default();
        let mut feed = |ms, extra: Vec<Frame>| {
            let mut frames = vec![frame(0x4A3, 2), frame(0x4B4, 1), frame(0x4B9, ACTIVE)];
            frames.extend(extra);
            driver.feed(ms, 0., frames, true)
        };
        let proshort = |offset| frame(0x4DC, (16 << 53) | (2 << 33) | PATH | offset);
        assert!(feed(1_000, vec![proshort(100)]).merge.is_none());
        assert_eq!(
            feed(1_250, vec![stub(0x01, 0, 97, false)]).merge,
            Some((97., 1_250 * MS))
        );
        assert!(feed(1_500, vec![proshort(183)]).merge.is_none());
        for now in (1_750..=4_000).step_by(250) {
            assert!(feed(now, vec![]).merge.is_none());
        }
        assert!(feed(4_250, vec![proshort(35)]).merge.is_none());
        let other_path = frame(0x4DC, (16 << 53) | (2 << 33) | (9 << 13) | 36);
        assert!(feed(4_500, vec![other_path]).merge.is_none());
    }

    #[test]
    fn long_approach_and_stop_keep_city_turn_until_a_closer_refresh() {
        let mut driver = Driver::default();
        driver.tick(1000, 0., vec![frame(0x4B9, ACTIVE)]);
        let turn = driver.tick(1250, 0., vec![city(64, 777)]).turn.unwrap();
        assert!(turn.city);
        assert_eq!(turn.distance, 777.);
        assert!(!turn.connectable);

        let turn = driver.drive(204, 0.).turn.unwrap();
        assert_eq!(turn.distance, 777.);
        assert!(!turn.connectable);

        let turn = driver.drive(116, 10.).turn.unwrap();
        assert_eq!(turn.distance, 197.);
        assert!(!turn.connectable);
        let turn = driver
            .tick(driver.ms + 250, 0., vec![city(64, 191)])
            .turn
            .unwrap();
        assert_eq!(turn.distance, 191.);
        assert_eq!(turn.first_seen, 1250 * MS);
        assert_eq!(turn.last_seen, driver.ms * MS);
        assert!(turn.connectable);
        let turn = driver
            .turns
            .preview(driver.route.route(), 2, 207., None)
            .turn
            .unwrap();
        assert!(!turn.connectable);
        let turn = driver
            .turns
            .preview(driver.route.route(), 1, 191., None)
            .turn
            .unwrap();
        assert!(!turn.connectable);
    }

    #[test]
    fn closest_city_turn_stays_visible_through_control_candidate_expiry() {
        let mut driver = Driver::default();
        let mut control = super::super::selected_turn::SelectedTurn::default();
        for i in 0..93 {
            let now = (1000 + i * 500) * MS;
            let mut frames = vec![frame(0x4A3, 0), frame(0x4B4, 1), frame(0x4B9, ACTIVE)];
            if i == 0 {
                frames.push(city(64, 211));
            }
            let packets = [Packet {
                mono_time: now,
                frames,
            }];
            driver.route.update(&packets, now, true);
            driver.turns.update(&packets, 0, now, 4., true);
            let published = control.update(&packets, 0, now, 4., true);
            if i == 92 {
                assert_eq!(published, None);
                let turn = driver
                    .turns
                    .preview(driver.route.route(), 0, 0., None)
                    .turn
                    .unwrap();
                assert_eq!(turn.distance, 27.);
                assert!(turn.connectable);
            }
        }
    }

    #[test]
    fn only_matching_independent_evidence_connects_the_first_far_city_turn() {
        use super::super::selected_turn::SelectedTurn;

        let mut driver = Driver::default();
        let mut control = SelectedTurn::default();
        let mut tick = |driver: &mut Driver, ms, speed, extra: Vec<Frame>| {
            let mut frames = vec![frame(0x4A3, 0), frame(0x4B4, 1)];
            frames.extend(extra);
            driver.feed(ms, speed, frames.clone(), true);
            control.set_approach_route(driver.route.route());
            let now = ms * MS;
            let legacy = control.update(
                &[Packet {
                    mono_time: now,
                    frames,
                }],
                0,
                now,
                speed,
                true,
            );
            control.approach_evidence(legacy.map_or(0, |(side, _)| side))
        };

        tick(&mut driver, 1100, 0., vec![frame(0x4B9, ACTIVE)]);
        tick(&mut driver, 1550, 0., vec![city(-65, 1058)]);
        tick(&mut driver, 1589, 0., vec![city(-65, 1058)]);
        tick(&mut driver, 1637, 0., vec![city(-65, 1058)]);
        tick(&mut driver, 2000, 16., vec![city(-58, 1226)]);
        for ms in (2250..54_500).step_by(250) {
            let frames = if ms == 42_500 {
                vec![frame(0x4B9, ACTIVE)]
            } else {
                vec![]
            };
            tick(&mut driver, ms, 16., frames);
        }
        let evidence = tick(&mut driver, 54_500, 16., vec![]).unwrap();
        let route = driver.route.route();
        let connects = |turns: &DisplayTurns, approach| {
            turns
                .preview(route, 0, 0., approach)
                .turn
                .unwrap()
                .connectable
        };
        assert!(!connects(&driver.turns, None));
        assert!(connects(&driver.turns, Some(&evidence)));
        let wrong_point = ApproachEvidence {
            first_seen: evidence.first_seen + MS,
            ..evidence
        };
        assert!(!connects(&driver.turns, Some(&wrong_point)));
        let wrong_path = ApproachEvidence {
            path: 9,
            ..evidence
        };
        assert!(!connects(&driver.turns, Some(&wrong_path)));

        driver.turns.interrupted_selection = driver.turns.selection;
        assert!(!connects(&driver.turns, Some(&evidence)));
        driver.turns.interrupted_selection = None;
        let first = driver.turns.points[0];
        driver.turns.points.insert(
            1,
            Point {
                target: first.target + 30.,
                side: 2,
                ..first
            },
        );
        assert!(!connects(&driver.turns, Some(&evidence)));
    }

    #[test]
    fn only_the_nearest_turn_can_connect_and_pass_requires_fresh_confirmation() {
        let mut driver = Driver::default();
        driver.tick(1000, 0., vec![frame(0x4B9, ACTIVE), city(64, 60)]);
        driver.tick(1250, 0., vec![city(64, 140)]);
        assert!(driver.drive(2, 0.).turn.unwrap().connectable);
        let turn = driver.drive(13, 10.).turn.unwrap();
        assert_eq!(turn.distance, 75.);
        assert!(!turn.connectable);
        let turn = driver
            .tick(driver.ms + 250, 0., vec![city(64, 74)])
            .turn
            .unwrap();
        assert_eq!(turn.first_seen, 1250 * MS);
        assert!(turn.connectable);

        let mut driver = Driver::default();
        driver.tick(
            1000,
            0.,
            vec![frame(0x4B9, ACTIVE), city(64, 60), city(64, 100)],
        );
        let turn = driver.drive(2, 0.).turn.unwrap();
        assert_eq!(turn.side, 2);
        assert!(!turn.connectable);
        driver.tick(driver.ms + 250, 0., vec![city(-64, 63)]);
        let turn = driver.drive(1, 0.).turn.unwrap();
        assert_eq!(turn.side, 0);
        assert!(!turn.connectable);
    }

    #[test]
    fn confirmed_near_city_lookahead_connects_after_the_preceding_turn_passes() {
        for (first, next, angle, side) in [(25, 211, 64, 2), (29, 238, -64, 1)] {
            let mut driver = Driver::default();
            driver.tick(1000, 0., vec![frame(0x4B9, ACTIVE), city(-64, first)]);
            driver.tick(1250, 0., vec![city(-64, first)]);
            driver.tick(1500, 0., vec![city(angle, next)]);
            driver.tick(1750, 0., vec![city(angle, next)]);

            let before_pass = driver.drive(u64::from(first + 3), 2.).turn.unwrap();
            assert_eq!(before_pass.first_seen, 1000 * MS);
            assert!(!before_pass.connectable);
            let after_pass = driver.drive(1, 2.).turn.unwrap();
            assert_eq!(after_pass.first_seen, 1500 * MS);
            assert_eq!(after_pass.last_seen, 1750 * MS);
            assert_eq!(after_pass.side, side);
            assert_eq!(after_pass.distance, f64::from(next - first - 4));
            assert!(after_pass.connectable);

            let repeated = driver
                .tick(driver.ms + 250, 0., vec![city(-64, 1)])
                .turn
                .unwrap();
            assert_eq!(repeated.first_seen, after_pass.first_seen);
            assert_eq!(repeated.last_seen, after_pass.last_seen);
            assert!(driver.drive(5, 10.).turn.unwrap().connectable);
        }
    }

    #[test]
    fn pre_pass_lookahead_requires_separation_near_offsets_and_two_observations() {
        // The preceding target is at 25 m and the car advances to 30 m.
        for (offset, repeat_first, repeat_next, expected) in [
            (144, true, true, false),
            (145, true, true, true),
            (250, true, true, true),
            (251, true, true, false),
            (211, false, true, false),
            (211, true, false, false),
            (777, true, true, false),
            (872, true, true, false),
            (937, true, true, false),
        ] {
            let mut driver = Driver::default();
            driver.tick(1000, 0., vec![frame(0x4B9, ACTIVE), city(-64, 25)]);
            driver.tick(
                1250,
                0.,
                if repeat_first {
                    vec![city(-64, 25)]
                } else {
                    vec![]
                },
            );
            driver.tick(1500, 0., vec![city(64, offset)]);
            driver.tick(
                1750,
                0.,
                if repeat_next {
                    vec![city(64, offset)]
                } else {
                    vec![]
                },
            );
            let turn = driver.drive(2, 30.).turn.unwrap();
            assert_eq!(turn.first_seen, 1500 * MS);
            assert_eq!(turn.connectable, expected, "offset {offset}");
            if offset > 450 {
                let turn = driver.drive(u64::from(offset - 225 - 30), 2.).turn.unwrap();
                assert_eq!(turn.distance, 225.);
                assert!(!turn.connectable, "offset {offset}");
            }
        }
    }

    #[test]
    fn early_opposite_city_bursts_are_eligible_only_around_the_preceding_pass() {
        for (angle, offset, repeat, connectable) in [
            (64, 340, true, true),
            (-64, 340, true, false),
            (64, 340, false, false),
            (64, 451, true, false),
            (64, 240, true, false),
        ] {
            let mut driver = Driver::default();
            driver.tick(1_000, 0., vec![frame(0x4B9, ACTIVE), city(-64, 185)]);
            driver.tick(1_100, 0., vec![city(-64, 185)]);
            driver.tick(1_200, 0., vec![city(angle, offset)]);
            if repeat {
                driver.tick(1_300, 0., vec![city(angle, offset)]);
            }
            let before = driver.drive(12, 30.).turn.unwrap();
            assert_eq!(before.first_seen, 1_000 * MS);
            let after = driver.drive(1, 30.).turn.unwrap();
            assert_eq!(after.first_seen, 1_200 * MS);
            assert_eq!(after.connectable, connectable, "offset {offset}");
            assert!(!driver.drive(25, 0.).turn.unwrap().connectable);
        }
    }

    #[test]
    fn pre_pass_lookahead_does_not_override_ambiguity() {
        let mut driver = Driver::default();
        driver.tick(1000, 0., vec![frame(0x4B9, ACTIVE), city(-64, 25)]);
        driver.tick(1250, 0., vec![city(-64, 25)]);
        driver.tick(1500, 0., vec![city(64, 211)]);
        driver.tick(1750, 0., vec![city(64, 211), city(-64, 235)]);
        let turn = driver.drive(3, 30.).turn.unwrap();
        assert_eq!(turn.first_seen, 1500 * MS);
        assert_eq!(turn.side, 0);
        assert!(!turn.connectable);
    }

    #[test]
    fn confirmed_lookahead_is_not_revived_after_the_selection_expires() {
        let mut driver = Driver::default();
        driver.tick(1000, 0., vec![frame(0x4B9, ACTIVE), city(-64, 25)]);
        driver.tick(1250, 0., vec![city(-64, 25)]);
        driver.tick(1500, 0., vec![city(64, 211)]);
        driver.tick(1750, 0., vec![city(64, 211)]);
        driver.drive(28, 2.);
        assert!(driver.drive(1, 2.).turn.unwrap().connectable);
        // Stop refreshing the selection until ROUTE_AGE lapses.
        for _ in 0..90 {
            driver.tick(driver.ms + 500, 0., vec![]);
        }
        let expired = driver.tick(driver.ms + 500, 0., vec![]);
        assert_eq!(expired.status, 1);
        assert!(expired.turn.is_none());
        let reselected = driver.tick(driver.ms + 500, 0., vec![frame(0x4B9, ACTIVE)]);
        assert!(reselected.turn.is_none());
        // A stale repeat of the old stub is a new observation, not the old turn.
        let repeated = driver.tick(driver.ms + 250, 0., vec![city(64, 190)]);
        assert_eq!(repeated.turn.unwrap().first_seen, driver.ms * MS);
    }

    #[test]
    fn ramp_range_is_independent_of_the_nearby_control_fields() {
        let mut driver = Driver::default();
        driver.tick(
            1000,
            0.,
            vec![
                frame(0x4B9, ACTIVE),
                stub(0x01, -7, 10, true),
                stub(0x49, 7, 2001, true),
                stub(0x49, 7, 2000, true),
            ],
        );
        let turn = driver.drive(2, 0.).turn.unwrap();
        assert_eq!(turn.distance, 2000.);
        assert_eq!(turn.side, 2);
        assert!(!turn.city);
        assert!(!turn.connectable);
        let turn = driver.drive(80, 25.).turn.unwrap();
        assert_eq!(turn.distance, 1000.);
        assert!(turn.connectable);
    }

    #[test]
    fn preview_wire_fields_preserve_the_legacy_turn() {
        use openpilot_cereal::car_capnp::car_state;

        let mut driver = Driver::default();
        driver.tick(1000, 0., vec![frame(0x4B9, ACTIVE), city(-64, 1800)]);
        let preview = driver.drive(2, 0.);
        let mut message = capnp::message::Builder::new_default();
        let mut car = message.init_root::<car_state::Builder>();
        car.set_vehicle_navi_map_turn_side(2);
        car.set_vehicle_navi_map_turn_distance(80.);
        let mut display = car.reborrow().init_vehicle_navi_display_route();
        display.set_status(2);
        display.set_start_mono_time(700 * MS);
        display.set_turn_side(2);
        display.set_turn_distance(80.);
        display.set_city_turn(true);
        display.set_turn_mono_time(800 * MS);
        assert!(!display.reborrow_as_reader().get_turn_connectable());

        preview.write(display);
        let car = car.into_reader();
        let display = car.get_vehicle_navi_display_route();
        assert_eq!(car.get_vehicle_navi_map_turn_side(), 2);
        assert_eq!(car.get_vehicle_navi_map_turn_distance(), 80.);
        assert_eq!(display.get_status(), 2);
        assert_eq!(display.get_start_mono_time(), 700 * MS);
        assert_eq!(display.get_turn_side(), 2);
        assert_eq!(display.get_turn_distance(), 80.);
        assert!(display.get_city_turn());
        assert_eq!(display.get_turn_mono_time(), 800 * MS);
        assert_eq!(display.get_display_status(), 2);
        assert_eq!(display.get_display_start_mono_time(), 1000 * MS);
        assert_eq!(display.get_display_turn_side(), 1);
        assert_eq!(display.get_display_turn_distance(), 1800.);
        assert!(display.get_display_city_turn());
        assert_eq!(display.get_display_turn_mono_time(), 1000 * MS);
        assert_eq!(display.get_display_turn_last_mono_time(), 1000 * MS);
        assert!(!display.get_turn_connectable());
    }

    #[test]
    fn reroute_and_path_change_require_new_observations_but_padding_does_not() {
        let mut driver = Driver::default();
        driver.tick(1000, 0., vec![frame(0x4B9, ACTIVE), city(64, 100)]);
        let preview = driver.tick(
            1500,
            0.,
            vec![frame(0x4B9, u64::MAX), frame(0x4B9, PATH | 3 << 22)],
        );
        assert_eq!(preview.epoch, 1000 * MS);
        assert!(preview.turn.is_some());
        let preview = driver.tick(2000, 0., vec![frame(0x4B9, RECALCULATING), city(64, 110)]);
        assert_eq!(preview.status, 3);
        assert!(preview.turn.is_none());
        let preview = driver.tick(2500, 0., vec![frame(0x4B9, ACTIVE)]);
        assert_eq!(preview.epoch, 2500 * MS);
        assert!(preview.turn.is_none());
        assert!(driver.tick(3000, 0., vec![city(64, 130)]).turn.is_some());
        let preview = driver.tick(
            3500,
            0.,
            vec![frame(0x4B9, 1 << 22 | 9 << 13), city(64, 130)],
        );
        assert_eq!(preview.epoch, 3500 * MS);
        assert!(preview.turn.is_none());
    }

    #[test]
    fn bit3_downgrades_temporarily_then_expires_from_the_first_invalid_frame() {
        let mut driver = Driver::default();
        driver.tick(1000, 0., vec![frame(0x4B9, ACTIVE), city(64, 100)]);
        assert!(driver.drive(2, 0.).turn.unwrap().connectable);
        let invalid = || vec![stub(0xA9, 64, 100, false)];
        assert!(!driver.tick(2500, 0., invalid()).turn.unwrap().connectable);
        assert!(
            driver
                .tick(3000, 0., vec![city(64, 100)])
                .turn
                .unwrap()
                .connectable
        );
        for ms in [3500, 4000, 4500, 5000] {
            assert!(!driver.tick(ms, 0., invalid()).turn.unwrap().connectable);
        }
        assert!(driver.tick(5500, 0., invalid()).turn.is_none());
    }

    #[test]
    fn grace_expiry_allows_a_new_ramp_without_a_city_stub_to_rearm_it() {
        let mut driver = Driver::default();
        driver.tick(1000, 0., vec![frame(0x4B9, ACTIVE), city(64, 100)]);
        assert!(driver.drive(2, 0.).turn.unwrap().connectable);
        let invalid = stub(0xA9, 64, 100, false);
        assert!(
            !driver
                .tick(2500, 0., vec![invalid])
                .turn
                .unwrap()
                .connectable
        );
        assert!(driver.drive(4, 0.).turn.is_none());
        let ramp = stub(0x49, 9, 400, true);
        let turn = driver.tick(5000, 0., vec![ramp]).turn.unwrap();
        assert!(!turn.city);
        assert_eq!(turn.distance, 400.);
        assert!(driver.drive(2, 0.).turn.unwrap().connectable);
    }

    #[test]
    fn wrong_path_stubs_do_not_modify_the_selected_turn_after_a_gap() {
        let mut driver = Driver::default();
        driver.tick(1000, 0., vec![frame(0x4B9, ACTIVE), city(64, 100)]);
        assert!(driver.drive(2, 0.).turn.unwrap().connectable);
        let wrong_path = |angle, offset, valid| {
            let mut f = stub(0xA9, angle, offset, valid);
            f.data[1] |= 1 << 5; // path 9 instead of the selected path 8
            f
        };
        let turn = driver
            .tick(
                2500,
                0.,
                vec![wrong_path(-64, 90, true), wrong_path(64, 100, false)],
            )
            .turn
            .unwrap();
        assert!(turn.connectable);
        assert_eq!(turn.first_seen, 1000 * MS);
        let preview = driver.tick(
            3100,
            0.,
            vec![frame(0x4B9, ACTIVE), wrong_path(64, 100, true)],
        );
        assert_eq!(preview.epoch, 3100 * MS);
        assert!(preview.turn.is_none());
        let turn = driver.tick(3600, 0., vec![city(64, 100)]).turn.unwrap();
        assert_eq!(turn.first_seen, 3600 * MS);
    }

    #[test]
    fn losing_position_can_or_route_heartbeat_never_revives_old_points() {
        let mut driver = Driver::default();
        driver.tick(1000, 0., vec![frame(0x4B9, ACTIVE), city(64, 100)]);
        for ms in [1500, 2000] {
            assert!(driver
                .feed(ms, 0., vec![frame(0x4A3, 0)], true)
                .turn
                .is_some());
        }
        assert_eq!(driver.feed(2250, 0., vec![frame(0x4A3, 0)], true).status, 4);
        assert!(driver.tick(2500, 0., vec![]).turn.is_none());
        assert!(driver.tick(3000, 0., vec![city(64, 100)]).turn.is_some());
        assert_eq!(driver.tick(3600, 0., vec![city(64, 100)]).status, 4);
        assert!(driver
            .tick(4000, 0., vec![frame(0x4B9, ACTIVE)])
            .turn
            .is_none());
        assert!(driver.tick(4500, 0., vec![city(64, 100)]).turn.is_some());
        assert_eq!(driver.feed(4750, 0., vec![], false).status, 4);
        assert!(driver
            .tick(5000, 0., vec![frame(0x4B9, ACTIVE)])
            .turn
            .is_none());
        assert!(driver.tick(5500, 0., vec![city(64, 100)]).turn.is_some());
        for _ in 0..89 {
            assert!(driver.tick(driver.ms + 500, 0., vec![]).turn.is_some());
        }
        assert_eq!(driver.tick(50_500, 0., vec![city(64, 100)]).status, 1);
        assert!(driver
            .tick(51_000, 0., vec![frame(0x4B9, ACTIVE)])
            .turn
            .is_none());
    }

    fn expired_selection(speed: f64) -> Driver {
        let mut driver = Driver::default();
        driver.tick(1000, 0., vec![frame(0x4B9, ACTIVE), city(64, 100)]);
        for _ in 0..90 {
            driver.tick(driver.ms + 500, speed, vec![]);
        }
        let expired = driver.tick(46_500, speed, vec![]);
        assert_eq!(expired.status, 1);
        assert!(expired.turn.is_none());
        assert_eq!(expired.continuity_lost, speed == 0.);
        assert_eq!(expired.epoch, if speed == 0. { 1_000 * MS } else { 0 });
        driver
    }

    #[test]
    fn expired_approach_identity_has_a_fixed_deadline_and_no_turn() {
        let mut driver = expired_selection(0.);
        while driver.ms < 58_000 {
            let preview = driver.tick(driver.ms + 500, 0., vec![city(64, 100)]);
            assert_eq!(preview.epoch, 1_000 * MS);
            assert!(preview.continuity_lost);
            assert!(preview.turn.is_none());
            assert!(preview.merge.is_none());
        }
        let preview = driver.tick(58_500, 0., vec![city(64, 100)]);
        assert_eq!(preview.epoch, 0);
        assert!(!preview.continuity_lost);
        assert!(preview.turn.is_none());
    }

    #[test]
    fn same_path_after_expiry_requests_display_hold_without_restoring_the_turn() {
        use openpilot_cereal::car_capnp::car_state;

        let mut driver = expired_selection(0.);
        driver.tick(47_000, 0., vec![frame(0x4B9, u64::MAX)]);
        let preview = driver.tick(47_500, 0., vec![frame(0x4B9, ACTIVE)]);
        assert_eq!(preview.epoch, 47_500 * MS);
        assert!(preview.turn.is_none());
        assert!(preview.continuity_lost);
        let mut message = capnp::message::Builder::new_default();
        let car = message.init_root::<car_state::Builder>();
        preview.write(car.init_vehicle_navi_display_route());
        let display = message
            .get_root_as_reader::<car_state::Reader>()
            .unwrap()
            .get_vehicle_navi_display_route();
        assert!(display.get_display_continuity_lost());
        assert_eq!(display.get_display_turn_mono_time(), 0);
        assert_eq!(display.get_display_turn_distance(), 0.);

        let far = driver.tick(48_000, 0., vec![city(64, 1997)]);
        assert!(far.continuity_lost);
        assert!(!far.turn.unwrap().connectable);
        driver.tick(48_500, 0., vec![city(64, 140)]);
        let near = driver.drive(2, 0.);
        assert!(near.continuity_lost); // The display worker must verify the map match.
        let turn = near.turn.unwrap();
        assert_eq!(turn.first_seen, 48_500 * MS);
        assert!(turn.connectable);
    }

    #[test]
    fn reroute_path_change_and_signal_loss_break_display_continuity() {
        for reset in [PATH, RECALCULATING, 1 << 22 | 9 << 13] {
            let mut driver = expired_selection(0.);
            driver.tick(47_000, 0., vec![frame(0x4B9, reset)]);
            let same_path = driver.tick(47_500, 0., vec![frame(0x4B9, ACTIVE)]);
            assert!(!same_path.continuity_lost);
            assert!(same_path.turn.is_none());
        }
        let mut driver = expired_selection(0.);
        for ms in [47_000, 47_500, 48_000] {
            driver.feed(ms, 0., vec![frame(0x4A3, 0)], true);
        }
        let recovered = driver.tick(48_500, 0., vec![frame(0x4B9, ACTIVE)]);
        assert!(!recovered.continuity_lost);
        assert!(recovered.turn.is_none());

        let mut driver = expired_selection(0.);
        driver.feed(47_000, 0., vec![], false);
        let recovered = driver.tick(47_500, 0., vec![frame(0x4B9, ACTIVE)]);
        assert!(!recovered.continuity_lost);

        let mut driver = expired_selection(0.);
        let recovered = driver.tick(47_100, 0., vec![frame(0x4B9, ACTIVE)]);
        assert!(!recovered.continuity_lost);
    }

    #[test]
    fn an_already_passed_turn_does_not_require_a_display_hold() {
        let mut driver = expired_selection(10.);
        let resumed = driver.tick(47_000, 10., vec![frame(0x4B9, ACTIVE)]);
        assert_eq!(resumed.status, 2);
        assert!(resumed.turn.is_none());
        assert!(!resumed.continuity_lost);
    }
}
