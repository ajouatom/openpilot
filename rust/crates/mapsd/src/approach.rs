//! Independent, model-only confirmation of the first distant city turn.
//! Never re-stamp the OEM observation or promote a web preview to a route.
use super::{car_state, Candidate, ControlPath, Error, Exit, Motion, Position, Turn, MIN_SPEED};
use openpilot_mapsd::stock_route::DisplayPath;

const SECOND: u64 = 1_000_000_000;
const MAX_ERROR: f64 = 10.;
const MATCH_INTERVAL: f64 = 0.4;

#[cfg(test)]
mod tests;

#[derive(Clone, Copy)]
pub(super) struct Observation {
    candidate: Candidate,
    motion: Motion,
    gps: [f64; 2],
    gps_time: u64,
}

fn metres(a: [f64; 2], b: [f64; 2]) -> f64 {
    111_195. * ((a[0] - b[0]) * a[1].to_radians().cos()).hypot(a[1] - b[1])
}

/// Tile backoff stops matching, but does not revoke a still-valid OEM turn.
/// Loss of evidence or a different turn still invalidates the published map.
pub(super) fn for_lookup(
    observation: Option<Observation>,
    tiles_ready: bool,
) -> (Option<Turn>, Option<Observation>) {
    (
        observation.map(Observation::turn),
        observation.filter(|_| tiles_ready),
    )
}

impl Observation {
    fn turn(self) -> Turn {
        self.candidate.turn
    }

    pub(super) fn read(
        car: car_state::Reader<'_>,
        now: f64,
        mut motion: Motion,
        fix_time: f64,
    ) -> Option<Self> {
        let route = car.get_vehicle_navi_display_route();
        let hint = car.get_vehicle_navi_approach();
        let stamp = hint.get_first_mono_time();
        let epoch = route.get_start_mono_time();
        let last = hint.get_last_mono_time();
        let selected = hint.get_selection_mono_time();
        let now_ns = (now * 1e9) as u64;
        let side = hint.get_side();
        let distance = f64::from(hint.get_distance());
        if !matches!(side, 1 | 2)
            || !car.get_can_valid()
            || car.get_can_timeout()
            || car.get_gear_shifter() != Ok(car_state::GearShifter::Drive)
            || car.get_standstill()
            || car.get_brake_pressed()
            || car.get_gas_pressed()
            || car.get_vehicle_navi_map_turn_side() != 0
            || car.get_vehicle_navi_junction_type() != 0
            || route.get_status() != 2
            || route.get_turn_side() != 0
            || epoch == 0
            || stamp <= epoch
            || !(451..=1200).contains(&hint.get_initial_distance())
            || !(1. ..=225.).contains(&distance)
            || last.checked_sub(stamp)? < SECOND / 20
            || now_ns.checked_sub(last)? <= 45 * SECOND
            || now_ns.checked_sub(stamp)? > 90 * SECOND
            || selected.checked_sub(stamp)? < 10 * SECOND
            || now_ns.checked_sub(selected)? > 45 * SECOND
        {
            return None;
        }
        let candidate = Candidate {
            turn: Turn {
                epoch,
                stamp,
                city: true,
                side,
            },
            distance,
        };
        if !candidate.driver_allows(
            [car.get_left_blinker(), car.get_right_blinker()],
            [false; 2],
        ) {
            return None;
        }
        let gps = car.get_vehicle_gps().ok()?;
        let gps_time = gps.get_sample_mono_time();
        let point = [gps.get_longitude(), gps.get_latitude()];
        let gps_at = gps_time as f64 / 1e9;
        let heading = f64::from(gps.get_heading_deg());
        // carState can lead the next carrotMan tick by one sample. In
        // that interval use the new measurement itself, never the previous
        // projection as a second independent GPS observation.
        let skew = gps_at - fix_time;
        if skew > 1e-6 {
            motion.pose = Position {
                longitude: point[0],
                latitude: point[1],
                bearing: heading,
            };
        }
        let pose = motion.pose;
        let heading_error = ((pose.bearing - heading + 180.).rem_euclid(360.) - 180.).abs();
        let speed = f64::from(car.get_v_ego());
        let age = now - gps_at;
        // No parked fix, dead reckoning across a lost GPS sample, or new
        // timestamp on an old fix. The live pose may advance between fixes.
        if !gps.get_available()
            || !gps.get_valid()
            || !gps.get_heading_valid()
            || !(0. ..1.5).contains(&age)
            || gps_time == 0
            || !(-1e-6..=1.3).contains(&skew)
            || (skew > 1e-6 && age > 0.15)
            || !(0. ..=360.).contains(&heading)
            || !(0. ..=20.).contains(&heading_error)
            || !(MIN_SPEED..=55.).contains(&speed)
            || !(MIN_SPEED..=55.).contains(&motion.speed)
            || (motion.speed - speed).abs() > 4.
            || !(0. ..=180.).contains(&point[0])
            || !(0. ..=85.).contains(&point[1])
            || point[0] == 0.
            || point[1] == 0.
            || !(0. ..=speed * age + 6.).contains(&metres(point, [pose.longitude, pose.latitude]))
        {
            return None;
        }
        Some(Self {
            candidate,
            motion,
            gps: point,
            gps_time,
        })
    }
}

struct Match {
    at: f64,
    sample: Observation,
    junction: [f64; 2],
    path: ControlPath,
    verified: bool,
}

impl Match {
    fn agrees(&self, next: Observation) -> bool {
        self.path.turn == next.candidate.turn
            && next.gps_time >= self.sample.gps_time
            && next.candidate.distance <= self.sample.candidate.distance + 1.
            && self
                .path
                .distance(next.motion)
                .is_some_and(|d| (d - next.candidate.distance).abs() <= MAX_ERROR)
    }

    fn confirmed_by(&self, next: Observation, junction: [f64; 2]) -> bool {
        if !self.agrees(next) || metres(junction, self.junction) > 4. {
            return false;
        }
        if next.gps_time == self.sample.gps_time {
            return self.verified && next.gps == self.sample.gps;
        }
        let dt = (next.gps_time - self.sample.gps_time) as f64 / 1e9;
        let travel = metres(next.gps, self.sample.gps);
        (0.25..=1.5).contains(&dt) && travel >= 2. && (travel - dt * next.motion.speed).abs() <= 6.
    }
}

#[derive(Default)]
pub(super) struct Matcher {
    next: f64,
    last_lookup: Option<Turn>,
    matched: Option<Match>,
    // Diagnostic only. Never used to grant or retain a match.
    last_failure: Option<&'static str>,
}

impl Matcher {
    pub(super) fn waiting_reason(&self) -> &'static str {
        self.last_failure.unwrap_or("approach_pending")
    }

    pub(super) fn update(
        &mut self,
        hint: Option<Observation>,
        now: f64,
        lookup: impl FnOnce(Position, Exit) -> Result<Option<DisplayPath>, Error>,
    ) -> Result<(), Error> {
        let Some(sample) = hint else {
            self.matched = None;
            self.last_failure = None;
            return Ok(());
        };
        let previous = self
            .matched
            .take()
            .filter(|m| (0. ..0.55).contains(&(now - m.at)) && m.agrees(sample));
        if self.last_lookup == Some(sample.turn()) && now < self.next {
            self.matched = previous;
            return Ok(());
        }
        self.last_lookup = Some(sample.turn());
        self.next = now + MATCH_INTERVAL;
        self.last_failure = Some("approach_unmatched");
        let candidate = sample.candidate;
        let Some(exit) = Exit::city_turn(candidate.turn.side, candidate.distance) else {
            return Ok(());
        };
        let Some(geometry) = lookup(sample.motion.pose, exit)? else {
            return Ok(());
        };
        let Some(junction) = geometry.turn else {
            return Ok(());
        };
        let Some(path) = ControlPath::new(geometry, sample.motion, candidate) else {
            return Ok(());
        };
        let verified = previous.is_some_and(|m| m.confirmed_by(sample, junction));
        let matched = Match {
            at: now,
            sample,
            junction,
            path,
            verified,
        };
        if matched.agrees(sample) {
            self.last_failure = None;
            self.matched = Some(matched);
        } else {
            // The turn, time and distance in this first sample are identical
            // to those on the new path. Only the map distance can disagree.
            self.last_failure = Some("approach_distance");
        }
        Ok(())
    }

    pub(super) fn verified(
        &self,
        hint: Option<Observation>,
        now: f64,
    ) -> Option<(Position, &[[f64; 2]])> {
        let sample = hint?;
        let matched = self.matched.as_ref()?;
        (matched.verified && (0. ..0.5).contains(&(now - matched.at)) && matched.agrees(sample))
            .then_some((sample.motion.pose, matched.path.points()))
    }
}
