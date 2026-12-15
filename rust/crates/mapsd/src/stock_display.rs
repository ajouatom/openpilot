//! Shared state for the onroad panel and web preview.
use crate::{
    display::{RampPhase, TurnNotice},
    renderer::Position,
    route::cumulative_distance,
    stock_route::{
        DisplayPath, DisplayRequest, Exit, GuidanceMatch, MatchFailure, RampGeometry,
        DISPLAY_MATCH_DEGREES, DISPLAY_MATCH_METERS,
    },
    Error,
};
use openpilot_navd::stock_turn::{Candidate, Turn, DISTANCE_TOLERANCE, MIN_DISTANCE};
use std::sync::Arc;

const HOLD_METERS: f64 = 45.;
const HOLD_SECONDS: f64 = 12.;
const DEVIATION_METERS: f64 = 14.;
const DEVIATION_SECONDS: f64 = 2.;
const DEVIATION_MAX_SAMPLE_GAP: f64 = 1.5;
const DEVIATION_RELEASE_SECONDS: f64 = 20.;
const HEADING_MIN_SPEED: f64 = 3.;
const PROJECTION_TOLERANCE: f64 = 3.;
const TURN_PASS_METERS: f64 = 3.;
const TURN_APPROACH_METERS: f64 = 20.;
const TURN_EXIT_DEGREES: f64 = 20.;
const TURN_EXIT_SETTLE_SECONDS: f64 = 0.5;
const STRAIGHT_REFRESH_METERS: f64 = 140.;
const STRAIGHT_REFRESH_PROGRESS: f64 = 50.;
const EXPIRED_APPROACH_METERS: f64 = 120.;
const MERGE_MAX_AGE_NS: u64 = 2_000_000_000;

#[derive(Clone, Copy, PartialEq)]
pub struct Motion {
    pub pose: Position,
    pub speed: f64,
}

#[derive(Clone, Copy, PartialEq)]
pub struct TurnCandidate {
    pub exit: Exit,
    pub stamp: u64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MergeNotice {
    pub distance: f64,
    pub observed_at: u64,
}

impl TurnCandidate {
    fn identity(self) -> (u64, u8) {
        (self.stamp, self.exit.side)
    }
}

#[derive(Clone)]
struct Path {
    geometry: DisplayPath,
    distances: Vec<f64>,
    initial_progress: f64,
    turn_at: Option<f64>,
    turn_candidate: Option<(u64, u8)>,
    turn_city: bool,
    passed_at: Option<f64>,
    exit_aligned_since: Option<f64>,
    awaiting_since: Option<f64>,
    distance_mismatch_since: Option<f64>,
    ramp: Option<Arc<RampGeometry>>,
}

struct Projection {
    distance: f64,
    lateral: f64,
    heading_error: f64,
    progress: f64,
    past_end: bool,
}

impl Projection {
    fn heading_disagrees(&self, speed: f64) -> bool {
        speed >= HEADING_MIN_SPEED && self.heading_error > DISPLAY_MATCH_DEGREES
    }

    fn deviating(&self, speed: f64) -> bool {
        self.lateral > DEVIATION_METERS || self.heading_disagrees(speed)
    }
}

impl Path {
    fn new(geometry: DisplayPath, motion: Motion, turn: Option<TurnCandidate>) -> Option<Self> {
        let distances = cumulative_distance(&geometry.points);
        let turn_at = geometry
            .turn
            .and_then(|turn| geometry.points.iter().position(|point| *point == turn))
            .map(|i| distances[i]);
        let mut path = Self {
            geometry,
            distances,
            initial_progress: 0.,
            turn_at,
            turn_candidate: turn.map(TurnCandidate::identity),
            turn_city: turn.is_some_and(|turn| turn.exit.is_city()),
            passed_at: None,
            exit_aligned_since: None,
            awaiting_since: None,
            distance_mismatch_since: None,
            ramp: None,
        };
        let projection = path.project(motion.pose)?;
        if projection.distance > DISPLAY_MATCH_METERS || projection.heading_disagrees(motion.speed)
        {
            return None;
        }
        path.initial_progress = projection.progress;
        Some(path)
    }

    fn uniquely_on_ramp(&self, pose: Position, projection: &Projection) -> bool {
        let Some(ramp) = &self.ramp else {
            return false;
        };
        !projection.past_end
            && projection.distance <= DISPLAY_MATCH_METERS
            && projection.heading_error <= TURN_EXIT_DEGREES
            && !ramp.alternatives.iter().any(|segment| {
                let local = local_projection(pose, segment);
                local.is_some_and(|(distance, heading)| {
                    distance <= DISPLAY_MATCH_METERS
                        && heading <= DISPLAY_MATCH_DEGREES
                        && distance + heading * 0.25
                            <= projection.distance + projection.heading_error * 0.25 + 3.5
                })
            })
    }

    fn ramp_notice(&self, remaining: f64, now: f64, merge: Option<MergeNotice>) -> TurnNotice {
        let merge = self.ramp.as_ref().is_some_and(|ramp| ramp.merge)
            && merge.is_some_and(|merge| {
                ((now * 1e9).round() as u64)
                    .checked_sub(merge.observed_at)
                    .is_some_and(|age| age <= MERGE_MAX_AGE_NS)
                    && self
                        .passed_at
                        .is_some_and(|passed| merge.observed_at >= (passed * 1e9).round() as u64)
                    && (1. ..=500.).contains(&merge.distance)
                    && remaining >= 1.
                    && (remaining - merge.distance).abs() <= DISTANCE_TOLERANCE
            });
        TurnNotice {
            side: 0,
            distance: if merge { remaining } else { 0. },
            city: false,
            confirmed: true,
            phase: Some(if merge {
                RampPhase::Merge
            } else {
                RampPhase::Ramp
            }),
        }
    }

    fn same_road(&self, next: &Self, pose: Position) -> bool {
        let Some(projected) = next.project(pose) else {
            return false;
        };
        let at = projected.progress + 25.;
        let index = next.distances.partition_point(|distance| *distance < at);
        if index == 0 || index >= next.distances.len() {
            return false;
        }
        let start = next.geometry.points[index - 1];
        let end = next.geometry.points[index];
        let progress =
            (at - next.distances[index - 1]) / (next.distances[index] - next.distances[index - 1]);
        let longitude_delta = (end[0] - start[0] + 180.).rem_euclid(360.) - 180.;
        let latitude_delta = end[1] - start[1];
        let bearing = (longitude_delta * pose.latitude.to_radians().cos())
            .atan2(latitude_delta)
            .to_degrees();
        self.project(Position {
            longitude: start[0] + longitude_delta * progress,
            latitude: start[1] + latitude_delta * progress,
            bearing,
        })
        .is_some_and(|overlap| {
            !overlap.past_end && overlap.lateral <= 5. && overlap.heading_error <= 20.
        })
    }

    fn city_turn_stamp(&self) -> Option<u64> {
        self.turn_candidate
            .filter(|_| self.turn_city)
            .map(|(stamp, _)| stamp)
    }

    fn on_turn_approach(&self, pose: Position) -> Option<(f64, bool)> {
        let branch = self.geometry.turn?;
        let index = self
            .geometry
            .points
            .iter()
            .position(|point| *point == branch)?;
        let branch_progress = self.distances[index];
        let before = self.distances[..index].partition_point(|at| *at < branch_progress - 15.);
        let before = self.geometry.points[before.min(index.checked_sub(1)?)];
        let local = |[lon, lat]: [f64; 2]| {
            let lon = (lon - branch[0] + 180.).rem_euclid(360.) - 180.;
            [
                lon * branch[1].to_radians().cos() * 111_195.,
                (lat - branch[1]) * 111_195.,
            ]
        };
        let [x, y] = local([pose.longitude, pose.latitude]);
        let [east, north] = local(before);
        let length = east.hypot(north);
        if length <= 0.01 {
            return None;
        }
        let forward = -(x * east + y * north) / length;
        let lateral = (x * north - y * east).abs() / length;
        let approach_bearing = (-east).atan2(-north).to_degrees();
        let heading_error = (pose.bearing - approach_bearing + 180.).rem_euclid(360.) - 180.;
        Some((forward, lateral <= 5. && heading_error.abs() < 12.))
    }

    fn project(&self, pose: Position) -> Option<Projection> {
        let degrees = 111_195.;
        let x_scale = degrees * pose.latitude.to_radians().cos();
        let local = |[lon, lat]: [f64; 2]| {
            let lon = (lon - pose.longitude + 180.).rem_euclid(360.) - 180.;
            [lon * x_scale, (lat - pose.latitude) * degrees]
        };
        let mut best: Option<(f64, Projection)> = None;
        for (i, segment) in self.geometry.points.windows(2).enumerate() {
            let [x, y] = local(segment[0]);
            let [end_x, end_y] = local(segment[1]);
            let (dx, dy) = (end_x - x, end_y - y);
            let length = dx.hypot(dy);
            if length < 0.01 {
                continue;
            }
            let along = -(x * dx + y * dy) / length.powi(2);
            let fraction = along.clamp(0., 1.);
            let distance = (x + fraction * dx).hypot(y + fraction * dy);
            let heading = dx.atan2(dy).to_degrees();
            let heading_error = ((heading - pose.bearing + 180.).rem_euclid(360.) - 180.).abs();
            // Prefer the aligned segment at corners, without snapping to a remote segment.
            let score = distance + PROJECTION_TOLERANCE * (heading_error / 90.).min(1.);
            if best.as_ref().is_none_or(|(old, _)| score < *old) {
                let past_end = i + 2 == self.geometry.points.len() && along > 1.;
                // A nearby-map window can end on a continuing road. Separate
                // longitudinal overrun from departure across the road.
                let progress = self.distances[i]
                    + (if past_end { along } else { fraction })
                        * (self.distances[i + 1] - self.distances[i]);
                let lateral = if past_end {
                    (x * dy - y * dx).abs() / length
                } else {
                    distance
                };
                best = Some((
                    score,
                    Projection {
                        distance,
                        lateral,
                        heading_error,
                        progress,
                        past_end,
                    },
                ));
            }
        }
        best.map(|(_, projection)| projection)
    }
}

fn local_projection(pose: Position, [start, end]: &[[f64; 2]; 2]) -> Option<(f64, f64)> {
    let x_scale = 111_195. * pose.latitude.to_radians().cos();
    let local = |[lon, lat]: [f64; 2]| {
        let lon = (lon - pose.longitude + 180.).rem_euclid(360.) - 180.;
        [lon * x_scale, (lat - pose.latitude) * 111_195.]
    };
    let [x, y] = local(*start);
    let [end_x, end_y] = local(*end);
    let (dx, dy) = (end_x - x, end_y - y);
    let length = dx.hypot(dy);
    if length < 0.01 {
        return None;
    }
    let along = -(x * dx + y * dy) / length.powi(2);
    let fraction = along.clamp(0., 1.);
    let distance = (x + fraction * dx).hypot(y + fraction * dy);
    let heading = dx.atan2(dy).to_degrees();
    let heading_error = ((heading - pose.bearing + 180.).rem_euclid(360.) - 180.).abs();
    Some((distance, heading_error))
}

/// The control path is independently checked against the current motion.
/// The web path can outlive a turn for display and is never used here.
pub struct ControlPath {
    pub turn: Turn,
    path: Path,
}

impl ControlPath {
    pub fn new(geometry: DisplayPath, motion: Motion, candidate: Candidate) -> Option<Self> {
        let path = Path::new(geometry, motion, None)?;
        let matched = Self {
            turn: candidate.turn,
            path,
        };
        let distance = matched.distance(motion)?;
        candidate.remaining(candidate.turn, distance, candidate.distance)?;
        Some(matched)
    }

    pub fn distance(&self, motion: Motion) -> Option<f64> {
        let projection = self.path.project(motion.pose)?;
        let distance = self.path.turn_at? - projection.progress;
        (!projection.deviating(motion.speed) && distance >= MIN_DISTANCE).then_some(distance)
    }

    pub fn points(&self) -> &[[f64; 2]] {
        &self.path.geometry.points
    }
}

#[derive(Clone, Default)]
pub struct StockDisplay {
    epoch: u64,
    path: Option<Path>,
    deviation_since: Option<f64>,
    last_sample: Option<f64>,
    deviated_at: Option<f64>,
    turn_after: Option<u64>,
    passed_exit: Option<(u64, u8)>,
    passed_at_ns: u64,
    last_passed_city_turn: Option<u64>,
    connected: bool,
    continuity_restored: bool,
    missed_guidance: bool,
    last_offered: Option<(u64, u8)>,
    rejected_turn: Option<(u64, u8)>,
    match_failure: Option<MatchFailure>,
    merge: Option<MergeNotice>,
    ramp_notice: Option<TurnNotice>,
    selection_expired: bool,
}

#[derive(Debug, PartialEq)]
pub enum Preview<'a> {
    Path(&'a [[f64; 2]]),
    NoMatch,
    Deviated,
}

impl StockDisplay {
    pub fn expired_approach(
        &mut self,
        epoch: u64,
        now: f64,
        motion: Motion,
        match_path: impl FnOnce(Position, DisplayRequest) -> Result<GuidanceMatch, Error>,
    ) -> Vec<[f64; 2]> {
        // Take the old route out of the normal guidance path immediately.
        let old = self.path.take().filter(|path| {
            self.epoch == epoch
                && self.deviation_since.is_none()
                && self.deviated_at.is_none()
                && self
                    .last_sample
                    .is_some_and(|at| (0. ..=DEVIATION_MAX_SAMPLE_GAP).contains(&(now - at)))
                && path.passed_at.is_none()
                && path.awaiting_since.is_none()
                && path.distance_mismatch_since.is_none()
        });
        let epoch = self.epoch;
        *self = Self {
            epoch,
            selection_expired: true,
            ..Self::default()
        };
        let Some(mut old) = old else {
            return Vec::new();
        };
        if let Some(branch) = old.turn_at {
            let cutoff = branch - DISTANCE_TOLERANCE;
            let end = old.distances.partition_point(|&at| at <= cutoff);
            if end == 0 {
                return Vec::new();
            }
            let [lon, lat] = old.geometry.points[end - 1];
            let [next_lon, next_lat] = old.geometry.points[end];
            let fraction =
                (cutoff - old.distances[end - 1]) / (old.distances[end] - old.distances[end - 1]);
            let delta_lon = (next_lon - lon + 180.).rem_euclid(360.) - 180.;
            old.geometry.points.truncate(end);
            if fraction > 0. {
                old.geometry.points.push([
                    (lon + fraction * delta_lon + 180.).rem_euclid(360.) - 180.,
                    lat + fraction * (next_lat - lat),
                ]);
            }
            let Some(path) = Path::new(
                DisplayPath {
                    points: old.geometry.points,
                    turn: None,
                },
                motion,
                None,
            ) else {
                return Vec::new();
            };
            old = path;
        }
        let Some(projection) = old.project(motion.pose).filter(|p| {
            !p.past_end && p.distance <= DISPLAY_MATCH_METERS && !p.heading_disagrees(motion.speed)
        }) else {
            return Vec::new();
        };
        let horizon = EXPIRED_APPROACH_METERS
            .min(old.distances.last().copied().unwrap_or_default() - projection.progress);
        if horizon < 25. {
            return Vec::new();
        }
        let request = DisplayRequest {
            horizon,
            turn: None,
            connectable: false,
            stop_at_junction: true,
        };
        let Some(path) = match_path(motion.pose, request)
            .ok()
            .and_then(|matched| matched.path)
            .filter(|geometry| geometry.turn.is_none())
            .and_then(|geometry| Path::new(geometry, motion, None))
            .filter(|path| old.same_road(path, motion.pose))
        else {
            return Vec::new();
        };
        // Retain only the pre-expiry approach as the bound for another tick.
        old.turn_candidate = None;
        old.turn_city = false;
        self.path = Some(old);
        self.last_sample = Some(now);
        path.geometry.points
    }

    pub fn connected(&self) -> bool {
        self.connected
    }

    pub fn set_merge(&mut self, merge: Option<MergeNotice>) {
        self.merge = merge;
    }

    pub fn ramp_notice(&self) -> Option<TurnNotice> {
        self.ramp_notice
    }

    pub fn match_failure(&self) -> Option<MatchFailure> {
        self.match_failure
    }

    pub fn passed(&self, turn: TurnCandidate) -> bool {
        self.passed_exit == Some(turn.identity())
            || self.path.as_ref().is_some_and(|path| {
                path.turn_candidate == Some(turn.identity()) && path.passed_at.is_some()
            })
    }

    pub fn show_turn(&self, turn: TurnCandidate) -> bool {
        !self.selection_expired
            && self.turn_after.is_none_or(|stamp| turn.stamp > stamp)
            && !self.passed(turn)
    }

    // The card checks the separation and CAN observations before marking a
    // buffered A9 turn connectable. The previous stamp belongs to this epoch.
    fn is_buffered_followup(turn: Option<TurnCandidate>, prior: Option<u64>) -> bool {
        turn.zip(prior)
            .is_some_and(|(turn, stamp)| turn.stamp > stamp && turn.exit.is_city())
    }

    pub fn update_guidance(
        &mut self,
        epoch: u64,
        now: f64,
        motion: Motion,
        turn: Option<TurnCandidate>,
        last_seen: u64,
        request: DisplayRequest,
        mut match_path: impl FnMut(Position, DisplayRequest) -> Result<Option<DisplayPath>, Error>,
    ) -> Result<Preview<'_>, Error> {
        self.update_guidance_with_match(
            epoch,
            now,
            motion,
            turn,
            last_seen,
            request,
            |pose, request| {
                Ok(GuidanceMatch {
                    path: match_path(pose, request)?,
                    ..GuidanceMatch::default()
                })
            },
        )
    }

    pub fn update_guidance_with_match(
        &mut self,
        epoch: u64,
        now: f64,
        motion: Motion,
        turn: Option<TurnCandidate>,
        last_seen: u64,
        request: DisplayRequest,
        match_path: impl FnMut(Position, DisplayRequest) -> Result<GuidanceMatch, Error>,
    ) -> Result<Preview<'_>, Error> {
        let buffered = request.connectable
            && epoch == self.epoch
            && last_seen <= self.passed_at_ns
            && Self::is_buffered_followup(turn, self.last_passed_city_turn);
        if buffered {
            self.missed_guidance = true;
            self.continuity_restored = false;
        }
        let request = DisplayRequest {
            connectable: request.connectable
                && (epoch != self.epoch || last_seen > self.passed_at_ns || buffered),
            ..request
        };
        self.update_inner(epoch, now, motion, turn, Some(request), match_path)
    }

    pub fn update(
        &mut self,
        epoch: u64,
        now: f64,
        motion: Motion,
        turn: Option<TurnCandidate>,
        mut match_path: impl FnMut(Position, Option<Exit>) -> Result<Option<DisplayPath>, Error>,
    ) -> Result<Preview<'_>, Error> {
        self.update_inner(epoch, now, motion, turn, None, |pose, request| {
            Ok(GuidanceMatch {
                path: match_path(pose, request.turn)?,
                ..GuidanceMatch::default()
            })
        })
    }

    fn update_inner(
        &mut self,
        epoch: u64,
        now: f64,
        motion: Motion,
        mut turn: Option<TurnCandidate>,
        request: Option<DisplayRequest>,
        mut match_path: impl FnMut(Position, DisplayRequest) -> Result<GuidanceMatch, Error>,
    ) -> Result<Preview<'_>, Error> {
        if self.epoch != epoch || self.selection_expired {
            *self = Self {
                epoch,
                merge: self.merge,
                ..Self::default()
            };
        }
        let guided = request.is_some();
        self.ramp_notice = None;
        self.match_failure = None;
        let mut request = request.unwrap_or(DisplayRequest {
            horizon: 500.,
            turn: None,
            connectable: true,
            stop_at_junction: false,
        });
        let offered = turn.map(TurnCandidate::identity);
        if guided
            && self.last_offered.is_some()
            && self.last_offered != offered
            && self.last_offered != self.passed_exit
            && self.path.as_ref().is_none_or(|path| path.turn_at.is_none())
        {
            self.missed_guidance = true;
            self.continuity_restored = false;
        }
        self.last_offered = offered;
        if self.rejected_turn.is_some() && self.rejected_turn == offered {
            request.connectable = false;
        }
        if !request.stop_at_junction {
            self.continuity_restored = false;
        }
        request.stop_at_junction =
            (request.stop_at_junction || self.missed_guidance) && !self.continuity_restored;
        self.connected = false;
        // Keep the cutoff for the rest of this epoch, including after a timeout
        // or after a newer candidate releases the latch.
        turn = turn.filter(|candidate| self.turn_after.is_none_or(|at| candidate.stamp > at));
        if let Some(at) = self.deviated_at {
            if now - at < DEVIATION_RELEASE_SECONDS && turn.is_none() {
                return Ok(Preview::Deviated);
            }
            self.deviated_at = None;
            self.deviation_since = None;
            self.passed_exit = None;
        }
        let sample_gap = self
            .last_sample
            .is_none_or(|last| now - last > DEVIATION_MAX_SAMPLE_GAP);
        if sample_gap {
            self.deviation_since = None;
        }
        self.last_sample = Some(now);
        turn = turn.filter(|candidate| Some(candidate.identity()) != self.passed_exit);
        if let Some(path) = self
            .path
            .as_ref()
            .filter(|path| guided && path.passed_at.is_none())
        {
            let identity = turn.map(TurnCandidate::identity);
            let different = identity.is_some() && identity != path.turn_candidate;
            let near_branch =
                path.turn_at
                    .zip(path.project(motion.pose))
                    .is_some_and(|(branch, projection)| {
                        projection.progress >= branch - TURN_APPROACH_METERS
                    });
            let lost_turn =
                path.turn_at.is_none() && path.turn_candidate.is_some() && identity.is_none();
            let withdrawn_turn = path.turn_at.is_some() && identity.is_none() && !near_branch;
            let uncertain = path.turn_at.is_some()
                && identity.is_some()
                && !request.connectable
                && !near_branch;
            // The CAN odometer can advance guidance while the car is still on
            // the approach. Keep the matched turn to verify its actual exit.
            let replaced_before_pass = different && !near_branch;
            if (replaced_before_pass && path.turn_at.is_some()) || withdrawn_turn {
                // The card moved on before the mapped turn was observed.
                self.missed_guidance = true;
                self.continuity_restored = false;
                request.stop_at_junction = true;
            }
            if replaced_before_pass
                || lost_turn
                || withdrawn_turn
                || uncertain
                || (request.stop_at_junction && path.turn_at.is_none())
            {
                self.path = None;
            }
        }
        if let Some(path) = &mut self.path {
            let projection = path.project(motion.pose).expect("validated display path");
            let since_turn = path.turn_at.map_or(0., |turn| projection.progress - turn);
            let next_turn =
                turn.is_some_and(|candidate| Some(candidate.identity()) != path.turn_candidate);
            let awaiting_pass = guided
                && path.turn_at.is_some()
                && path.passed_at.is_none()
                && (turn.is_none() || next_turn || !request.connectable);
            let consistent_distance = !guided
                || (!awaiting_pass
                    && turn.is_some_and(|candidate| {
                        (candidate.exit.distance + since_turn).abs() <= DISTANCE_TOLERANCE
                    }));
            let hold_expired = path
                .passed_at
                .is_some_and(|passed| since_turn >= HOLD_METERS || now - passed >= HOLD_SECONDS);
            let approach = guided.then(|| path.on_turn_approach(motion.pose)).flatten();
            let has_ramp = guided && path.ramp.is_some();
            let on_ramp = has_ramp && path.uniquely_on_ramp(motion.pose, &projection);
            let leaving_ramp = has_ramp
                && path.passed_at.is_some()
                && (!on_ramp || sample_gap || request.stop_at_junction);
            let missed = approach.is_some_and(|(ahead, in_line)| in_line && ahead >= HOLD_METERS)
                && path.passed_at.is_none();
            if (projection.deviating(motion.speed) || missed)
                && !(path.passed_at.is_some() && next_turn)
                && !leaving_ramp
            {
                path.exit_aligned_since = None;
                let since = *self.deviation_since.get_or_insert(now);
                if missed || now - since >= DEVIATION_SECONDS {
                    if guided {
                        self.missed_guidance = true;
                        self.continuity_restored = false;
                    }
                    self.turn_after = Some((now * 1e9).round() as u64);
                    self.path = None;
                    self.deviated_at = Some(now);
                    return Ok(Preview::Deviated);
                }
                self.match_failure = Some(MatchFailure::RoadPosition);
                return Ok(
                    if hold_expired
                        || awaiting_pass
                        || (path.turn_at.is_some() && !consistent_distance)
                    {
                        Preview::NoMatch
                    } else {
                        self.preview()
                    },
                );
            }
            self.deviation_since = None;
            if path.turn_at.is_some() {
                if path.passed_at.is_none() {
                    let on_exit = since_turn >= TURN_PASS_METERS
                        && approach.is_none_or(|(_, in_line)| !in_line)
                        && (!guided
                            || (projection.distance <= DISPLAY_MATCH_METERS
                                && projection.heading_error <= TURN_EXIT_DEGREES))
                        && (consistent_distance
                            || (awaiting_pass && path.distance_mismatch_since.is_none()))
                        && (!has_ramp || on_ramp);
                    if sample_gap || !on_exit {
                        path.exit_aligned_since = None;
                    }
                    if on_exit
                        && (!guided
                            || now - *path.exit_aligned_since.get_or_insert(now)
                                >= TURN_EXIT_SETTLE_SECONDS)
                    {
                        path.passed_at = Some(now);
                        self.passed_at_ns = (now * 1e9).round() as u64;
                        self.last_passed_city_turn = path.city_turn_stamp();
                        if request.stop_at_junction {
                            self.continuity_restored = true;
                            self.missed_guidance = false;
                        }
                        request.connectable &=
                            guided && Self::is_buffered_followup(turn, self.last_passed_city_turn);
                    }
                }
                if path.passed_at.is_some() {
                    if has_ramp && !leaving_ramp {
                        self.passed_exit = path.turn_candidate;
                        let remaining = path.distances.last().unwrap() - projection.progress;
                        self.ramp_notice = Some(path.ramp_notice(remaining, now, self.merge));
                        return Ok(self.preview());
                    }
                    if !leaving_ramp && !next_turn && !hold_expired && since_turn < HOLD_METERS {
                        self.connected = !guided || turn.is_some();
                        return Ok(self.preview());
                    }
                    if leaving_ramp
                        || (guided
                            && (path.turn_city || request.connectable)
                            && (turn.is_none()
                                || Self::is_buffered_followup(turn, self.last_passed_city_turn)))
                    {
                        request.stop_at_junction = true;
                        self.missed_guidance = true;
                        self.continuity_restored = false;
                    }
                    self.passed_exit = path.turn_candidate;
                    turn = turn.filter(|candidate| Some(candidate.identity()) != self.passed_exit);
                } else if awaiting_pass {
                    self.match_failure = Some(MatchFailure::AwaitingPassage);
                    if now - *path.awaiting_since.get_or_insert(now) < HOLD_SECONDS {
                        return Ok(Preview::NoMatch);
                    }
                    self.missed_guidance = true;
                    self.continuity_restored = false;
                    request.stop_at_junction = true;
                    self.rejected_turn = path.turn_candidate;
                    request.connectable &= next_turn;
                } else if turn.map(TurnCandidate::identity) == path.turn_candidate
                    || (turn.is_none() && since_turn >= -TURN_APPROACH_METERS)
                {
                    if consistent_distance {
                        path.awaiting_since = None;
                        path.distance_mismatch_since = None;
                        self.connected = true;
                        return Ok(self.preview());
                    }
                    self.match_failure = Some(MatchFailure::DistanceMismatch);
                    if now - *path.distance_mismatch_since.get_or_insert(now) < DEVIATION_SECONDS {
                        return Ok(Preview::NoMatch);
                    }
                    self.rejected_turn = path.turn_candidate;
                    self.missed_guidance = true;
                    self.continuity_restored = false;
                    request.stop_at_junction = true;
                    request.connectable = false;
                }
                if guided || !next_turn {
                    self.path = None;
                }
            } else {
                let remaining =
                    path.distances.last().expect("validated display path") - projection.progress;
                if projection.past_end {
                    self.path = None;
                } else if turn.is_none()
                    && (remaining
                        >= if guided {
                            request.horizon * 0.4
                        } else {
                            STRAIGHT_REFRESH_METERS
                        }
                        || projection.progress - path.initial_progress < STRAIGHT_REFRESH_PROGRESS)
                {
                    return Ok(self.preview());
                }
            }
        }
        if guided && turn.is_some() {
            self.path = None;
        }
        if motion.speed >= HEADING_MIN_SPEED {
            request.turn = turn.map(|candidate| candidate.exit);
            let matched = match_path(motion.pose, request)?;
            self.match_failure = self.match_failure.or(matched.failure);
            if let Some(geometry) = matched.path {
                let Some(mut path) = Path::new(geometry, motion, turn) else {
                    self.match_failure = Some(MatchFailure::RoadPosition);
                    return Ok(self.preview());
                };
                path.ramp = matched.ramp.map(Arc::new);
                if self.path.as_ref().is_none_or(|old| {
                    turn.is_some() || old.turn_at.is_some() || old.same_road(&path, motion.pose)
                }) {
                    self.connected = path.turn_at.is_some();
                    self.path = Some(path);
                }
            }
        }
        Ok(self.preview())
    }

    fn preview(&self) -> Preview<'_> {
        self.path.as_ref().map_or(Preview::NoMatch, |path| {
            Preview::Path(&path.geometry.points)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn point(east: f64, north: f64) -> [f64; 2] {
        [east / 111_195., north / 111_195.]
    }

    fn motion(east: f64, north: f64, bearing: f64) -> Motion {
        let [longitude, latitude] = point(east, north);
        Motion {
            pose: Position {
                longitude,
                latitude,
                bearing,
            },
            speed: 10.,
        }
    }

    fn turn(side: u8, meters: f64, stamp: u64) -> Option<TurnCandidate> {
        Some(TurnCandidate {
            exit: Exit::city_turn(side, meters).unwrap(),
            stamp: stamp * 1_000_000_000,
        })
    }

    fn paths(pose: Position, exit: Option<Exit>) -> Result<Option<DisplayPath>, Error> {
        Ok(Some(if exit.is_some() {
            DisplayPath {
                points: vec![point(0., 0.), point(0., 50.), point(150., 50.)],
                turn: Some(point(0., 50.)),
            }
        } else if pose.bearing == 90. {
            DisplayPath {
                points: vec![point(0., 50.), point(340., 50.)],
                turn: None,
            }
        } else {
            DisplayPath {
                points: vec![point(0., 0.), point(0., 340.)],
                turn: None,
            }
        }))
    }

    #[test]
    fn expired_approach_keeps_only_the_current_road_and_cannot_reappear_after_departure() {
        let mut display = StockDisplay::default();
        let candidate = turn(2, 180., 1);
        display
            .update_guidance(
                1,
                46.,
                motion(0., 0., 0.),
                candidate,
                1_000_000_000,
                DisplayRequest {
                    horizon: 500.,
                    turn: candidate.map(|c| c.exit),
                    connectable: true,
                    stop_at_junction: false,
                },
                |_, _| {
                    Ok(Some(DisplayPath {
                        points: vec![point(0., -25.), point(0., 180.), point(200., 180.)],
                        turn: Some(point(0., 180.)),
                    }))
                },
            )
            .unwrap();
        assert!(display.connected());

        for (time, north, expected_horizon) in [(46.25, 10., 120.), (46.5, 55., 95.)] {
            let line = display.expired_approach(1, time, motion(0., north, 0.), |_, query| {
                assert!(query.stop_at_junction && !query.connectable && query.turn.is_none());
                assert!((query.horizon - expected_horizon).abs() < 0.01);
                Ok(GuidanceMatch {
                    path: Some(DisplayPath {
                        points: vec![point(0., north), point(0., north + query.horizon)],
                        turn: None,
                    }),
                    ..GuidanceMatch::default()
                })
            });
            assert_eq!(line.len(), 2);
            assert!(!display.connected());
            assert!(display.ramp_notice().is_none());
            assert!(display.path.as_ref().unwrap().turn_candidate.is_none());
        }
        for (time, east) in [(46.75, 20.), (47., 0.)] {
            let line = display.expired_approach(1, time, motion(east, 60., 0.), |_, _| {
                panic!("the expired approach cannot be rebuilt after departure")
            });
            assert!(line.is_empty());
        }
    }

    #[test]
    fn the_mainline_cannot_inherit_a_ramp_and_merge_needs_a_fresh_matching_hint() {
        let exit = TurnCandidate {
            exit: Exit::display(2, 50., false).unwrap(),
            stamp: 1_000_000_000,
        };
        let request = DisplayRequest {
            horizon: 1_000.,
            turn: None,
            connectable: true,
            stop_at_junction: false,
        };
        let branch = point(0., 50.);
        let connector = || {
            Ok(GuidanceMatch {
                path: Some(DisplayPath {
                    points: vec![
                        point(0., -30.),
                        branch,
                        point(4., 75.),
                        point(25., 130.),
                        point(25., 240.),
                    ],
                    turn: Some(branch),
                }),
                ramp: Some(RampGeometry {
                    merge: true,
                    alternatives: vec![[branch, point(0., 300.)]],
                }),
                ..GuidanceMatch::default()
            })
        };

        for takes_ramp in [false, true] {
            let mut display = StockDisplay::default();
            display
                .update_guidance_with_match(
                    1,
                    1.,
                    motion(0., 0., 0.),
                    Some(exit),
                    exit.stamp,
                    request,
                    |_, _| connector(),
                )
                .unwrap();
            let (east, heading) = if takes_ramp { (18., 21.) } else { (0., 0.) };
            let position = if takes_ramp {
                motion(east, 112., heading)
            } else {
                motion(east, 68., heading)
            };
            for now in [1.25, 1.75] {
                display
                    .update_guidance_with_match(1, now, position, None, 0, request, |_, _| {
                        Ok(GuidanceMatch::default())
                    })
                    .unwrap();
            }
            if !takes_ramp {
                assert!(display.ramp_notice().is_none());
                continue;
            }
            assert_eq!(display.ramp_notice().unwrap().phase, Some(RampPhase::Ramp));
            assert!(display.passed(exit));
            for (now, distance, observed_at, phase) in [
                (2., 58., 2_000_000_000, RampPhase::Ramp),
                (2.25, 123., 2_250_000_000, RampPhase::Merge),
                (3., 123., 500_000_000, RampPhase::Ramp),
            ] {
                display.set_merge(Some(MergeNotice {
                    distance,
                    observed_at,
                }));
                display
                    .update_guidance_with_match(1, now, position, None, 0, request, |_, _| {
                        panic!("keep tracking the same connector")
                    })
                    .unwrap();
                assert_eq!(display.ramp_notice().unwrap().phase, Some(phase));
            }
            display
                .update_guidance_with_match(
                    1,
                    3.25,
                    motion(0., 245., 0.),
                    None,
                    0,
                    request,
                    |_, query| {
                        assert!(query.stop_at_junction);
                        Ok(GuidanceMatch::default())
                    },
                )
                .unwrap();
            assert!(display.ramp_notice().is_none());
        }
    }

    #[test]
    fn a_distance_jump_hides_the_branch_and_cannot_move_the_same_candidate() {
        let mut display = StockDisplay::default();
        let initial = turn(2, 50., 1);
        let jumped = turn(2, 110., 1);
        let request = DisplayRequest {
            horizon: 1_000.,
            turn: None,
            connectable: true,
            stop_at_junction: false,
        };
        display
            .update_guidance(
                1,
                1.,
                motion(0., 0., 0.),
                initial,
                1_000_000_000,
                request,
                |pose, query| paths(pose, query.turn),
            )
            .unwrap();
        for now in [1.5, 2.5, 3.5] {
            assert_eq!(
                display
                    .update_guidance(
                        1,
                        now,
                        motion(0., 0., 0.),
                        jumped,
                        1_000_000_000,
                        request,
                        |_, query| {
                            assert!(query.stop_at_junction);
                            assert!(!query.connectable);
                            Ok(None)
                        }
                    )
                    .unwrap(),
                Preview::NoMatch
            );
            assert!(!display.connected());
            assert_eq!(
                display.match_failure(),
                Some(MatchFailure::DistanceMismatch)
            );
        }
    }

    #[test]
    fn holds_completed_turn_until_the_first_distance_or_time_limit() {
        let turn = turn(2, 50., 1);
        for (time, east) in [(3., 46.), (14., 10.)] {
            let mut display = StockDisplay::default();
            display
                .update(1, 1., motion(0., 0., 0.), turn, paths)
                .unwrap();
            let turning = display
                .update(1, 2., motion(6., 50., 90.), None, paths)
                .unwrap();
            assert!(matches!(turning, Preview::Path(points) if points.len() == 3));
            let held = display
                .update(1, time - 0.1, motion(30., 50., 90.), None, paths)
                .unwrap();
            assert!(matches!(held, Preview::Path(points) if points.len() == 3));
            let straight = display
                .update(1, time, motion(east, 50., 90.), turn, paths)
                .unwrap();
            assert!(matches!(straight, Preview::Path(points) if points.len() == 2));
        }
    }

    #[test]
    fn deviation_hides_the_path_for_up_to_twenty_seconds() {
        for off in [motion(16., 20., 0.), motion(0., 20., 90.)] {
            let mut display = StockDisplay::default();
            display
                .update(1, 1., motion(0., 0., 0.), None, paths)
                .unwrap();
            assert!(matches!(
                display.update(1, 2., off, None, paths).unwrap(),
                Preview::Path(_)
            ));
            display.update(1, 3., off, None, paths).unwrap();
            assert_eq!(
                display.update(1, 4., off, None, paths).unwrap(),
                Preview::Deviated
            );
            assert_eq!(
                display
                    .update(1, 5., motion(0., 20., 0.), None, paths)
                    .unwrap(),
                Preview::Deviated
            );
            assert_eq!(
                display
                    .update(1, 23.999, motion(0., 20., 0.), None, paths)
                    .unwrap(),
                Preview::Deviated
            );
            let new_points = [point(16., 20.), point(16., 340.)];
            assert_eq!(
                display
                    .update(1, 24., motion(16., 20., 0.), None, |_, exit| {
                        assert!(exit.is_none());
                        Ok(Some(DisplayPath {
                            points: new_points.to_vec(),
                            turn: None,
                        }))
                    })
                    .unwrap(),
                Preview::Path(&new_points)
            );
        }
    }

    #[test]
    fn deviation_releases_on_a_turn_first_seen_after_the_latch() {
        let mut display = StockDisplay::default();
        display
            .update(1, 1., motion(0., 0., 0.), None, paths)
            .unwrap();
        for time in [2., 3., 4.] {
            display
                .update(1, time, motion(16., 20., 0.), None, paths)
                .unwrap();
        }
        assert_eq!(
            display
                .update(1, 5., motion(0., 20., 0.), turn(2, 30., 4), paths)
                .unwrap(),
            Preview::Deviated
        );
        let new_points = [point(0., 0.), point(0., 50.), point(150., 50.)];
        assert_eq!(
            display
                .update(1, 6., motion(0., 20., 0.), turn(2, 30., 5), paths)
                .unwrap(),
            Preview::Path(&new_points)
        );
        let straight = display
            .update(1, 7., motion(0., 20., 0.), turn(2, 30., 3), |pose, exit| {
                assert!(exit.is_none());
                paths(pose, exit)
            })
            .unwrap();
        assert!(matches!(straight, Preview::Path(points) if points.len() == 2));
    }

    #[test]
    fn deviation_timeout_cannot_restore_a_turn_from_before_the_latch() {
        let mut display = StockDisplay::default();
        display
            .update(1, 1., motion(0., 0., 0.), None, paths)
            .unwrap();
        let parallel = motion(16., 20., 0.);
        for time in [2., 3., 4.] {
            display.update(1, time, parallel, None, paths).unwrap();
        }
        let parallel_paths = |pose, exit| {
            let mut path = paths(pose, exit)?.unwrap();
            // A tempting turn on the parallel road, but no straight path
            // within the birth gate in the supplied tile.
            if exit.is_some() {
                for vertex in &mut path.points {
                    vertex[0] += point(16., 0.)[0];
                }
                path.turn = Some(path.points[1]);
            }
            Ok(Some(path))
        };
        for (now, stamp) in [(24., 3), (24.5, 4)] {
            assert_eq!(
                display
                    .update(1, now, parallel, turn(2, 30., stamp), parallel_paths)
                    .unwrap(),
                Preview::NoMatch
            );
        }
        let fresh = display
            .update(1, 25., parallel, turn(2, 30., 25), parallel_paths)
            .unwrap();
        assert!(matches!(fresh, Preview::Path(points) if points.len() == 3));
    }

    #[test]
    fn deviation_then_reroute_within_twenty_seconds_only_shows_the_new_route() {
        let mut display = StockDisplay::default();
        display
            .update(1, 1., motion(0., 0., 0.), None, paths)
            .unwrap();
        let off = motion(16., 20., 0.);
        for time in [2., 3., 4.] {
            display.update(1, time, off, None, paths).unwrap();
        }
        assert_eq!(
            display.update(1, 11., off, None, paths).unwrap(),
            Preview::Deviated
        );
        let new_points = [point(16., 0.), point(16., 340.)];
        assert_eq!(
            display
                .update(2, 16.2, off, None, |_, exit| {
                    assert!(exit.is_none());
                    Ok(Some(DisplayPath {
                        points: new_points.to_vec(),
                        turn: None,
                    }))
                })
                .unwrap(),
            Preview::Path(&new_points)
        );
    }

    #[test]
    fn new_display_paths_must_be_within_ten_metres_and_aligned() {
        for (mut pose, accepted) in [
            (motion(9., 20., 39.), true),
            (motion(11., 20., 0.), false),
            (motion(0., 20., 41.), false),
            (motion(0., 351., 0.), false),
        ] {
            let mut display = StockDisplay::default();
            pose.speed = 3.;
            assert_eq!(
                matches!(
                    display.update(1, 1., pose, None, paths).unwrap(),
                    Preview::Path(_)
                ),
                accepted
            );
        }
    }

    #[test]
    fn consecutive_same_side_turns_are_distinguished_by_their_stamp() {
        let first = turn(2, 50., 1);
        let next = turn(2, 50., 3);
        for (progress, point_count) in [(20., 3), (46., 2)] {
            let mut display = StockDisplay::default();
            display
                .update(1, 1., motion(0., 0., 0.), first, paths)
                .unwrap();
            display
                .update(1, 2., motion(6., 50., 90.), first, paths)
                .unwrap();
            let preview = display
                .update(1, 3., motion(progress, 50., 90.), first, paths)
                .unwrap();
            assert!(matches!(preview, Preview::Path(points) if points.len() == point_count));
            let second_points = [point(0., 50.), point(100., 50.), point(100., -50.)];
            assert_eq!(
                display
                    .update(1, 4., motion(progress + 4., 50., 90.), next, |_, exit| {
                        assert_eq!(exit.unwrap().side, 2);
                        Ok(Some(DisplayPath {
                            points: second_points.to_vec(),
                            turn: Some(second_points[1]),
                        }))
                    })
                    .unwrap(),
                Preview::Path(&second_points)
            );
        }
    }

    #[test]
    fn a_new_route_discards_the_held_turn_before_matching() {
        let mut display = StockDisplay::default();
        display
            .update(1, 1., motion(0., 0., 0.), turn(2, 50., 1), paths)
            .unwrap();
        display
            .update(1, 2., motion(6., 50., 90.), None, paths)
            .unwrap();
        assert_eq!(
            display
                .update(2, 7.2, motion(6., 50., 90.), None, |_, exit| {
                    assert!(exit.is_none());
                    Ok(None)
                })
                .unwrap(),
            Preview::NoMatch
        );
    }

    #[test]
    fn straight_tile_boundary_expires_the_window_without_latching_deviation() {
        let mut display = StockDisplay::default();
        display
            .update(1, 0., motion(0., 300., 0.), None, paths)
            .unwrap();
        for time in [1., 2., 3.] {
            let result = display.update(1, time, motion(0., 360., 0.), None, |_, _| Ok(None));
            assert_eq!(result.unwrap(), Preview::NoMatch);
        }
        assert!(matches!(
            display
                .update(1, 4., motion(0., 360., 0.), None, |_, _| Ok(Some(
                    DisplayPath {
                        points: vec![point(0., 340.), point(0., 650.)],
                        turn: None,
                    }
                )))
                .unwrap(),
            Preview::Path(_)
        ));
    }

    #[test]
    fn pending_rematch_keeps_a_still_aligned_display_path() {
        let mut display = StockDisplay::default();
        display
            .update(1, 0., motion(0., 0., 0.), None, paths)
            .unwrap();
        let pending = display
            .update(1, 1., motion(0., 206., 0.), None, |_, _| Ok(None))
            .unwrap();
        assert!(matches!(pending, Preview::Path(points) if points.len() == 2));
    }
    #[test]
    fn display_holds_a_completed_turn_after_candidate_loss() {
        let mut display = StockDisplay::default();
        let candidate = turn(2, 50., 1);
        let request = DisplayRequest {
            horizon: 1_000.,
            turn: None,
            connectable: true,
            stop_at_junction: false,
        };
        assert_eq!(
            display
                .update_guidance(
                    1,
                    1.,
                    motion(0., 0., 0.),
                    candidate,
                    1_000_000_000,
                    request,
                    |pose, query| paths(pose, query.turn),
                )
                .unwrap(),
            Preview::Path(&[point(0., 0.), point(0., 50.), point(150., 50.)])
        );
        assert_eq!(
            display
                .update_guidance(
                    1,
                    2.,
                    motion(4., 50., 90.),
                    None,
                    0,
                    request,
                    |_, _| panic!("retain the matched turn during exit verification"),
                )
                .unwrap(),
            Preview::NoMatch
        );
        assert!(matches!(
            display
                .update_guidance(
                    1,
                    2.5,
                    motion(9., 50., 90.),
                    None,
                    0,
                    request,
                    |_, _| panic!("keep the completed turn through the hold"),
                )
                .unwrap(),
            Preview::Path(_)
        ));
        assert!(display.passed(candidate.unwrap()));
        assert!(matches!(
            display
                .update_guidance(
                    1,
                    3.,
                    motion(55., 50., 90.),
                    candidate,
                    1_000_000_000,
                    request,
                    |pose, query| {
                        assert!(query.turn.is_none());
                        paths(pose, query.turn)
                    },
                )
                .unwrap(),
            Preview::Path(_)
        ));
    }

    #[test]
    fn a_mismatched_new_turn_drops_the_previous_straight_line() {
        let mut display = StockDisplay::default();
        let request = DisplayRequest {
            horizon: 1_000.,
            turn: None,
            connectable: false,
            stop_at_junction: false,
        };
        display
            .update_guidance(
                1,
                1.,
                motion(0., 0., 0.),
                None,
                0,
                request,
                |pose, query| paths(pose, query.turn),
            )
            .unwrap();
        let result = display
            .update_guidance(
                1,
                2.,
                motion(0., 25., 0.),
                turn(1, 100., 2),
                2_000_000_000,
                request,
                |_, _| Ok(None),
            )
            .unwrap();
        assert_eq!(result, Preview::NoMatch);
    }
    #[test]
    fn a_buffered_city_turn_waits_for_the_mapped_exit_and_stays_eligible() {
        for distance in [211., 238.] {
            let mut display = StockDisplay::default();
            let request = DisplayRequest {
                horizon: 1_000.,
                turn: None,
                connectable: true,
                stop_at_junction: false,
            };
            let candidate = turn(2, 50., 1);
            display
                .update_guidance(
                    1,
                    1.,
                    motion(0., 0., 0.),
                    candidate,
                    1_000_000_000,
                    request,
                    |pose, query| paths(pose, query.turn),
                )
                .unwrap();
            let next = Some(TurnCandidate {
                exit: Exit::display(2, distance, true).unwrap(),
                stamp: 2_000_000_000,
            });
            for (now, pose, pending, connectable) in [
                (2.6, motion(0., 45., 0.), turn(2, 1., 1), false),
                (3., motion(0., 49., 0.), next, true),
                (3.25, motion(4., 50., 0.), next, true),
                (3.5, motion(8., 50., 90.), next, true),
            ] {
                assert_eq!(
                    display
                        .update_guidance(
                            1,
                            now,
                            pose,
                            pending,
                            2_500_000_000,
                            DisplayRequest {
                                connectable,
                                ..request
                            },
                            |_, _| panic!("the car has not established the mapped exit heading"),
                        )
                        .unwrap(),
                    Preview::NoMatch
                );
            }
            let mut attempted = false;
            display
                .update_guidance(
                    1,
                    4.,
                    motion(13., 50., 90.),
                    next,
                    2_500_000_000,
                    request,
                    |_, query| {
                        assert!(query.connectable);
                        assert!(query.stop_at_junction);
                        assert_eq!(query.turn.unwrap().distance, distance);
                        attempted = true;
                        Ok(None)
                    },
                )
                .unwrap();
            assert!(attempted);
            assert!(display.passed(candidate.unwrap()));
            display
                .update_guidance(
                    1,
                    4.25,
                    motion(15., 50., 90.),
                    next,
                    2_500_000_000,
                    request,
                    |_, query| {
                        assert!(query.connectable);
                        assert!(query.stop_at_junction);
                        Ok(None)
                    },
                )
                .unwrap();
        }
    }

    #[test]
    fn an_ignored_turn_still_guards_the_first_junction_after_deviation_timeout() {
        let mut display = StockDisplay::default();
        let request = DisplayRequest {
            horizon: 1_000.,
            turn: None,
            connectable: true,
            stop_at_junction: false,
        };
        let candidate = turn(2, 50., 1);
        display
            .update_guidance(
                1,
                1.,
                motion(0., 0., 0.),
                candidate,
                1_000_000_000,
                request,
                |pose, query| paths(pose, query.turn),
            )
            .unwrap();
        let missed = display
            .update_guidance(
                1,
                2.,
                motion(0., 96., 0.),
                candidate,
                1_000_000_000,
                request,
                |_, _| panic!("departure should latch before rematching"),
            )
            .unwrap();
        assert_eq!(missed, Preview::Deviated);
        let pending = display
            .update_guidance(
                1,
                23.,
                motion(0., 98., 0.),
                candidate,
                1_000_000_000,
                request,
                |_, query| {
                    assert!(query.stop_at_junction);
                    assert!(query.turn.is_none());
                    Ok(None)
                },
            )
            .unwrap();
        assert_eq!(pending, Preview::NoMatch);
    }

    #[test]
    fn a_buffered_city_turn_cannot_recover_after_a_mapped_exit_is_missed() {
        let mut display = StockDisplay::default();
        let request = DisplayRequest {
            horizon: 1_000.,
            turn: None,
            connectable: true,
            stop_at_junction: false,
        };
        let initial = turn(2, 50., 1);
        display
            .update_guidance(
                1,
                1.,
                motion(0., 0., 0.),
                initial,
                1_000_000_000,
                request,
                |pose, query| paths(pose, query.turn),
            )
            .unwrap();
        let past_fork = motion(0., 96., 0.);
        let later = turn(2, 211., 2);
        for (now, candidate, connectable) in
            [(4., initial, true), (5., initial, true), (6., later, false)]
        {
            assert_eq!(
                display
                    .update_guidance(
                        1,
                        now,
                        past_fork,
                        candidate,
                        3_000_000_000,
                        DisplayRequest {
                            connectable,
                            ..request
                        },
                        |_, _| panic!("the discarded or unconfirmed turn cannot release deviation"),
                    )
                    .unwrap(),
                Preview::Deviated
            );
        }
        for (now, candidate) in [(7., later), (8., initial), (30., later)] {
            assert_eq!(
                display
                    .update_guidance(
                        1,
                        now,
                        past_fork,
                        candidate,
                        3_000_000_000,
                        request,
                        |_, query| {
                            assert!(query.stop_at_junction);
                            assert!(query.turn.is_none());
                            Ok(None)
                        },
                    )
                    .unwrap(),
                if now < 24. {
                    Preview::Deviated
                } else {
                    Preview::NoMatch
                }
            );
        }
    }
}
