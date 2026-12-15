//! Local stock-navigation route synthesis. Only a confirmed upcoming exit
//! can select a branch. A missing or ambiguous match yields no route.
use crate::{
    renderer::{mercator, Position},
    vector_tile::HighwayRoad,
};
use openpilot_navd::stock_turn::{DISTANCE_TOLERANCE, MAX_DISTANCE};
use std::collections::HashMap;

const EARTH_CIRCUMFERENCE: f64 = 40_075_016.685_578_49;
const GRAPH_RADIUS: f64 = 400.;
const DISPLAY_GRAPH_RADIUS: f64 = 550.;
const SNAP: f64 = 2.5;
const AHEAD: f64 = 192.;
const DISPLAY_AHEAD: f64 = 500.;
const DISPLAY_STRAIGHT_DEGREES: f64 = 20.;
const DISPLAY_CITY_TURN_MIN: f64 = 35.;
const SHALLOW_TURN_WINDOW: f64 = 15.;
const SHALLOW_THROUGH_DEGREES: f64 = 15.;
const DISPLAY_TURN_TAIL: f64 = 90.;
const CITY_TURN_TAIL: f64 = 500.;
const RAMP_TAIL: f64 = 1_000.;
const MIN_VERIFIED_TAIL: f64 = 15.;
pub const MAX_DISPLAY_DISTANCE: f64 = 2_000.;
const DISPLAY_EXIT_DISTANCE: f64 = 1_000.;
const DISPLAY_COMPETING_WINDOW: f64 = 60.;
pub(crate) const DISPLAY_MATCH_METERS: f64 = 10.;
pub(crate) const DISPLAY_MATCH_DEGREES: f64 = 40.;

#[derive(Clone)]
pub struct DisplayPath {
    pub points: Vec<[f64; 2]>,
    pub turn: Option<[f64; 2]>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MatchFailure {
    TileCoverage,
    RoadPosition,
    RoadContinuation,
    GuidanceUncertain,
    OutsideWindow,
    CompetingJunction,
    Continuity,
    BranchMismatch,
    DistanceMismatch,
    AwaitingPassage,
}

impl MatchFailure {
    pub fn reason(self) -> &'static str {
        match self {
            Self::TileCoverage => "tile_coverage",
            Self::RoadPosition => "road_position",
            Self::RoadContinuation => "road_continuation",
            Self::GuidanceUncertain => "guidance_uncertain",
            Self::OutsideWindow => "outside_window",
            Self::CompetingJunction => "competing_junction",
            Self::Continuity => "continuity",
            Self::BranchMismatch => "branch_mismatch",
            Self::DistanceMismatch => "distance_mismatch",
            Self::AwaitingPassage => "awaiting_passage",
        }
    }
}

#[derive(Default)]
pub struct GuidanceMatch {
    pub path: Option<DisplayPath>,
    pub failure: Option<MatchFailure>,
    pub(crate) ramp: Option<RampGeometry>,
}

impl GuidanceMatch {
    pub(crate) fn failed(failure: MatchFailure) -> Self {
        Self {
            failure: Some(failure),
            ..Self::default()
        }
    }
}

#[derive(Clone)]
pub(crate) struct RampGeometry {
    pub merge: bool,
    pub alternatives: Vec<[Point; 2]>,
}

struct TurnMatch {
    failure: MatchFailure,
    connector: bool,
    ramp_fork: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Exit {
    /// 1 is left, 2 is right.
    pub side: u8,
    pub distance: f64,
    city_turn: bool,
}

impl Exit {
    pub fn selected(
        route_active: bool,
        route_state: u8,
        junction_type: u8,
        side: u8,
        distance: f64,
    ) -> Option<Self> {
        (route_active
            && route_state == 1
            && junction_type == 1
            && matches!(side, 1 | 2)
            && (1. ..=MAX_DISTANCE).contains(&distance))
        .then_some(Self {
            side,
            distance,
            city_turn: false,
        })
    }

    pub(crate) fn is_city(self) -> bool {
        self.city_turn
    }

    pub fn display(side: u8, distance: f64, city_turn: bool) -> Option<Self> {
        (side <= 2 && (1. ..=MAX_DISPLAY_DISTANCE).contains(&distance)).then_some(Self {
            side,
            distance,
            city_turn,
        })
    }

    pub fn city_turn(side: u8, distance: f64) -> Option<Self> {
        (matches!(side, 1 | 2) && (1. ..=MAX_DISTANCE).contains(&distance)).then_some(Self {
            side,
            distance,
            city_turn: true,
        })
    }
}

#[derive(Clone, Copy)]
pub(crate) struct RoadEdge {
    pub start: [f64; 2],
    pub end: [f64; 2],
    pub level: i8,
    pub caps: [bool; 2],
    pub oneway: i8,
    pub highway: HighwayRoad,
}

/// Display-only query. An observed turn always bounds the straight approach,
/// including while the observation is still too uncertain to select a branch.
#[derive(Clone, Copy)]
pub struct DisplayRequest {
    pub horizon: f64,
    pub turn: Option<Exit>,
    pub connectable: bool,
    pub stop_at_junction: bool,
}

impl DisplayRequest {
    pub(crate) fn radius(self) -> f64 {
        let tail = self.turn.map_or(0., |turn| {
            if self.connection_radius() == 0. {
                return 0.;
            }
            turn.distance
                + if turn.city_turn {
                    CITY_TURN_TAIL
                } else {
                    RAMP_TAIL
                }
        });
        self.horizon.max(tail) + DISTANCE_TOLERANCE
    }

    pub(crate) fn connection_radius(self) -> f64 {
        self.turn
            .filter(|turn| {
                self.connectable
                    && turn.distance
                        <= self
                            .horizon
                            .min(if turn.city_turn || self.stop_at_junction {
                                MAX_DISTANCE
                            } else {
                                DISPLAY_EXIT_DISTANCE
                            })
            })
            .map_or(0., |turn| {
                turn.distance + DISPLAY_TURN_TAIL + DISTANCE_TOLERANCE
            })
    }

    pub fn cutoff(self) -> f64 {
        self.turn.map_or(self.horizon, |turn| {
            self.horizon
                .min((turn.distance - DISTANCE_TOLERANCE).max(0.))
        })
    }
}

type Point = [f64; 2];
type Cell = (i32, i32, i8);

#[derive(Default)]
struct Graph {
    nodes: Vec<(Point, Vec<usize>)>,
    cells: HashMap<Cell, Vec<usize>>,
    highway: HashMap<(usize, usize), HighwayRoad>,
}

fn delta(a: Point, b: Point) -> Point {
    [b[0] - a[0], b[1] - a[1]]
}

fn distance(a: Point, b: Point) -> f64 {
    let [x, y] = delta(a, b);
    x.hypot(y)
}

fn bearing(a: Point, b: Point) -> f64 {
    let [east, north] = delta(a, b);
    east.atan2(north).to_degrees()
}

fn turn(from: f64, to: f64) -> f64 {
    (to - from + 180.).rem_euclid(360.) - 180.
}

impl Graph {
    fn node(&mut self, point: Point, level: i8) -> usize {
        let cell = |v: f64| (v / SNAP).floor() as i32;
        let (x, y) = (cell(point[0]), cell(point[1]));
        let mut nearest = None;
        let mut best = SNAP;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for &id in self
                    .cells
                    .get(&(x + dx, y + dy, level))
                    .into_iter()
                    .flatten()
                {
                    let d = distance(point, self.nodes[id].0);
                    if d < best {
                        nearest = Some(id);
                        best = d;
                    }
                }
            }
        }
        nearest.unwrap_or_else(|| {
            let id = self.nodes.len();
            self.nodes.push((point, Vec::new()));
            self.cells.entry((x, y, level)).or_default().push(id);
            id
        })
    }

    #[cfg(test)]
    fn edge(&mut self, a: Point, b: Point, level: i8, oneway: i8) {
        self.road(a, b, level, oneway, HighwayRoad::Other);
    }

    fn road(&mut self, a: Point, b: Point, level: i8, oneway: i8, highway: HighwayRoad) {
        let (a, b) = (self.node(a, level), self.node(b, level));
        if a == b {
            return;
        }
        if oneway >= 0 {
            self.directed_road(a, b, highway);
        }
        if oneway <= 0 {
            self.directed_road(b, a, highway);
        }
    }

    fn directed_road(&mut self, from: usize, to: usize, highway: HighwayRoad) {
        if !self.nodes[from].1.contains(&to) {
            self.nodes[from].1.push(to);
            if highway != HighwayRoad::Other {
                self.highway.insert((from, to), highway);
            }
        } else if self.highway.get(&(from, to)) != Some(&highway) {
            self.highway.remove(&(from, to));
        }
    }

    fn directed_highway(&self, from: usize, to: usize, class: HighwayRoad) -> bool {
        self.highway.get(&(from, to)) == Some(&class) && !self.nodes[to].1.contains(&from)
    }

    fn start(
        &self,
        heading: f64,
        max_meters: f64,
        max_heading_error: f64,
    ) -> Option<(usize, usize, Point)> {
        let mut best = Vec::new();
        for (a, (point, adjacent)) in self.nodes.iter().enumerate() {
            for &b in adjacent {
                let error = turn(heading, bearing(*point, self.nodes[b].0)).abs();
                if error > max_heading_error {
                    continue;
                }
                let [x, y] = delta(*point, self.nodes[b].0);
                let along = (-(point[0] * x + point[1] * y) / (x * x + y * y)).clamp(0., 1.);
                let snapped = [point[0] + x * along, point[1] + y * along];
                let meters = distance([0., 0.], snapped);
                if meters <= max_meters {
                    best.push((meters + error * 0.25, a, b, snapped));
                }
            }
        }
        best.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        let &(score, a, b, snapped) = best.first()?;
        if best
            .iter()
            .skip(1)
            .take_while(|e| e.0 <= score + 3.5)
            .any(|e| e.1 != a && e.1 != b && e.2 != a && e.2 != b)
        {
            return None;
        }
        Some((a, b, snapped))
    }

    /// Inspect the outgoing direction across short geometry segments, before
    /// the next branch. This handles tapered ramps with a shallow first edge.
    fn outgoing_bearing(&self, node: usize, next: usize) -> f64 {
        let (mut before, mut after) = (node, next);
        for _ in 0..8 {
            if distance(self.nodes[node].0, self.nodes[after].0) >= 22. {
                break;
            }
            let mut neighbors = self.nodes[after].1.iter().copied().filter(|&v| v != before);
            let Some(candidate) = neighbors.next() else {
                break;
            };
            if neighbors.next().is_some() {
                break;
            }
            if candidate == node {
                break;
            }
            (before, after) = (after, candidate);
        }
        bearing(self.nodes[node].0, self.nodes[after].0)
    }

    // If the horizon distance fits two junctions on the through road, the
    // selected route cannot distinguish which one the instruction refers to.
    fn competing_junction(
        &self,
        mut from: usize,
        mut to: usize,
        mut traveled: f64,
        end: f64,
        direction: f64,
        angles: &std::ops::RangeInclusive<f64>,
    ) -> bool {
        for _ in 0..40 {
            traveled += distance(self.nodes[from].0, self.nodes[to].0);
            if traveled > end {
                return false;
            }
            let incoming = bearing(self.nodes[from].0, self.nodes[to].0);
            let mut options: Vec<_> = self.nodes[to]
                .1
                .iter()
                .copied()
                .filter(|&id| id != from)
                .map(|id| (turn(incoming, self.outgoing_bearing(to, id)), id))
                .collect();
            if options.len() > 1
                && options
                    .iter()
                    .any(|&(a, _)| angles.contains(&(direction * a)))
            {
                return true;
            }
            let next = if options.len() == 1 {
                Some(options[0].1)
            } else {
                straight(&mut options)
            };
            let Some(next) = next else { return false };
            (from, to) = (to, next);
        }
        true
    }

    fn trace(&self, heading: f64, exit: Exit, display: bool) -> Option<DisplayPath> {
        if display {
            let start = self.display_start(heading)?;
            return self
                .trace_turn(start, exit, true, None)
                .or_else(|| self.trace_turn(start, exit, false, None));
        }
        self.trace_turn(self.start(heading, 20., 45.)?, exit, false, None)
    }

    fn display_start(&self, heading: f64) -> Option<(usize, usize, Point)> {
        self.start(heading, DISPLAY_MATCH_METERS, DISPLAY_MATCH_DEGREES)
    }

    fn trace_turn(
        &self,
        start: (usize, usize, Point),
        exit: Exit,
        long_tail: bool,
        first_junction: Option<usize>,
    ) -> Option<DisplayPath> {
        self.trace_turn_with(start, exit, long_tail, first_junction, None)
    }

    fn trace_turn_with(
        &self,
        (mut previous, mut current, snapped): (usize, usize, Point),
        exit: Exit,
        long_tail: bool,
        first_junction: Option<usize>,
        mut guidance: Option<&mut TurnMatch>,
    ) -> Option<DisplayPath> {
        let guided = guidance.is_some();
        let mut points = vec![self.nodes[previous].0, snapped, self.nodes[current].0];
        let mut traveled = distance(snapped, self.nodes[current].0);
        let mut branch = None;
        let mut branch_at = 0.;
        let window = DISTANCE_TOLERANCE;
        let mut required = if long_tail {
            0.
        } else {
            AHEAD.max(exit.distance + 35.)
        };
        let direction = if exit.side == 1 { -1. } else { 1. };
        let mut visited = vec![previous, current];
        for _ in 0..if long_tail { 512 } else { 150 } {
            if traveled >= required && branch.is_some() {
                if long_tail && traveled > required {
                    let end = points.pop()?;
                    let start = *points.last()?;
                    let fraction = 1. - (traveled - required) / distance(start, end);
                    points.push(std::array::from_fn(|axis| {
                        start[axis] + fraction * (end[axis] - start[axis])
                    }));
                }
                points.dedup_by(|a, b| distance(*a, *b) < 0.01);
                return Some(DisplayPath {
                    points,
                    turn: branch,
                });
            }
            if branch.is_none() && traveled > exit.distance + window {
                return None;
            }
            let point = self.nodes[current].0;
            // Use the incoming geometry over ~20 m, not the last short stub.
            let approach = points[..points.len() - 1]
                .iter()
                .rev()
                .find(|&&p| distance(p, point) >= 18.)
                .copied()
                .unwrap_or(self.nodes[previous].0);
            let inbound = bearing(approach, point);
            let mut choices = Vec::new();
            for &next in &self.nodes[current].1 {
                if !visited.contains(&next) {
                    let angle = turn(inbound, self.outgoing_bearing(current, next));
                    if angle.abs() <= if exit.city_turn { 135. } else { 115. } {
                        choices.push((angle, next));
                    }
                }
            }
            let verified_tail = traveled - branch_at >= MIN_VERIFIED_TAIL;
            if branch.is_some()
                && ((first_junction.is_some() && choices.len() > 1)
                    || (guided && exit.city_turn && choices.len() != 1))
            {
                return (!guided || verified_tail).then_some(DisplayPath {
                    points,
                    turn: branch,
                });
            }
            let at_exit =
                branch.is_none() && traveled >= 1. && (traveled - exit.distance).abs() <= window;
            let turn_range = if exit.city_turn {
                (if guided { DISPLAY_CITY_TURN_MIN } else { 45. })..=135.
            } else {
                16. ..=115.
            };
            let mut side = choices
                .iter()
                .filter(|(angle, _)| turn_range.contains(&(direction * angle)));
            let next = if at_exit && choices.len() >= 2 {
                if let Some(&(angle, next)) = side.next() {
                    let same_side_competitor = side.next().is_some();
                    if first_junction.is_some_and(|node| node != current)
                        || same_side_competitor
                        || (!exit.city_turn && !choices.iter().any(|(angle, _)| angle.abs() <= 15.))
                    {
                        if let Some(result) = guidance.as_deref_mut() {
                            result.failure = if first_junction.is_some_and(|node| node != current) {
                                MatchFailure::Continuity
                            } else if same_side_competitor {
                                MatchFailure::CompetingJunction
                            } else {
                                MatchFailure::BranchMismatch
                            };
                        }
                        return None;
                    }
                    let mut through = choices
                        .iter()
                        .copied()
                        .filter(|&(angle, id)| id != next && angle.abs() <= 32.)
                        .collect::<Vec<_>>();
                    if guided && exit.city_turn && angle.abs() < 45. {
                        // A shallow city turn needs a distinct through road and
                        // tighter distance agreement. A second shallow fork
                        // can make this ambiguous even below the turn minimum.
                        let shallow_competitor = choices.iter().any(|&(angle, id)| {
                            id != next && direction * angle > SHALLOW_THROUGH_DEGREES
                        });
                        if through.len() != 1
                            || through[0].0.abs() > SHALLOW_THROUGH_DEGREES
                            || (traveled - exit.distance).abs() > SHALLOW_TURN_WINDOW
                            || shallow_competitor
                        {
                            return None;
                        }
                    }
                    if through.len() > 1 {
                        if let Some(result) = guidance.as_deref_mut() {
                            result.failure = MatchFailure::CompetingJunction;
                        }
                        return None;
                    }
                    if long_tail
                        && !exit.city_turn
                        && through.first().is_none_or(|v| v.0.abs() > 15.)
                    {
                        return None;
                    }
                    if straight(&mut through).is_some_and(|continuation| {
                        self.competing_junction(
                            current,
                            continuation,
                            traveled,
                            exit.distance
                                + if long_tail {
                                    DISPLAY_COMPETING_WINDOW
                                } else {
                                    window
                                },
                            direction,
                            &turn_range,
                        )
                    }) {
                        if let Some(result) = guidance.as_deref_mut() {
                            result.failure = MatchFailure::CompetingJunction;
                        }
                        return None;
                    }
                    branch = Some(point);
                    branch_at = traveled;
                    if long_tail {
                        required = traveled
                            + if guided && exit.city_turn {
                                CITY_TURN_TAIL
                            } else {
                                DISPLAY_TURN_TAIL
                            };
                    }
                    if let Some(result) = guidance.as_deref_mut() {
                        if !exit.city_turn
                            && self.directed_highway(current, next, HighwayRoad::Connector)
                        {
                            result.connector = true;
                            result.ramp_fork = self.is_ramp_fork(previous, current, next);
                            points.push(self.nodes[next].0);
                            points.dedup_by(|a, b| distance(*a, *b) < 0.01);
                            return Some(DisplayPath {
                                points,
                                turn: branch,
                            });
                        }
                    }
                    next
                } else {
                    straight(&mut choices)?
                }
            } else if choices.len() == 1 {
                let (angle, next) = choices[0];
                if long_tail && branch.is_none() && angle.abs() > DISPLAY_STRAIGHT_DEGREES {
                    return None;
                }
                next
            } else if long_tail && branch.is_some() && !exit.city_turn {
                return None;
            } else {
                straight(&mut choices)?
            };
            traveled += distance(point, self.nodes[next].0);
            points.push(self.nodes[next].0);
            visited.push(next);
            (previous, current) = (current, next);
        }
        None
    }

    fn is_ramp_fork(&self, from: usize, fork: usize, connector: usize) -> bool {
        if !self.directed_highway(from, fork, HighwayRoad::Mainline)
            || !self.directed_highway(fork, connector, HighwayRoad::Connector)
        {
            return false;
        }
        let mut outgoing = self.nodes[fork].1.iter().copied();
        outgoing.len() == 2
            && outgoing.any(|to| self.directed_highway(fork, to, HighwayRoad::Mainline))
    }

    fn joins_mainline(&self, from: usize, at: usize, to: usize) -> bool {
        if !self.directed_highway(at, to, HighwayRoad::Mainline) {
            return false;
        }
        let mut incoming = self
            .nodes
            .iter()
            .enumerate()
            .filter_map(|(node, (_, next))| (node != from && next.contains(&at)).then_some(node));
        let Some(mainline) = incoming.next() else {
            return false;
        };
        let end = self.nodes[at].0;
        let outgoing = self.outgoing_bearing(at, to);
        incoming.next().is_none()
            && self.directed_highway(mainline, at, HighwayRoad::Mainline)
            && turn(bearing(self.nodes[mainline].0, end), outgoing).abs() <= 20.
            && turn(bearing(self.nodes[from].0, end), outgoing).abs() <= 35.
    }

    fn ramp_geometry(&self, mut path: DisplayPath) -> Option<(DisplayPath, RampGeometry)> {
        let point = path.turn?;
        let branch = path.points.iter().position(|p| *p == point)?;
        let node = |point| self.nodes.iter().position(|(p, _)| *p == point);
        let mut from = node(path.points[branch])?;
        let mut to = node(*path.points.get(branch + 1)?)?;
        // The guided trace returns immediately after a verified link fork.
        if path.points.len() != branch + 2
            || !self.directed_highway(from, to, HighwayRoad::Connector)
        {
            return None;
        }
        let mut connector = Vec::new();
        let mut traveled = 0.;
        let mut merge = false;
        for _ in 0..512 {
            connector.push((from, to));
            let start = self.nodes[from].0;
            let end = self.nodes[to].0;
            let length = distance(start, end);
            if traveled + length > RAMP_TAIL {
                let fraction = (RAMP_TAIL - traveled) / length;
                *path.points.last_mut()? =
                    std::array::from_fn(|i| start[i] + fraction * (end[i] - start[i]));
                traveled = RAMP_TAIL;
                break;
            }
            traveled += length;
            let [next] = self.nodes[to].1.as_slice() else {
                break;
            };
            if !self.directed_highway(to, *next, HighwayRoad::Connector) {
                merge = self.joins_mainline(from, to, *next);
                break;
            }
            if connector.iter().any(|&(visited, _)| visited == *next)
                || turn(bearing(start, end), self.outgoing_bearing(to, *next)).abs() > 60.
            {
                break;
            }
            path.points.push(self.nodes[*next].0);
            (from, to) = (to, *next);
        }
        if traveled < MIN_VERIFIED_TAIL {
            return None;
        }
        let (mut lower, mut upper) = (point, point);
        for p in &path.points[branch + 1..] {
            for axis in 0..2 {
                lower[axis] = lower[axis].min(p[axis]);
                upper[axis] = upper[axis].max(p[axis]);
            }
        }
        let mut alternatives = Vec::new();
        for (from, (start, next)) in self.nodes.iter().enumerate() {
            for &to in next {
                let end = self.nodes[to].0;
                if (0..2).all(|i| {
                    start[i].min(end[i]) <= upper[i] + DISPLAY_MATCH_METERS
                        && start[i].max(end[i]) >= lower[i] - DISPLAY_MATCH_METERS
                }) && !connector.contains(&(from, to))
                {
                    alternatives.push([*start, end]);
                }
            }
        }
        Some((
            path,
            RampGeometry {
                merge,
                alternatives,
            },
        ))
    }

    #[cfg(test)]
    fn trace_display(
        &self,
        heading: f64,
        request: DisplayRequest,
        covered: bool,
    ) -> Option<DisplayPath> {
        self.guidance(heading, request, covered).path
    }

    fn guidance(&self, heading: f64, request: DisplayRequest, covered: bool) -> GuidanceMatch {
        let Some(start) = self.display_start(heading) else {
            return GuidanceMatch::failed(MatchFailure::RoadPosition);
        };
        let first_junction = if request.stop_at_junction {
            self.first_junction(start, request.horizon)
        } else {
            None
        };
        if request.stop_at_junction && first_junction.is_none() {
            return GuidanceMatch {
                path: covered
                    .then(|| self.trace_straight_to(start, request.cutoff(), true))
                    .flatten(),
                failure: Some(MatchFailure::Continuity),
                ..GuidanceMatch::default()
            };
        }
        let mut failure = request.turn.map(|_| {
            if request.connectable {
                MatchFailure::OutsideWindow
            } else {
                MatchFailure::GuidanceUncertain
            }
        });
        if let Some(exit) = request.turn.filter(|turn| {
            request.connectable
                && matches!(turn.side, 1 | 2)
                && turn.distance
                    <= if turn.city_turn || request.stop_at_junction {
                        MAX_DISTANCE
                    } else {
                        DISPLAY_EXIT_DISTANCE
                    }
                && turn.distance <= request.horizon
        }) {
            if !self.competing_junction_before(start, exit) {
                let mut result = TurnMatch {
                    failure: MatchFailure::BranchMismatch,
                    connector: false,
                    ramp_fork: false,
                };
                if let Some(path) = self.trace_turn_with(
                    start,
                    exit,
                    true,
                    first_junction.map(|(node, _)| node),
                    Some(&mut result),
                ) {
                    if result.connector {
                        if let Some((path, ramp)) = self.ramp_geometry(path) {
                            return GuidanceMatch {
                                path: Some(path),
                                failure: None,
                                ramp: result.ramp_fork.then_some(ramp),
                            };
                        }
                    } else {
                        return GuidanceMatch {
                            path: Some(path),
                            ..GuidanceMatch::default()
                        };
                    }
                }
                failure = Some(result.failure);
            } else {
                failure = Some(MatchFailure::CompetingJunction);
            }
        }
        let mut limit = request.cutoff();
        if let Some((_, junction)) = first_junction {
            limit = limit.min((junction - DISTANCE_TOLERANCE).max(0.));
        }
        let path = self.trace_straight_to(start, limit, request.stop_at_junction);
        GuidanceMatch {
            failure: failure.or_else(|| path.is_none().then_some(MatchFailure::RoadContinuation)),
            path,
            ..GuidanceMatch::default()
        }
    }

    fn first_junction(
        &self,
        (mut previous, mut current, snapped): (usize, usize, Point),
        horizon: f64,
    ) -> Option<(usize, f64)> {
        let mut traveled = distance(snapped, self.nodes[current].0);
        let mut visited = vec![previous];
        for _ in 0..512 {
            if traveled > horizon {
                return None;
            }
            visited.push(current);
            let point = self.nodes[current].0;
            let incoming = bearing(self.nodes[previous].0, point);
            let mut choices = self.nodes[current]
                .1
                .iter()
                .copied()
                .filter(|next| !visited.contains(next))
                .map(|next| (turn(incoming, self.outgoing_bearing(current, next)), next))
                .filter(|(angle, _)| angle.abs() <= 135.);
            let (angle, next) = choices.next()?;
            if choices.next().is_some() {
                return Some((current, traveled));
            }
            if angle.abs() > DISPLAY_STRAIGHT_DEGREES {
                return None;
            }
            traveled += distance(point, self.nodes[next].0);
            (previous, current) = (current, next);
        }
        None
    }

    // Look for a second same-side branch before the tolerance window as well.
    // trace_turn checks the known continuation beyond the selected junction.
    fn competing_junction_before(&self, start: (usize, usize, Point), exit: Exit) -> bool {
        let (mut previous, mut current, snapped) = start;
        let mut traveled = distance(snapped, self.nodes[current].0);
        let direction = if exit.side == 1 { -1. } else { 1. };
        let angles = if exit.city_turn {
            DISPLAY_CITY_TURN_MIN..=135.
        } else {
            16. ..=115.
        };
        for _ in 0..512 {
            if traveled >= exit.distance - DISTANCE_TOLERANCE {
                return false;
            }
            let point = self.nodes[current].0;
            let incoming = bearing(self.nodes[previous].0, point);
            let mut choices: Vec<_> = self.nodes[current]
                .1
                .iter()
                .copied()
                .filter(|&next| next != previous)
                .map(|next| (turn(incoming, self.outgoing_bearing(current, next)), next))
                .collect();
            if choices.len() > 1
                && traveled >= exit.distance - DISPLAY_COMPETING_WINDOW
                && choices
                    .iter()
                    .any(|(angle, _)| angles.contains(&(direction * angle)))
            {
                return true;
            }
            let next = if choices.len() == 1 {
                Some(choices[0].1)
            } else {
                straight(&mut choices)
            };
            let Some(next) = next else { return false };
            traveled += distance(point, self.nodes[next].0);
            (previous, current) = (current, next);
        }
        true
    }

    fn trace_straight(&self, heading: f64) -> Option<DisplayPath> {
        self.trace_straight_to(self.display_start(heading)?, DISPLAY_AHEAD, false)
    }

    fn trace_straight_to(
        &self,
        (mut previous, mut current, snapped): (usize, usize, Point),
        limit: f64,
        require_limit: bool,
    ) -> Option<DisplayPath> {
        let before = self.nodes[previous].0;
        let behind = distance(before, snapped);
        let mut points = vec![
            [
                snapped[0] + (before[0] - snapped[0]) * (25. / behind.max(25.)),
                snapped[1] + (before[1] - snapped[1]) * (25. / behind.max(25.)),
            ],
            snapped,
        ];
        let mut traveled = 0.;
        let mut visited = vec![previous];
        for _ in 0..512 {
            let point = self.nodes[current].0;
            let last = *points.last()?;
            let length = distance(last, point);
            if traveled + length >= limit {
                let t = if length > 0. {
                    (limit - traveled) / length
                } else {
                    0.
                };
                points.push(std::array::from_fn(|axis| {
                    last[axis] + t * (point[axis] - last[axis])
                }));
                traveled = limit;
                break;
            }
            traveled += length;
            points.push(point);
            visited.push(current);
            let inbound = bearing(self.nodes[previous].0, point);
            let mut choices = self.nodes[current]
                .1
                .iter()
                .filter(|id| !visited.contains(id))
                .copied()
                .filter(|&id| {
                    turn(inbound, self.outgoing_bearing(current, id)).abs()
                        <= DISPLAY_STRAIGHT_DEGREES
                });
            let Some(next) = choices.next() else { break };
            if choices.next().is_some() {
                break;
            }
            (previous, current) = (current, next);
        }
        points.dedup_by(|a, b| distance(*a, *b) < 0.01);
        (traveled >= 25. && (!require_limit || traveled >= limit))
            .then_some(DisplayPath { points, turn: None })
    }
}

fn straight(choices: &mut [(f64, usize)]) -> Option<usize> {
    choices.sort_unstable_by(|a, b| a.0.abs().total_cmp(&b.0.abs()));
    let &(angle, next) = choices.first()?;
    (angle.abs() <= 32.
        && choices
            .get(1)
            .is_none_or(|b| b.0.abs() - angle.abs() >= 13.))
    .then_some(next)
}

pub(crate) fn synthesize(
    position: Position,
    exit: Exit,
    edges: impl Iterator<Item = RoadEdge>,
) -> Option<DisplayPath> {
    synthesize_path(position, edges, GRAPH_RADIUS, |graph| {
        graph.trace_turn(graph.display_start(position.bearing)?, exit, false, None)
    })
}

pub(crate) fn synthesize_display(
    position: Position,
    exit: Option<Exit>,
    edges: impl Iterator<Item = RoadEdge>,
) -> Option<DisplayPath> {
    synthesize_path(position, edges, DISPLAY_GRAPH_RADIUS, |graph| match exit {
        Some(exit) => graph.trace(position.bearing, exit, true),
        None => graph.trace_straight(position.bearing),
    })
}

pub(crate) fn synthesize_guidance(
    position: Position,
    request: DisplayRequest,
    covered: bool,
    edges: impl Iterator<Item = RoadEdge>,
) -> GuidanceMatch {
    with_local_graph(
        position,
        edges,
        request.radius(),
        true,
        |graph, geographic| {
            let mut matched = graph.guidance(position.bearing, request, covered);
            matched.path = matched.path.map(|path| geographic_path(path, geographic));
            if let Some(ramp) = &mut matched.ramp {
                for segment in &mut ramp.alternatives {
                    *segment = segment.map(geographic);
                }
            }
            matched
        },
    )
    .unwrap_or_else(|| GuidanceMatch::failed(MatchFailure::RoadPosition))
}

fn synthesize_path(
    position: Position,
    edges: impl Iterator<Item = RoadEdge>,
    radius: f64,
    trace: impl FnOnce(&Graph) -> Option<DisplayPath>,
) -> Option<DisplayPath> {
    with_local_graph(position, edges, radius, false, |graph, geographic| {
        trace(graph).map(|path| geographic_path(path, geographic))
    })?
}

fn geographic_path(path: DisplayPath, geographic: impl Fn(Point) -> Point) -> DisplayPath {
    DisplayPath {
        points: path.points.into_iter().map(&geographic).collect(),
        turn: path.turn.map(geographic),
    }
}

fn with_local_graph<T>(
    position: Position,
    edges: impl Iterator<Item = RoadEdge>,
    radius: f64,
    display: bool,
    trace: impl FnOnce(&Graph, &dyn Fn(Point) -> Point) -> T,
) -> Option<T> {
    if !position.longitude.is_finite()
        || !position.latitude.is_finite()
        || !position.bearing.is_finite()
        || position.latitude.abs() > crate::route::MAX_LATITUDE
    {
        return None;
    }
    let origin = mercator(position.longitude, position.latitude);
    let scale = EARTH_CIRCUMFERENCE * position.latitude.to_radians().cos();
    let local = |p: Point| {
        [
            ((p[0] - origin[0] + 0.5).rem_euclid(1.) - 0.5) * scale,
            (origin[1] - p[1]) * scale,
        ]
    };
    let edges: Vec<_> = edges
        .filter_map(|edge| {
            let (start, end) = (local(edge.start), local(edge.end));
            (start.iter().chain(&end).all(|v| v.is_finite())
                && (0..2)
                    .all(|i| start[i].min(end[i]) <= radius && start[i].max(end[i]) >= -radius))
            .then_some(RoadEdge { start, end, ..edge })
        })
        .collect();
    let mut endpoints: Vec<_> = edges
        .iter()
        .flat_map(|e| {
            e.caps
                .into_iter()
                .zip([e.start, e.end])
                .filter_map(|(cap, p)| cap.then_some((p, e.level)))
        })
        .collect();
    endpoints.sort_unstable_by(|a, b| a.0[0].total_cmp(&b.0[0]));
    let mut graph = Graph::default();
    for edge in edges {
        let highway = if display {
            edge.highway
        } else {
            HighwayRoad::Other
        };
        let (a, b) = (edge.start, edge.end);
        let [x, y] = delta(a, b);
        let length = x.hypot(y);
        if length <= 0.25 {
            continue;
        }
        // Tiles may terminate joining roads against the middle of a line.
        // Only snap same-level endpoints, never crossing interiors.
        let first = endpoints.partition_point(|(p, _)| p[0] < a[0].min(b[0]) - SNAP);
        let end = endpoints.partition_point(|(p, _)| p[0] <= a[0].max(b[0]) + SNAP);
        let mut splits: Vec<_> = endpoints[first..end]
            .iter()
            .filter_map(|&(p, level)| {
                if level != edge.level {
                    return None;
                }
                let [dx, dy] = delta(a, p);
                let along = (dx * x + dy * y) / length;
                let cross = (dx * y - dy * x).abs() / length;
                (along > SNAP && along < length - SNAP && cross < SNAP).then_some(along / length)
            })
            .collect();
        splits.sort_unstable_by(f64::total_cmp);
        let mut previous = a;
        for t in splits {
            let next = [a[0] + x * t, a[1] + y * t];
            if distance(previous, next) > SNAP {
                graph.road(previous, next, edge.level, edge.oneway, highway);
                previous = next;
            }
        }
        graph.road(previous, b, edge.level, edge.oneway, highway);
    }
    let geographic = |[x, y]: Point| {
        [
            ((origin[0] + x / scale).rem_euclid(1.) - 0.5) * 360.,
            ((std::f64::consts::PI * (1. - 2. * (origin[1] - y / scale))).sinh())
                .atan()
                .to_degrees(),
        ]
    };
    Some(trace(&graph, &geographic))
}

#[cfg(test)]
mod tests {
    use super::*;

    impl Graph {
        fn model_trace(&self, heading: f64, exit: Exit) -> Option<Vec<Point>> {
            self.trace(heading, exit, false).map(|path| path.points)
        }
    }

    fn junction() -> Graph {
        let mut g = Graph::default();
        for (a, b) in [
            ([0., -30.], [0., 50.]),
            ([0., 50.], [0., 240.]),
            ([0., 50.], [30., 95.]),
            ([30., 95.], [140., 170.]),
            ([140., 170.], [230., 220.]),
        ] {
            g.edge(a, b, 0, 0);
        }
        g
    }

    #[test]
    fn shallow_city_turns_require_a_unique_near_display_branch() {
        for (sign, side) in [(-1., 1), (1., 2)] {
            let mut graph = Graph::default();
            for (a, b) in [
                ([0., -30.], [0., 80.]),
                ([0., 80.], [0., 300.]),
                ([0., 80.], [sign * 80., 180.]),
                ([sign * 80., 180.], [sign * 240., 380.]),
            ] {
                graph.edge(a, b, 0, 1);
            }
            let request = |distance, connectable| DisplayRequest {
                horizon: 500.,
                turn: Exit::display(side, distance, true),
                connectable,
                stop_at_junction: false,
            };
            let matched = |graph: &Graph, query| {
                graph
                    .trace_display(0., query, true)
                    .and_then(|path| path.turn)
            };
            assert_eq!(matched(&graph, request(88., true)), Some([0., 80.]));
            assert_eq!(matched(&graph, request(97., true)), None);
            assert_eq!(matched(&graph, request(88., false)), None);
            assert!(graph
                .model_trace(0., Exit::city_turn(side, 88.).unwrap())
                .is_none());
            graph.edge([0., 80.], [sign * 66., 180.], 0, 1);
            assert_eq!(matched(&graph, request(88., true)), None);
        }
    }

    #[test]
    fn city_guidance_extends_500_m_and_stops_at_the_next_unselected_fork() {
        let mut graph = Graph::default();
        for (a, b) in [
            ([0., -30.], [0., 50.]),
            ([0., 50.], [0., 500.]),
            ([0., 50.], [200., 50.]),
            ([200., 50.], [620., 50.]),
        ] {
            graph.edge(a, b, 0, 1);
        }
        let request = DisplayRequest {
            horizon: 1_000.,
            turn: Exit::display(2, 50., true),
            connectable: true,
            stop_at_junction: false,
        };
        let long = graph.trace_display(0., request, true).unwrap();
        assert_eq!(long.turn, Some([0., 50.]));
        assert_eq!(long.points.last(), Some(&[500., 50.]));

        graph.edge([200., 50.], [260., 110.], 0, 1);
        let cut = graph.trace_display(0., request, true).unwrap();
        assert_eq!(cut.turn, long.turn);
        assert_eq!(cut.points.last(), Some(&[200., 50.]));
    }

    #[test]
    fn a_ramp_path_stops_at_the_directed_mainline_join() {
        let mut graph = Graph::default();
        for (a, b) in [
            ([0., -30.], [0., 50.]),
            ([0., 50.], [0., 250.]),
            ([0., 250.], [0., 500.]),
        ] {
            graph.road(a, b, 0, 1, HighwayRoad::Mainline);
        }
        for (a, b) in [
            ([0., 50.], [28., 100.]),
            ([28., 100.], [24., 165.]),
            ([24., 165.], [0., 250.]),
        ] {
            graph.road(a, b, 0, 1, HighwayRoad::Connector);
        }
        let request = DisplayRequest {
            horizon: 1_000.,
            turn: Exit::display(2, 50., false),
            connectable: true,
            stop_at_junction: false,
        };
        let matched = graph.guidance(0., request, true);
        assert_eq!(matched.failure, None);
        assert_eq!(matched.path.unwrap().points.last(), Some(&[0., 250.]));
        let ramp = matched.ramp.unwrap();
        assert!(ramp.merge);
        assert!(ramp.alternatives.contains(&[[0., 50.], [0., 250.]]));

        graph.road([24., 165.], [80., 195.], 0, 1, HighwayRoad::Connector);
        let cut = graph.guidance(0., request, true);
        assert_eq!(cut.path.unwrap().points.last(), Some(&[24., 165.]));
        assert!(!cut.ramp.unwrap().merge);
    }

    #[test]
    fn traces_confirmed_exit_but_never_uses_the_opposite_or_a_distant_exit() {
        let g = junction();
        let path = g
            .model_trace(0., Exit::selected(true, 1, 1, 2, 52.).unwrap())
            .unwrap();
        assert_eq!(path[0..4], [[0., -30.], [0., 0.], [0., 50.], [30., 95.]]);
        assert!(g
            .model_trace(0., Exit::selected(true, 1, 1, 1, 52.).unwrap())
            .is_none());
        assert!(g
            .model_trace(0., Exit::selected(true, 1, 1, 2, 130.).unwrap())
            .is_none());
    }

    #[test]
    fn suppresses_ambiguous_roads_and_same_side_branches() {
        let mut branches = junction();
        branches.edge([0., 50.], [38., 74.], 0, 0);
        let exit = Exit::selected(true, 1, 1, 2, 52.).unwrap();
        assert!(branches.model_trace(0., exit).is_none());
        let mut parallel = junction();
        parallel.edge([3., -30.], [3., 190.], 0, 0);
        assert!(parallel.model_trace(0., exit).is_none());
        assert!(parallel.trace_straight(0.).is_none());
        let mut bridge = junction();
        bridge.edge([0., 50.], [38., 74.], 1, 0);
        assert!(bridge.model_trace(0., exit).is_some());
    }

    #[test]
    fn rejects_mpp_rerouting_unknown_or_passed_exit() {
        for (active, state, kind, side, distance) in [
            (false, 0, 1, 2, 50.),
            (true, 2, 1, 2, 50.),
            (true, 3, 1, 2, 50.),
            (true, 1, 2, 2, 50.),
            (true, 1, 1, 0, 50.),
            (true, 1, 1, 2, 0.),
            (true, 1, 1, 2, f64::NAN),
            (true, 1, 1, 2, 226.),
        ] {
            assert!(Exit::selected(active, state, kind, side, distance).is_none());
        }
    }

    #[test]
    fn rejects_two_junctions_within_one_instruction_window() {
        let mut g = Graph::default();
        for (a, b) in [
            ([0., -30.], [0., 55.]),
            ([0., 55.], [0., 67.]),
            ([0., 67.], [0., 240.]),
            ([0., 55.], [210., 55.]),
            ([0., 67.], [210., 67.]),
        ] {
            g.edge(a, b, 0, 1);
        }
        assert!(g
            .model_trace(0., Exit::city_turn(2, 61.).unwrap())
            .is_none());
    }

    #[test]
    fn city_turn_respects_each_road_direction() {
        let mut g = Graph::default();
        g.edge([0., -30.], [0., 50.], 0, 1);
        g.edge([0., 50.], [0., 240.], 0, 1);
        g.edge([0., 50.], [-210., 50.], 0, 1);
        g.edge([0., 50.], [210., 50.], 0, -1);
        assert!(g
            .model_trace(0., Exit::city_turn(1, 50.).unwrap())
            .is_some());
        assert!(g
            .model_trace(0., Exit::city_turn(2, 50.).unwrap())
            .is_none());
    }

    #[test]
    fn straight_and_turn_displays_use_a_tighter_start_than_the_model() {
        let exit = Exit::selected(true, 1, 1, 2, 52.).unwrap();
        let graph = junction();
        assert!(graph.model_trace(42., exit).is_some());
        assert!(graph.trace(42., exit, true).is_none());
        assert!(graph.trace_straight(42.).is_none());

        let mut offset = Graph::default();
        for (a, b) in [
            ([15., -30.], [15., 50.]),
            ([15., 50.], [15., 240.]),
            ([15., 50.], [45., 95.]),
            ([45., 95.], [155., 170.]),
            ([155., 170.], [245., 220.]),
        ] {
            offset.edge(a, b, 0, 0);
        }
        assert!(offset.model_trace(0., exit).is_some());
        assert!(offset.trace(0., exit, true).is_none());
        assert!(offset.trace_straight(0.).is_none());
    }

    #[test]
    fn straight_display_follows_the_through_road_and_stops_at_500_m() {
        let mut graph = junction();
        graph.edge([0., 240.], [0., 520.], 0, 0);
        let path = graph.trace_straight(0.).unwrap();
        assert_eq!(path.turn, None);
        assert_eq!(
            path.points,
            [[0., -25.], [0., 0.], [0., 50.], [0., 240.], [0., 500.]]
        );
        let model_before = graph.model_trace(0., Exit::selected(true, 1, 1, 2, 52.).unwrap());
        let display_turn = graph
            .trace(0., Exit::selected(true, 1, 1, 2, 52.).unwrap(), true)
            .unwrap();
        assert_eq!(display_turn.turn, Some([0., 50.]));
        assert_eq!(
            graph.model_trace(0., Exit::selected(true, 1, 1, 2, 52.).unwrap()),
            model_before
        );
    }

    #[test]
    fn straight_display_stops_at_a_sharp_or_ambiguous_branch() {
        let mut graph = Graph::default();
        graph.edge([0., -15.], [0., 50.], 0, 1);
        graph.edge([0., 50.], [150., 50.], 0, 1);
        let straight = [[0., -15.], [0., 0.], [0., 50.]];
        assert_eq!(graph.trace_straight(0.).unwrap().points, straight);
        assert_eq!(
            graph
                .trace(0., Exit::city_turn(2, 55.).unwrap(), true)
                .map(|p| p.turn),
            None
        );
        graph.edge([0., 50.], [0., 600.], 0, 1);
        graph.edge([0., 50.], [100., 600.], 0, 1);
        assert_eq!(graph.trace_straight(0.).unwrap().points, straight);
    }
    #[test]
    fn far_or_unconfirmed_guidance_caps_the_approach() {
        let mut graph = Graph::default();
        graph.edge([0., -20.], [0., 2_100.], 0, 1);
        let request = DisplayRequest {
            horizon: 2_000.,
            turn: None,
            connectable: false,
            stop_at_junction: false,
        };
        let straight = graph.trace_display(0., request, true).unwrap();
        assert_eq!(straight.points.last(), Some(&[0., 2_000.]));
        let far = graph
            .trace_display(
                0.,
                DisplayRequest {
                    turn: Exit::display(2, 1_800., false),
                    ..request
                },
                true,
            )
            .unwrap();
        assert_eq!(far.points.last(), Some(&[0., 1_770.]));
        assert!(far.turn.is_none());
    }

    #[test]
    fn the_only_verified_exit_can_connect_and_a_competitor_cuts_the_line() {
        let mut graph = Graph::default();
        graph.edge([0., -20.], [0., 340.], 0, 1);
        graph.edge([0., 340.], [0., 400.], 0, 1);
        graph.edge([0., 400.], [0., 1_000.], 0, 1);
        graph.edge([0., 400.], [60., 550.], 0, 1);
        let right = DisplayRequest {
            horizon: 1_000.,
            turn: Exit::display(2, 400., false),
            connectable: true,
            stop_at_junction: false,
        };
        assert_eq!(
            graph.trace_display(0., right, true).unwrap().turn,
            Some([0., 400.])
        );
        let cut = graph
            .trace_display(
                0.,
                DisplayRequest {
                    connectable: false,
                    ..right
                },
                true,
            )
            .unwrap();
        assert_eq!(cut.points.last(), Some(&[0., 370.]));
        let left = graph
            .trace_display(
                0.,
                DisplayRequest {
                    turn: Exit::display(1, 400., false),
                    ..right
                },
                true,
            )
            .unwrap();
        assert!(left.turn.is_none());
        graph.edge([0., 340.], [80., 480.], 0, 1);
        let competing = graph.trace_display(0., right, true).unwrap();
        assert!(competing.turn.is_none());
        assert!(competing.points.last().unwrap()[1] <= 370.);
    }
    #[test]
    fn continuity_loss_stops_at_first_fork_until_that_fork_is_matched() {
        let mut graph = Graph::default();
        graph.edge([0., -20.], [0., 85.], 0, 1);
        graph.edge([0., 85.], [0., 175.], 0, 1);
        graph.edge([0., 175.], [0., 1_200.], 0, 1);
        graph.edge([0., 85.], [-30., 85.], 0, 1);
        graph.edge([-30., 85.], [-200., 85.], 0, 1);
        graph.edge([0., 175.], [200., 175.], 0, 1);
        let pending = DisplayRequest {
            horizon: 1_000.,
            turn: None,
            connectable: false,
            stop_at_junction: true,
        };
        for request in [
            pending,
            DisplayRequest {
                turn: Exit::display(2, 800., false),
                connectable: true,
                ..pending
            },
            DisplayRequest {
                turn: Exit::display(2, 175., true),
                connectable: true,
                ..pending
            },
        ] {
            let path = graph.trace_display(0., request, true).unwrap();
            assert!(path.turn.is_none());
            assert!((path.points.last().unwrap()[1] - 55.).abs() < 1e-9);
        }
        let first = DisplayRequest {
            turn: Exit::display(1, 85., true),
            connectable: true,
            ..pending
        };
        assert_eq!(
            graph.trace_display(0., first, true).unwrap().turn,
            Some([0., 85.])
        );

        let mut no_junction = Graph::default();
        no_junction.edge([0., -20.], [0., 1_200.], 0, 1);
        assert!(no_junction.trace_display(0., pending, false).is_none());
        let verified = no_junction.trace_display(0., pending, true).unwrap();
        assert!((verified.points.last().unwrap()[1] - 1_000.).abs() < 1e-9);
        assert!(verified.turn.is_none());
        let mut truncated = Graph::default();
        truncated.edge([0., -20.], [0., 150.], 0, 1);
        assert!(truncated.trace_display(0., pending, true).is_none());
        let short_notice = DisplayRequest {
            turn: Exit::display(2, 140., true),
            ..pending
        };
        assert!(truncated.trace_display(0., short_notice, false).is_none());
        let short = truncated.trace_display(0., short_notice, true).unwrap();
        assert!((short.points.last().unwrap()[1] - 110.).abs() < 1e-9);

        graph.edge([-30., 85.], [-30., 180.], 0, 1);
        let matched = graph.trace_display(0., first, true).unwrap();
        assert_eq!(matched.turn, Some([0., 85.]));
        assert_eq!(matched.points.last(), Some(&[-30., 85.]));
    }
}
