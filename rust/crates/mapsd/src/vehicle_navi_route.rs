//! Stock-navi route synthesis (carrot `vehicle_navi_route.py`).
//!
//! Stock vehicle navigation (Hyundai/Kia CAN-FD 0x2A3) gives the next maneuver
//! and its distance, not a route polyline. The model map only covers 256x256 m
//! (192 m ahead of the ego), so the local route is traced on the Mapbox road
//! graph the renderer already decodes, failing closed whenever the road or the
//! turn branch cannot be matched unambiguously. The same pass measures the
//! city-turn angle (ATC) and the link-road curves ahead (ramp curve speed),
//! which mapsd hands to carrot_man in two small JSON files.
use crate::{
    renderer::{mercator, MapRenderer, TileSource, EARTH_CIRCUMFERENCE},
    route::RouteTracker,
    vector_tile::Road,
    Error,
};
use openpilot_navd::position::NavigationPosition;
use serde::{de::DeserializeOwned, Deserialize, Serialize};
use std::{
    collections::{HashMap, HashSet},
    path::{Path, PathBuf},
};

const GRAPH_RADIUS_M: f64 = 360.0;
const SNAP_RADIUS_M: f64 = 2.5;
const T_JUNCTION_MIN_END_DIST_M: f64 = 1.0;
const MAX_MATCH_DIST_M: f64 = 25.0;
const MAX_MATCH_HEADING_DEG: f64 = 55.0;
/// Similar scores on distinct parallel roads do not establish a position.
const MATCH_SCORE_MARGIN: f64 = 3.0;
/// Rounded TBT distance cannot distinguish equally plausible nearby branches.
const TURN_SCORE_MARGIN: f64 = 10.0;
const BACK_TRACE_M: f64 = 75.0;
const STRAIGHT_TRACE_M: f64 = 340.0;
/// The map covers 192 m ahead of the ego; rebuild before the line falls short.
const STRAIGHT_CACHE_MIN_AHEAD_M: f64 = 195.0;
const STRAIGHT_CACHE_TIMEOUT_S: f64 = 10.0;
const STRAIGHT_CACHE_MAX_HEADING_DEG: f64 = 35.0;
const POST_TURN_TRACE_M: f64 = 200.0;
const TURN_LOOKAHEAD_M: f64 = 225.0;
const TURN_FAIL_CLOSED_M: f64 = 175.0;
const JUNCTION_EARLY_WINDOW_M: f64 = 50.0;
const JUNCTION_LATE_WINDOW_M: f64 = 60.0;
const BRANCH_HEADING_LOOKAHEAD_M: f64 = 22.0;
const LOCK_TIMEOUT_S: f64 = 12.0;
const LOCK_MAX_ROUTE_DIST_M: f64 = 25.0;
const LOCK_MAX_PAST_JUNCTION_M: f64 = 45.0;
const MIN_ROUTE_LENGTH_M: f64 = 25.0;
// City-turn geometry for ATC: the sharpest branch on the TBT side at
// junctions this close to the reported turn.
const TURN_MEASURE_WINDOW_M: f64 = 35.0;
const TURN_MEASURE_MIN_DEG: f64 = 5.0;
const TURN_MEASURE_MAX_DEG: f64 = 170.0;
const TURN_MEASURE_RESET_JUMP_M: f64 = 60.0;
// Ramp curves read from the road graph along the synthesized route, for exits
// where stock navi sends no ramp profile (route state 3, e.g. CarPlay
// guidance). Only curves on link roads (IC/JC ramps) are reported.
const RAMP_CURVE_SAMPLE_M: f64 = 5.0;
const RAMP_CURVE_WINDOW_M: f64 = 30.0;
const RAMP_CURVE_MAX_RADIUS_M: f64 = 600.0;
const RAMP_CURVE_EDGE_MATCH_M: f64 = 8.0;
/// A ramp's diverge kink (~10-20 deg at the junction node) is not a curve.
const RAMP_CURVE_MIN_TURN_DEG: f64 = 25.0;
const MINOR_DETAILS: [&str; 5] = ["service", "driveway", "parking_aisle", "alley", "track"];

/// carrot `TURN_STATUS_PATH`; `CARROT_NAVI_TURN_STATUS` overrides it.
pub fn turn_status_path() -> PathBuf {
    std::env::var_os("CARROT_NAVI_TURN_STATUS")
        .map_or_else(|| "/dev/shm/carrot_navi_turn.json".into(), PathBuf::from)
}

/// carrot `RAMP_STATUS_PATH`; `CARROT_NAVI_RAMP_STATUS` overrides it.
pub fn ramp_status_path() -> PathBuf {
    std::env::var_os("CARROT_NAVI_RAMP_STATUS")
        .map_or_else(|| "/dev/shm/carrot_navi_ramp.json".into(), PathBuf::from)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurnSpec {
    /// Degrees clockwise (+right, -left).
    pub min_angle: f64,
    pub max_angle: f64,
    pub ideal_angle: f64,
    pub prefer_link: bool,
    pub uturn: bool,
}

const fn spec(min_angle: f64, max_angle: f64, ideal_angle: f64) -> TurnSpec {
    TurnSpec {
        min_angle,
        max_angle,
        ideal_angle,
        prefer_link: false,
        uturn: false,
    }
}

pub fn turn_spec(maneuver_type: &str, maneuver_modifier: &str) -> Option<TurnSpec> {
    let mtype = maneuver_type.trim().to_lowercase();
    let mmod = maneuver_modifier.trim().to_lowercase();
    match mtype.as_str() {
        "turn" => match mmod.as_str() {
            "left" => Some(spec(-140., -40., -90.)),
            "right" => Some(spec(40., 140., 90.)),
            "sharp left" => Some(spec(-160., -70., -120.)),
            "sharp right" => Some(spec(70., 160., 120.)),
            "slight left" => Some(spec(-75., -10., -30.)),
            "slight right" => Some(spec(10., 75., 30.)),
            "uturn" => Some(TurnSpec {
                uturn: true,
                ..spec(135., 180., 180.)
            }),
            _ => None,
        },
        "fork" if mmod.contains("left") => Some(spec(-75., -8., -30.)),
        "fork" if mmod.contains("right") => Some(spec(8., 75., 30.)),
        "off ramp" | "on ramp" => {
            let (min, max, ideal) = if mmod.contains("left") {
                (-110., -5., -30.)
            } else if mmod.contains("right") {
                (5., 110., 30.)
            } else {
                (-110., 110., 25.)
            };
            Some(TurnSpec {
                prefer_link: true,
                ..spec(min, max, ideal)
            })
        }
        _ => None,
    }
}

/// +1/-1 for a stock-navi city turn to the right/left, 0 otherwise.
pub fn turn_side(maneuver_type: &str, maneuver_modifier: &str) -> i32 {
    if maneuver_type.trim().to_lowercase() != "turn" {
        return 0;
    }
    let mmod = maneuver_modifier.trim().to_lowercase();
    if mmod.contains("uturn") {
        0
    } else if mmod.contains("right") {
        1
    } else if mmod.contains("left") {
        -1
    } else {
        0
    }
}

/// Signed clockwise angle from heading a to heading b in [-180, 180).
pub fn angle_diff_deg(a: f64, b: f64) -> f64 {
    (b - a + 180.).rem_euclid(360.) - 180.
}

fn segment_heading_deg(p0: [f64; 2], p1: [f64; 2]) -> f64 {
    (p1[0] - p0[0])
        .atan2(p1[1] - p0[1])
        .to_degrees()
        .rem_euclid(360.)
}

fn distance(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// Normalized Web Mercator -> metres east/north of `origin`.
fn to_enu(points: &[[f64; 2]], origin: [f64; 2], scale: f64) -> Vec<[f64; 2]> {
    points
        .iter()
        .map(|p| {
            let east = (p[0] - origin[0] + 0.5).rem_euclid(1.0) - 0.5;
            [east * scale, -(p[1] - origin[1]) * scale]
        })
        .collect()
}

/// Metres east/north of `origin` (normalized Web Mercator) -> (longitude, latitude).
fn to_lonlat(point: [f64; 2], origin: [f64; 2], scale: f64) -> [f64; 2] {
    let mx = (origin[0] + point[0] / scale).rem_euclid(1.0);
    let my = origin[1] - point[1] / scale;
    let latitude = (std::f64::consts::PI * (1. - 2. * my))
        .sinh()
        .atan()
        .to_degrees();
    [mx * 360. - 180., latitude]
}

fn road_rank(road: &Road) -> i32 {
    match road.detail.as_str() {
        "motorway" => 6,
        "trunk" => 5,
        "primary" => 4,
        "secondary" | "motorway_link" | "trunk_link" => 3,
        "tertiary" | "primary_link" | "secondary_link" => 2,
        "tertiary_link" | "street" | "street_limited" | "residential" | "unclassified"
        | "living_street" => 1,
        "service" | "driveway" | "parking_aisle" | "alley" | "track" => 0,
        _ => match road.kind.as_str() {
            "highway" => 4,
            "major_road" => 2,
            "minor_road" => 1,
            _ => 0,
        },
    }
}

/// carrot `road_level`: tunnels, ground roads and bridges never join.
fn road_level(road: &Road) -> i8 {
    if road.bridge {
        1
    } else if road.tunnel {
        -1
    } else {
        0
    }
}

#[derive(Clone, Copy, Debug)]
struct Edge {
    idx: usize,
    u: usize,
    v: usize,
    p0: [f64; 2],
    p1: [f64; 2],
    length: f64,
    heading: f64,
    rank: i32,
    is_link: bool,
    is_minor: bool,
    reverse_idx: Option<usize>,
}

struct Polyline {
    points: Vec<[f64; 2]>,
    level: i8,
    rank: i32,
    is_link: bool,
    is_minor: bool,
    oneway: bool,
}

/// Directed road graph on the local tangent plane around the ego.
#[derive(Default)]
struct LocalRoadGraph {
    node_pos: Vec<[f64; 2]>,
    edges: Vec<Edge>,
    outgoing: Vec<Vec<usize>>,
    incoming: Vec<Vec<usize>>,
}

impl LocalRoadGraph {
    fn new(polylines: &[(Vec<[f64; 2]>, &Road)]) -> Self {
        let mut graph = Self::default();
        graph.build(polylines);
        graph
    }

    fn build(&mut self, polylines: &[(Vec<[f64; 2]>, &Road)]) {
        // Roads crossing the local radius, without consecutive repeated points.
        let mut filtered = Vec::new();
        let mut endpoints: HashMap<i8, Vec<[f64; 2]>> = HashMap::new();
        for (points, road) in polylines {
            if points.len() < 2 {
                continue;
            }
            let fold = |axis: usize, max: bool| {
                points.iter().map(|p| p[axis]).fold(
                    if max {
                        f64::NEG_INFINITY
                    } else {
                        f64::INFINITY
                    },
                    |a, b| if max { a.max(b) } else { a.min(b) },
                )
            };
            if fold(0, true) < -GRAPH_RADIUS_M
                || fold(0, false) > GRAPH_RADIUS_M
                || fold(1, true) < -GRAPH_RADIUS_M
                || fold(1, false) > GRAPH_RADIUS_M
            {
                continue;
            }
            let mut clean = vec![points[0]];
            clean.extend(
                points
                    .windows(2)
                    .filter(|w| distance(w[1], w[0]) > 0.25)
                    .map(|w| w[1]),
            );
            if clean.len() < 2 {
                continue;
            }
            let level = road_level(road);
            let ends = endpoints.entry(level).or_default();
            ends.push(clean[0]);
            ends.push(clean[clean.len() - 1]);
            filtered.push(Polyline {
                points: clean,
                level,
                rank: road_rank(road),
                is_link: road.detail.ends_with("_link"),
                is_minor: MINOR_DETAILS.contains(&road.detail.as_str()),
                oneway: road.oneway,
            });
        }
        // Split polylines at T-junctions where another same-level road's
        // endpoint touches an interior segment.
        for line in &mut filtered {
            let ends = endpoints.get(&line.level).map_or(&[][..], Vec::as_slice);
            if ends.len() <= 2 {
                continue;
            }
            let mut points = vec![line.points[0]];
            for w in line.points.windows(2) {
                let (a, b) = (w[0], w[1]);
                let ab = [b[0] - a[0], b[1] - a[1]];
                let length2 = ab[0] * ab[0] + ab[1] * ab[1];
                if length2 > 4.0 {
                    let length = length2.sqrt();
                    let (x0, x1) = (
                        a[0].min(b[0]) - SNAP_RADIUS_M,
                        a[0].max(b[0]) + SNAP_RADIUS_M,
                    );
                    let (y0, y1) = (
                        a[1].min(b[1]) - SNAP_RADIUS_M,
                        a[1].max(b[1]) + SNAP_RADIUS_M,
                    );
                    let mut splits: Vec<f64> = ends
                        .iter()
                        .filter(|c| c[0] >= x0 && c[0] <= x1 && c[1] >= y0 && c[1] <= y1)
                        .filter_map(|c| {
                            let t = ((c[0] - a[0]) * ab[0] + (c[1] - a[1]) * ab[1]) / length2;
                            let perp = distance(*c, [a[0] + t * ab[0], a[1] + t * ab[1]]);
                            let along = t * length;
                            (perp <= SNAP_RADIUS_M
                                && along >= T_JUNCTION_MIN_END_DIST_M
                                && along <= length - T_JUNCTION_MIN_END_DIST_M)
                                .then_some(t)
                        })
                        .collect();
                    splits.sort_by(f64::total_cmp);
                    let mut last = 0.0;
                    for t in splits {
                        if (t - last) * length >= 1.0 {
                            points.push([a[0] + t * ab[0], a[1] + t * ab[1]]);
                            last = t;
                        }
                    }
                }
                points.push(b);
            }
            line.points = points;
        }
        // Same-level nodes within the snap radius are one node.
        let mut grid: HashMap<(i8, i64, i64), Vec<usize>> = HashMap::new();
        let mut seen: HashSet<(usize, usize)> = HashSet::new();
        for line in &filtered {
            let ids: Vec<usize> = line
                .points
                .iter()
                .map(|&point| self.node(&mut grid, point, line.level))
                .collect();
            for w in ids.windows(2) {
                let (u, v) = (w[0], w[1]);
                if u == v {
                    continue;
                }
                let length = distance(self.node_pos[v], self.node_pos[u]);
                if length < 0.25 {
                    continue;
                }
                let forward = seen
                    .insert((u, v))
                    .then(|| self.add_edge(u, v, length, line, None));
                if !line.oneway && seen.insert((v, u)) {
                    let reverse = self.add_edge(v, u, length, line, forward);
                    if let Some(forward) = forward {
                        self.edges[forward].reverse_idx = Some(reverse);
                    }
                }
            }
        }
    }

    fn node(
        &mut self,
        grid: &mut HashMap<(i8, i64, i64), Vec<usize>>,
        point: [f64; 2],
        level: i8,
    ) -> usize {
        let gx = (point[0] / SNAP_RADIUS_M).floor() as i64;
        let gy = (point[1] / SNAP_RADIUS_M).floor() as i64;
        let (mut best, mut best_d2) = (None, SNAP_RADIUS_M * SNAP_RADIUS_M);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for &id in grid.get(&(level, gx + dx, gy + dy)).into_iter().flatten() {
                    let p = self.node_pos[id];
                    let d2 = (p[0] - point[0]).powi(2) + (p[1] - point[1]).powi(2);
                    if d2 <= best_d2 {
                        (best, best_d2) = (Some(id), d2);
                    }
                }
            }
        }
        if let Some(id) = best {
            return id;
        }
        let id = self.node_pos.len();
        self.node_pos.push(point);
        self.outgoing.push(Vec::new());
        self.incoming.push(Vec::new());
        grid.entry((level, gx, gy)).or_default().push(id);
        id
    }

    fn add_edge(
        &mut self,
        u: usize,
        v: usize,
        length: f64,
        line: &Polyline,
        reverse_idx: Option<usize>,
    ) -> usize {
        let idx = self.edges.len();
        let (p0, p1) = (self.node_pos[u], self.node_pos[v]);
        self.edges.push(Edge {
            idx,
            u,
            v,
            p0,
            p1,
            length,
            heading: segment_heading_deg(p0, p1),
            rank: line.rank,
            is_link: line.is_link,
            is_minor: line.is_minor,
            reverse_idx,
        });
        self.outgoing[u].push(idx);
        self.incoming[v].push(idx);
        idx
    }

    /// Directed edges on the same road continuation through `start` (not
    /// distinct parallel roads).
    fn same_road_edges(&self, start: &Edge) -> HashSet<usize> {
        let mut same = HashSet::from([start.idx]);
        for forward in [true, false] {
            let (mut cur, mut dist) = (*start, 0.0);
            while dist < MAX_MATCH_DIST_M {
                let node = if forward { cur.v } else { cur.u };
                // Only collapse unbranched vertices. A straight-looking exit or
                // merge is still a competing match, even when it shares the
                // nearest node.
                let neighbors: HashSet<usize> = self.outgoing[node]
                    .iter()
                    .map(|&i| self.edges[i].v)
                    .chain(self.incoming[node].iter().map(|&i| self.edges[i].u))
                    .collect();
                if neighbors.len() != 2 {
                    break;
                }
                let next = if forward {
                    self.straightest_next(&cur, 55., &same)
                } else {
                    self.straightest_prev(&cur, 55., &same)
                };
                let Some(next) = next.filter(|n| {
                    n.rank == start.rank
                        && n.is_link == start.is_link
                        && n.is_minor == start.is_minor
                }) else {
                    break;
                };
                same.insert(next.idx);
                dist += next.length;
                cur = next;
            }
        }
        same
    }

    /// The ego at (0, 0) heading `bearing` on the closest heading-aligned
    /// directed edge: (edge, fraction along it, projection).
    fn match_ego(&self, bearing: f64) -> Option<(Edge, f64, [f64; 2])> {
        let mut best: Option<(Edge, f64, [f64; 2])> = None;
        let mut best_cost = f64::INFINITY;
        let mut candidates = Vec::new();
        for e in &self.edges {
            let ab = [e.p1[0] - e.p0[0], e.p1[1] - e.p0[1]];
            let t = (-(e.p0[0] * ab[0] + e.p0[1] * ab[1]) / (e.length * e.length).max(1e-12))
                .clamp(0., 1.);
            let proj = [e.p0[0] + t * ab[0], e.p0[1] + t * ab[1]];
            let dist = proj[0].hypot(proj[1]);
            if dist > MAX_MATCH_DIST_M {
                continue;
            }
            let heading_error = angle_diff_deg(bearing, e.heading).abs();
            if heading_error > MAX_MATCH_HEADING_DEG {
                continue;
            }
            let cost = dist + 0.35 * heading_error - 0.6 * f64::from(e.rank)
                + if e.is_minor { 6. } else { 0. };
            candidates.push((e.idx, cost, proj));
            if cost < best_cost {
                best_cost = cost;
                best = Some((*e, t, proj));
            }
        }
        let (edge, _, proj) = best?;
        let same_road = self.same_road_edges(&edge);
        let ambiguous = candidates.iter().any(|&(id, cost, p)| {
            !same_road.contains(&id)
                && cost <= best_cost + MATCH_SCORE_MARGIN
                && distance(p, proj) > SNAP_RADIUS_M
        });
        if ambiguous {
            None
        } else {
            best
        }
    }

    /// The outgoing direction of a branch over ~20 m, smoothing short chamfer fillets.
    fn branch_heading(&self, start: &Edge) -> f64 {
        let origin = start.p0;
        let (mut cur, mut dist, mut end) = (*start, start.length, start.p1);
        let mut visited = HashSet::from([cur.idx]);
        while dist < BRANCH_HEADING_LOOKAHEAD_M {
            let Some(next) = self.straightest_next(&cur, 45., &visited) else {
                break;
            };
            visited.insert(next.idx);
            dist += next.length;
            end = next.p1;
            cur = next;
        }
        if distance(end, origin) < 1.0 {
            return start.heading;
        }
        segment_heading_deg(origin, end)
    }

    fn straightest_next(
        &self,
        edge: &Edge,
        max_angle: f64,
        visited: &HashSet<usize>,
    ) -> Option<Edge> {
        let mut best = None;
        let mut best_cost = f64::INFINITY;
        for &id in &self.outgoing[edge.v] {
            if Some(id) == edge.reverse_idx || visited.contains(&id) {
                continue;
            }
            let cand = self.edges[id];
            let da = angle_diff_deg(edge.heading, cand.heading).abs();
            if da > max_angle {
                continue;
            }
            // Prefer continuing on the same road class and avoiding minor service exits.
            let cost = da
                + f64::from((cand.rank - edge.rank).abs()) * 4.
                + if cand.is_minor && !edge.is_minor {
                    18.
                } else {
                    0.
                }
                + if cand.is_link && !edge.is_link {
                    12.
                } else {
                    0.
                };
            if cost < best_cost {
                best_cost = cost;
                best = Some(cand);
            }
        }
        best
    }

    fn straightest_prev(
        &self,
        edge: &Edge,
        max_angle: f64,
        visited: &HashSet<usize>,
    ) -> Option<Edge> {
        let mut best = None;
        let mut best_cost = f64::INFINITY;
        for &id in &self.incoming[edge.u] {
            if Some(id) == edge.reverse_idx || visited.contains(&id) {
                continue;
            }
            let cand = self.edges[id];
            let da = angle_diff_deg(cand.heading, edge.heading).abs();
            if da > max_angle {
                continue;
            }
            let cost = da
                + f64::from((cand.rank - edge.rank).abs()) * 4.
                + if cand.is_minor && !edge.is_minor {
                    18.
                } else {
                    0.
                };
            if cost < best_cost {
                best_cost = cost;
                best = Some(cand);
            }
        }
        best
    }

    /// The incoming road behind the ego's projection, returned start-to-ego.
    fn trace_backward(&self, start: &Edge, t_ego: f64, target: f64) -> Vec<[f64; 2]> {
        let mut points = Vec::new();
        let mut traveled = t_ego * start.length;
        if traveled > 0.5 {
            points.push(start.p0);
        }
        let mut cur = *start;
        let mut visited = HashSet::from([cur.idx]);
        while traveled < target {
            let Some(prev) = self.straightest_prev(&cur, 55., &visited) else {
                break;
            };
            visited.insert(prev.idx);
            traveled += prev.length;
            points.push(prev.p0);
            cur = prev;
        }
        points.reverse();
        points
    }

    fn trace_straight(
        &self,
        start: &Edge,
        start_point: [f64; 2],
        initial_remaining: f64,
        target: f64,
        clip_end: bool,
    ) -> Vec<[f64; 2]> {
        let lerp =
            |a: [f64; 2], b: [f64; 2], t: f64| [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
        if clip_end && target < initial_remaining {
            return vec![
                start_point,
                lerp(start_point, start.p1, target / initial_remaining),
            ];
        }
        let mut points = vec![start_point, start.p1];
        let mut traveled = initial_remaining;
        let mut cur = *start;
        let mut visited = HashSet::from([cur.idx]);
        while traveled < target {
            let Some(next) = self.straightest_next(&cur, 55., &visited) else {
                break;
            };
            if clip_end && traveled + next.length > target {
                points.push(lerp(next.p0, next.p1, (target - traveled) / next.length));
                break;
            }
            visited.insert(next.idx);
            points.push(next.p1);
            traveled += next.length;
            cur = next;
        }
        points
    }

    /// Walk forward along the ego road, select the best matching turn
    /// junction and trace past it: (route points, junction point).
    fn trace_with_turn(
        &self,
        start: &Edge,
        start_point: [f64; 2],
        initial_remaining: f64,
        spec: &TurnSpec,
        maneuver_dist: f64,
    ) -> Option<(Vec<[f64; 2]>, [f64; 2])> {
        let search_min = (maneuver_dist - JUNCTION_EARLY_WINDOW_M).max(-5.0);
        let search_max = (maneuver_dist + JUNCTION_LATE_WINDOW_M).max(35.0);
        let walk_limit = (STRAIGHT_TRACE_M + 40.0).min((search_max + 20.0).max(120.0));
        let mut prefix = vec![start_point];
        let mut cur = *start;
        let mut dist_to_v = initial_remaining;
        let mut visited = HashSet::from([cur.idx]);
        let mut best_score = f64::INFINITY;
        let mut best: Option<(Vec<[f64; 2]>, Edge, [f64; 2])> = None;
        let mut candidates = Vec::new();
        loop {
            prefix.push(cur.p1);
            if search_min <= dist_to_v && dist_to_v <= search_max {
                for &id in &self.outgoing[cur.v] {
                    if Some(id) == cur.reverse_idx && !spec.uturn {
                        continue;
                    }
                    let cand = self.edges[id];
                    let out = if spec.uturn {
                        cand.heading
                    } else {
                        self.branch_heading(&cand)
                    };
                    let turn = angle_diff_deg(cur.heading, out);
                    let angle_error = if spec.uturn {
                        if turn.abs() < spec.min_angle {
                            continue;
                        }
                        (180.0 - turn.abs()).abs()
                    } else {
                        if !(spec.min_angle <= turn && turn <= spec.max_angle) {
                            continue;
                        }
                        (turn - spec.ideal_angle).abs()
                    };
                    // Prefer links for ramps, avoid minor service alleys for regular turns.
                    let mut class = 0.0;
                    if spec.prefer_link && cand.is_link {
                        class -= 20.0;
                    }
                    if cand.is_minor && !cur.is_minor {
                        class += 25.0;
                    }
                    if !spec.prefer_link && !cand.is_minor {
                        class -= f64::from(cand.rank.min(4)) * 2.0;
                    }
                    let score = (dist_to_v - maneuver_dist).abs() + 0.55 * angle_error + class;
                    candidates.push((score, cand.idx));
                    if score < best_score {
                        best_score = score;
                        best = Some((prefix.clone(), cand, cur.p1));
                    }
                }
            }
            if dist_to_v >= walk_limit {
                break;
            }
            let Some(next) = self.straightest_next(&cur, 55., &visited) else {
                break;
            };
            visited.insert(next.idx);
            dist_to_v += next.length;
            cur = next;
        }
        let (mut points, branch, junction) = best?;
        if candidates
            .iter()
            .any(|&(score, id)| id != branch.idx && score <= best_score + TURN_SCORE_MARGIN)
        {
            return None;
        }
        let post = self.trace_straight(&branch, branch.p0, branch.length, POST_TURN_TRACE_M, false);
        // post[0] is the branch start, the prefix's last point.
        points.extend_from_slice(&post[1..]);
        Some((points, junction))
    }

    /// True when the closest edge to `point` (within 8 m) is a link road (ramp).
    fn link_at(&self, point: [f64; 2]) -> bool {
        let mut best: Option<&Edge> = None;
        let mut best_d = RAMP_CURVE_EDGE_MATCH_M;
        for e in &self.edges {
            let ab = [e.p1[0] - e.p0[0], e.p1[1] - e.p0[1]];
            let t = (((point[0] - e.p0[0]) * ab[0] + (point[1] - e.p0[1]) * ab[1])
                / (e.length * e.length).max(1e-12))
            .clamp(0., 1.);
            let d = distance(point, [e.p0[0] + t * ab[0], e.p0[1] + t * ab[1]]);
            if d <= best_d {
                (best, best_d) = (Some(e), d);
            }
        }
        best.is_some_and(|e| e.is_link)
    }

    /// The sharpest branch angle (deg, > 0) on `side` (+1 right, -1 left) at
    /// junctions near `maneuver_dist`. Unlike `trace_with_turn` this ignores
    /// the maneuver's angle range, so a stock-navi "turn right" onto a
    /// near-straight fork still reports its real (shallow) angle. Taking the
    /// sharpest branch of every junction in the window keeps the estimate
    /// conservative: a 90 deg side street next to the turn keeps the full ATC
    /// slowdown.
    fn measure_turn_angle(
        &self,
        start: &Edge,
        initial_remaining: f64,
        maneuver_dist: f64,
        side: i32,
    ) -> Option<f64> {
        let (lo, hi) = (
            maneuver_dist - TURN_MEASURE_WINDOW_M,
            maneuver_dist + TURN_MEASURE_WINDOW_M,
        );
        let mut cur = *start;
        let mut dist_to_v = initial_remaining;
        let mut visited = HashSet::from([cur.idx]);
        let mut best: Option<f64> = None;
        loop {
            if lo <= dist_to_v && dist_to_v <= hi {
                let outs: Vec<Edge> = self.outgoing[cur.v]
                    .iter()
                    .filter(|&&id| Some(id) != cur.reverse_idx)
                    .map(|&id| self.edges[id])
                    .collect();
                if outs.len() >= 2 {
                    for cand in outs {
                        if cand.is_minor && !cur.is_minor {
                            continue;
                        }
                        let angle = angle_diff_deg(cur.heading, self.branch_heading(&cand))
                            * f64::from(side);
                        if (TURN_MEASURE_MIN_DEG..=TURN_MEASURE_MAX_DEG).contains(&angle) {
                            best = Some(best.map_or(angle, |b| b.max(angle)));
                        }
                    }
                }
            }
            if dist_to_v >= hi {
                break;
            }
            let Some(next) = self.straightest_next(&cur, 55., &visited) else {
                break;
            };
            visited.insert(next.idx);
            dist_to_v += next.length;
            cur = next;
        }
        best
    }
}

/// numpy `interp` on an increasing `xp`, for `x` inside it.
fn interp(x: f64, xp: &[f64], fp: &[f64]) -> f64 {
    let right = xp.partition_point(|&v| v <= x).clamp(1, xp.len() - 1);
    let left = right - 1;
    if x <= xp[left] {
        return fp[left];
    }
    if x >= xp[right] {
        return fp[right];
    }
    fp[left] + (x - xp[left]) * (fp[right] - fp[left]) / (xp[right] - xp[left])
}

/// numpy `unwrap` with the default discontinuity (pi).
fn unwrap(phase: &[f64]) -> Vec<f64> {
    use std::f64::consts::PI;
    let mut out = phase.to_vec();
    let mut correction = 0.0;
    for i in 1..phase.len() {
        let dd = phase[i] - phase[i - 1];
        let mut ddmod = (dd + PI).rem_euclid(2. * PI) - PI;
        if ddmod == -PI && dd > 0. {
            ddmod = PI;
        }
        if dd.abs() >= PI {
            correction += ddmod - dd;
        }
        out[i] = phase[i] + correction;
    }
    out
}

/// Curve apexes along a route in metres east/north: (arc length from the
/// route start, radius m, apex point) with a radius below 600 m.
pub fn route_curves(route: &[[f64; 2]]) -> Vec<(f64, f64, [f64; 2])> {
    if route.len() < 2 {
        return Vec::new();
    }
    let mut cum = vec![0.0];
    for w in route.windows(2) {
        cum.push(cum[cum.len() - 1] + distance(w[1], w[0]));
    }
    let total = cum[cum.len() - 1];
    if total < RAMP_CURVE_WINDOW_M + RAMP_CURVE_SAMPLE_M {
        return Vec::new();
    }
    let (xs, ys): (Vec<f64>, Vec<f64>) = route.iter().map(|p| (p[0], p[1])).unzip();
    let samples = (total / RAMP_CURVE_SAMPLE_M).ceil() as usize;
    let s: Vec<f64> = (0..samples)
        .map(|i| i as f64 * RAMP_CURVE_SAMPLE_M)
        .collect();
    let xy: Vec<[f64; 2]> = s
        .iter()
        .map(|&v| [interp(v, &cum, &xs), interp(v, &cum, &ys)])
        .collect();
    let d: Vec<[f64; 2]> = xy
        .windows(2)
        .map(|w| [w[1][0] - w[0][0], w[1][1] - w[0][1]])
        .collect();
    // The heading of the sample interval i -> i + 1.
    let heading = unwrap(&d.iter().map(|v| v[0].atan2(v[1])).collect::<Vec<_>>());
    let half = ((RAMP_CURVE_WINDOW_M / RAMP_CURVE_SAMPLE_M / 2.).round() as usize).max(1);
    let mut curves = Vec::new();
    type Apex = (f64, f64, [f64; 2]);
    let mut run: Option<(usize, Apex)> = None;
    // The total heading change across the run (window edges included)
    // separates real curves from junction kinks.
    let close = |curves: &mut Vec<_>, start: usize, end: usize, apex| {
        let turn = (heading[(end + half).min(heading.len() - 1)]
            - heading[start.saturating_sub(half)])
        .abs();
        if turn.to_degrees() >= RAMP_CURVE_MIN_TURN_DEG {
            curves.push(apex);
        }
    };
    for i in half..heading.len().saturating_sub(half) {
        let turn = (heading[i + half] - heading[i - half]).abs();
        let radius = if turn > 1e-6 {
            (2. * half as f64 * RAMP_CURVE_SAMPLE_M) / turn
        } else {
            f64::INFINITY
        };
        if radius < RAMP_CURVE_MAX_RADIUS_M {
            let apex = (
                s[i] + RAMP_CURVE_SAMPLE_M / 2.,
                radius,
                [xy[i][0] + d[i][0] / 2., xy[i][1] + d[i][1] / 2.],
            );
            match &mut run {
                None => run = Some((i, apex)),
                Some((_, best)) if radius < best.1 => *best = apex,
                Some(_) => {}
            }
        } else if let Some((start, apex)) = run.take() {
            close(&mut curves, start, i - 1, apex);
        }
    }
    if let Some((start, apex)) = run {
        close(&mut curves, start, heading.len() - half - 1, apex);
    }
    curves
}

/// One stock-navi maneuver: Mapbox step type, modifier and distance (m).
#[derive(Clone, Debug, PartialEq)]
pub struct Maneuver {
    pub kind: String,
    pub modifier: String,
    pub distance: f64,
}

/// carrot `_extract_primary_maneuver`: the first of `allManeuvers`, else the
/// instruction's own maneuver, when its type is set and its distance finite.
pub fn primary_maneuver(
    first: Option<(&str, &str, f64)>,
    own: (&str, &str, f64),
) -> Option<Maneuver> {
    [first, Some(own)]
        .into_iter()
        .flatten()
        .find(|(kind, _, distance)| !kind.is_empty() && *kind != "invalid" && distance.is_finite())
        .map(|(kind, modifier, distance)| Maneuver {
            kind: kind.to_owned(),
            modifier: modifier.to_owned(),
            distance,
        })
}

/// The city-turn angle mapsd measured for the current maneuver
/// (`/dev/shm/carrot_navi_turn.json`, read by carrot_man's ATC).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TurnStatus {
    #[serde(rename = "type")]
    pub kind: String,
    pub modifier: String,
    pub distance: f64,
    pub angle: Option<f64>,
    pub mono: f64,
}

/// Link-road curves ahead on the synthesized route
/// (`/dev/shm/carrot_navi_ramp.json`, read by carrot_man's ramp curve speed).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RampStatus {
    pub mono: f64,
    /// [metres ahead, radius m] of each curve apex.
    pub curves: Vec<[f64; 2]>,
}

/// carrot `write_turn_status`: the status as JSON (`{}` for none), replaced
/// atomically; a write failure only skips this update.
pub fn write_status<T: Serialize>(status: Option<&T>, path: &Path) {
    let mut temporary = path.as_os_str().to_owned();
    temporary.push(format!(".{}.tmp", std::process::id()));
    let temporary = PathBuf::from(temporary);
    let body = status.map_or_else(|| Ok(b"{}".to_vec()), serde_json::to_vec);
    let written = body
        .map_err(std::io::Error::other)
        .and_then(|body| std::fs::write(&temporary, body))
        .and_then(|()| std::fs::rename(&temporary, path));
    if written.is_err() {
        let _ = std::fs::remove_file(&temporary);
    }
}

/// carrot `read_turn_status`/`read_ramp_status`: None when missing, empty or unreadable.
pub fn read_status<T: DeserializeOwned>(path: &Path) -> Option<T> {
    serde_json::from_slice(&std::fs::read(path).ok()?).ok()
}

fn round1(value: f64) -> f64 {
    (value * 10.).round() / 10.
}

fn ramp_status(curves: &[(f64, f64)], progress: f64, now: f64) -> RampStatus {
    RampStatus {
        mono: now,
        curves: curves
            .iter()
            .filter(|(s, _)| s - progress > -20.)
            .map(|&(s, radius)| [round1(s - progress), round1(radius)])
            .collect(),
    }
}

/// The visible roads for the view at a point (normalized Web Mercator
/// polylines with their road) and whether every tile of the view exists.
pub type ViewRoads<'a> = (Vec<(Vec<[f64; 2]>, &'a Road)>, bool);

/// Where the synthesizer reads the road graph: carrot `MapRenderer.view_roads`.
pub trait RoadView {
    fn view_roads(&mut self, longitude: f64, latitude: f64) -> Result<ViewRoads<'_>, Error>;
}

/// The renderer's decoded tiles from `source`.
pub struct TileView<'a> {
    pub renderer: &'a mut MapRenderer,
    pub source: &'a mut dyn TileSource,
}

impl RoadView for TileView<'_> {
    fn view_roads(&mut self, longitude: f64, latitude: f64) -> Result<ViewRoads<'_>, Error> {
        self.renderer
            .view_roads(&mut *self.source, longitude, latitude)
    }
}

/// A route ((longitude, latitude) rows) and the map pose on it (longitude,
/// latitude, bearing).
pub type Synthesized = (Vec<[f64; 2]>, (f64, f64, f64));

struct Lock {
    maneuver: (String, String),
    route: Vec<[f64; 2]>,
    tracker: RouteTracker,
    junction_progress: f64,
    last_mdist: f64,
    expires: f64,
    ramp_curves: Vec<(f64, f64)>,
}

// carrot also drops this cache when the renderer is replaced; mapsd resets the
// synthesizer whenever it replaces the renderer.
struct Straight {
    route: Vec<[f64; 2]>,
    tracker: RouteTracker,
    expires: f64,
    ramp_curves: Vec<(f64, f64)>,
}

fn advance(gps: &NavigationPosition, now: f64) -> f64 {
    let elapsed = (now - gps.time).max(0.);
    (gps.speed * elapsed.min(0.5)).max(0.)
}

/// Stateful local route synthesizer with temporal junction lock-on for stock navi.
#[derive(Default)]
pub struct VehicleNaviRouteSynthesizer {
    locked: Option<Lock>,
    straight: Option<Straight>,
    pub turn_status: Option<TurnStatus>,
    pub ramp_status: Option<RampStatus>,
    /// Why the last `synthesize` drew no route (None after a route).
    pub last_failure: Option<&'static str>,
}

impl VehicleNaviRouteSynthesizer {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    fn try_straight_cache(
        &mut self,
        gps: &NavigationPosition,
        bearing: f64,
        now: f64,
    ) -> Option<Synthesized> {
        let cache = self.straight.as_mut()?;
        let advance = advance(gps, now);
        let pose = (now < cache.expires)
            .then(|| {
                cache.tracker.update_pose_nearby(
                    gps.longitude,
                    gps.latitude,
                    advance,
                    MAX_MATCH_DIST_M + advance,
                )
            })
            .flatten()
            .filter(|pose| {
                cache.tracker.length() - (cache.tracker.progress() + advance)
                    >= STRAIGHT_CACHE_MIN_AHEAD_M
                    && angle_diff_deg(bearing, pose.2).abs() <= STRAIGHT_CACHE_MAX_HEADING_DEG
            });
        let Some(pose) = pose else {
            self.straight = None;
            return None;
        };
        self.ramp_status = Some(ramp_status(
            &cache.ramp_curves,
            cache.tracker.progress(),
            now,
        ));
        Some((cache.route.clone(), pose))
    }

    /// Keep the sharpest angle measured for this maneuver; a failed match
    /// keeps the earlier measurement.
    fn update_turn_status(&mut self, maneuver: &Maneuver, angle: Option<f64>, now: f64) {
        let mut angle = angle;
        match &self.turn_status {
            Some(prev)
                if prev.kind == maneuver.kind
                    && prev.modifier == maneuver.modifier
                    && maneuver.distance <= prev.distance + TURN_MEASURE_RESET_JUMP_M =>
            {
                if prev.angle.is_some_and(|p| angle.is_none_or(|a| p > a)) {
                    angle = prev.angle;
                }
            }
            _ if angle.is_none() => {
                self.turn_status = None;
                return;
            }
            _ => {}
        }
        self.turn_status = Some(TurnStatus {
            kind: maneuver.kind.clone(),
            modifier: maneuver.modifier.clone(),
            distance: maneuver.distance,
            angle: angle.map(round1),
            mono: now,
        });
    }

    fn try_locked(
        &mut self,
        gps: &NavigationPosition,
        bearing: f64,
        maneuver: &Maneuver,
        now: f64,
    ) -> Option<Synthesized> {
        let lock = self.locked.as_mut()?;
        let advance = advance(gps, now);
        // A lock ends when it expires, the maneuver changes or the TBT jumps
        // forward to a new distant maneuver; it holds while approaching or
        // turning through the locked junction.
        let pose = (now < lock.expires
            && lock.maneuver.0 == maneuver.kind
            && lock.maneuver.1 == maneuver.modifier
            && maneuver.distance <= lock.last_mdist + 60.)
            .then(|| {
                lock.tracker.update_pose_nearby(
                    gps.longitude,
                    gps.latitude,
                    advance,
                    LOCK_MAX_ROUTE_DIST_M + advance,
                )
            })
            .flatten()
            .filter(|pose| {
                lock.tracker.progress() <= lock.junction_progress + LOCK_MAX_PAST_JUNCTION_M
                    && angle_diff_deg(bearing, pose.2).abs() <= 75.
            });
        let Some(pose) = pose else {
            self.locked = None;
            return None;
        };
        lock.last_mdist = maneuver.distance;
        lock.expires = now + LOCK_TIMEOUT_S;
        self.ramp_status = Some(ramp_status(&lock.ramp_curves, lock.tracker.progress(), now));
        Some((lock.route.clone(), pose))
    }

    /// The local route for `maneuver` at `gps`, or None (with `last_failure`)
    /// when it cannot be matched unambiguously. Errors are tile failures.
    pub fn synthesize(
        &mut self,
        gps: Option<&NavigationPosition>,
        maneuver: Option<&Maneuver>,
        view: &mut dyn RoadView,
        now: f64,
    ) -> Result<Option<Synthesized>, Error> {
        self.last_failure = None;
        let (Some(gps), Some(maneuver)) = (gps, maneuver) else {
            self.reset();
            return Ok(None);
        };
        let mdist = maneuver.distance;
        // The roundabout direction alone cannot select a tile-graph exit. Limit
        // the route to the approach, allowing for error in the reported
        // junction distance.
        let roundabout = maneuver.kind == "roundabout";
        let trace_distance = if roundabout {
            STRAIGHT_TRACE_M.min(mdist - JUNCTION_EARLY_WINDOW_M)
        } else {
            STRAIGHT_TRACE_M
        };
        if mdist < -40. || trace_distance <= 0. {
            self.reset();
            return Ok(None);
        }
        let (lon, lat, bearing) = (gps.longitude, gps.latitude, gps.bearing);
        if ![lon, lat, bearing].iter().all(|v| v.is_finite()) {
            return Ok(None);
        }
        let side = turn_side(&maneuver.kind, &maneuver.modifier);
        if side == 0 {
            self.turn_status = None;
        }
        let spec = turn_spec(&maneuver.kind, &maneuver.modifier);
        if spec.is_some() {
            if let Some(locked) = self.try_locked(gps, bearing, maneuver, now) {
                self.straight = None;
                if side != 0 {
                    self.update_turn_status(maneuver, None, now);
                }
                return Ok(Some(locked));
            }
        } else {
            self.locked = None;
        }
        let roundabout_clipping = roundabout && mdist <= STRAIGHT_TRACE_M + JUNCTION_EARLY_WINDOW_M;
        let near_turn = mdist <= TURN_LOOKAHEAD_M && (spec.is_some() || side != 0);
        let can_cache_straight = !roundabout_clipping && !near_turn;
        if can_cache_straight {
            if let Some(cached) = self.try_straight_cache(gps, bearing, now) {
                if side != 0 {
                    self.update_turn_status(maneuver, None, now);
                }
                return Ok(Some(cached));
            }
        } else {
            self.straight = None;
        }

        let (roads, complete) = view.view_roads(lon, lat)?;
        if !complete || roads.is_empty() {
            self.last_failure = Some(if complete { "no_roads" } else { "tiles" });
            return Ok(None);
        }
        let origin = mercator(lon, lat);
        let scale = EARTH_CIRCUMFERENCE * lat.to_radians().cos();
        let enu: Vec<(Vec<[f64; 2]>, &Road)> = roads
            .iter()
            .map(|(points, road)| (to_enu(points, origin, scale), *road))
            .collect();
        let graph = LocalRoadGraph::new(&enu);
        let Some((edge, t_ego, ego)) = graph.match_ego(bearing) else {
            self.last_failure = Some("match_ego");
            return Ok(None);
        };
        let initial_remaining = (1. - t_ego) * edge.length;
        if side != 0 {
            let angle = (mdist <= TURN_LOOKAHEAD_M)
                .then(|| graph.measure_turn_angle(&edge, initial_remaining, mdist, side))
                .flatten();
            self.update_turn_status(maneuver, angle, now);
        }
        let back = graph.trace_backward(&edge, t_ego, BACK_TRACE_M);
        let mut junction = None;
        let forward = match spec.filter(|_| mdist <= TURN_LOOKAHEAD_M) {
            Some(spec) => {
                match graph.trace_with_turn(&edge, ego, initial_remaining, &spec, mdist) {
                    Some((points, point)) => {
                        junction = Some(point);
                        points
                    }
                    // Never draw a misleading straight route through an imminent unmatched turn.
                    None if mdist <= TURN_FAIL_CLOSED_M => {
                        self.last_failure = Some("unmatched_turn");
                        return Ok(None);
                    }
                    None => graph.trace_straight(
                        &edge,
                        ego,
                        initial_remaining,
                        (mdist - 15.).max(60.),
                        false,
                    ),
                }
            }
            None => graph.trace_straight(&edge, ego, initial_remaining, trace_distance, roundabout),
        };
        let mut route_enu: Vec<[f64; 2]> = Vec::new();
        for point in back.into_iter().chain(forward) {
            if route_enu
                .last()
                .is_none_or(|last| distance(point, *last) >= 0.5)
            {
                route_enu.push(point);
            }
        }
        let length: f64 = route_enu.windows(2).map(|w| distance(w[1], w[0])).sum();
        if route_enu.len() < 2 || length < MIN_ROUTE_LENGTH_M {
            self.last_failure = Some("short_route");
            return Ok(None);
        }
        let route: Vec<[f64; 2]> = route_enu
            .iter()
            .map(|&p| to_lonlat(p, origin, scale))
            .collect();
        let tracker = route
            .iter()
            .flatten()
            .all(|v| v.is_finite())
            .then(|| RouteTracker::new(route.clone()))
            .flatten();
        let Some(mut tracker) = tracker else {
            self.last_failure = Some("invalid_route");
            return Ok(None);
        };
        let advance = advance(gps, now);
        let Some(pose) = tracker.update_pose_nearby(lon, lat, advance, MAX_MATCH_DIST_M + advance)
        else {
            self.last_failure = Some("pose");
            return Ok(None);
        };
        if angle_diff_deg(bearing, pose.2).abs() > 75. {
            self.last_failure = Some("heading");
            return Ok(None);
        }
        // Route progress is measured on lon/lat; the arc length in metres
        // matches it within the local plane's scale error.
        let ramp_curves: Vec<(f64, f64)> = route_curves(&route_enu)
            .into_iter()
            .filter(|&(_, _, apex)| graph.link_at(apex))
            .map(|(s, radius, _)| (s, radius))
            .collect();
        self.ramp_status = Some(ramp_status(&ramp_curves, tracker.progress(), now));
        let ahead = tracker.length() - (tracker.progress() + advance);
        if let (Some(_), Some(junction)) = (spec, junction) {
            let [j_lon, j_lat] = to_lonlat(junction, origin, scale);
            let junction_progress =
                RouteTracker::new(route.clone()).map_or(f64::NAN, |t| t.locate(j_lon, j_lat));
            self.locked = Some(Lock {
                maneuver: (maneuver.kind.clone(), maneuver.modifier.clone()),
                route: route.clone(),
                tracker,
                junction_progress,
                last_mdist: mdist,
                expires: now + LOCK_TIMEOUT_S,
                ramp_curves,
            });
            self.straight = None;
        } else if can_cache_straight && ahead >= STRAIGHT_CACHE_MIN_AHEAD_M {
            self.straight = Some(Straight {
                route: route.clone(),
                tracker,
                expires: now + STRAIGHT_CACHE_TIMEOUT_S,
                ramp_curves,
            });
        } else {
            self.straight = None;
        }
        Ok(Some((route, pose)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::renderer::{Position, ZOOM};

    const ORIGIN_LAT: f64 = 37.6611;
    const ORIGIN_LON: f64 = 126.8412;

    type Spec = (Vec<[f64; 2]>, &'static str, &'static str, bool);

    fn scale() -> f64 {
        EARTH_CIRCUMFERENCE * ORIGIN_LAT.to_radians().cos()
    }

    /// (east, north) m from the origin -> normalized Web Mercator.
    fn merc(p: [f64; 2]) -> [f64; 2] {
        let o = mercator(ORIGIN_LON, ORIGIN_LAT);
        [o[0] + p[0] / scale(), o[1] - p[1] / scale()]
    }

    fn lonlat(east: f64, north: f64) -> [f64; 2] {
        to_lonlat([east, north], mercator(ORIGIN_LON, ORIGIN_LAT), scale())
    }

    fn gps(east: f64, north: f64, bearing: f64, speed: f64, t: f64) -> NavigationPosition {
        let [longitude, latitude] = lonlat(east, north);
        NavigationPosition {
            latitude,
            longitude,
            bearing,
            speed,
            time: t,
            fix_time: t,
        }
    }

    fn at(east: f64, north: f64, bearing: f64) -> NavigationPosition {
        gps(east, north, bearing, 10., 10.)
    }

    fn inst(kind: &str, modifier: &str, distance: f64) -> Maneuver {
        Maneuver {
            kind: kind.into(),
            modifier: modifier.into(),
            distance,
        }
    }

    /// A fixed road view counting its reads; exact geometry instead of a tile's 0.24 m grid.
    struct Map {
        roads: Vec<(Vec<[f64; 2]>, Road)>,
        complete: bool,
        reads: usize,
    }

    fn road(class: &str, structure: &str, oneway: bool) -> Road {
        let kind = match class {
            "motorway" | "trunk" | "primary" | "motorway_link" => "highway",
            "secondary" | "tertiary" => "major_road",
            _ => "minor_road",
        };
        Road {
            points: Vec::new(),
            kind: kind.into(),
            extent: 4096,
            detail: class.into(),
            tunnel: structure == "tunnel",
            bridge: structure == "bridge",
            oneway,
        }
    }

    fn map(specs: Vec<Spec>) -> Map {
        Map {
            roads: specs
                .into_iter()
                .map(|(points, class, structure, oneway)| {
                    (
                        points.into_iter().map(merc).collect(),
                        road(class, structure, oneway),
                    )
                })
                .collect(),
            complete: true,
            reads: 0,
        }
    }

    impl RoadView for Map {
        fn view_roads(&mut self, _: f64, _: f64) -> Result<ViewRoads<'_>, Error> {
            self.reads += 1;
            let roads = self
                .roads
                .iter()
                .map(|(points, road)| (points.clone(), road))
                .collect();
            Ok((roads, self.complete))
        }
    }

    fn run(
        s: &mut VehicleNaviRouteSynthesizer,
        m: &mut Map,
        gps: NavigationPosition,
        maneuver: Maneuver,
        now: f64,
    ) -> Option<Synthesized> {
        s.synthesize(Some(&gps), Some(&maneuver), m, now).unwrap()
    }

    /// A north-south primary avenue crossing an east-west secondary street at (0, 80).
    fn cross_roads() -> Vec<Spec> {
        vec![
            (
                vec![[0., -150.], [0., 80.], [0., 320.]],
                "primary",
                "none",
                false,
            ),
            (
                vec![[-220., 80.], [0., 80.], [220., 80.]],
                "secondary",
                "none",
                false,
            ),
        ]
    }

    /// The north primary road with a secondary branch leaving (0, 80) at `deg` clockwise.
    fn fork_roads(deg: f64) -> Vec<Spec> {
        let end = [
            240. * deg.to_radians().sin(),
            80. + 240. * deg.to_radians().cos(),
        ];
        vec![
            (
                vec![[0., -150.], [0., 80.], [0., 320.]],
                "primary",
                "none",
                false,
            ),
            (vec![[0., 80.], end], "secondary", "none", false),
        ]
    }

    #[test]
    fn ambiguous_parallel_roads_do_not_synthesize_a_route() {
        let mut m = map([-4., 4.]
            .iter()
            .map(|&x| (vec![[x, -150.], [x, 350.]], "primary", "none", true))
            .collect());
        let mut s = VehicleNaviRouteSynthesizer::default();
        assert!(run(
            &mut s,
            &mut m,
            at(0., 0., 0.),
            inst("turn", "right", 450.),
            10.
        )
        .is_none());
        assert_eq!(s.last_failure, Some("match_ego"));
    }

    #[test]
    fn segmented_single_road_vertices_do_not_self_reject_the_ego_match() {
        // Mapbox subdivides roads at vertices, junctions and tile edges; a vertex
        // 2.8-4 m away on the same road is not a parallel road.
        let points = vec![
            [-1.5, -150.],
            [-1.5, -3.],
            [-1.5, 2.8],
            [-1.2, 8.],
            [-1., 350.],
        ];
        let mut m = map(vec![(points, "primary", "none", false)]);
        let mut s = VehicleNaviRouteSynthesizer::default();
        assert!(run(
            &mut s,
            &mut m,
            at(0., 0., 0.),
            inst("continue", "straight", 300.),
            10.
        )
        .is_some());
        assert_eq!(s.last_failure, None);
    }

    #[test]
    fn a_nearby_fork_or_merge_is_not_a_single_road() {
        for direction in [1., -1.] {
            let mut branch = vec![[-1.5, 2.8 * direction], [5., 350. * direction]];
            if direction < 0. {
                branch.reverse();
            }
            let main = vec![[-1.5, -150.], [-1.5, 2.8 * direction], [-1.5, 350.]];
            let mut m = map(vec![
                (main, "primary", "none", true),
                (branch, "primary", "none", true),
            ]);
            let mut s = VehicleNaviRouteSynthesizer::default();
            assert!(run(
                &mut s,
                &mut m,
                at(0., 0., 0.),
                inst("continue", "straight", 300.),
                10.
            )
            .is_none());
            assert_eq!(s.last_failure, Some("match_ego"), "direction {direction}");
        }
    }

    #[test]
    fn missing_tiles_are_told_apart_from_an_empty_map() {
        let mut s = VehicleNaviRouteSynthesizer::default();
        for (complete, expected) in [(false, "tiles"), (true, "no_roads")] {
            let mut m = map(Vec::new());
            m.complete = complete;
            assert!(run(
                &mut s,
                &mut m,
                at(0., 0., 0.),
                inst("continue", "straight", 300.),
                10.
            )
            .is_none());
            assert_eq!(s.last_failure, Some(expected));
        }
        s.reset();
        assert_eq!(s.last_failure, None);
    }

    #[test]
    fn equally_plausible_nearby_turns_do_not_choose_arbitrarily() {
        let mut specs = vec![(vec![[0., -150.], [0., 350.]], "primary", "none", true)];
        for y in [70., 90.] {
            specs.push((vec![[0., y], [220., y]], "secondary", "none", true));
        }
        let mut m = map(specs);
        let mut s = VehicleNaviRouteSynthesizer::default();
        assert!(run(
            &mut s,
            &mut m,
            at(0., 0., 0.),
            inst("turn", "right", 80.),
            10.
        )
        .is_none());
    }

    #[test]
    fn a_distant_maneuver_draws_the_road_straight_ahead() {
        let mut m = map(cross_roads());
        let mut s = VehicleNaviRouteSynthesizer::default();
        let (route, (_, _, bearing)) = run(
            &mut s,
            &mut m,
            at(0., 0., 0.),
            inst("turn", "right", 450.),
            10.,
        )
        .unwrap();
        assert!(bearing.min(360. - bearing) < 2., "{bearing}");
        assert!(route.iter().all(|p| (p[0] - ORIGIN_LON).abs() < 0.0002));
    }

    #[test]
    fn a_right_turn_takes_the_east_branch_and_locks_through_the_junction() {
        let mut m = map(cross_roads());
        let mut s = VehicleNaviRouteSynthesizer::default();
        let (route, _) = run(
            &mut s,
            &mut m,
            at(0., 0., 0.),
            inst("turn", "right", 80.),
            10.,
        )
        .unwrap();
        assert!(route.last().unwrap()[0] > ORIGIN_LON + 0.0012);
        // Turning through the junction (-10 m, heading 45 deg) keeps the locked route.
        let hold = run(
            &mut s,
            &mut m,
            gps(5., 80., 45., 10., 14.),
            inst("turn", "right", -10.),
            14.,
        )
        .unwrap();
        assert_eq!(hold.0, route);
        assert_eq!(m.reads, 1);
    }

    #[test]
    fn a_left_turn_takes_the_west_branch() {
        let mut m = map(cross_roads());
        let mut s = VehicleNaviRouteSynthesizer::default();
        let (route, _) = run(
            &mut s,
            &mut m,
            at(0., 0., 0.),
            inst("turn", "left", 80.),
            10.,
        )
        .unwrap();
        assert!(route.last().unwrap()[0] < ORIGIN_LON - 0.0012);
    }

    #[test]
    fn a_right_off_ramp_prefers_the_motorway_link() {
        let mut m = map(vec![
            (
                vec![[0., -150.], [0., 100.], [0., 350.]],
                "motorway",
                "none",
                true,
            ),
            (
                vec![[0., 100.], [25., 160.], [70., 220.], [140., 260.]],
                "motorway_link",
                "none",
                true,
            ),
        ]);
        let mut s = VehicleNaviRouteSynthesizer::default();
        let (route, _) = run(
            &mut s,
            &mut m,
            gps(0., 0., 0., 25., 10.),
            inst("off ramp", "right", 100.),
            10.,
        )
        .unwrap();
        assert!(route.last().unwrap()[0] > ORIGIN_LON + 0.0008);
    }

    #[test]
    fn an_overpass_never_turns_onto_the_road_underneath() {
        let mut m = map(vec![
            (
                vec![[0., -150.], [0., 80.], [0., 320.]],
                "motorway",
                "bridge",
                true,
            ),
            (
                vec![[-200., 80.], [0., 80.], [200., 80.]],
                "secondary",
                "none",
                false,
            ),
        ]);
        let mut s = VehicleNaviRouteSynthesizer::default();
        assert!(run(
            &mut s,
            &mut m,
            at(0., 0., 0.),
            inst("turn", "right", 80.),
            10.
        )
        .is_none());
    }

    fn oneway_west() -> Vec<Spec> {
        vec![
            (
                vec![[0., -150.], [0., 80.], [0., 320.]],
                "primary",
                "none",
                false,
            ),
            // One-way west only: turning right (east) is illegal.
            (
                vec![[220., 80.], [0., 80.], [-220., 80.]],
                "secondary",
                "none",
                true,
            ),
        ]
    }

    #[test]
    fn a_oneway_street_blocks_the_wrong_way_turn() {
        let mut m = map(oneway_west());
        let mut s = VehicleNaviRouteSynthesizer::default();
        assert!(run(
            &mut s,
            &mut m,
            at(0., 0., 0.),
            inst("turn", "right", 80.),
            10.
        )
        .is_none());
        let (route, _) = run(
            &mut s,
            &mut m,
            at(0., 0., 0.),
            inst("turn", "left", 80.),
            10.,
        )
        .unwrap();
        assert!(route.last().unwrap()[0] < ORIGIN_LON - 0.0012);
    }

    #[test]
    fn fails_closed_off_the_road_or_without_the_turn() {
        let mut m = map(vec![(
            vec![[0., -150.], [0., 320.]],
            "primary",
            "none",
            false,
        )]);
        let mut s = VehicleNaviRouteSynthesizer::default();
        assert!(run(
            &mut s,
            &mut m,
            at(50., 0., 0.),
            inst("turn", "right", 400.),
            10.
        )
        .is_none());
        assert!(run(
            &mut s,
            &mut m,
            at(0., 0., 0.),
            inst("turn", "right", 90.),
            10.
        )
        .is_none());
        assert_eq!(s.last_failure, Some("unmatched_turn"));
    }

    #[test]
    fn a_roundabout_draws_its_approach_without_inventing_an_exit() {
        let mut m = map(cross_roads());
        let mut s = VehicleNaviRouteSynthesizer::default();
        assert!(run(
            &mut s,
            &mut m,
            at(0., 0., 0.),
            inst("roundabout", "left", 450.),
            10.
        )
        .is_some());
        let (route, _) = run(
            &mut s,
            &mut m,
            at(0., 0., 0.),
            inst("roundabout", "left", 80.),
            10.1,
        )
        .unwrap();
        let north = route.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max);
        assert!((north - lonlat(0., 30.)[1]).abs() < 0.00002);
        assert!(run(
            &mut s,
            &mut m,
            at(0., 0., 0.),
            inst("roundabout", "left", 40.),
            10.2
        )
        .is_none());
        assert!(run(
            &mut s,
            &mut m,
            at(0., 0., 0.),
            inst("continue", "straight", 80.),
            10.3
        )
        .is_some());
    }

    #[test]
    fn the_city_turn_status_reports_the_real_junction_angle() {
        let path =
            std::env::temp_dir().join(format!("carrot-navi-turn-{}.json", std::process::id()));
        for (roads, (modifier, distance), expected) in [
            (cross_roads(), ("right", 80.), 90.),
            (cross_roads(), ("left", 80.), 90.),
            // stock navi says "turn right" at a near-straight fork
            (fork_roads(20.), ("right", 80.), 20.),
            (fork_roads(45.), ("right", 95.), 45.),
        ] {
            let mut m = map(roads);
            let mut s = VehicleNaviRouteSynthesizer::default();
            run(
                &mut s,
                &mut m,
                at(0., 0., 0.),
                inst("turn", modifier, distance),
                10.,
            );
            let status = s.turn_status.clone().unwrap();
            assert_eq!((status.modifier.as_str(), status.mono), (modifier, 10.));
            assert!((status.angle.unwrap() - expected).abs() <= 3., "{status:?}");
            write_status(Some(&status), &path);
            assert_eq!(read_status::<TurnStatus>(&path), Some(status));
            write_status::<TurnStatus>(None, &path);
            assert_eq!(read_status::<TurnStatus>(&path), None);
        }
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn the_city_turn_status_keeps_the_sharpest_and_clears_for_other_maneuvers() {
        let mut roads = fork_roads(20.);
        roads.push((vec![[0., 110.], [200., 110.]], "secondary", "none", false));
        let mut m = map(roads);
        let mut s = VehicleNaviRouteSynthesizer::default();
        run(
            &mut s,
            &mut m,
            at(0., 0., 0.),
            inst("turn", "right", 80.),
            10.,
        );
        // A 90 deg side street 30 m past the fork is inside the window: keep the full slowdown.
        let angle = s.turn_status.as_ref().and_then(|t| t.angle).unwrap();
        assert!((angle - 90.).abs() <= 3., "{angle}");
        run(
            &mut s,
            &mut m,
            at(0., 0., 0.),
            inst("turn", "right", 400.),
            11.,
        );
        assert_eq!(
            s.turn_status, None,
            "a new maneuver too far ahead to measure"
        );
        run(
            &mut s,
            &mut m,
            at(0., 0., 0.),
            inst("fork", "right", 80.),
            12.,
        );
        assert_eq!(s.turn_status, None);
    }

    #[test]
    fn straight_cruise_reuses_the_route_until_a_turn_or_a_heading_change() {
        let mut m = map(vec![
            (
                vec![[0., -150.], [0., 80.], [0., 500.]],
                "primary",
                "none",
                false,
            ),
            (
                vec![[-220., 80.], [0., 80.], [220., 80.]],
                "secondary",
                "none",
                false,
            ),
        ]);
        let mut s = VehicleNaviRouteSynthesizer::default();
        let first = run(
            &mut s,
            &mut m,
            gps(0., 0., 0., 10., 10.),
            inst("turn", "right", 600.),
            10.,
        )
        .unwrap();
        assert_eq!(m.reads, 1);
        // Straight ahead with >= 195 m of the route left: no new graph.
        let a = run(
            &mut s,
            &mut m,
            gps(0., 40., 0., 10., 12.),
            inst("turn", "right", 560.),
            12.,
        )
        .unwrap();
        let b = run(
            &mut s,
            &mut m,
            gps(0., 80., 0., 10., 14.),
            inst("continue", "straight", 500.),
            14.,
        )
        .unwrap();
        assert!(a.0 == first.0 && b.0 == first.0);
        assert_eq!(m.reads, 1);
        // A heading 50 deg off rebuilds.
        run(
            &mut s,
            &mut m,
            gps(0., 80., 50., 10., 15.),
            inst("continue", "straight", 500.),
            15.,
        );
        assert_eq!(m.reads, 2);
        // Within 225 m of the turn the branch is matched and its angle measured.
        let (route, _) = run(
            &mut s,
            &mut m,
            gps(0., 0., 0., 10., 16.),
            inst("turn", "right", 80.),
            16.,
        )
        .unwrap();
        assert!(route.last().unwrap()[0] > ORIGIN_LON + 0.0012);
        let angle = s.turn_status.as_ref().and_then(|t| t.angle).unwrap();
        assert!((angle - 90.).abs() <= 3.);
        assert_eq!(m.reads, 3);
    }

    #[test]
    fn a_far_roundabout_reuses_the_route_and_clips_it_when_close() {
        let mut m = map(vec![
            (
                vec![[0., -150.], [0., 80.], [0., 500.]],
                "primary",
                "none",
                false,
            ),
            (
                vec![[-220., 80.], [0., 80.], [220., 80.]],
                "secondary",
                "none",
                false,
            ),
        ]);
        let mut s = VehicleNaviRouteSynthesizer::default();
        let r0 = run(
            &mut s,
            &mut m,
            gps(0., 0., 0., 10., 10.),
            inst("roundabout", "left", 900.),
            10.,
        )
        .unwrap();
        let r1 = run(
            &mut s,
            &mut m,
            gps(0., 40., 0., 10., 12.),
            inst("roundabout", "left", 860.),
            12.,
        )
        .unwrap();
        assert_eq!(r0.0, r1.0);
        assert_eq!(m.reads, 1);
        // Inside the clipping window (<= 390 m) it rebuilds and ends 50 m before the roundabout.
        let (route, _) = run(
            &mut s,
            &mut m,
            gps(0., 0., 0., 10., 13.),
            inst("roundabout", "left", 80.),
            13.,
        )
        .unwrap();
        assert_eq!(m.reads, 2);
        let north = route.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max);
        assert!((north - lonlat(0., 30.)[1]).abs() < 0.00002);
    }

    #[test]
    fn route_curves_find_the_apex_radius() {
        let mut points = vec![[0., -100.]];
        for deg in (0..=90).step_by(5) {
            let t = f64::from(deg).to_radians();
            points.push([60. - 60. * t.cos(), 60. * t.sin()]);
        }
        points.push([160., 60.]);
        let curves = route_curves(&points);
        assert_eq!(curves.len(), 1);
        let (apex, radius, _) = curves[0];
        assert!((radius - 60.).abs() <= 9., "{radius}");
        assert!(100. < apex && apex < 100. + 0.5 * std::f64::consts::PI * 60.);
        assert!(route_curves(&[[0., 0.], [0., 300.]]).is_empty());
    }

    /// A motorway north with a right off-ramp at (0, 100) bending 90 deg on a 60 m radius.
    fn loop_ramp() -> Vec<Spec> {
        let mut ramp = vec![[0., 100.], [15., 140.]];
        for deg in (10..=90).step_by(10) {
            let t = f64::from(deg).to_radians();
            ramp.push([75. - 60. * t.cos(), 140. + 60. * t.sin()]);
        }
        ramp.push([200., 200.]);
        vec![
            (
                vec![[0., -150.], [0., 100.], [0., 350.]],
                "motorway",
                "none",
                true,
            ),
            (ramp, "motorway_link", "none", true),
        ]
    }

    #[test]
    fn an_off_ramp_reports_its_link_curves_ahead_and_follows_progress() {
        let mut m = map(loop_ramp());
        let mut s = VehicleNaviRouteSynthesizer::default();
        assert!(run(
            &mut s,
            &mut m,
            gps(0., 0., 0., 25., 10.),
            inst("off ramp", "right", 100.),
            10.
        )
        .is_some());
        let status = s.ramp_status.clone().unwrap();
        assert_eq!(status.mono, 10.);
        assert_eq!(status.curves.len(), 1);
        let [ahead, radius] = status.curves[0];
        assert!((radius - 60.).abs() <= 12., "{radius}");
        // 100 m to the junction, then ~40 m straight and into the arc.
        assert!(140. < ahead && ahead < 230., "{ahead}");
        // Locked through the junction: the same apex comes closer as the car advances.
        run(
            &mut s,
            &mut m,
            gps(0., 60., 0., 25., 12.),
            inst("off ramp", "right", 40.),
            12.,
        );
        let closer = s.ramp_status.as_ref().unwrap().curves[0][0];
        assert!((closer - (ahead - 60.)).abs() <= 8., "{closer}");
    }

    #[test]
    fn main_road_curves_are_not_ramp_curves() {
        let mut road = vec![[0., -150.], [0., 120.]];
        for deg in (10..=90).step_by(10) {
            let a = f64::from(deg).to_radians();
            road.push([150. - 150. * a.cos(), 120. + 150. * a.sin()]);
        }
        road.push([400., 270.]);
        let mut m = map(vec![(road, "motorway", "none", true)]);
        let mut s = VehicleNaviRouteSynthesizer::default();
        assert!(run(
            &mut s,
            &mut m,
            gps(0., 0., 0., 25., 10.),
            inst("off ramp", "right", 600.),
            10.
        )
        .is_some());
        assert!(s.ramp_status.unwrap().curves.is_empty());
    }

    #[test]
    fn the_first_valid_maneuver_wins() {
        let m = primary_maneuver(Some(("turn", "right", 80.)), ("fork", "left", 300.));
        assert_eq!(m, Some(inst("turn", "right", 80.)));
        let m = primary_maneuver(Some(("invalid", "right", 80.)), ("fork", "left", 300.));
        assert_eq!(m, Some(inst("fork", "left", 300.)));
        assert_eq!(primary_maneuver(None, ("", "left", 300.)), None);
        assert_eq!(primary_maneuver(None, ("turn", "left", f64::NAN)), None);
    }

    fn varint(mut v: u64, out: &mut Vec<u8>) {
        loop {
            let byte = (v & 127) as u8;
            v >>= 7;
            if v == 0 {
                out.push(byte);
                return;
            }
            out.push(byte | 128);
        }
    }

    fn bytes(tag: u64, data: &[u8], out: &mut Vec<u8>) {
        varint(tag << 3 | 2, out);
        varint(data.len() as u64, out);
        out.extend_from_slice(data);
    }

    fn zigzag(v: i64) -> u64 {
        ((v << 1) ^ (v >> 63)) as u64
    }

    /// Mapbox Streets v8 road tiles each holding every road, as carrot's test archive.
    struct Tiles(Vec<Spec>);

    impl TileSource for Tiles {
        fn tile(&mut self, z: u8, x: u64, y: u64) -> Result<Option<Vec<u8>>, Error> {
            assert_eq!(z, ZOOM);
            let n = (1u64 << ZOOM) as f64;
            let mut values: Vec<&str> = Vec::new();
            let mut layer = Vec::new();
            varint(15 << 3, &mut layer);
            varint(2, &mut layer);
            bytes(1, b"road", &mut layer);
            for (points, class, structure, oneway) in &self.0 {
                let mut tags = Vec::new();
                for (key, value) in [
                    (0, *class),
                    (1, *structure),
                    (2, if *oneway { "true" } else { "false" }),
                ] {
                    if !values.contains(&value) {
                        values.push(value);
                    }
                    varint(key, &mut tags);
                    varint(
                        values.iter().position(|v| *v == value).unwrap() as u64,
                        &mut tags,
                    );
                }
                let mut geometry = Vec::new();
                let mut last = (0i64, 0i64);
                for (i, p) in points.iter().enumerate() {
                    let m = merc(*p);
                    let tx = ((m[0] * n - x as f64) * 4096.).round() as i64;
                    let ty = ((m[1] * n - y as f64) * 4096.).round() as i64;
                    if i == 0 {
                        varint(9, &mut geometry);
                    } else if i == 1 {
                        varint(((points.len() as u64 - 1) << 3) | 2, &mut geometry);
                    }
                    varint(zigzag(tx - last.0), &mut geometry);
                    varint(zigzag(ty - last.1), &mut geometry);
                    last = (tx, ty);
                }
                let mut feature = Vec::new();
                bytes(2, &tags, &mut feature);
                varint(3 << 3, &mut feature);
                varint(2, &mut feature);
                bytes(4, &geometry, &mut feature);
                bytes(2, &feature, &mut layer);
            }
            for key in ["class", "structure", "oneway"] {
                bytes(3, key.as_bytes(), &mut layer);
            }
            for value in values {
                let mut encoded = Vec::new();
                bytes(1, value.as_bytes(), &mut encoded);
                bytes(4, &encoded, &mut layer);
            }
            varint(5 << 3, &mut layer);
            varint(4096, &mut layer);
            let mut tile = Vec::new();
            bytes(3, &layer, &mut tile);
            Ok(Some(tile))
        }
    }

    #[test]
    fn decoded_tiles_keep_oneway_and_the_route_renders_a_valid_map() {
        let mut renderer = MapRenderer::default();
        let mut tiles = Tiles(oneway_west());
        let mut s = VehicleNaviRouteSynthesizer::default();
        let mut view = TileView {
            renderer: &mut renderer,
            source: &mut tiles,
        };
        let right = s.synthesize(
            Some(&at(0., 0., 0.)),
            Some(&inst("turn", "right", 80.)),
            &mut view,
            10.,
        );
        assert!(right.unwrap().is_none(), "the oneway blocks the right turn");
        let left = s.synthesize(
            Some(&at(0., 0., 0.)),
            Some(&inst("turn", "left", 80.)),
            &mut view,
            10.,
        );
        let (route, (lon, lat, bearing)) = left.unwrap().unwrap();
        assert!(route.last().unwrap()[0] < ORIGIN_LON - 0.0012);
        let position = Position {
            latitude: lat,
            longitude: lon,
            bearing,
        };
        let result = renderer.render(&mut tiles, position, Some(&route)).unwrap();
        assert!(result.valid());
        assert!(result.image.contains(&128), "the route is drawn");
    }
}
