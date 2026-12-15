//! Lane-excluding structural wall / guardrail estimator (`BarrierMap` v2).
//!
//! Fixed-size (`16 x 5 m` bins per side, `O(1)`, zero heap allocation on hot path)
//! with Invariants W1 (drivable-lane exclusion zone), W2 (differential edge-backed vs
//! unbacked promotion), W3 (vehicle punch-through + asymmetric tunnel/rapid-change lifetime),
//! and Rules B1/B2 (wall clutter absorption + beyond-wall & mirror-reflection ghost rejection).

use super::object::{TrackedObject, VehicleKind};
use super::road_frame::{edge_overrides_outer_line, line_y, trusted_inner_line_d, RoadFrame};
use super::{RoadObservation, VisionObservation};
use crate::input::live_tracks::RawPoint;
use crate::world::PoseAt;

pub const WALL_BIN_M: f64 = 5.0;
pub const WALL_BINS: usize = 16; // s in [-10 m .. +70 m]
const _: () = assert!(WALL_BINS <= u16::BITS as usize);
const WALL_S_MIN: f64 = -10.0;
pub const WALL_CONFIRM_LOG_ODDS: f64 = 1.25;
const LOG_ODDS_MIN: f64 = -2.0;
const LOG_ODDS_MAX: f64 = 5.0;
const ECHO_RING_LEN: usize = 48;
const ECHO_WINDOW_S: f64 = 1.5;

const TAU_WALL_BASE_S: f64 = 4.0;
const TAU_WALL_RAPID_S: f64 = 1.3;
const RAMP_OPENING_JUMP_M: f64 = 1.50;
const ADJACENT_LANE_MIN_GAP_M: f64 = 1.85;
const OPEN_EDGE_MAX_STD: f32 = 1.40;
pub(super) const FAR_RADAR_ONLY_M: f64 = 25.0;

#[derive(Clone, Copy, Debug, Default)]
pub struct WallBin {
    pub d_wall: f64,
    pub d_var: f64,
    pub log_odds: f64,
    pub static_posts: u8,
    pub edge_backed: bool,
    pub near_boundary: bool,
}

impl WallBin {
    pub fn confirmed(&self) -> bool {
        self.log_odds >= WALL_CONFIRM_LOG_ODDS && self.d_wall.abs() > 0.5
    }
}

#[derive(Clone, Copy, Debug)]
struct StaticEcho {
    time: f64,
    wx: f64,
    wy: f64,
    side: u8,
    strict_static: bool,
    valid: bool,
}

impl Default for StaticEcho {
    fn default() -> Self {
        Self {
            time: f64::NEG_INFINITY,
            wx: 0.0,
            wy: 0.0,
            side: 0,
            strict_static: false,
            valid: false,
        }
    }
}

pub struct BarrierMap {
    pub sides: [[WallBin; WALL_BINS]; 2], // [0: Left, 1: Right]
    open_adjacent_bins: [u16; 2],
    narrow_shoulder_ticks: [u8; 2],
    recent_echoes: [StaticEcho; ECHO_RING_LEN],
    cursor: usize,
    s_shift_acc: f64,
    inner_boundary_since: [Option<f64>; 2],
    inner_boundary_last_model_t: [Option<f64>; 2],
    inner_boundary_samples: [u8; 2],
}

impl Default for BarrierMap {
    fn default() -> Self {
        Self {
            sides: [[WallBin::default(); WALL_BINS]; 2],
            open_adjacent_bins: [0; 2],
            narrow_shoulder_ticks: [0; 2],
            recent_echoes: [StaticEcho::default(); ECHO_RING_LEN],
            cursor: 0,
            s_shift_acc: 0.0,
            inner_boundary_since: [None; 2],
            inner_boundary_last_model_t: [None; 2],
            inner_boundary_samples: [0; 2],
        }
    }
}

impl BarrierMap {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn bin_index(s: f64) -> Option<usize> {
        if !s.is_finite() {
            return None;
        }
        let idx = ((s - WALL_S_MIN) / WALL_BIN_M).floor() as isize;
        if (0..WALL_BINS as isize).contains(&idx) {
            Some(idx as usize)
        } else {
            None
        }
    }

    fn bin_center_s(idx: usize) -> f64 {
        WALL_S_MIN + (idx as f64 + 0.5) * WALL_BIN_M
    }

    /// Shift bins longitudinally as ego advances by `ds >= 0`.
    pub fn shift_longitudinal(&mut self, ds: f64) {
        if !ds.is_finite() || ds <= 0.0 {
            return;
        }
        self.s_shift_acc += ds;
        let shift_bins = (self.s_shift_acc / WALL_BIN_M).floor() as usize;
        if shift_bins == 0 {
            return;
        }
        self.s_shift_acc -= shift_bins as f64 * WALL_BIN_M;
        for side in 0..2 {
            if shift_bins >= WALL_BINS {
                self.sides[side] = [WallBin::default(); WALL_BINS];
            } else {
                for i in 0..(WALL_BINS - shift_bins) {
                    self.sides[side][i] = self.sides[side][i + shift_bins];
                }
                for i in (WALL_BINS - shift_bins)..WALL_BINS {
                    self.sides[side][i] = WallBin::default();
                }
            }
        }
    }

    /// Co-shift wall lateral positions when `World-Spine Lock` recenters by `±W`.
    /// When spine shifts right by `+W`, pass `delta_d = -W` so `d_wall <- d_wall - W`.
    pub fn shift_lateral(&mut self, delta_d: f64) {
        if !delta_d.is_finite() || delta_d.abs() < 1e-6 {
            return;
        }
        if delta_d.abs() >= 1.0 {
            self.open_adjacent_bins = [0; 2];
            self.narrow_shoulder_ticks = [0; 2];
        }
        for side in 0..2 {
            let sign = if side == 0 { -1.0 } else { 1.0 };
            for bin in &mut self.sides[side] {
                if bin.log_odds <= 0.0 && bin.d_wall == 0.0 {
                    continue;
                }
                let shifted = bin.d_wall + delta_d;
                if shifted * sign <= 0.5 {
                    *bin = WallBin::default();
                } else {
                    bin.d_wall = shifted;
                }
            }
        }
    }

    /// Compute Invariant W1 minimum allowed wall lateral distance `d_wall_min(side, s) > 0`.
    pub(super) fn d_wall_min(
        side: usize,
        s: f64,
        frame: &RoadFrame,
        road: Option<RoadObservation<'_>>,
        model_pose: PoseAt,
        ego: PoseAt,
    ) -> f64 {
        let w = frame.lane_width();
        let sign = if side == 0 { -1.0 } else { 1.0 };
        let default_inner = (frame.center_offset() + sign * 0.5 * w).abs().max(1.2);

        let Some(road) = road else {
            return default_inner + 0.45;
        };
        let Some(model) = road.lines else {
            return default_inner + 0.45;
        };

        let inner_idx = if side == 0 { 1 } else { 2 };
        let outer_idx = if side == 0 { 0 } else { 3 };
        let p_inner = model.lane_line_probs.get(inner_idx).copied().unwrap_or(0.0);
        let p_outer = model.lane_line_probs.get(outer_idx).copied().unwrap_or(0.0);
        let edge_std = road
            .road_edge_stds
            .get(side)
            .copied()
            .unwrap_or(f32::INFINITY);

        let project_line = |line: &crate::input::model_v2::Line, x_query: f64| -> Option<f64> {
            let ym = line_y(line, x_query.max(0.0))?;
            let (wx, wy) = model_pose.to_world(x_query.max(0.0), -ym);
            let (ex, ey) = ego.to_ego(wx, wy);
            let (_, d) = frame.project(ex, -ey);
            Some(d)
        };

        let d_inner = model
            .lane_lines
            .get(inner_idx)
            .filter(|_| p_inner >= 0.45)
            .and_then(|l| project_line(l, s))
            .map_or(default_inner, f64::abs);

        if edge_std < 1.10 {
            if let Some(d_edge) = model.road_edges.get(side).and_then(|l| project_line(l, s)) {
                return (d_inner + 0.45).max(d_edge.abs() - 0.85);
            }
        }
        if p_outer >= 0.45 {
            if let Some(d_outer) = model
                .lane_lines
                .get(outer_idx)
                .and_then(|l| project_line(l, s))
            {
                return (d_outer.abs() - 0.45).max(d_inner + 0.45);
            }
        }
        if p_inner >= 0.55 {
            return d_inner + w - 0.55;
        }
        d_inner + 0.45
    }

    fn inner_only_line_y(
        road: RoadObservation<'_>,
        side: usize,
        x: f64,
        min_prob: f32,
    ) -> Option<f64> {
        let model = road.lines?;
        let inner_idx = if side == 0 { 1 } else { 2 };
        let outer_idx = if side == 0 { 0 } else { 3 };
        let p_inner = model.lane_line_probs.get(inner_idx).copied().unwrap_or(0.0);
        if p_inner < min_prob {
            return None;
        }
        let inner_y = line_y(model.lane_lines.get(inner_idx)?, x)?;
        let p_outer = model.lane_line_probs.get(outer_idx).copied().unwrap_or(0.0);
        if p_outer < 0.30 {
            return Some(inner_y);
        }
        let edge_std = road
            .road_edge_stds
            .get(side)
            .copied()
            .unwrap_or(f32::INFINITY);
        if edge_std >= 0.90 {
            return None;
        }
        let outer_y = line_y(model.lane_lines.get(outer_idx)?, x)?;
        let edge = line_y(model.road_edges.get(side)?, x)?;
        edge_overrides_outer_line(side, edge_std, inner_y, edge, outer_y).then_some(inner_y)
    }

    /// Projected inner-boundary floor `|d_inner| + 0.15 m` where no adjacent lane is observed.
    /// Never falls back to snapped lanes or default lane width.
    pub(super) fn d_inner_only(
        side: usize,
        s: f64,
        frame: &RoadFrame,
        road: Option<RoadObservation<'_>>,
        model_pose: PoseAt,
        ego: PoseAt,
    ) -> Option<f64> {
        let road = road.filter(|r| !r.changing_lanes)?;
        let x_query = s.max(0.0);
        let ym = Self::inner_only_line_y(road, side, x_query, 0.55)?;
        let (wx, wy) = model_pose.to_world(x_query, -ym);
        let (ex, ey) = ego.to_ego(wx, wy);
        let (_, d) = frame.project(ex, -ey);
        let sign = if side == 0 { -1.0 } else { 1.0 };
        (d.is_finite() && d * sign > 0.5).then_some(d.abs() + 0.15)
    }

    /// Update BarrierMap from current tick's road edges, radar static echoes, vision boxes, and tracked vehicles.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn update(
        &mut self,
        now: f64,
        dt: f64,
        speed: f64,
        yaw: Option<f64>,
        frame: &RoadFrame,
        road: Option<RoadObservation<'_>>,
        model_pose: PoseAt,
        ego: PoseAt,
        radar: &[RawPoint],
        vision: &[VisionObservation],
        objects: &[TrackedObject],
    ) {
        let dt = dt.clamp(0.0, 0.25);
        let yaw_abs = yaw.map_or(0.0, f64::abs);
        let rapid_uncertain = frame.s_valid() < 12.0 && yaw_abs > 0.12;
        let stable_tunnel = frame.s_valid() >= 35.0;

        // Track an inner boundary with no adjacent lane across distinct model samples for >= 0.30 s.
        let mut inner_boundary_active = [false; 2];
        for side in 0..2 {
            let trusted_model_t = road
                .filter(|r| !r.changing_lanes)
                .and_then(|r| Self::inner_only_line_y(r, side, 5.0, 0.55).map(|_| r.time));
            if let Some(model_t) = trusted_model_t {
                match self.inner_boundary_last_model_t[side] {
                    None => {
                        self.inner_boundary_since[side] = Some(model_t);
                        self.inner_boundary_last_model_t[side] = Some(model_t);
                        self.inner_boundary_samples[side] = 1;
                    }
                    Some(prev_t) if model_t > prev_t => {
                        self.inner_boundary_last_model_t[side] = Some(model_t);
                        self.inner_boundary_samples[side] =
                            self.inner_boundary_samples[side].saturating_add(1);
                    }
                    Some(prev_t) if model_t < prev_t => {
                        self.inner_boundary_since[side] = Some(model_t);
                        self.inner_boundary_last_model_t[side] = Some(model_t);
                        self.inner_boundary_samples[side] = 1;
                    }
                    Some(_) => {}
                }
                inner_boundary_active[side] = self.inner_boundary_samples[side] >= 2
                    && self.inner_boundary_since[side]
                        .is_some_and(|t0| model_t - t0 >= 0.30 - 1e-9);
            } else {
                self.inner_boundary_since[side] = None;
                self.inner_boundary_last_model_t[side] = None;
                self.inner_boundary_samples[side] = 0;
            }
        }

        // Track which bins saw a static echo or mirror pair this tick (for tunnel persistence).
        let mut refreshed = [[false; WALL_BINS]; 2];

        // 1. Ingest static radar echoes while driving (v_ego > 2.5 m/s) or along a sustained
        // inner-only boundary from 0.30 m/s upward (`|v_ground| <= 0.8 m/s`, moving/vision protected).
        let high_speed = speed > 2.5;
        if high_speed
            || (speed >= 0.30 - 1e-9 && (inner_boundary_active[0] || inner_boundary_active[1]))
        {
            let static_tol = (0.06 * speed).max(1.3);
            for p in radar {
                if p.track_id == 0 || p.source != 0 || !p.measured || p.track_state < 2 {
                    continue;
                }
                let (x, y, v_rel) = (f64::from(p.d_rel), -f64::from(p.y_rel), f64::from(p.v_rel));
                if !(1.0..=70.0).contains(&x) || !y.is_finite() || y.abs() > 13.0 {
                    continue;
                }
                let cos_theta = x / x.hypot(y).max(0.5);
                let v_ground = v_rel + speed * cos_theta;
                if high_speed {
                    if !stable_tunnel && v_ground.abs() > static_tol {
                        continue;
                    }
                } else if v_ground.abs() > 0.8 + 1e-9 {
                    continue;
                }
                let (s, d) = frame.project(x, y);
                let Some(bin_idx) = Self::bin_index(s) else {
                    continue;
                };
                if d.abs() < 1.2 {
                    continue;
                }
                let side = usize::from(d > 0.0);

                // Check tunnel mirror-pair support even for moving echoes.
                if high_speed && stable_tunnel && self.sides[side][bin_idx].confirmed() {
                    let d_wall = self.sides[side][bin_idx].d_wall;
                    if (d - d_wall).abs() <= 0.75 {
                        refreshed[side][bin_idx] = true;
                    } else if Self::matches_mirror_of_interior(s, d, v_rel, d_wall, side, objects) {
                        refreshed[side][bin_idx] = true;
                    }
                }

                if high_speed {
                    if v_ground.abs() > static_tol {
                        continue;
                    }
                } else {
                    if !inner_boundary_active[side] || v_ground.abs() > 0.8 + 1e-9 {
                        continue;
                    }
                    let near_moving_or_seen_obj = objects.iter().any(|o| {
                        (o.moved || o.evidence.last_vision_t.is_some_and(|t| now - t <= 2.0))
                            && (o.s - s).abs() <= 2.0
                            && (o.d - d).abs() <= 1.2
                    });
                    if near_moving_or_seen_obj {
                        continue;
                    }
                }
                // Skip if a GPU vision vehicle box is nearby.
                let near_vision = vision
                    .iter()
                    .any(|v| v.position && v.confidence >= 0.45 && (v.x - x).hypot(v.y - y) <= 1.2);
                if near_vision {
                    continue;
                }

                let (wx, wy) = ego.to_world(x, -y);
                self.recent_echoes[self.cursor] = StaticEcho {
                    time: now,
                    wx,
                    wy,
                    side: side as u8,
                    strict_static: v_ground.abs() <= 0.8 + 1e-6,
                    valid: true,
                };
                self.cursor = (self.cursor + 1) % ECHO_RING_LEN;
            }
        }

        // 2. RoadEdges direct reinforcement + Ramp Opening separation (Scenario 2).
        self.open_adjacent_bins = [0; 2];
        // A dropped model sample must not open a corridor with a confirmed wall.
        let elapsed_ticks = (dt / 0.05).round().max(1.0) as u8;
        for ticks in &mut self.narrow_shoulder_ticks {
            *ticks = ticks.saturating_sub(elapsed_ticks);
        }
        if let Some(road_obs) = road {
            if road_obs.changing_lanes {
                self.narrow_shoulder_ticks = [0; 2];
            }
            if let Some(model) = road_obs.lines {
                for side in 0..2 {
                    let edge_std = road_obs
                        .road_edge_stds
                        .get(side)
                        .copied()
                        .unwrap_or(f32::INFINITY);
                    if !edge_std.is_finite() || edge_std >= OPEN_EDGE_MAX_STD {
                        continue;
                    }
                    let Some(edge_line) = model.road_edges.get(side) else {
                        continue;
                    };
                    let sign = if side == 0 { -1.0 } else { 1.0 };
                    let inner_idx = side + 1;
                    let p_inner = model.lane_line_probs.get(inner_idx).copied().unwrap_or(0.0);
                    let inner_line = model.lane_lines.get(inner_idx).filter(|_| p_inner >= 0.45);
                    let default_inner = (frame.center_offset() + sign * 0.5 * frame.lane_width())
                        .abs()
                        .max(1.2);
                    let gap = |edge: f64, inner: f64| (edge - inner) * sign;
                    if !road_obs.changing_lanes && edge_std < 1.10 {
                        let narrow = [5.0, 15.0].into_iter().all(|x| {
                            line_y(edge_line, x).is_some_and(|edge| {
                                let inner = inner_line.and_then(|line| line_y(line, x));
                                inner.map_or_else(
                                    || {
                                        // Without an inner line, compare in the curved road frame.
                                        let (wx, wy) = model_pose.to_world(x, -edge);
                                        let (ex, ey) = ego.to_ego(wx, wy);
                                        let (_, d_edge) = frame.project(ex, -ey);
                                        (0.0..default_inner + 0.75).contains(&(d_edge * sign))
                                    },
                                    |inner| {
                                        (-0.35..ADJACENT_LANE_MIN_GAP_M).contains(&gap(edge, inner))
                                    },
                                )
                            })
                        });
                        self.narrow_shoulder_ticks[side] = if narrow { 3 } else { 0 };
                    }
                    for idx in 0..WALL_BINS {
                        let s_c = Self::bin_center_s(idx);
                        if s_c < 0.0 {
                            continue;
                        }
                        let Some(ym) = line_y(edge_line, s_c) else {
                            continue;
                        };
                        let inner_y = inner_line.and_then(|line| line_y(line, s_c));
                        // Measure the gap in the same model frame. Projection onto a different
                        // curved spine can compress the apparent room in an opening lane.
                        if !road_obs.changing_lanes
                            && inner_y
                                .is_some_and(|inner_y| gap(ym, inner_y) >= ADJACENT_LANE_MIN_GAP_M)
                        {
                            self.open_adjacent_bins[side] |= 1 << idx;
                        }
                        if edge_std >= 1.15 {
                            continue;
                        }
                        let (wx, wy) = model_pose.to_world(s_c, -ym);
                        let (ex, ey) = ego.to_ego(wx, wy);
                        let (_, d_edge) = frame.project(ex, -ey);
                        if d_edge * sign <= 0.8 {
                            continue;
                        }
                        let d_min = if edge_std < 1.10 {
                            // Same edge-backed W1 check as d_wall_min with the samples already read.
                            let d_inner = inner_y.map_or(default_inner, |y| {
                                let (wx, wy) = model_pose.to_world(s_c, -y);
                                let (ex, ey) = ego.to_ego(wx, wy);
                                frame.project(ex, -ey).1.abs()
                            });
                            (d_inner + 0.45).max(d_edge.abs() - 0.85)
                        } else {
                            Self::d_wall_min(side, s_c, frame, road, model_pose, ego)
                        };
                        if d_edge.abs() < d_min {
                            continue;
                        }
                        let bin = &mut self.sides[side][idx];
                        // Ramp opening: sudden outward jump > 1.50 m -> reset instead of averaging into lane!
                        if bin.log_odds > 0.25
                            && (d_edge.abs() - bin.d_wall.abs()) > RAMP_OPENING_JUMP_M
                        {
                            *bin = WallBin {
                                d_wall: d_edge,
                                d_var: f64::from(edge_std * edge_std).max(0.15),
                                log_odds: (0.9 * f64::from(1.15 - edge_std))
                                    .clamp(0.0, LOG_ODDS_MAX),
                                static_posts: 0,
                                edge_backed: true,
                                near_boundary: false,
                            };
                        } else if bin.log_odds <= 0.0 && bin.d_wall == 0.0 {
                            bin.d_wall = d_edge;
                            bin.d_var = f64::from(edge_std * edge_std).max(0.15);
                            bin.log_odds = (bin.log_odds + 0.9 * f64::from(1.15 - edge_std))
                                .clamp(LOG_ODDS_MIN, LOG_ODDS_MAX);
                            bin.edge_backed = true;
                            bin.near_boundary = false;
                        } else {
                            let obs_var = f64::from(edge_std * edge_std).max(0.15);
                            let k = (bin.d_var / (bin.d_var + obs_var)).clamp(0.15, 0.5);
                            bin.d_wall += k * (d_edge - bin.d_wall);
                            bin.d_var = ((1.0 - k) * bin.d_var).max(0.08);
                            bin.log_odds = (bin.log_odds + 0.9 * f64::from(1.15 - edge_std))
                                .clamp(LOG_ODDS_MIN, LOG_ODDS_MAX);
                            bin.edge_backed = true;
                            bin.near_boundary = false;
                        }
                        refreshed[side][idx] = true;
                    }
                }
            }
        }

        // 3. Collinear static echo chain promotion with Invariants W1 & W2.
        for side in 0..2 {
            let sign = if side == 0 { -1.0 } else { 1.0 };
            let edge_std = road
                .and_then(|r| r.road_edge_stds.get(side).copied())
                .unwrap_or(f32::INFINITY);

            // Project valid recent echoes for this side into current Frenet frame.
            let mut pts: [(f64, f64, bool); ECHO_RING_LEN] = [(0.0, 0.0, false); ECHO_RING_LEN];
            let mut n_pts = 0usize;
            for e in &self.recent_echoes {
                if !e.valid
                    || e.side as usize != side
                    || now - e.time > ECHO_WINDOW_S
                    || e.time > now
                {
                    continue;
                }
                let (ex, ey) = ego.to_ego(e.wx, e.wy);
                if !(-8.0..=74.0).contains(&ex) || ey.abs() > 16.0 {
                    continue;
                }
                let (s, d) = frame.project(ex, -ey);
                if (-5.0..=68.0).contains(&s) && d * sign > 1.2 {
                    pts[n_pts] = (s, d, e.strict_static);
                    n_pts += 1;
                }
            }
            if n_pts < 3 {
                continue;
            }

            // Compute median-like mean d, span, 2m longitudinal buckets, and lateral std.
            let mut s_min = f64::INFINITY;
            let mut s_max = f64::NEG_INFINITY;
            let mut sum_d = 0.0;
            for &(s, d, _) in &pts[..n_pts] {
                s_min = s_min.min(s);
                s_max = s_max.max(s);
                sum_d += d;
            }
            let mean_d = sum_d / n_pts as f64;
            let mut var_d = 0.0;
            let mut buckets: [i32; ECHO_RING_LEN] = [0; ECHO_RING_LEN];
            let mut n_buckets = 0usize;
            for &(s, d, _) in &pts[..n_pts] {
                var_d += (d - mean_d).powi(2);
                let b = (s / 2.0).floor() as i32;
                if !buckets[..n_buckets].contains(&b) {
                    buckets[n_buckets] = b;
                    n_buckets += 1;
                }
            }
            let sigma_d = (var_d / n_pts as f64).sqrt();
            let span = s_max - s_min;
            let s_mid = 0.5 * (s_min + s_max);

            // Invariant W1: Drivable-Lane Exclusion Zone!
            let d_min = Self::d_wall_min(side, s_mid, frame, road, model_pose, ego);
            let mut promoted = false;
            if mean_d.abs() >= d_min {
                // Check edge backing at s_mid.
                let d_edge_mid = road
                    .filter(|_| edge_std < 1.15)
                    .and_then(|r| r.lines)
                    .and_then(|m| m.road_edges.get(side))
                    .and_then(|line| line_y(line, s_mid.max(0.0)))
                    .map(|ym| {
                        let (wx, wy) = model_pose.to_world(s_mid.max(0.0), -ym);
                        let (ex, ey) = ego.to_ego(wx, wy);
                        frame.project(ex, -ey).1
                    });
                let edge_backed = d_edge_mid.is_some_and(|de| (mean_d - de).abs() <= 0.90);

                promoted = if edge_backed {
                    n_buckets >= 3 && span >= 6.0 && sigma_d <= 0.35
                } else {
                    // Invariant W2: strict unbacked gate (v >= 8 m/s, 4 buckets, >= 10 m, sigma <= 0.30,
                    // zero recent vision vehicle boxes or moved vehicles within 1.2 m).
                    let has_nearby_vehicle = objects.iter().any(|o| {
                        (o.moved || o.evidence.last_vision_t.is_some_and(|t| now - t <= 2.0))
                            && o.s >= s_min - 2.0
                            && o.s <= s_max + 2.0
                            && (o.d - mean_d).abs() <= 1.2
                    });
                    speed >= 8.0
                        && n_buckets >= 4
                        && span >= 10.0
                        && sigma_d <= 0.30
                        && !has_nearby_vehicle
                };

                if promoted {
                    let start_bin = Self::bin_index(s_min).unwrap_or(0);
                    let end_bin = Self::bin_index(s_max).unwrap_or(WALL_BINS - 1);
                    for idx in start_bin..=end_bin {
                        let s_c = Self::bin_center_s(idx);
                        let bin_d_min = Self::d_wall_min(side, s_c, frame, road, model_pose, ego);
                        if mean_d.abs() < bin_d_min {
                            continue;
                        }
                        let bin = &mut self.sides[side][idx];
                        if bin.log_odds <= 0.0 && bin.d_wall == 0.0 {
                            bin.d_wall = mean_d;
                            bin.d_var = (sigma_d * sigma_d).max(0.08);
                        } else {
                            bin.d_wall += 0.30 * (mean_d - bin.d_wall);
                            bin.d_var = (0.7 * bin.d_var + 0.3 * sigma_d * sigma_d).max(0.05);
                        }
                        let boost = if edge_backed { 1.1 } else { 1.0 };
                        bin.log_odds = (bin.log_odds + boost).clamp(LOG_ODDS_MIN, LOG_ODDS_MAX);
                        bin.static_posts = bin.static_posts.saturating_add(1);
                        bin.edge_backed |= edge_backed;
                        bin.near_boundary = false;
                        refreshed[side][idx] = true;
                    }
                }
            }

            // Inner-boundary collinear radar point-chain promotion (guardrail / centerline bollards).
            // Requires a sustained inner-only boundary for >= 0.30 s,
            // speed >= 0.30 m/s, >= 4 consecutive unique 2 m buckets, span >= 8 m, sigma_d <= 0.30 m,
            // per-bin W1 check (`|d_inner| + 0.15 m`), no gap-filling, and vehicle proximity veto.
            if !promoted && inner_boundary_active[side] && speed >= 0.30 - 1e-9 && n_pts >= 4 {
                let mut bin_floors: [Option<Option<f64>>; WALL_BINS] = [None; WALL_BINS];
                let mut corridor: [(f64, f64, i32); ECHO_RING_LEN] = [(0.0, 0.0, 0); ECHO_RING_LEN];
                let mut n_corr = 0usize;
                let mut c_buckets: [i32; ECHO_RING_LEN] = [0; ECHO_RING_LEN];
                let mut n_cb = 0usize;
                for &(s, d, strict_static) in &pts[..n_pts] {
                    if !strict_static {
                        continue;
                    }
                    let floor = if let Some(bidx) = Self::bin_index(s) {
                        *bin_floors[bidx].get_or_insert_with(|| {
                            Self::d_inner_only(side, Self::bin_center_s(bidx), frame, road, model_pose, ego)
                        })
                    } else {
                        Self::d_inner_only(side, s, frame, road, model_pose, ego)
                    };
                    let Some(floor) = floor else {
                        continue;
                    };
                    if d.abs() >= floor - 1e-6 && d.abs() <= floor + 2.0 {
                        let b = (s / 2.0).floor() as i32;
                        corridor[n_corr] = (s, d, b);
                        n_corr += 1;
                        if !c_buckets[..n_cb].contains(&b) {
                            c_buckets[n_cb] = b;
                            n_cb += 1;
                        }
                    }
                }
                if n_cb >= 4 {
                    c_buckets[..n_cb].sort_unstable();
                    let mut run_start = 0usize;
                    while run_start < n_cb {
                        let mut run_end = run_start;
                        while run_end + 1 < n_cb && c_buckets[run_end + 1] == c_buckets[run_end] + 1
                        {
                            run_end += 1;
                        }
                        if run_end - run_start + 1 >= 4 {
                            let b_lo = c_buckets[run_start];
                            let b_hi = c_buckets[run_end];
                            let mut r_s_min = f64::INFINITY;
                            let mut r_s_max = f64::NEG_INFINITY;
                            let mut r_sum_d = 0.0;
                            let mut r_count = 0usize;
                            let mut occupied_bins = [false; WALL_BINS];
                            for &(s, d, b) in &corridor[..n_corr] {
                                if b >= b_lo && b <= b_hi {
                                    r_s_min = r_s_min.min(s);
                                    r_s_max = r_s_max.max(s);
                                    r_sum_d += d;
                                    r_count += 1;
                                    if let Some(idx) = Self::bin_index(s) {
                                        occupied_bins[idx] = true;
                                    }
                                }
                            }
                            let r_span = r_s_max - r_s_min;
                            if r_count >= 4 && r_span >= 8.0 - 1e-6 {
                                let r_mean_d = r_sum_d / r_count as f64;
                                let mut r_var_d = 0.0;
                                for &(_, d, b) in &corridor[..n_corr] {
                                    if b >= b_lo && b <= b_hi {
                                        r_var_d += (d - r_mean_d).powi(2);
                                    }
                                }
                                let r_sigma_d = (r_var_d / r_count as f64).sqrt();
                                let r_s_mid = 0.5 * (r_s_min + r_s_max);
                                let floor_ok =
                                    Self::d_inner_only(side, r_s_mid, frame, road, model_pose, ego)
                                        .is_some_and(|f| r_mean_d.abs() >= f - 1e-6);
                                let has_nearby_vehicle = objects.iter().any(|o| {
                                    (o.moved
                                        || o.evidence
                                            .last_vision_t
                                            .is_some_and(|t| now - t <= 2.0)
                                        || (o.is_confirmed() && o.vision_hits > 0))
                                        && o.s >= r_s_min - 2.0
                                        && o.s <= r_s_max + 2.0
                                        && (o.d - r_mean_d).abs() <= 1.2
                                }) || vision.iter().any(|v| {
                                    if !v.position || v.confidence < 0.45 {
                                        return false;
                                    }
                                    let (vs, vd) = frame.project(v.x, v.y);
                                    vs >= r_s_min - 2.0
                                        && vs <= r_s_max + 2.0
                                        && (vd - r_mean_d).abs() <= 1.2
                                });
                                if floor_ok && r_sigma_d <= 0.30 + 1e-6 && !has_nearby_vehicle {
                                    for (idx, &occ) in occupied_bins.iter().enumerate() {
                                        if !occ {
                                            continue;
                                        }
                                        let s_c = Self::bin_center_s(idx);
                                        let bin_floor_ok = Self::d_inner_only(
                                            side, s_c, frame, road, model_pose, ego,
                                        )
                                        .is_some_and(|f| r_mean_d.abs() >= f - 1e-6);
                                        if !bin_floor_ok {
                                            continue;
                                        }
                                        let bin = &mut self.sides[side][idx];
                                        if bin.log_odds <= 0.0 && bin.d_wall == 0.0 {
                                            bin.d_wall = r_mean_d;
                                            bin.d_var = (r_sigma_d * r_sigma_d).max(0.08);
                                        } else {
                                            bin.d_wall += 0.30 * (r_mean_d - bin.d_wall);
                                            bin.d_var = (0.7 * bin.d_var
                                                + 0.3 * r_sigma_d * r_sigma_d)
                                                .max(0.05);
                                        }
                                        bin.near_boundary = true;
                                        bin.log_odds =
                                            (bin.log_odds + 1.0).clamp(LOG_ODDS_MIN, LOG_ODDS_MAX);
                                        bin.static_posts = bin.static_posts.saturating_add(1);
                                        refreshed[side][idx] = true;
                                    }
                                }
                            }
                        }
                        run_start = run_end + 1;
                    }
                }
            }
        }

        // 4. Invariant W3: Vehicle Punch-Through erosion.
        for o in objects {
            let is_real_vehicle = (o.moved && o.verified_travel >= 1.5)
                || o.evidence
                    .last_vision_t
                    .is_some_and(|t| now - t <= 0.5 && o.vision_hits > 0);
            if !is_real_vehicle || o.d.abs() < 0.8 {
                continue;
            }
            let side = usize::from(o.d > 0.0);
            let sign = if side == 0 { -1.0 } else { 1.0 };
            if let Some(idx) = Self::bin_index(o.s) {
                let lane_open = self.observed_adjacent_lane(side, o.s);
                let bin = &mut self.sides[side][idx];
                if bin.d_wall.abs() > 0.5 && (o.d - bin.d_wall).abs() <= 0.80 {
                    if bin.edge_backed
                        && o.s > FAR_RADAR_ONLY_M
                        && !o.camera_fresh
                        && o.kind == VehicleKind::Unknown
                        && !lane_open
                    {
                        let d_inner = road
                            .and_then(|r| {
                                trusted_inner_line_d(r, model_pose, ego, frame, side, o.s)
                            })
                            .unwrap_or_else(|| frame.lane_center(o.s, side as f64 - 0.5));
                        if (bin.d_wall - d_inner) * sign < ADJACENT_LANE_MIN_GAP_M {
                            continue;
                        }
                    }
                    bin.log_odds = (bin.log_odds - 2.0).clamp(LOG_ODDS_MIN, LOG_ODDS_MAX);
                    refreshed[side][idx] = false;
                }
            }
        }

        // 4b. Immediate invalidation when near-boundary evidence disappears, an adjacent lane
        // opens, or a bin intrudes into a confirmed drivable lane.
        let trusted_road = road.filter(|r| !r.changing_lanes);
        for side in 0..2 {
            let inner_idx = if side == 0 { 1 } else { 2 };
            let outer_idx = if side == 0 { 0 } else { 3 };
            let side_model = trusted_road.and_then(|r| {
                let model = r.lines?;
                let edge_std = r
                    .road_edge_stds
                    .get(side)
                    .copied()
                    .unwrap_or(f32::INFINITY);
                let p_outer = model.lane_line_probs.get(outer_idx).copied().unwrap_or(0.0);
                let p_inner = model.lane_line_probs.get(inner_idx).copied().unwrap_or(0.0);
                let outer_line = (edge_std >= 1.10 && p_outer >= 0.45)
                    .then(|| model.lane_lines.get(outer_idx))
                    .flatten();
                let inner_line = (p_inner >= 0.55)
                    .then(|| model.lane_lines.get(inner_idx))
                    .flatten();
                (outer_line.is_some() || inner_line.is_some()).then_some((outer_line, inner_line))
            });
            for idx in 0..WALL_BINS {
                if refreshed[side][idx] {
                    continue;
                }
                let bin = &mut self.sides[side][idx];
                if bin.log_odds <= 0.0 && bin.d_wall == 0.0 {
                    continue;
                }
                let s_c = Self::bin_center_s(idx);
                if bin.near_boundary {
                    // Retain an already-confirmed near-boundary bin across minor p_inner jitter
                    // (`>= 0.30`) while no adjacent lane opens and the bin stays
                    // outside `|d_inner| + 0.15 m`. Clear immediately if a driving lane opens or
                    // inner-line evidence genuinely disappears.
                    let still_valid = if inner_boundary_active[side] {
                        Self::d_inner_only(side, s_c, frame, road, model_pose, ego)
                            .is_some_and(|f| bin.d_wall.abs() >= f - 1e-6)
                    } else if bin.confirmed() && speed <= 2.5 + 1e-9 {
                        trusted_road
                            .and_then(|r| {
                                let x_q = s_c.max(0.0);
                                let ym = Self::inner_only_line_y(r, side, x_q, 0.30)?;
                                let (wx, wy) = model_pose.to_world(x_q, -ym);
                                let (ex, ey) = ego.to_ego(wx, wy);
                                let (_, d_in) = frame.project(ex, -ey);
                                let sign = if side == 0 { -1.0 } else { 1.0 };
                                (d_in.is_finite()
                                    && d_in * sign > 0.5
                                    && bin.d_wall.abs() >= d_in.abs() + 0.15 - 1e-6)
                                    .then_some(())
                            })
                            .is_some()
                    } else {
                        false
                    };
                    if !still_valid {
                        *bin = WallBin::default();
                    }
                    continue;
                }
                if let Some((outer_line, inner_line)) = side_model {
                    let x_q = s_c.max(0.0);
                    let d_abs = bin.d_wall.abs();
                    // Fast pre-check in model frame before paying polyline projection cost.
                    let may_intrude_outer = outer_line
                        .and_then(|l| line_y(l, x_q))
                        .is_some_and(|ym| d_abs < ym.abs() + 0.5);
                    let may_intrude_inner = inner_line
                        .and_then(|l| line_y(l, x_q))
                        .is_some_and(|ym| d_abs < ym.abs() + 1.0);
                    if !may_intrude_outer && !may_intrude_inner {
                        continue;
                    }
                    let project_line = |line: &crate::input::model_v2::Line| -> Option<f64> {
                        let ym = line_y(line, x_q)?;
                        let (wx, wy) = model_pose.to_world(x_q, -ym);
                        let (ex, ey) = ego.to_ego(wx, wy);
                        Some(frame.project(ex, -ey).1)
                    };
                    let intrudes_outer = may_intrude_outer
                        && outer_line
                            .and_then(project_line)
                            .is_some_and(|d_outer| d_abs < d_outer.abs() - 0.45);
                    let intrudes_inner = may_intrude_inner
                        && inner_line
                            .and_then(project_line)
                            .is_some_and(|d_inner| d_abs < d_inner.abs() + 0.15);
                    if intrudes_outer || intrudes_inner {
                        *bin = WallBin::default();
                    }
                }
            }
        }

        // 5. Asymmetric time decay (low-speed freeze for already-confirmed bins, tunnel persistence,
        // rapid-change fast clearance).
        if dt > 0.0 {
            for side in 0..2 {
                for idx in 0..WALL_BINS {
                    let bin = &mut self.sides[side][idx];
                    if bin.log_odds <= 0.0 {
                        bin.log_odds *= (-dt / TAU_WALL_BASE_S).exp();
                        continue;
                    }
                    if refreshed[side][idx] {
                        if stable_tunnel && bin.log_odds >= WALL_CONFIRM_LOG_ODDS {
                            bin.log_odds = bin.log_odds.max(1.8);
                        }
                        continue;
                    }
                    let s_c = Self::bin_center_s(idx);
                    if speed <= 2.5 + 1e-9
                        && bin.confirmed()
                        && !(rapid_uncertain && s_c > frame.s_valid())
                    {
                        continue;
                    }
                    let tau = if rapid_uncertain && s_c > frame.s_valid() {
                        TAU_WALL_RAPID_S
                    } else {
                        TAU_WALL_BASE_S
                    };
                    bin.log_odds *= (-dt / tau).exp();
                    if bin.log_odds < 0.05 {
                        bin.static_posts = 0;
                    }
                }
            }
        }
    }

    pub(super) fn observed_adjacent_lane(&self, side: usize, s: f64) -> bool {
        Self::bin_index(s).is_some_and(|idx| self.open_adjacent_bins[side] & (1 << idx) != 0)
    }

    pub(super) fn supports_narrow_corridor(&self, side: usize, s: f64) -> bool {
        self.narrow_shoulder_ticks[side] > 0 && !self.observed_adjacent_lane(side, s)
    }

    /// Two confirmed narrow bins establish a corridor. Model evidence of an open
    /// lane or a wider target bin takes precedence over its neighbors.
    pub(super) fn blocks_adjacent_lane(&self, side: usize, s: f64, d_inner: f64) -> bool {
        let Some(idx) = Self::bin_index(s) else {
            return false;
        };
        let bins = &self.sides[side];
        let sign = if side == 0 { -1.0 } else { 1.0 };
        let narrow = |bin: &WallBin| (bin.d_wall - d_inner) * sign < ADJACENT_LANE_MIN_GAP_M;
        if self.observed_adjacent_lane(side, s)
            || (bins[idx].d_wall.abs() > 0.5 && !narrow(&bins[idx]))
        {
            return false;
        }
        let nearby = &bins[idx.saturating_sub(1)..=(idx + 1).min(WALL_BINS - 1)];
        nearby
            .iter()
            .filter(|bin| bin.confirmed() && narrow(bin))
            .take(2)
            .count()
            == 2
    }

    /// Rule B1: absorb static radar return lying directly on a confirmed wall (`|d - d_wall| <= 0.55 m`)
    /// when there is no vision vehicle box supporting it.
    pub(super) fn absorbs_static_clutter(
        &self,
        s: f64,
        d: f64,
        is_static: bool,
        has_vehicle_box: bool,
    ) -> bool {
        if !is_static || has_vehicle_box || d.abs() < 0.8 {
            return false;
        }
        let side = usize::from(d > 0.0);
        let Some(idx) = Self::bin_index(s) else {
            return false;
        };
        let bin = &self.sides[side][idx];
        bin.confirmed() && (d - bin.d_wall).abs() <= 0.55
    }

    /// Rule B2: reject unconfirmed-by-vision track beyond a confirmed wall (`|d| > |d_wall| + 0.35 m`)
    /// OR mirror-reflection ghost (`d_mirror = 2 * d_wall - d_veh`) of an interior confirmed vehicle.
    pub(super) fn rejects_beyond_or_mirror(
        &self,
        s: f64,
        d: f64,
        v_s: f64,
        has_vehicle_box: bool,
        objects: &[TrackedObject],
    ) -> bool {
        if d.abs() < 0.8 {
            return false;
        }
        let side = usize::from(d > 0.0);
        let sign = if side == 0 { -1.0 } else { 1.0 };
        let Some(idx) = Self::bin_index(s) else {
            return false;
        };
        let bin = &self.sides[side][idx];
        if !bin.confirmed() {
            return false;
        }
        // Rule B2b: mirror reflection ghost of an interior vehicle (even if moving!).
        if Self::matches_mirror_of_interior(s, d, v_s, bin.d_wall, side, objects) {
            return true;
        }
        // Rule B2a: beyond-wall track without vision box.
        !has_vehicle_box && d * sign > bin.d_wall * sign + 0.35
    }

    fn matches_mirror_of_interior(
        s: f64,
        d: f64,
        v_s: f64,
        d_wall: f64,
        side: usize,
        objects: &[TrackedObject],
    ) -> bool {
        let sign = if side == 0 { -1.0 } else { 1.0 };
        // Only consider points outside the wall (on the mirror side).
        if d * sign <= d_wall * sign {
            return false;
        }
        objects.iter().any(|v| {
            v.existence_log_odds >= 0.5
                && v.d * sign < d_wall * sign - 0.3
                && (s - v.s).abs() <= 4.5
                && (v_s - v.v_s).abs() <= 3.0
                && (d - (2.0 * d_wall - v.d)).abs() <= 1.2
        })
    }

    /// Diagnostic helper: returns true if any confirmed wall bin lies strictly inside the adjacent
    /// drivable lane (used in tests and replay verification).
    #[cfg(test)]
    pub(super) fn has_wall_at(&self, side: usize, s: f64) -> Option<f64> {
        let idx = Self::bin_index(s)?;
        let bin = &self.sides[side][idx];
        bin.confirmed().then_some(bin.d_wall)
    }
}
