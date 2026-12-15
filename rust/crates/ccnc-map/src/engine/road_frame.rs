//! Maneuver-aware local Frenet road frame in the model's right-positive convention (RoadFrame v2).

use std::f64::consts::PI;

#[cfg(test)]
use super::PathSample;
use super::RoadObservation;
use crate::input::model_v2::{Line, Model, ModelMeta};
use crate::world::PoseAt;

pub(crate) const LANE_WIDTH: f64 = 3.5;
pub(super) const STATIONARY_INNER_LANE_MIN_PROB: f32 = 0.55;
const LANE_WIDTH_MIN: f64 = 2.90;
const LANE_WIDTH_MAX: f64 = 3.85;
const POCKET_WIDTH_FREEZE_M: f64 = 3.95;
const POCKET_TAPER_FREEZE: f64 = 0.06;
const DIVERGE_DELTA_M: f64 = 1.10;

/// Maximum forward tangent angle (75 deg = 5*pi/12 rad) for both measurement and extrapolation.
pub(super) const MAX_TANGENT_RAD: f64 = 5.0 * PI / 12.0;
const COS_MAX_TANGENT: f64 = 0.258_819_045_102_520_74; // cos(75 deg)
/// Maximum additional rotation during extrapolation (30 deg = pi/6 rad).
const MAX_EXTRAP_DELTA_RAD: f64 = PI / 6.0;
const MAX_CURVATURE: f64 = 0.025;

const SIGMA_MAX: f64 = 1.35;
const SIGMA_0: f64 = 0.35;
const MEMORY_MIN_S_VALID: f64 = 25.0;
const MEMORY_MAX_S: f64 = 75.0;
const MEMORY_MAX_TRAVEL_M: f64 = 45.0;
const MEMORY_MAX_HEADING_RAD: f64 = 0.30;
const MEMORY_SEAM_D_MAX: f64 = 1.20;
const MEMORY_SEAM_THETA_MAX: f64 = 0.22;

const LOCK_RECENTER_U: f64 = 0.55;
const LOCK_RELEASE_HOLD_S: f64 = 0.45;
const UNLOCK_BLEND_TAU_S: f64 = 0.60;
const STEADY_BLINKER_HOLD_S: f64 = 3.0;

type Point = (f64, f64);

#[derive(Clone, Copy, Debug)]
struct Segment {
    start: Point,
    tangent: Point,
    length: f64,
    s: f64,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct LaneState {
    pub center_offset: f64,
    pub width: f64,
    pub curvature: f64,
    pub diverging: bool,
}

impl Default for LaneState {
    fn default() -> Self {
        Self {
            center_offset: 0.0,
            width: LANE_WIDTH,
            curvature: 0.0,
            diverging: false,
        }
    }
}

#[derive(Clone, Debug)]
pub(super) struct WorldSpineMemory {
    /// Pure measured world spine points (wx, wy in PoseAt left-positive world coords), up to 75 m.
    pub samples_world: Vec<(f64, f64)>,
    pub saved_pose: PoseAt,
}

#[derive(Clone, Debug)]
pub(super) struct SpineLockState {
    /// Locked road spine in world coordinates (wx, wy in PoseAt left-positive world coords).
    pub locked_world_spine: Vec<(f64, f64)>,
    /// Unblended pure locked world spine for physical ego lateral displacement `u_ego` (#277 0x161).
    pub pure_world_spine: Vec<(f64, f64)>,
    pub locked_curvature: f64,
    pub locked_center_offset: f64,
    pub locked_width: f64,
    pub release_ready_since: Option<f64>,
    pub steady_blinker_since: Option<f64>,
}

#[derive(Clone, Default)]
pub(super) struct RoadFrameMemory {
    pub world_spine: Option<WorldSpineMemory>,
    pub spine_lock: Option<SpineLockState>,
    pub unlock_from_world: Option<Vec<(f64, f64)>>,
    pub unlock_blend_until: f64,
    pub lane_state: LaneState,
    pub prev_center_meas: Option<(f64, f64)>,
}

pub(super) struct RoadBuildInput<'a> {
    pub now: f64,
    pub dt: f64,
    pub speed: f64,
    pub yaw: Option<f64>,
    pub blinkers: [bool; 2],
    pub steering_pressed: bool,
    pub road: Option<RoadObservation<'a>>,
    pub model_pose: PoseAt,
    pub ego: PoseAt,
    pub previous_pose: PoseAt,
    pub previous: Option<(&'a RoadFrame, PoseAt)>,
}

#[derive(Clone)]
pub(super) struct RoadFrame {
    segments: Vec<Segment>,
    origin: f64,
    forward_end: f64,
    s_valid: f64,
    lane_state: LaneState,
    locked: bool,
    locked_ego_u: Option<f64>,
    // Distance, centre offset and width from trustworthy lane pairs.
    lanes: Vec<(f64, f64, f64)>,
}

impl RoadFrame {
    #[cfg(test)]
    pub(super) fn new(
        path: &[Point],
        model: Option<&Model>,
        model_pose: PoseAt,
        ego: PoseAt,
        past: impl Iterator<Item = PoseAt>,
        changing_lanes: bool,
    ) -> Self {
        Self::new_with_previous(path, model, model_pose, ego, past, changing_lanes, None)
    }

    #[cfg(test)]
    pub(super) fn new_with_previous(
        path: &[Point],
        model: Option<&Model>,
        model_pose: PoseAt,
        ego: PoseAt,
        past: impl Iterator<Item = PoseAt>,
        changing_lanes: bool,
        previous: Option<(&Self, PoseAt)>,
    ) -> Self {
        let samples: Vec<PathSample> = path
            .iter()
            .map(|&(x, y)| PathSample {
                x,
                y,
                y_std: SIGMA_0,
            })
            .collect();
        let mut mem = RoadFrameMemory::default();
        if let Some((prev, prev_pose)) = previous {
            mem.lane_state = prev.lane_state;
            if prev.s_valid >= 1.0 {
                let mut ws = Vec::new();
                let limit = prev.s_valid.min(MEMORY_MAX_S);
                let mut s = 0.0;
                while s <= limit {
                    let (px, py) = prev.cartesian(s, 0.0);
                    ws.push(prev_pose.to_world(px, -py));
                    s += 3.0;
                }
                if ws.len() >= 2 {
                    mem.world_spine = Some(WorldSpineMemory {
                        samples_world: ws,
                        saved_pose: prev_pose,
                    });
                }
            }
        }
        let road = RoadObservation {
            time: 0.0,
            path: &samples,
            lines: model,
            road_edge_stds: [f32::INFINITY; 2],
            changing_lanes,
            meta: ModelMeta::default(),
        };
        let (frame, _) = Self::build(
            RoadBuildInput {
                now: 0.0,
                dt: 0.05,
                speed: 0.0,
                yaw: None,
                blinkers: [false; 2],
                steering_pressed: false,
                road: Some(road),
                model_pose,
                ego,
                previous_pose: previous.map_or(ego, |(_, p)| p),
                previous,
            },
            past,
            &mut mem,
        );
        frame
    }

    /// Build maneuver-aware RoadFrame v2. Returns `(frame, co_shift_d)` where `co_shift_d` is
    /// non-zero (`±W`) on the exact tick a `World-Spine Lock` lane crossing recenters the frame.
    pub(super) fn build(
        input: RoadBuildInput<'_>,
        past: impl Iterator<Item = PoseAt>,
        mem: &mut RoadFrameMemory,
    ) -> (Self, f64) {
        let ego = input.ego;
        let model_pose = input.model_pose;
        let dt = input.dt.clamp(0.0, 0.25);
        let speed = input.speed.max(0.0);
        let yaw_abs = input.yaw.map_or(0.0, f64::abs);
        let blinker_on = input.blinkers[0] || input.blinkers[1];
        let meta = input.road.map_or_else(ModelMeta::default, |r| r.meta);
        let model = input.road.and_then(|r| r.lines);
        let path = input.road.map_or(&[][..], |r| r.path);
        let lc_state_on =
            meta.lane_change_state != 0 || input.road.is_some_and(|r| r.changing_lanes);
        let desire_lc_max = meta.desire_lc_prob()[0].max(meta.desire_lc_prob()[1]);
        let desire_turn_max = meta.desire_turn_prob()[0].max(meta.desire_turn_prob()[1]);
        // #277 488--87 safety invariant 1: exclude intersection turns (v < 8.5 m/s && |yaw| > 0.12
        // or turn desire) and clear residual heading/offset state.
        let is_intersection_turn =
            (speed < 8.5 && yaw_abs > 0.12) || meta.is_turn_desire() || desire_turn_max >= 0.45;
        // #277 488--87 safety invariant 2: forbid new World-Spine Lock entry when both inner lane
        // lines are absent (probs[1,2] < 0.50); an already-active lock may persist across lane drop.
        let has_lane_for_lock_entry = model.is_none_or(|m| {
            m.lane_line_probs.get(1).copied().unwrap_or(0.0) >= 0.50
                || m.lane_line_probs.get(2).copied().unwrap_or(0.0) >= 0.50
        });

        let to_ego = |(x, y): Point| {
            let (wx, wy) = model_pose.to_world(x, -y);
            let (ex, ey) = ego.to_ego(wx, wy);
            (ex, -ey)
        };

        // 1. Collect valid measured forward points with yStd filtering and <= 75 deg monotonicity.
        let mut meas_pts: Vec<Point> = vec![(0.0, 0.0)];
        let mut s_valid = 0.0;
        let mut direction: Option<Point> = None;
        for sample in path {
            if !sample.x.is_finite() || !sample.y.is_finite() {
                break;
            }
            let sigma = if sample.y_std.is_finite() && sample.y_std >= 0.0 {
                sample.y_std
            } else {
                SIGMA_0
            };
            if sigma > SIGMA_MAX {
                break;
            }
            let mut pt = to_ego((sample.x, sample.y));
            if pt.0 < 0.35 {
                continue;
            }
            let prev_pt = *meas_pts.last().unwrap();
            let (dx, dy) = (pt.0 - prev_pt.0, pt.1 - prev_pt.1);
            let seg_len = dx.hypot(dy);
            if seg_len <= 0.15 {
                continue;
            }
            // Enforce forward progress |theta_seg| <= 75 deg (dx / ds >= cos(75 deg)) and no fold-back.
            if dx / seg_len < COS_MAX_TANGENT {
                break;
            }
            if direction.is_some_and(|(tx, ty)| dx * tx + dy * ty <= 0.0) {
                break;
            }
            // yStd uncertainty-weighted fusion with previous frame (when unlocked and compatible).
            if mem.spine_lock.is_none() {
                if let Some((prev_frame, prev_pose)) = input.previous {
                    let s_cand = s_valid + seg_len;
                    if !prev_frame.beyond_forecast(s_cand) && sigma > SIGMA_0 {
                        let (px, py) = prev_frame.cartesian(s_cand, 0.0);
                        let (wx, wy) = prev_pose.to_world(px, -py);
                        let (ex, ey) = ego.to_ego(wx, wy);
                        let prev_y = -ey;
                        if (pt.1 - prev_y).abs() <= 1.20 && (pt.0 - ex).abs() <= 2.5 {
                            let w = 1.0 / (1.0 + (sigma / SIGMA_0).powi(2));
                            pt.1 = w * pt.1 + (1.0 - w) * prev_y;
                        }
                    }
                }
            }
            let (dx2, dy2) = (pt.0 - prev_pt.0, pt.1 - prev_pt.1);
            let len2 = dx2.hypot(dy2);
            if len2 <= 0.15 || dx2 / len2 < COS_MAX_TANGENT {
                break;
            }
            direction = Some((dx2, dy2));
            s_valid += len2;
            meas_pts.push(pt);
        }

        // Quick center-offset measurement for unblinkered manual lane crossing trigger.
        let quick_dc = quick_center_offset(model, to_ego);
        let dc_rate = quick_dc.and_then(|dc| {
            mem.prev_center_meas.and_then(|(t_prev, dc_prev)| {
                let d_t = input.now - t_prev;
                (d_t > 0.01 && d_t <= 0.5).then_some((dc - dc_prev) / d_t)
            })
        });
        if let Some(dc) = quick_dc {
            mem.prev_center_meas = Some((input.now, dc));
        }

        // 2. World-Spine Lock state machine (Scenario 1 defense).
        let manual_cross = quick_dc
            .is_some_and(|dc| dc.abs() >= 0.75 && dc_rate.is_some_and(|r| dc.signum() * r >= 0.25));
        let lock_trig = !is_intersection_turn
            && ((speed >= 4.0 && blinker_on)
                || lc_state_on
                || desire_lc_max >= 0.25
                || manual_cross);

        if is_intersection_turn {
            mem.spine_lock = None;
            mem.unlock_from_world = None;
            mem.unlock_blend_until = 0.0;
            mem.world_spine = None;
            mem.prev_center_meas = None;
        } else if lock_trig && has_lane_for_lock_entry && mem.spine_lock.is_none() {
            let locked_world = capture_locked_world_spine(input.previous, &meas_pts, ego);
            if locked_world.len() >= 2 {
                mem.spine_lock = Some(SpineLockState {
                    pure_world_spine: locked_world.clone(),
                    locked_world_spine: locked_world,
                    locked_curvature: mem.lane_state.curvature,
                    locked_center_offset: mem.lane_state.center_offset,
                    locked_width: mem.lane_state.width,
                    release_ready_since: None,
                    steady_blinker_since: None,
                });
            }
        }

        let mut co_shift_d = 0.0;
        let mut locked_active = false;
        let mut locked_ego_u: Option<f64> = None;
        let mut forward_pts: Vec<Point>;
        let mut effective_s_valid = s_valid;

        if let Some(mut lock) = mem.spine_lock.take() {
            // Update locked curvature gently from continuous lane lines (10..35 m) on curved roads;
            // when lane lines are lost (e.g. night), decay stale curvature gently so it cannot drift.
            if let Some(k_line) = continuous_line_curvature(model, to_ego) {
                let alpha = 1.0 - (-dt / 1.2).exp();
                lock.locked_curvature = (lock.locked_curvature
                    + alpha * (k_line - lock.locked_curvature))
                    .clamp(-MAX_CURVATURE, MAX_CURVATURE);
            } else {
                lock.locked_curvature *= (-dt / 1.5).exp();
            }

            // Transform locked world spine and pure unblended world spine into current ego coords.
            let mut ego_locked: Vec<Point> = lock
                .locked_world_spine
                .iter()
                .map(|&(wx, wy)| {
                    let (ex, ey) = ego.to_ego(wx, wy);
                    (ex, -ey)
                })
                .filter(|(x, y)| x.is_finite() && y.is_finite())
                .collect();
            let mut ego_pure: Vec<Point> = lock
                .pure_world_spine
                .iter()
                .map(|&(wx, wy)| {
                    let (ex, ey) = ego.to_ego(wx, wy);
                    (ex, -ey)
                })
                .filter(|(x, y)| x.is_finite() && y.is_finite())
                .collect();

            // Project ego (0, 0) onto pure locked spine to measure physical lateral position u_ego.
            let (_, mut d_ego) = project_polyline(&ego_pure, (0.0, 0.0));
            let lock_w = lock.locked_width.max(LANE_WIDTH_MIN);
            let mut u_ego = (d_ego - lock.locked_center_offset) / lock_w;

            if u_ego.abs() >= LOCK_RECENTER_U {
                let shift = u_ego.signum() * lock.locked_width;
                co_shift_d = shift;
                ego_locked = offset_polyline(&ego_locked, shift);
                ego_pure = offset_polyline(&ego_pure, shift);
                lock.locked_world_spine = ego_locked
                    .iter()
                    .map(|&(ex, ey)| ego.to_world(ex, -ey))
                    .collect();
                lock.pure_world_spine = ego_pure
                    .iter()
                    .map(|&(ex, ey)| ego.to_world(ex, -ey))
                    .collect();
                lock.steady_blinker_since = None;
                d_ego -= shift;
                u_ego = (d_ego - lock.locked_center_offset) / lock_w;
            }

            // Steady blinker without moving, OR when modelV2.position has no S-curve preview:
            // track measured road orientation on `ego_locked` (for 0x162 night-curve projection)
            // while keeping `ego_pure` strictly unblended for #277 0x161 physical u_ego tracking.
            let y_pos_20 = sample_y_at_x(&meas_pts, 20.0);
            let y_pos_25 = sample_y_at_x(&meas_pts, 25.0);
            let y_pos_30 = sample_y_at_x(&meas_pts, 30.0);
            let y_pos_50 = sample_y_at_x(&meas_pts, 50.0);
            let y_lock_25 = sample_y_at_x(&ego_locked, 25.0);
            let no_s_curve = y_pos_20.is_some_and(|yp| yp.abs() <= 0.45)
                && y_pos_30.is_none_or(|yp| yp.abs() <= 0.65)
                && y_pos_50.is_none_or(|yp| yp.abs() <= 1.20);
            if no_s_curve && meas_pts.len() >= 3 {
                blend_polyline_toward(&mut ego_locked, &meas_pts, 0.50);
                lock.locked_world_spine = ego_locked
                    .iter()
                    .map(|&(ex, ey)| ego.to_world(ex, -ey))
                    .collect();
            } else if let (Some(yp), Some(yl)) = (y_pos_25, y_lock_25) {
                let diff = (yp - yl).abs();
                if u_ego.abs() < 0.25 && diff < 0.45 && !input.steering_pressed {
                    let since = *lock.steady_blinker_since.get_or_insert(input.now);
                    if input.now - since >= STEADY_BLINKER_HOLD_S && meas_pts.len() >= 3 {
                        blend_polyline_toward(&mut ego_locked, &meas_pts, 0.08);
                        lock.locked_world_spine = ego_locked
                            .iter()
                            .map(|&(ex, ey)| ego.to_world(ex, -ey))
                            .collect();
                    }
                } else if diff > 0.65 {
                    lock.steady_blinker_since = None;
                }
            }

            // Ensure both locked spines extend forward to at least 75 m in ego frame.
            let trimmed = trim_and_extend_locked(&ego_locked, lock.locked_curvature, 75.0);
            lock.locked_world_spine = trimmed
                .iter()
                .map(|&(ex, ey)| ego.to_world(ex, -ey))
                .collect();
            let trimmed_pure = trim_and_extend_locked(&ego_pure, lock.locked_curvature, 75.0);
            lock.pure_world_spine = trimmed_pure
                .iter()
                .map(|&(ex, ey)| ego.to_world(ex, -ey))
                .collect();

            // Check release hysteresis: release after 0.45 s once blinker/LC are off and converged,
            // or unconditionally after 0.90 s with blinker/LC off so lock can never stay stuck.
            let can_release = !blinker_on && !lc_state_on && desire_lc_max < 0.10;
            let converged = {
                let y_mid_20 = lane_mid_at_x(model, to_ego, 20.0);
                match (y_pos_20, y_mid_20) {
                    (Some(yp), Some(ym)) => (yp - ym).abs() <= 0.45,
                    _ => y_pos_20.is_some_and(|yp| yp.abs() <= 0.45) || u_ego.abs() <= 0.25,
                }
            };
            let should_release = if can_release {
                let since = *lock.release_ready_since.get_or_insert(input.now);
                let held = input.now - since;
                (converged && held >= LOCK_RELEASE_HOLD_S) || held >= 0.90
            } else {
                lock.release_ready_since = None;
                false
            };

            forward_pts = reanchor_to_origin(&trimmed);
            effective_s_valid = polyline_length(&forward_pts);

            if should_release {
                mem.unlock_from_world = Some(lock.locked_world_spine);
                mem.unlock_blend_until = input.now + UNLOCK_BLEND_TAU_S;
                mem.spine_lock = None;
                locked_active = false;
            } else {
                mem.spine_lock = Some(lock);
                locked_active = true;
                locked_ego_u = Some(u_ego);
            }
        } else {
            // Unlocked: start from measured points and optionally stitch compatible WorldSpineMemory.
            forward_pts = meas_pts.clone();

            if s_valid < MEMORY_MAX_S {
                if let Some(ws) = mem.world_spine.as_ref() {
                    let heading_diff = angle_diff(ego.heading, ws.saved_pose.heading).abs();
                    let travel_dist = (ego.s - ws.saved_pose.s).max(0.0);
                    let turn_intent = meta.is_turn_desire()
                        || desire_turn_max >= 0.45
                        || (speed < 7.0 && blinker_on && yaw_abs > 0.06);

                    let mut compatible = heading_diff <= MEMORY_MAX_HEADING_RAD
                        && travel_dist <= MEMORY_MAX_TRAVEL_M
                        && !turn_intent;

                    let mem_ego: Vec<Point> = if compatible {
                        ws.samples_world
                            .iter()
                            .map(|&(wx, wy)| {
                                let (ex, ey) = ego.to_ego(wx, wy);
                                (ex, -ey)
                            })
                            .filter(|(x, y)| x.is_finite() && y.is_finite())
                            .collect()
                    } else {
                        Vec::new()
                    };

                    if compatible && mem_ego.len() >= 2 && s_valid >= 5.0 {
                        let meas_end = *forward_pts.last().unwrap();
                        let (s_mem_j, d_seam) = project_polyline(&mem_ego, meas_end);
                        let theta_meas = end_tangent_angle(&forward_pts);
                        let theta_mem = tangent_angle_at_s(&mem_ego, s_mem_j);
                        let d_theta = angle_diff(theta_meas, theta_mem).abs();
                        if d_seam.abs() > MEMORY_SEAM_D_MAX || d_theta > MEMORY_SEAM_THETA_MAX {
                            compatible = false;
                        }
                    }

                    if compatible && mem_ego.len() >= 2 {
                        // C1-compatible stitch for points beyond s_valid.
                        let last_meas = *forward_pts.last().unwrap();
                        let (s_join, _) = project_polyline(&mem_ego, last_meas);
                        let mut acc = 0.0;
                        let mut prev_m = mem_ego[0];
                        for &pt in mem_ego.iter().skip(1) {
                            let seg_l = (pt.0 - prev_m.0).hypot(pt.1 - prev_m.1);
                            acc += seg_l;
                            prev_m = pt;
                            if acc <= s_join + 0.5 {
                                continue;
                            }
                            let last = *forward_pts.last().unwrap();
                            let (dx, dy) = (pt.0 - last.0, pt.1 - last.1);
                            let l = dx.hypot(dy);
                            if l < 0.25 || dx / l < COS_MAX_TANGENT {
                                continue;
                            }
                            forward_pts.push(pt);
                            if polyline_length(&forward_pts) >= MEMORY_MAX_S {
                                break;
                            }
                        }
                    } else if !compatible {
                        // Discard stale incompatible spine memory immediately (Scenario 4).
                        mem.world_spine = None;
                    }
                }
            }

            // Non-recursive update of WorldSpineMemory from pure measured spine only.
            if s_valid >= MEMORY_MIN_S_VALID && yaw_abs <= 0.15 {
                let mut ws_pts = Vec::with_capacity(meas_pts.len());
                let mut acc = 0.0;
                let mut prev = meas_pts[0];
                ws_pts.push(ego.to_world(prev.0, -prev.1));
                for &pt in meas_pts.iter().skip(1) {
                    acc += (pt.0 - prev.0).hypot(pt.1 - prev.1);
                    ws_pts.push(ego.to_world(pt.0, -pt.1));
                    prev = pt;
                    if acc >= MEMORY_MAX_S {
                        break;
                    }
                }
                if ws_pts.len() >= 2 {
                    mem.world_spine = Some(WorldSpineMemory {
                        samples_world: ws_pts,
                        saved_pose: ego,
                    });
                }
            }
        }

        // Post-unlock smooth exponential blending from locked world spine to measured spine.
        if !locked_active && input.now < mem.unlock_blend_until {
            if let Some(ref world_pts) = mem.unlock_from_world {
                let remain = (mem.unlock_blend_until - input.now).max(0.0);
                let weight_old = (remain / UNLOCK_BLEND_TAU_S).clamp(0.0, 1.0);
                let old_ego: Vec<Point> = world_pts
                    .iter()
                    .map(|&(wx, wy)| {
                        let (ex, ey) = ego.to_ego(wx, wy);
                        (ex, -ey)
                    })
                    .collect();
                blend_polyline_toward(&mut forward_pts, &old_ego, weight_old);
            }
        } else if !locked_active {
            mem.unlock_from_world = None;
        }

        // 3. Step 3: Constant-curvature decaying arc extrapolation with |theta| <= 75 deg hard cap.
        let s_end = polyline_length(&forward_pts);
        let kappa_yaw = input
            .yaw
            .filter(|_| !locked_active)
            .map(|y| -y / speed.max(1.5));

        let kappa_ext = if locked_active {
            mem.spine_lock
                .as_ref()
                .map_or(0.0, |l| l.locked_curvature)
                .clamp(-MAX_CURVATURE, MAX_CURVATURE)
        } else if s_end >= 6.0 {
            let s0 = (s_end - 20.0).max(4.0).min(s_end - 2.0);
            let s1 = 0.5 * (s0 + s_end);
            let p0 = sample_polyline_at_s(&forward_pts, s0);
            let p1 = sample_polyline_at_s(&forward_pts, s1);
            let p2 = *forward_pts.last().unwrap();
            let k_path = circumcircle_curvature(p0, p1, p2).unwrap_or(0.0);
            let k_comb = if speed >= 3.0 {
                if let Some(ky) = kappa_yaw {
                    0.7 * k_path + 0.3 * ky
                } else {
                    k_path
                }
            } else {
                k_path
            };
            k_comb.clamp(-MAX_CURVATURE, MAX_CURVATURE)
        } else if speed >= 0.8 {
            kappa_yaw
                .unwrap_or(0.0)
                .clamp(-MAX_CURVATURE, MAX_CURVATURE)
        } else {
            0.0
        };

        let l_kappa = (0.45 / (kappa_ext.abs() + 0.002)).min(55.0);
        let s_max = (s_end + (0.65 / (kappa_ext.abs() + 0.004)).min(65.0)).clamp(35.0, 120.0);

        // If forward_pts only has origin (no valid path and no memory), start along (1, 0).
        let theta_0 = if forward_pts.len() >= 2 {
            end_tangent_angle(&forward_pts).clamp(-MAX_TANGENT_RAD, MAX_TANGENT_RAD)
        } else {
            0.0
        };
        let theta_min = (-MAX_TANGENT_RAD).max(theta_0 - MAX_EXTRAP_DELTA_RAD);
        let theta_max = MAX_TANGENT_RAD.min(theta_0 + MAX_EXTRAP_DELTA_RAD);

        let mut extrap_pts = forward_pts.clone();
        let mut s_cur = s_end;
        let mut theta = theta_0;
        let mut pos = *extrap_pts.last().unwrap();
        let step_ds = 4.0;
        while s_cur < s_max {
            let ds = (s_max - s_cur).min(step_ds);
            let k_s = kappa_ext * (-(s_cur - s_end) / l_kappa).exp();
            let theta_next = (theta + k_s * ds).clamp(theta_min, theta_max);
            let theta_mid = 0.5 * (theta + theta_next);
            pos = (pos.0 + ds * theta_mid.cos(), pos.1 + ds * theta_mid.sin());
            extrap_pts.push(pos);
            theta = theta_next;
            s_cur += ds;
        }

        // Prepend past ego poses behind origin.
        let mut all_points: Vec<Point> = past
            .map(|p| {
                let (x, y) = ego.to_ego(p.x, p.y);
                (x, -y)
            })
            .filter(|(x, y)| x.is_finite() && y.is_finite())
            .collect();
        all_points.extend(extrap_pts);

        // Build segment list.
        let mut s = 0.0;
        let mut segments = Vec::with_capacity(all_points.len());
        for p in all_points.windows(2) {
            let (dx, dy) = (p[1].0 - p[0].0, p[1].1 - p[0].1);
            let length = dx.hypot(dy);
            if length < 0.01 {
                continue;
            }
            segments.push(Segment {
                start: p[0],
                tangent: (dx / length, dy / length),
                length,
                s,
            });
            s += length;
        }
        if segments.is_empty() {
            segments.push(Segment {
                start: (0.0, 0.0),
                tangent: (1.0, 0.0),
                length: 35.0,
                s: 0.0,
            });
            s = 35.0;
        }
        // Final unbounded ray continues along saturated tangent (NO (1, 0) straight reset!).
        let last = *segments.last().unwrap();
        let end_pt = (
            last.start.0 + last.length * last.tangent.0,
            last.start.1 + last.length * last.tangent.1,
        );
        let final_theta = last
            .tangent
            .1
            .atan2(last.tangent.0)
            .clamp(-MAX_TANGENT_RAD, MAX_TANGENT_RAD);
        segments.push(Segment {
            start: end_pt,
            tangent: (final_theta.cos(), final_theta.sin()),
            length: 0.0,
            s,
        });

        let mut frame = Self {
            segments,
            origin: 0.0,
            forward_end: 0.0,
            s_valid: effective_s_valid,
            lane_state: mem.lane_state,
            locked: locked_active,
            locked_ego_u,
            lanes: Vec::new(),
        };
        frame.origin = frame.project(0.0, 0.0).0;
        frame.forward_end = frame.origin + s_end;

        // 4. Step 4: LaneState with IC/JC Single-Anchor width protection & neutral relaxation.
        mem.lane_state.curvature = (mem.lane_state.curvature
            + 0.25 * (kappa_ext - mem.lane_state.curvature))
            .clamp(-MAX_CURVATURE, MAX_CURVATURE);

        let ds_ego = (ego.s - input.previous_pose.s).max(0.0);
        update_lane_state(
            &mut frame,
            &mut mem.lane_state,
            model,
            to_ego,
            lc_state_on || blinker_on,
            ds_ego,
            input.previous,
            ego,
        );
        frame.lane_state = mem.lane_state;
        if locked_active && (lc_state_on || blinker_on) {
            // While actively changing lanes with World-Spine Lock reanchored at ego (0, 0),
            // do not subtract stale pre-LC center offset from ego-anchored d.
            frame.lane_state.center_offset = 0.0;
        }

        (frame, co_shift_d)
    }

    pub(super) fn curvature(&self) -> f64 {
        self.lane_state.curvature
    }

    pub(super) fn is_diverging(&self) -> bool {
        self.lane_state.diverging
    }

    pub(super) fn lane_width(&self) -> f64 {
        self.lane_state.width
    }

    pub(super) fn center_offset(&self) -> f64 {
        self.lane_state.center_offset
    }

    pub(super) fn s_valid(&self) -> f64 {
        self.s_valid
    }

    pub(super) fn is_locked(&self) -> bool {
        self.locked
    }

    #[cfg(test)]
    pub(super) fn max_abs_tangent_rad(&self) -> f64 {
        self.segments
            .iter()
            .filter(|seg| seg.s + seg.length >= self.origin)
            .map(|seg| seg.tangent.1.atan2(seg.tangent.0).abs())
            .fold(0.0_f64, f64::max)
    }

    pub(super) fn ego_lane_coord(&self) -> f64 {
        self.locked_ego_u.unwrap_or_else(|| self.lane_u(0.0, 0.0))
    }

    pub(super) fn project(&self, x: f64, y: f64) -> (f64, f64) {
        self.project_in(x, y, f64::NEG_INFINITY, f64::INFINITY)
    }

    pub(super) fn project_near(&self, x: f64, y: f64, s: f64, radius: f64) -> (f64, f64) {
        self.project_in(x, y, s - radius, s + radius)
    }

    fn project_in(&self, x: f64, y: f64, min_s: f64, max_s: f64) -> (f64, f64) {
        let (mut best, mut road) = (f64::INFINITY, (x, y));
        for (i, seg) in self.segments.iter().enumerate() {
            let (tx, ty) = seg.tangent;
            let (dx, dy) = (x - seg.start.0, y - seg.start.1);
            let start = seg.s - self.origin;
            let lo = if i == 0 {
                min_s - start
            } else {
                (min_s - start).max(0.0)
            };
            let end = if i + 1 == self.segments.len() {
                f64::INFINITY
            } else {
                seg.length
            };
            let hi = (max_s - start).min(end);
            if lo > hi {
                continue;
            }
            let along = (dx * tx + dy * ty).clamp(lo, hi);
            let error = (dx - along * tx).powi(2) + (dy - along * ty).powi(2);
            if error < best {
                best = error;
                road = (seg.s + along - self.origin, dy * tx - dx * ty);
            }
        }
        road
    }

    fn segment(&self, s: f64) -> &Segment {
        let i = self.segments.partition_point(|p| p.s <= s + self.origin);
        &self.segments[i.saturating_sub(1)]
    }

    pub(super) fn cartesian(&self, s: f64, d: f64) -> Point {
        let seg = self.segment(s);
        let (tx, ty) = seg.tangent;
        let along = s + self.origin - seg.s;
        (
            seg.start.0 + along * tx - d * ty,
            seg.start.1 + along * ty + d * tx,
        )
    }

    pub(super) fn beyond_forecast(&self, s: f64) -> bool {
        s + self.origin > self.forward_end
    }

    pub(super) fn disagrees(&self, old: &Self, past: PoseAt, ego: PoseAt) -> bool {
        if self.locked || old.locked {
            return false;
        }
        [12.0, 24.0, 36.0, 48.0].into_iter().any(|s| {
            if old.beyond_forecast(s) {
                return false;
            }
            let (x, y) = old.cartesian(s, 0.0);
            let (wx, wy) = past.to_world(x, -y);
            let (x, y) = ego.to_ego(wx, wy);
            let (new_s, d) = self.project(x, -y);
            !self.beyond_forecast(new_s) && d.abs() > 1.0 + 0.035 * s
        })
    }

    pub(super) fn advance(mut self, past: PoseAt, ego: PoseAt) -> Self {
        let (sin, cos) = (past.heading - ego.heading).sin_cos();
        for seg in &mut self.segments {
            let (wx, wy) = past.to_world(seg.start.0, -seg.start.1);
            let (ex, ey) = ego.to_ego(wx, wy);
            seg.start = (ex, -ey);
            let (tx, ty) = seg.tangent;
            seg.tangent = (cos * tx + sin * ty, cos * ty - sin * tx);
        }
        let shift = self.project(0.0, 0.0).0;
        self.origin += shift;
        for (sample, _, _) in &mut self.lanes {
            *sample -= shift;
        }
        self
    }

    fn lane_geometry(&self, s: f64) -> (f64, f64) {
        if self.lanes.is_empty() {
            return (
                self.lane_state.center_offset,
                0.5 * (self.lane_state.width + LANE_WIDTH),
            );
        }
        let mut weights = 0.0;
        let (mut offset, mut width_delta) = (0.0, 0.0);
        for &(sample, centre, width) in &self.lanes {
            let weight = (1.0 - (s - sample).abs() / 12.0).max(0.0);
            offset += weight * centre;
            width_delta += weight * (width - self.lane_state.width);
            weights += weight;
        }
        if weights <= 1e-6 {
            return (self.lane_state.center_offset, self.lane_state.width);
        }
        let norm = weights.max(1.0);
        let blended_offset =
            (offset + (1.0 - weights.min(1.0)) * self.lane_state.center_offset) / norm;
        let blended_width =
            (self.lane_state.width + width_delta / norm).clamp(LANE_WIDTH_MIN, LANE_WIDTH_MAX);
        (blended_offset, blended_width)
    }

    pub(super) fn lane_u(&self, s: f64, d: f64) -> f64 {
        let (offset, width) = self.lane_geometry(s);
        (d - offset) / width
    }

    pub(super) fn lane_center(&self, s: f64, lane: f64) -> f64 {
        let (offset, width) = self.lane_geometry(s);
        offset + lane * width
    }
}

#[allow(clippy::too_many_arguments)]
fn update_lane_state(
    frame: &mut RoadFrame,
    state: &mut LaneState,
    model: Option<&Model>,
    to_ego: impl Fn(Point) -> Point,
    locked_or_changing: bool,
    ds_ego: f64,
    previous: Option<(&RoadFrame, PoseAt)>,
    ego: PoseAt,
) {
    state.diverging = false;
    if locked_or_changing {
        return;
    }

    let mut had_line_evidence = false;

    if let Some(model) = model.filter(|m| m.lane_lines.len() >= 3 && m.lane_line_probs.len() >= 3) {
        let p_left = f64::from(model.lane_line_probs[1]);
        let p_right = f64::from(model.lane_line_probs[2]);
        let left = &model.lane_lines[1];
        let right = &model.lane_lines[2];

        // Check taper slope ∂W/∂x and pocket width W_meas > 3.95 m.
        let w_10 = line_y(left, 10.0)
            .zip(line_y(right, 10.0))
            .map(|(yl, yr)| yr - yl);
        let w_25 = line_y(left, 25.0)
            .zip(line_y(right, 25.0))
            .map(|(yl, yr)| yr - yl);
        let taper_slope = w_10.zip(w_25).map_or(0.0, |(a, b)| (b - a) / 15.0);
        let w_near = w_10.or(w_25).unwrap_or(state.width);
        let pocket_split = w_near > POCKET_WIDTH_FREEZE_M || taper_slope > POCKET_TAPER_FREEZE;

        if p_left >= 0.70 && p_right >= 0.70 && !pocket_split {
            let mut sum_off = 0.0;
            let mut sum_w = 0.0;
            let mut count = 0.0;
            for x in [5.0, 10.0, 15.0, 20.0, 25.0, 30.0] {
                let (Some(yl), Some(yr)) = (line_y(left, x), line_y(right, x)) else {
                    continue;
                };
                let l = to_ego((x, yl));
                let r = to_ego((x, yr));
                let (sl, dl) = frame.project(l.0, l.1);
                let (sr, dr) = frame.project(r.0, r.1);
                let w = dr - dl;
                let off = 0.5 * (dr + dl);
                if (LANE_WIDTH_MIN..=POCKET_WIDTH_FREEZE_M).contains(&w)
                    && off.abs() <= 0.55
                    && (sl - sr).abs() <= 2.8
                {
                    let w_clamped = w.clamp(LANE_WIDTH_MIN, LANE_WIDTH_MAX);
                    frame.lanes.push((0.5 * (sl + sr), off, w_clamped));
                    sum_off += off;
                    sum_w += w_clamped;
                    count += 1.0;
                }
            }
            if count > 0.0 {
                had_line_evidence = true;
                let mean_off = (sum_off / count).clamp(-0.55, 0.55);
                let mean_w = (sum_w / count).clamp(LANE_WIDTH_MIN, LANE_WIDTH_MAX);
                state.center_offset += 0.25 * (mean_off - state.center_offset);
                state.width = (state.width + 0.15 * (mean_w - state.width))
                    .clamp(LANE_WIDTH_MIN, LANE_WIDTH_MAX);
            }
        } else if pocket_split && (p_left >= 0.60 || p_right >= 0.60) {
            // Single Anchor Line mode for IC/JC split/merge pockets (W_meas > 3.95 m or taper > 0.06):
            // width is frozen (alpha_W = 0), only center_offset updates from the closer anchor line.
            let expected_left = state.center_offset - 0.5 * state.width;
            let expected_right = state.center_offset + 0.5 * state.width;

            let cand_left = (p_left >= 0.60)
                .then(|| {
                    line_y(left, 10.0).map(|yl| {
                        let pt = to_ego((10.0, yl));
                        let (_, dl) = frame.project(pt.0, pt.1);
                        ((dl - expected_left).abs(), dl + 0.5 * state.width, left)
                    })
                })
                .flatten();
            let cand_right = (p_right >= 0.60)
                .then(|| {
                    line_y(right, 10.0).map(|yr| {
                        let pt = to_ego((10.0, yr));
                        let (_, dr) = frame.project(pt.0, pt.1);
                        ((dr - expected_right).abs(), dr - 0.5 * state.width, right)
                    })
                })
                .flatten();

            let chosen = match (cand_left, cand_right) {
                (Some(l), Some(r)) => {
                    if l.0 <= r.0 {
                        Some((l.1, l.2, -1.0))
                    } else {
                        Some((r.1, r.2, 1.0))
                    }
                }
                (Some(l), None) => Some((l.1, l.2, -1.0)),
                (None, Some(r)) => Some((r.1, r.2, 1.0)),
                (None, None) => None,
            };

            if let Some((delta_meas, anchor_line, anchor_sign)) = chosen {
                had_line_evidence = true;
                let clamped = delta_meas.clamp(-0.55, 0.55);
                state.center_offset += 0.20 * (clamped - state.center_offset);

                // Divergence detection at 25 m: |y_pos(25m) - y_anchor_center(25m)| > 1.10 m.
                if let Some(ya) = line_y(anchor_line, 25.0) {
                    let pt = to_ego((25.0, ya));
                    let (_, d_anchor_25) = frame.project(pt.0, pt.1);
                    let anchor_center_25 = d_anchor_25 - anchor_sign * 0.5 * state.width;
                    if anchor_center_25.abs() > DIVERGE_DELTA_M {
                        state.diverging = true;
                    }
                }
            }
        }
    }

    if !had_line_evidence {
        // Missing-lane neutral relaxation while driving; frozen while stopped.
        if ds_ego >= 0.02 {
            state.center_offset *= (-ds_ego / 60.0).exp();
            state.width = (LANE_WIDTH + (state.width - LANE_WIDTH) * (-ds_ego / 150.0).exp())
                .clamp(LANE_WIDTH_MIN, LANE_WIDTH_MAX);
        }
        // Carry forward local lane samples briefly when stopped.
        if let Some((prev, prev_pose)) = previous {
            let shift = (ego.s - prev_pose.s).max(0.0);
            for &(sample, offset, width) in &prev.lanes {
                let shifted = sample - shift;
                if (-5.0..=35.0).contains(&shifted) {
                    frame.lanes.push((shifted, offset, width));
                }
            }
        }
    }
}

fn quick_center_offset(model: Option<&Model>, to_ego: impl Fn(Point) -> Point) -> Option<f64> {
    let m = model?;
    if m.lane_lines.len() < 3 || m.lane_line_probs.len() < 3 {
        return None;
    }
    if m.lane_line_probs[1] < 0.55 || m.lane_line_probs[2] < 0.55 {
        return None;
    }
    let yl = line_y(&m.lane_lines[1], 10.0)?;
    let yr = line_y(&m.lane_lines[2], 10.0)?;
    let l = to_ego((10.0, yl));
    let r = to_ego((10.0, yr));
    let w = r.1 - l.1;
    (LANE_WIDTH_MIN..=4.5)
        .contains(&w)
        .then_some(0.5 * (l.1 + r.1))
}

fn lane_mid_at_x(model: Option<&Model>, to_ego: impl Fn(Point) -> Point, x: f64) -> Option<f64> {
    let m = model?;
    if m.lane_lines.len() < 3 || m.lane_line_probs.len() < 3 {
        return None;
    }
    if m.lane_line_probs[1] < 0.55 || m.lane_line_probs[2] < 0.55 {
        return None;
    }
    let yl = line_y(&m.lane_lines[1], x)?;
    let yr = line_y(&m.lane_lines[2], x)?;
    let l = to_ego((x, yl));
    let r = to_ego((x, yr));
    Some(0.5 * (l.1 + r.1))
}

fn continuous_line_curvature(
    model: Option<&Model>,
    to_ego: impl Fn(Point) -> Point,
) -> Option<f64> {
    let m = model?;
    if m.lane_lines.len() < 3 || m.lane_line_probs.len() < 3 {
        return None;
    }
    let mut sum = 0.0;
    let mut n = 0.0;
    for idx in [1usize, 2usize] {
        if m.lane_line_probs[idx] >= 0.65 {
            if let (Some(y0), Some(y1), Some(y2)) = (
                line_y(&m.lane_lines[idx], 10.0),
                line_y(&m.lane_lines[idx], 22.5),
                line_y(&m.lane_lines[idx], 35.0),
            ) {
                let p0 = to_ego((10.0, y0));
                let p1 = to_ego((22.5, y1));
                let p2 = to_ego((35.0, y2));
                if let Some(k) = circumcircle_curvature(p0, p1, p2) {
                    sum += k;
                    n += 1.0;
                }
            }
        }
    }
    (n > 0.0).then_some(sum / n)
}

fn capture_locked_world_spine(
    previous: Option<(&RoadFrame, PoseAt)>,
    meas_pts: &[Point],
    ego: PoseAt,
) -> Vec<(f64, f64)> {
    if let Some((prev, prev_pose)) = previous {
        let mut pts = Vec::with_capacity(28);
        let mut s = -6.0;
        while s <= 75.0 {
            let (px, py) = prev.cartesian(s, 0.0);
            pts.push(prev_pose.to_world(px, -py));
            s += 3.0;
        }
        return pts;
    }
    meas_pts
        .iter()
        .map(|&(ex, ey)| ego.to_world(ex, -ey))
        .collect()
}

fn project_polyline(pts: &[Point], target: Point) -> (f64, f64) {
    if pts.len() < 2 {
        return (target.0, target.1);
    }
    let mut best = f64::INFINITY;
    let mut out = (target.0, target.1);
    let mut s_acc = 0.0;
    for w in pts.windows(2) {
        let (dx, dy) = (w[1].0 - w[0].0, w[1].1 - w[0].1);
        let len = dx.hypot(dy);
        if len < 1e-6 {
            continue;
        }
        let (tx, ty) = (dx / len, dy / len);
        let (px, py) = (target.0 - w[0].0, target.1 - w[0].1);
        let along = (px * tx + py * ty).clamp(0.0, len);
        let err = (px - along * tx).powi(2) + (py - along * ty).powi(2);
        if err < best {
            best = err;
            out = (s_acc + along, py * tx - px * ty);
        }
        s_acc += len;
    }
    out
}

fn offset_polyline(pts: &[Point], shift_d: f64) -> Vec<Point> {
    if pts.len() < 2 {
        return pts.to_vec();
    }
    let mut out = Vec::with_capacity(pts.len());
    for i in 0..pts.len() {
        let (tx, ty) = if i == 0 {
            unit_dir(pts[0], pts[1])
        } else if i + 1 == pts.len() {
            unit_dir(pts[i - 1], pts[i])
        } else {
            unit_dir(pts[i - 1], pts[i + 1])
        };
        // Right normal of (tx, ty) in right-positive y coordinates is (-ty, tx).
        out.push((pts[i].0 - shift_d * ty, pts[i].1 + shift_d * tx));
    }
    out
}

fn trim_and_extend_locked(pts: &[Point], kappa: f64, min_forward_s: f64) -> Vec<Point> {
    let mut kept: Vec<Point> = pts
        .iter()
        .copied()
        .filter(|&(x, y)| x >= -15.0 && x.is_finite() && y.is_finite())
        .collect();
    if kept.len() < 2 {
        kept = vec![(0.0, 0.0), (10.0, 0.0)];
    }
    let mut s_fwd = kept.last().map_or(0.0, |p| p.0.max(0.0));
    let mut theta = end_tangent_angle(&kept).clamp(-MAX_TANGENT_RAD, MAX_TANGENT_RAD);
    let mut pos = *kept.last().unwrap();
    let step = 4.0;
    while s_fwd < min_forward_s {
        let theta_next = (theta + kappa * step).clamp(-MAX_TANGENT_RAD, MAX_TANGENT_RAD);
        let mid = 0.5 * (theta + theta_next);
        pos = (pos.0 + step * mid.cos(), pos.1 + step * mid.sin());
        kept.push(pos);
        theta = theta_next;
        s_fwd += step;
    }
    kept
}

fn reanchor_to_origin(pts: &[Point]) -> Vec<Point> {
    if pts.len() < 2 {
        return vec![(0.0, 0.0)];
    }
    // Keep locked road heading & curvature while anchoring s=0 at ego (0, 0) so ego's actual
    // lateral displacement across the lane line reflects naturally in d without S-curve preview whip.
    let mut out = Vec::with_capacity(pts.len());
    let mut origin_y = 0.0;
    let mut started = false;
    for w in pts.windows(2) {
        if !started && w[1].0 >= 0.0 {
            if w[0].0 < 0.0 {
                let t = (-w[0].0 / (w[1].0 - w[0].0).max(1e-6)).clamp(0.0, 1.0);
                origin_y = w[0].1 + t * (w[1].1 - w[0].1);
                out.push((0.0, 0.0));
            } else {
                origin_y = w[0].1;
                out.push((0.0, 0.0));
                if w[0].0 > 0.15 {
                    out.push((w[0].0, 0.0));
                }
            }
            out.push((w[1].0, w[1].1 - origin_y));
            started = true;
        } else if started {
            out.push((w[1].0, w[1].1 - origin_y));
        }
    }
    if out.len() < 2 {
        vec![(0.0, 0.0), (10.0, 0.0)]
    } else {
        out
    }
}

fn blend_polyline_toward(dst: &mut [Point], target: &[Point], alpha: f64) {
    if target.len() < 2 || alpha <= 0.0 {
        return;
    }
    for pt in dst.iter_mut() {
        if pt.0 < 0.5 {
            continue;
        }
        if let Some(ty) = sample_y_at_x(target, pt.0) {
            pt.1 += alpha * (ty - pt.1);
        }
    }
}

fn sample_y_at_x(pts: &[Point], x: f64) -> Option<f64> {
    if pts.len() < 2 {
        return None;
    }
    for w in pts.windows(2) {
        if w[0].0 <= x && x <= w[1].0 && (w[1].0 - w[0].0) > 1e-6 {
            let t = (x - w[0].0) / (w[1].0 - w[0].0);
            return Some(w[0].1 + t * (w[1].1 - w[0].1));
        }
    }
    None
}

fn polyline_length(pts: &[Point]) -> f64 {
    pts.windows(2)
        .map(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1))
        .sum()
}

fn sample_polyline_at_s(pts: &[Point], target_s: f64) -> Point {
    if pts.is_empty() {
        return (0.0, 0.0);
    }
    let mut acc = 0.0;
    for w in pts.windows(2) {
        let len = (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1);
        if len > 1e-9 && acc + len >= target_s {
            let t = ((target_s - acc) / len).clamp(0.0, 1.0);
            return (
                w[0].0 + t * (w[1].0 - w[0].0),
                w[0].1 + t * (w[1].1 - w[0].1),
            );
        }
        acc += len;
    }
    *pts.last().unwrap()
}

fn tangent_angle_at_s(pts: &[Point], target_s: f64) -> f64 {
    if pts.len() < 2 {
        return 0.0;
    }
    let mut acc = 0.0;
    for w in pts.windows(2) {
        let (dx, dy) = (w[1].0 - w[0].0, w[1].1 - w[0].1);
        let len = dx.hypot(dy);
        if len > 1e-6 && acc + len >= target_s {
            return dy.atan2(dx);
        }
        acc += len;
    }
    end_tangent_angle(pts)
}

fn end_tangent_angle(pts: &[Point]) -> f64 {
    if pts.len() < 2 {
        return 0.0;
    }
    let b = pts[pts.len() - 1];
    let a = pts[pts.len() - 2];
    (b.1 - a.1).atan2(b.0 - a.0)
}

fn unit_dir(a: Point, b: Point) -> Point {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let len = dx.hypot(dy);
    if len > 1e-6 {
        (dx / len, dy / len)
    } else {
        (1.0, 0.0)
    }
}

/// Signed circumcircle curvature (right-turn positive in right-positive y coordinates).
fn circumcircle_curvature(p0: Point, p1: Point, p2: Point) -> Option<f64> {
    let a = (p1.0 - p0.0).hypot(p1.1 - p0.1);
    let b = (p2.0 - p1.0).hypot(p2.1 - p1.1);
    let c = (p2.0 - p0.0).hypot(p2.1 - p0.1);
    let denom = a * b * c;
    if !denom.is_finite() || denom < 1e-3 {
        return None;
    }
    let cross = (p1.0 - p0.0) * (p2.1 - p0.1) - (p1.1 - p0.1) * (p2.0 - p0.0);
    let k = 2.0 * cross / denom;
    k.is_finite().then_some(k)
}

fn angle_diff(a: f64, b: f64) -> f64 {
    let mut d = (a - b) % (2.0 * PI);
    if d > PI {
        d -= 2.0 * PI;
    } else if d < -PI {
        d += 2.0 * PI;
    }
    d
}

pub(super) fn line_y(line: &Line, x: f64) -> Option<f64> {
    if line.x.len() != line.y.len() || line.x.len() < 2 {
        return None;
    }
    let i = line.x.partition_point(|v| f64::from(*v) < x);
    let (&hi, &right) = (line.x.get(i)?, line.y.get(i)?);
    let (&lo, &left) = (line.x.get(i.checked_sub(1)?)?, line.y.get(i - 1)?);
    if !(lo < hi && f64::from(lo) <= x && x <= f64::from(hi)) {
        return None;
    }
    Some(f64::from(left) + (x - f64::from(lo)) / f64::from(hi - lo) * f64::from(right - left))
}

pub(super) struct CornerLane<'a> {
    pub road: RoadObservation<'a>,
    pub model_pose: PoseAt,
    pub ego: PoseAt,
    /// Right-positive curvature from live ego rotation.
    pub curvature: f64,
}

impl CornerLane<'_> {
    fn in_model_frame(&self, (x, y): Point) -> Point {
        let (wx, wy) = self.ego.to_world(x, -y);
        let (x, y) = self.model_pose.to_ego(wx, wy);
        (x, -y)
    }

    fn boundary(&self, index: usize, x: f64, confidence: f32) -> Option<f64> {
        let model = self.road.lines?;
        if *model.lane_line_probs.get(index)? < confidence {
            return None;
        }
        line_y(model.lane_lines.get(index)?, x)
    }

    fn model_lane_u(&self, (x, y): Point) -> Option<f64> {
        let (x, y) = self.in_model_frame((x, y));
        let left = self.boundary(1, x, 0.75)?;
        let right = self.boundary(2, x, 0.75)?;
        let width = right - left;
        (2.8..=4.5)
            .contains(&width)
            .then(|| (y - (left + right) / 2.) / width)
    }

    pub fn same_lane_ahead(&self, lead: Point, far: Point, lead_u: f64, side_u: f64) -> bool {
        let (lx, ly) = lead;
        let (x, y) = far;
        if !(4. ..=32.).contains(&(x - lx)) || !(0.16..=0.85).contains(&(self.curvature * x).abs())
        {
            return false;
        }
        if let Some(u) = self.model_lane_u(far) {
            return u.abs() <= 0.34 && self.model_lane_u(lead).is_some_and(|u| u.abs() <= 0.40);
        }
        let (mx, my) = self.in_model_frame(far);
        let boundary = if side_u < 0. { 1 } else { 2 };
        if self
            .boundary(boundary, mx, 0.55)
            .is_some_and(|edge| (my - edge) * side_u.signum() > 0.45)
        {
            return false;
        }
        let k = 2. * ly / (lx * lx + ly * ly);
        if !(10. ..=35.).contains(&lx)
            || lead_u.abs() > 0.30
            || k * side_u <= 0.
            || (k - self.curvature).abs() > 0.55 * self.curvature.abs()
            || (k * x).abs() > 0.85
        {
            return false;
        }
        let residual = (2. * y - k * (x * x + y * y)) / (1. + (1. - k * y).hypot(k * x));
        residual.abs() <= 0.85
    }
}

/// A delayed detection beyond a trusted outer lane line can be passing oncoming traffic.
pub(super) fn inside_outer_line(
    road: RoadObservation<'_>,
    model_pose: PoseAt,
    ego: PoseAt,
    lane: f64,
    x: f64,
    y: f64,
) -> bool {
    let index = if lane < 0. { 0 } else { 3 };
    let Some(line) = road
        .lines
        .filter(|model| {
            !road.changing_lanes && model.lane_line_probs.get(index).is_some_and(|&p| p >= 0.75)
        })
        .and_then(|model| model.lane_lines.get(index))
    else {
        return true;
    };
    let (wx, wy) = ego.to_world(x, -y);
    let (mx, my) = model_pose.to_ego(wx, wy);
    line_y(line, mx).is_none_or(|edge| lane.signum() * (-my - edge) <= 0.25)
}

/// Signed lateral coordinate `d_inner_signed(s)` (right-positive) of a trusted inner lane line
/// (`p_inner >= 0.55`, not changing lanes) projected into `frame`.
pub(super) fn trusted_inner_line_d(
    road: RoadObservation<'_>,
    model_pose: PoseAt,
    ego: PoseAt,
    frame: &RoadFrame,
    side: usize,
    s: f64,
) -> Option<f64> {
    if road.changing_lanes || !s.is_finite() || s < 0.0 {
        return None;
    }
    let model = road.lines?;
    let inner_idx = if side == 0 { 1 } else { 2 };
    let p_inner = model.lane_line_probs.get(inner_idx).copied().unwrap_or(0.0);
    if p_inner < STATIONARY_INNER_LANE_MIN_PROB {
        return None;
    }
    let line = model.lane_lines.get(inner_idx)?;
    let ym = line_y(line, s)?;
    let (wx, wy) = model_pose.to_world(s, -ym);
    let (ex, ey) = ego.to_ego(wx, wy);
    let (_, d) = frame.project(ex, -ey);
    d.is_finite().then_some(d)
}

/// Whether a side stationary radar point `(x, y)` (ego right-positive) lies more than `0.25 m`
/// outside a trusted inner boundary where no adjacent lane is observed (`p_inner >= 0.55 && p_outer < 0.30`).
/// Excludes CF (`|lane_u| <= 0.5`), confident adjacent lanes (`p_outer >= 0.30`), lane changes, and
/// stale/missing models.
pub(super) fn outside_stationary_boundary(
    road: RoadObservation<'_>,
    model_pose: PoseAt,
    ego: PoseAt,
    lane_u: f64,
    x: f64,
    y: f64,
) -> bool {
    if lane_u.abs() <= 0.5 || road.changing_lanes {
        return false;
    }
    let Some(model) = road.lines else {
        return false;
    };
    let (inner_idx, outer_idx, sigma) = if lane_u < 0. {
        (1, 0, -1.0)
    } else {
        (2, 3, 1.0)
    };
    let p_inner = model.lane_line_probs.get(inner_idx).copied().unwrap_or(0.0);
    let p_outer = model.lane_line_probs.get(outer_idx).copied().unwrap_or(0.0);
    if !(p_inner >= STATIONARY_INNER_LANE_MIN_PROB && p_outer < 0.30) {
        return false;
    }
    let Some(line) = model.lane_lines.get(inner_idx) else {
        return false;
    };
    let (wx, wy) = ego.to_world(x, -y);
    let (mx, my) = model_pose.to_ego(wx, wy);
    line_y(line, mx).is_some_and(|edge| sigma * (-my - edge) > 0.25)
}

/// A confident, close road edge can separate our lane from an opposing lane line.
pub(super) fn edge_overrides_outer_line(
    side: usize,
    edge_std: f32,
    inner_y: f64,
    edge_y: f64,
    outer_y: f64,
) -> bool {
    let sign = if side == 0 { -1.0 } else { 1.0 };
    let edge_gap = (edge_y - inner_y) * sign;
    let outer_gap = (outer_y - edge_y) * sign;
    edge_std < 0.90 && (-0.35..=0.55 * LANE_WIDTH).contains(&edge_gap) && outer_gap >= 1.0
}

/// Whether `(x, y)` (ego coordinates, right-positive) lies more than `0.5 m` outside a
/// confident (`std < 1.0 m`) lane-adjacent (`|edge@5m| < 3.2 m`) road edge on `side` (`0`=L, `1`=R).
pub(super) fn outside_road_edge(
    road: RoadObservation<'_>,
    model_pose: PoseAt,
    ego: PoseAt,
    side: usize,
    x: f64,
    y: f64,
) -> bool {
    let edge_std = road
        .road_edge_stds
        .get(side)
        .copied()
        .unwrap_or(f32::INFINITY);
    if road.changing_lanes || !edge_std.is_finite() || edge_std >= 1.35 {
        return false;
    }
    let Some(model) = road.lines else {
        return false;
    };
    let Some(edge_line) = model.road_edges.get(side) else {
        return false;
    };
    let Some(edge_near) = line_y(edge_line, 5.) else {
        return false;
    };
    let outer_idx = if side == 0 { 0 } else { 3 };
    let inner_idx = if side == 0 { 1 } else { 2 };
    let outer_prob = model.lane_line_probs.get(outer_idx).copied().unwrap_or(0.);
    let inner_prob = model.lane_line_probs.get(inner_idx).copied().unwrap_or(0.);
    let (wx, wy) = ego.to_world(x, -y);
    let (mx, my) = model_pose.to_ego(wx, wy);
    let qx = mx.max(0.0);
    let Some(raw_edge) = line_y(edge_line, qx) else {
        return false;
    };
    let inner_line = model
        .lane_lines
        .get(inner_idx)
        .filter(|_| inner_prob >= 0.45);
    let outer_line = model
        .lane_lines
        .get(outer_idx)
        .filter(|_| outer_prob >= 0.45);
    let sign = if side == 0 { -1. } else { 1. };
    let inner_y = inner_line.and_then(|line| line_y(line, qx));
    let outer_y = outer_line.and_then(|line| line_y(line, qx));
    let edge_overrides_outer = inner_y.zip(outer_y).is_some_and(|(inner_y, outer_y)| {
        edge_overrides_outer_line(side, edge_std, inner_y, raw_edge, outer_y)
    });
    let has_outer_lane = outer_line.is_some() && !edge_overrides_outer;
    let outermost_by_inner = !has_outer_lane
        && inner_line
            .and_then(|line| line_y(line, 5.))
            .is_some_and(|inner_y| (edge_near - inner_y) * sign <= 0.65 * LANE_WIDTH);
    if !outermost_by_inner && edge_near.abs() >= 4.2 {
        return false;
    }
    // Protect real adjacent-lane vehicles whenever a trusted outer lane line exists.
    let edge_eff = if has_outer_lane {
        outer_y
            .filter(|&oy| (oy - inner_y.unwrap_or(0.0)) * sign > 0.0)
            .map_or(raw_edge, |oy| {
                sign * (sign * raw_edge).max(sign * oy + 0.35)
            })
    } else {
        raw_edge
    };
    let margin = 0.50 + 0.65 * f64::from((edge_std - 0.50).max(0.0));
    sign * (-my - edge_eff) > margin
}
