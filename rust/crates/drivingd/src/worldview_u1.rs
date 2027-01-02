//! In-process safety filter & cubic B-Spline re-synthesis for standalone `WorldView-LS2` (`wvls2-1`).
//!
//! Matches `unified_2b_src/model.py` (`PolicyNet.roll`, `plan`, `action`) and
//! `openpilot_worldviewd::filter::Filter::step`.
use openpilot_jetlink::{runtime::WorldViewSlices, worldview_u1 as u1};
use openpilot_modeld::prediction::DrivingPrediction;
use openpilot_worldviewd::filter::Filter;
use std::path::Path;

const KN: [f64; 13] = [
    0.0, 0.0, 0.0, 0.0, 0.75, 1.5, 2.5, 4.0, 6.0, 8.0, 8.0, 8.0, 8.0,
];
const DT: f64 = 0.25;
const CAM: f64 = 2.325;
const V_FLOOR: f64 = 2.5;
const MAX_CURVATURE: f64 = 0.2;

/// Evaluate all 9 cubic B-spline basis functions (`d=0`) or first derivatives (`d=1`) at `t`.
fn bspline_basis(t: f64, deriv: bool) -> [f64; 9] {
    if deriv && t >= 8.0 {
        return [0.0; 9];
    }
    let u = t.clamp(0.0, 8.0 - 1e-9);
    // Degree 0: 12 intervals for 13 knots.
    let mut n0 = [0.0f64; 12];
    for i in 0..12 {
        if KN[i] <= u && u < KN[i + 1] {
            n0[i] = 1.0;
        }
    }
    // Degree 1: 11 functions.
    let mut n1 = [0.0f64; 11];
    for i in 0..11 {
        let d1 = KN[i + 1] - KN[i];
        let d2 = KN[i + 2] - KN[i + 1];
        if d1 > 0.0 {
            n1[i] += (u - KN[i]) / d1 * n0[i];
        }
        if d2 > 0.0 {
            n1[i] += (KN[i + 2] - u) / d2 * n0[i + 1];
        }
    }
    // Degree 2: 10 functions.
    let mut n2 = [0.0f64; 10];
    for i in 0..10 {
        let d1 = KN[i + 2] - KN[i];
        let d2 = KN[i + 3] - KN[i + 1];
        if d1 > 0.0 {
            n2[i] += (u - KN[i]) / d1 * n1[i];
        }
        if d2 > 0.0 {
            n2[i] += (KN[i + 3] - u) / d2 * n1[i + 1];
        }
    }
    // Degree 3 (or 1st derivative of degree 3): 9 functions.
    let mut out = [0.0f64; 9];
    for i in 0..9 {
        let d1 = KN[i + 3] - KN[i];
        let d2 = KN[i + 4] - KN[i + 1];
        if deriv {
            if d1 > 0.0 {
                out[i] += 3.0 / d1 * n2[i];
            }
            if d2 > 0.0 {
                out[i] -= 3.0 / d2 * n2[i + 1];
            }
        } else {
            if d1 > 0.0 {
                out[i] += (u - KN[i]) / d1 * n2[i];
            }
            if d2 > 0.0 {
                out[i] += (KN[i + 4] - u) / d2 * n2[i + 1];
            }
        }
    }
    out
}

fn lerp_grid(arr: &[f64; 41], t: f64) -> f64 {
    let idx = (t / DT).clamp(0.0, 40.0);
    let lo = (idx.floor() as usize).min(40);
    let hi = (lo + 1).min(40);
    let f = idx - lo as f64;
    arr[lo] + (arr[hi] - arr[lo]) * f
}

fn remap_time(s_unfiltered: &[f64; 41], sf_filtered: &[f64; 41], t: f64) -> f64 {
    let target_s = lerp_grid(sf_filtered, t);
    if target_s <= 0.0 {
        return 0.0;
    }
    for j in 0..40 {
        if s_unfiltered[j + 1] >= target_s {
            let ds = s_unfiltered[j + 1] - s_unfiltered[j];
            let frac = if ds > 1e-12 {
                ((target_s - s_unfiltered[j]) / ds).clamp(0.0, 1.0)
            } else {
                0.0
            };
            return (j as f64 + frac) * DT;
        }
    }
    40.0 * DT
}

/// Re-synthesize `plan` (horizontal kinematics in openpilot camera frame) and `action[0..2]`
/// from one candidate's 17 B-spline control points (`dv[8]`, `k[9]`), matching `model.py`.
/// When `a_cap` is `Some(a_f)`, applies the speed ceiling `v0 + a_f * t` and arc-length
/// remaps curvature `k(r)` so the vehicle follows the same geometric path while braking.
/// Preserves existing vertical/roll/pitch columns (`2, 5, 8, 9, 10, 12, 13`) in `plan`.
pub fn synthesize_from_ctrl(
    ctrl: &[f32; 17],
    v0: f64,
    lat_action_t: f64,
    long_action_t: f64,
    plan: &mut [[f32; 15]; 33],
) -> ([f32; 2], f64) {
    synthesize_from_ctrl_with_cap(ctrl, v0, lat_action_t, long_action_t, None, plan)
}

pub fn synthesize_from_ctrl_with_cap(
    ctrl: &[f32; 17],
    v0: f64,
    lat_action_t: f64,
    long_action_t: f64,
    a_cap: Option<f64>,
    plan: &mut [[f32; 15]; 33],
) -> ([f32; 2], f64) {
    let v0 = v0.max(0.0);
    let dv: [f64; 8] = std::array::from_fn(|i| f64::from(ctrl[i]));
    let k: [f64; 9] = std::array::from_fn(|i| f64::from(ctrl[8 + i]));

    let eval_speed_accel = |t: f64| -> (f64, f64) {
        let b = bspline_basis(t, false);
        let db = bspline_basis(t, true);
        let raw = v0 + (0..8).map(|m| dv[m] * b[m + 1]).sum::<f64>();
        let a_raw = (0..8).map(|m| dv[m] * db[m + 1]).sum::<f64>();
        if let Some(a_f) = a_cap {
            let cap = v0 + a_f * t;
            let u = raw.min(cap);
            let vf = u.max(0.0);
            let af = if u <= 0.0 {
                0.0
            } else if raw < cap {
                a_raw
            } else if cap < raw {
                a_f
            } else {
                a_raw.min(a_f)
            };
            (vf, af)
        } else {
            (raw.max(0.0), a_raw)
        }
    };

    // 41-point 0.25s grids: unfiltered distance `s_g` and filtered distance `sf_g`.
    let mut v_raw_g = [0.0f64; 41];
    let mut s_g = [0.0f64; 41];
    let mut v_g = [0.0f64; 41];
    let mut sf_g = [0.0f64; 41];
    for j in 0..41 {
        let t = j as f64 * DT;
        let b = bspline_basis(t, false);
        let v_raw = (v0 + (0..8).map(|m| dv[m] * b[m + 1]).sum::<f64>()).max(0.0);
        let (vf, _) = eval_speed_accel(t);
        v_raw_g[j] = v_raw;
        v_g[j] = vf;
        if j > 0 {
            s_g[j] = s_g[j - 1] + 0.5 * DT * (v_raw_g[j - 1] + v_raw_g[j]);
            sf_g[j] = sf_g[j - 1] + 0.5 * DT * (v_g[j - 1] + v_g[j]);
        }
    }

    let eval_kappa = |t: f64| -> f64 {
        let r = if a_cap.is_some() {
            remap_time(&s_g, &sf_g, t)
        } else {
            t
        };
        let b = bspline_basis(r, false);
        (0..9).map(|m| k[m] * b[m]).sum::<f64>()
    };

    let mut th_g = [0.0f64; 41];
    let mut xr_g = [0.0f64; 41];
    let mut y_g = [0.0f64; 41];
    let mut vk_g = [0.0f64; 41];
    for j in 0..41 {
        let t = j as f64 * DT;
        let kap = eval_kappa(t);
        vk_g[j] = v_g[j] * kap;
        if j > 0 {
            th_g[j] = th_g[j - 1] + 0.5 * DT * (vk_g[j - 1] + vk_g[j]);
        }
    }
    let mut dx_g = [0.0f64; 41];
    let mut dy_g = [0.0f64; 41];
    for j in 0..41 {
        let h = (th_g[j] * 0.5).sin();
        dx_g[j] = (v_g[j] - v0) - 2.0 * v_g[j] * h * h;
        dy_g[j] = v_g[j] * th_g[j].sin();
        if j > 0 {
            xr_g[j] = xr_g[j - 1] + 0.5 * DT * (dx_g[j - 1] + dx_g[j]);
            y_g[j] = y_g[j - 1] + 0.5 * DT * (dy_g[j - 1] + dy_g[j]);
        }
    }

    for (i, row) in plan.iter_mut().enumerate() {
        let t = 10.0 * (i as f64 / 32.0).powi(2);
        let (v33, a33) = eval_speed_accel(t);
        let k33 = eval_kappa(t);
        let om33 = v33 * k33;
        let x33 = lerp_grid(&xr_g, t);
        let y33 = lerp_grid(&y_g, t);
        let th33 = lerp_grid(&th_g, t);
        let h = (th33 * 0.5).sin();

        row[0] = (x33 + v0 * t - 2.0 * CAM * h * h) as f32;
        row[1] = -(y33 + CAM * th33.sin()) as f32;
        row[3] = v33 as f32;
        row[4] = (-CAM * om33) as f32;
        row[6] = a33 as f32;
        row[7] = (-v33 * om33) as f32;
        row[11] = (-th33) as f32;
        row[14] = (-om33) as f32;
    }

    // Action evaluation via 0.05s hat interpolation on 0..=1.5s (31 points), matching model.py.
    let eval_hat = |t_act: f64, f: &dyn Fn(f64) -> f64| -> f64 {
        let pos = t_act.clamp(0.0, 1.5) * 20.0;
        let mut sum = 0.0;
        for j in 0..31 {
            let w = (1.0 - (pos - j as f64).abs()).max(0.0);
            if w > 0.0 {
                sum += w * f(j as f64 * 0.05);
            }
        }
        sum
    };
    let ka = eval_hat(lat_action_t, &|t| eval_kappa(t));
    let al = eval_hat(long_action_t, &|t| eval_speed_accel(t).1);
    let vf = v0.max(V_FLOOR);
    // Openpilot action[0] is right-positive (-ka * vf^2).
    ([(-ka * vf * vf) as f32, al as f32], -ka)
}

fn argmax(values: &[f32]) -> usize {
    (1..values.len()).fold(0, |best, i| if values[i] > values[best] { i } else { best })
}

#[derive(Default)]
struct Channel {
    filter: Filter,
    last_time: u64,
    last_obs_time: u64,
    last_frame: Option<u32>,
    last_plan: Option<openpilot_worldviewd::filter::Plan>,
}

#[derive(Default)]
pub struct UnifiedProcessor {
    // Two alternating 10 Hz histories matching `worldviewd` and `planner_v2`.
    channels: [Channel; 2],
    last_k_openpilot: Option<f64>,
    filter_lat_active: bool,
    last_lc_intent: u8,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct UnifiedDecision {
    pub curvature_override: Option<f64>,
    pub lane_change_cmd: Option<&'static str>,
}

impl UnifiedProcessor {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Filter a standalone `WorldView-LS2` output row in-process, re-synthesize `plan`/`action`
    /// on candidate or braking overrides, and write `UnifiedPlanReport` to SHM for `worldviewd`
    /// -> `plannerd` (`worldViewPlan`) & `rlog`.
    #[allow(clippy::too_many_arguments)]
    pub fn process(
        &mut self,
        prediction: &mut DrivingPrediction,
        row: &openpilot_jetlink::noo_v8::Row,
        slices: WorldViewSlices,
        policy: crate::worldview::Policy,
        allow_coarse_turn: bool,
        now_ns: u64,
        infer_us: u32,
        v_ego: f64,
        lat_action_t: f64,
        long_action_t: f64,
        can_valid: bool,
        lat_active: bool,
        steering_pressed: bool,
        steer_fault: bool,
        left_blinker: bool,
        right_blinker: bool,
        lane_change_off: bool,
    ) -> UnifiedDecision {
        self.process_at(
            Path::new(u1::SHM_TOKENS_PATH),
            Path::new(u1::SHM_PLAN_PATH),
            prediction,
            row,
            slices,
            policy,
            allow_coarse_turn,
            now_ns,
            infer_us,
            v_ego,
            lat_action_t,
            long_action_t,
            can_valid,
            lat_active,
            steering_pressed,
            steer_fault,
            left_blinker,
            right_blinker,
            lane_change_off,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn process_at(
        &mut self,
        tokens_path: &Path,
        plan_path: &Path,
        prediction: &mut DrivingPrediction,
        row: &openpilot_jetlink::noo_v8::Row,
        slices: WorldViewSlices,
        policy: crate::worldview::Policy,
        allow_coarse_turn: bool,
        now_ns: u64,
        infer_us: u32,
        v_ego: f64,
        lat_action_t: f64,
        long_action_t: f64,
        can_valid: bool,
        lat_active: bool,
        steering_pressed: bool,
        steer_fault: bool,
        left_blinker: bool,
        right_blinker: bool,
        lane_change_off: bool,
    ) -> UnifiedDecision {
        let Some(wv_traj) = row.values.get(slices.traj[0]..slices.traj[1]) else {
            return UnifiedDecision::default();
        };
        let Some(wv_mode) = row.values.get(slices.mode_logits[0]..slices.mode_logits[1]) else {
            return UnifiedDecision::default();
        };
        let Some(wv_costs) = row.values.get(slices.costs[0]..slices.costs[1]) else {
            return UnifiedDecision::default();
        };
        let Some(wv_intent) = row.values.get(slices.intent[0]..slices.intent[1]) else {
            return UnifiedDecision::default();
        };
        let Some(wv_stop) = row.values.get(slices.stop_reason[0]..slices.stop_reason[1]) else {
            return UnifiedDecision::default();
        };
        let Some(wv_ctrl) = row.values.get(slices.ctrl[0]..slices.ctrl[1]) else {
            return UnifiedDecision::default();
        };

        let raw_pick = argmax(wv_mode);
        let intent = argmax(wv_intent) as u8;
        let stop_reason = argmax(wv_stop) as u8;

        // Read stabilized Tokens + Context written by `worldviewd` at 20 Hz.
        let snap = u1::read_token_snapshot(tokens_path, now_ns, u1::FILTER_TTL_NS).and_then(
            |(meta, _, extra)| {
                openpilot_worldviewd::decode_filter_state(&extra).map(|(t, c)| (meta, t, c))
            },
        );

        let Some((meta, tokens, ctx)) = snap else {
            // Token snapshot missing/stale: keep WorldView-LS2's camera-only trajectory as-is.
            self.last_lc_intent = 0;
            return UnifiedDecision::default();
        };

        let idx = usize::from(meta.channel & 1);
        let ch = &mut self.channels[idx];
        if now_ns.saturating_sub(ch.last_time) > u1::FILTER_TTL_NS
            || meta.obs_time_ns < ch.last_obs_time
        {
            ch.filter = Filter::default();
            ch.last_frame = None;
            ch.last_plan = None;
        }
        ch.last_time = now_ns;
        ch.last_obs_time = meta.obs_time_ns;
        ch.filter.allow_no_bsd = policy.allow_no_bsd;

        let plan = if ch.last_frame == Some(meta.frame_id) {
            if let Some(prev) = &ch.last_plan {
                prev.clone()
            } else {
                let p = ch.filter.step(&tokens, &ctx, wv_traj, wv_mode, wv_costs);
                ch.last_plan = Some(p.clone());
                p
            }
        } else {
            let p = ch.filter.step(&tokens, &ctx, wv_traj, wv_mode, wv_costs);
            ch.last_frame = Some(meta.frame_id);
            ch.last_plan = Some(p.clone());
            p
        };
        if !plan.k.is_finite()
            || !plan.a.is_finite()
            || !plan.path.as_flattened().iter().all(|v| v.is_finite())
        {
            self.last_lc_intent = 0;
            return UnifiedDecision::default();
        }

        let align_lat_ok = meta.align == 0 || (meta.align == 1 && allow_coarse_turn);
        let active_lon = policy.direct_control;
        let active_lat = policy.direct_control && align_lat_ok && !plan.lat_blocked;
        let active_lc = active_lat && !plan.blocked && matches!(intent, 1 | 2);
        let reject_reason = if !policy.direct_control {
            "diagnostic_only"
        } else if !active_lat {
            if meta.align == 2 {
                "lost_lat_only"
            } else if !align_lat_ok {
                "coarse_lat_disabled"
            } else {
                "lat_blocked"
            }
        } else if plan.stay_fallback {
            "stay_fallback"
        } else if plan.blocked {
            "filtered"
        } else {
            ""
        };

        let mut curvature_override: Option<f64> = None;
        let can_actuate_lat =
            active_lat && can_valid && lat_active && !steer_fault && !steering_pressed;
        let can_sync_lon = active_lon && can_valid;

        let v_eff = v_ego.max(f64::from(tokens.ego[0])).max(0.0);
        let v_sq = v_ego.max(V_FLOOR).powi(2);
        let mut model_k_openpilot = prediction
            .direct_action
            .map(|a| f64::from(a[0]) / v_sq)
            .unwrap_or(0.0)
            .clamp(-MAX_CURVATURE, MAX_CURVATURE);
        let raw_accel = prediction.direct_action.map_or(plan.a, |a| a[1]);
        let candidate_switched = plan.pick != raw_pick;
        let brake_clamped = plan.a < raw_accel - 0.15;
        let accel_lifted = plan.a > raw_accel + 0.15;
        let emergency_brake = plan.a < raw_accel - 0.5 || plan.a <= -2.5;
        let is_turn = matches!(intent, 3 | 4) || tokens.turn(5) || tokens.turn(6);

        // Decouple longitudinal `plan`/`direct_action[1]` sync from lateral gating so
        // map LOST or driver steering override still keeps modelV2 consistent with plannerd.
        if (can_actuate_lat && candidate_switched) || (can_sync_lon && brake_clamped) {
            let synth_pick = if can_actuate_lat { plan.pick } else { raw_pick };
            if let Some(ctrl_slice) = wv_ctrl.get(synth_pick * 17..(synth_pick + 1) * 17) {
                if let Ok(ctrl) = <[f32; 17]>::try_from(ctrl_slice) {
                    let a_cap = (can_sync_lon && brake_clamped).then_some(f64::from(plan.a));
                    let (mut new_act, k_ctrl) = synthesize_from_ctrl_with_cap(
                        &ctrl,
                        v_eff,
                        lat_action_t,
                        long_action_t,
                        a_cap,
                        &mut prediction.plan,
                    );
                    if !can_actuate_lat {
                        new_act[0] = prediction.direct_action.map_or(new_act[0], |orig| orig[0]);
                    } else {
                        model_k_openpilot = k_ctrl.clamp(-MAX_CURVATURE, MAX_CURVATURE);
                    }
                    if can_sync_lon && plan.a < new_act[1] {
                        new_act[1] = plan.a;
                    }
                    prediction.direct_action = Some(new_act);
                }
            }
        } else if can_sync_lon && accel_lifted {
            // Reflect flashing-red proceed (+0.7 m/s^2) in modelV2.action as well.
            if let Some(act) = prediction.direct_action.as_mut() {
                act[1] = plan.a;
            }
        }

        // Use `filter_compat` pure-pursuit curvature (`plan.k`, including `r.follow(v)` on
        // `stay_fallback`) during turns, candidate switches, blocked plans, or emergency
        // lane-center recovery; keep smooth B-spline `action[0]` on clean lane-keep and ramp
        // smoothly back on exit.
        let use_filter_k = plan.stay_fallback || is_turn || candidate_switched || plan.blocked;
        if can_actuate_lat && use_filter_k {
            let mut k_op = (-f64::from(plan.k)).clamp(-MAX_CURVATURE, MAX_CURVATURE);
            if let Some(prev_k) = self.last_k_openpilot {
                let j_max = if emergency_brake || plan.stay_fallback {
                    5.0
                } else {
                    3.0
                };
                let dk_max = (j_max * 0.05 / v_sq).max(0.002);
                k_op = (prev_k + (k_op - prev_k).clamp(-dk_max, dk_max))
                    .clamp(-MAX_CURVATURE, MAX_CURVATURE);
            }
            if let Some(act) = prediction.direct_action.as_mut() {
                act[0] = (k_op * v_sq) as f32;
            }
            model_k_openpilot = k_op;
            curvature_override = Some(k_op);
            self.filter_lat_active = true;
        } else if can_actuate_lat && self.filter_lat_active {
            if let Some(prev_k) = self.last_k_openpilot {
                let dk_max = (3.0 * 0.05 / v_sq).max(0.002);
                let diff = model_k_openpilot - prev_k;
                if diff.abs() > dk_max {
                    let k_op =
                        (prev_k + diff.clamp(-dk_max, dk_max)).clamp(-MAX_CURVATURE, MAX_CURVATURE);
                    if let Some(act) = prediction.direct_action.as_mut() {
                        act[0] = (k_op * v_sq) as f32;
                    }
                    model_k_openpilot = k_op;
                    curvature_override = Some(k_op);
                } else {
                    self.filter_lat_active = false;
                }
            } else {
                self.filter_lat_active = false;
            }
        } else {
            self.filter_lat_active = false;
        }
        self.last_k_openpilot = Some(model_k_openpilot);

        // One-shot lane-change desire trigger (respects driver override and blinker state).
        let lc_intent = if can_actuate_lat && active_lc && matches!(intent, 1 | 2) {
            intent
        } else {
            0
        };
        let lane_change_cmd = if lc_intent != 0
            && lc_intent != self.last_lc_intent
            && lane_change_off
            && !left_blinker
            && !right_blinker
        {
            Some(if lc_intent == 1 {
                "laneLeft"
            } else {
                "laneRight"
            })
        } else {
            None
        };
        self.last_lc_intent = lc_intent;

        // Publish unified report to SHM for `worldviewd` -> `worldViewState`/`worldViewPlan`.
        // `desired_curvature` in `worldViewPlan` preserves WorldView left-positive convention.
        let report = u1::UnifiedPlanReport {
            stamp_ns: now_ns,
            capture_ns: meta.obs_time_ns,
            frame_id: row.frame,
            infer_us,
            valid: active_lat || active_lon,
            active_lat,
            active_lon,
            active_lane_change: active_lc,
            safety_blocked: plan.blocked,
            backend_code: 1,
            best_mode: plan.pick as u8,
            intent,
            stop_reason,
            align: meta.align,
            flash_phase: meta.flash_phase,
            direct_control: policy.direct_control,
            desired_accel: plan.a,
            desired_curvature: (-model_k_openpilot) as f32,
            traj: plan.path,
            reject_reason: reject_reason.to_owned(),
        };
        let _ = u1::write_plan_report(plan_path, &report);

        UnifiedDecision {
            curvature_override,
            lane_change_cmd,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bspline_basis_partition_of_unity_and_constant_curvature_circle() {
        // Partition of unity across [0, 8].
        for step in 0..=80 {
            let t = step as f64 * 0.1;
            let b = bspline_basis(t, false);
            let sum: f64 = b.iter().sum();
            assert!((sum - 1.0).abs() < 1e-12, "t={t} sum={sum}");
            let db = bspline_basis(t, true);
            let dsum: f64 = db.iter().sum();
            assert!(dsum.abs() < 1e-11, "t={t} dsum={dsum}");
        }

        // Constant left turn (k = +0.02 1/m, v0 = 10 m/s, dv = 0):
        // WorldView left turn must map to NEGATIVE openpilot Y, yaw, and action[0]!
        let mut ctrl = [0.0f32; 17];
        ctrl[8..].fill(0.02);
        let mut plan = [[0.0f32; 15]; 33];
        let (act, k_op) = synthesize_from_ctrl(&ctrl, 10.0, 0.2, 0.3, &mut plan);
        // k_op = -0.02 (right-positive openpilot), act[0] = -0.02 * 100 = -2.0 m/s^2.
        assert!((k_op - (-0.02)).abs() < 1e-6, "k_op={k_op}");
        assert!((act[0] - (-2.0)).abs() < 1e-4, "act0={}", act[0]);
        assert!(act[1].abs() < 1e-5, "act1={}", act[1]);
        // At t = 2.5s (index 16: 10*(16/32)^2 = 2.5s), left turn has negative openpilot Y and yaw!
        assert!(plan[16][0] > 20.0, "X={}", plan[16][0]);
        assert!(
            plan[16][1] < -5.0,
            "Y={} should be negative for left turn",
            plan[16][1]
        );
        assert!(
            plan[16][11] < -0.45,
            "yaw={} should be negative for left turn",
            plan[16][11]
        );
        assert!((plan[16][3] - 10.0).abs() < 1e-4, "v={}", plan[16][3]);
    }

    #[test]
    fn bspline_matches_python_reference_vectors() {
        let Ok(dir) = std::env::var("WVU1_VECTORS_DIR") else {
            return;
        };
        let path = Path::new(&dir).join("wvu1_bspline_vector.json");
        let v: serde_json::Value = serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
        let samples = v["samples"].as_array().unwrap();
        assert_eq!(samples.len(), 5);
        for sample in samples {
            let name = sample["name"].as_str().unwrap();
            let v0 = sample["v0"].as_f64().unwrap();
            let ctrl_vec: Vec<f32> = sample["wv_ctrl"]
                .as_array()
                .unwrap()
                .iter()
                .map(|x| x.as_f64().unwrap() as f32)
                .collect();
            let ctrl: [f32; 17] = ctrl_vec.try_into().unwrap();
            let t_lat = sample["action_t"][0].as_f64().unwrap();
            let t_lon = sample["action_t"][1].as_f64().unwrap();
            let a_f = sample["a_f"].as_f64().unwrap();

            for (label, cap, key) in [
                ("unfiltered", None, "unfiltered"),
                ("filtered", Some(a_f), "filtered"),
            ] {
                let mut plan = [[0.0f32; 15]; 33];
                let (act, _) =
                    synthesize_from_ctrl_with_cap(&ctrl, v0, t_lat, t_lon, cap, &mut plan);
                let expected_plan = sample[key]["plan"].as_array().unwrap();
                let expected_act = sample[key]["action"].as_array().unwrap();
                for c in [0usize, 1, 3, 4, 6, 7, 11, 14] {
                    for i in 0..33 {
                        let want = expected_plan[i * 15 + c].as_f64().unwrap();
                        let got = f64::from(plan[i][c]);
                        assert!(
                            (got - want).abs() < 1e-4,
                            "{name} {label} plan[{i}][{c}]: got={got} want={want}"
                        );
                    }
                }
                for j in 0..2 {
                    let want = expected_act[j].as_f64().unwrap();
                    let got = f64::from(act[j]);
                    assert!(
                        (got - want).abs() < 1e-4,
                        "{name} {label} action[{j}]: got={got} want={want}"
                    );
                }
            }
        }
    }

    fn empty_prediction(direct_action: [f32; 2]) -> DrivingPrediction {
        use openpilot_modeld::parse::Normal;
        DrivingPrediction {
            plan: [[0.0; 15]; 33],
            plan_std: [[0.0; 15]; 33],
            pose: Normal {
                mean: [0.0; 6],
                std: [0.0; 6],
            },
            wide_euler: Normal {
                mean: [0.0; 3],
                std: [0.0; 3],
            },
            road_transform: Normal {
                mean: [0.0; 6],
                std: [0.0; 6],
            },
            lanes: Normal {
                mean: [0.0; 264],
                std: [0.0; 264],
            },
            edges: Normal {
                mean: [0.0; 132],
                std: [0.0; 132],
            },
            leads: Normal {
                mean: [0.0; 72],
                std: [0.0; 72],
            },
            lane_prob: [0.0; 8],
            lead_prob: [0.0; 3],
            meta: [0.0; 55],
            desire_state: [0.0; 8],
            desire_prediction: [0.0; 32],
            direct_action: Some(direct_action),
            direct_curvature: None,
            noo_aux: None,
            kr_lateral: None,
        }
    }

    fn make_row(
        frame: u32,
        best_mode: usize,
        intent: usize,
        traj_y_at_1s: f32,
        traj_v_delta: f32,
    ) -> (openpilot_jetlink::noo_v8::Row, WorldViewSlices) {
        let slices = WorldViewSlices {
            traj: [0, 1152],
            mode_logits: [1152, 1176],
            costs: [1176, 1368],
            intent: [1368, 1374],
            stop_reason: [1374, 1380],
            ctrl: [1380, 1788],
        };
        let mut values = vec![0.0f32; 1788];
        values[1176..1368].fill(-10.0);
        values[1152 + best_mode] = 5.0;
        values[1368 + intent] = 5.0;
        for m in 0..24 {
            for j in 0..16 {
                let t = (j + 1) as f32 * 0.5;
                values[m * 48 + j * 3 + 1] = traj_y_at_1s * t * t;
                values[m * 48 + j * 3 + 2] = traj_v_delta;
            }
        }
        (
            openpilot_jetlink::noo_v8::Row {
                frame,
                values,
                stock_action: 0.0,
                wide: 0.0,
            },
            slices,
        )
    }

    fn write_test_snapshot(
        path: &Path,
        now_ns: u64,
        frame_id: u32,
        channel: u8,
        align: u8,
        tokens: &openpilot_worldviewd::Tokens,
        ctx: &openpilot_worldviewd::stabilize::Context,
    ) {
        let meta = u1::TokenMeta {
            stamp_ns: now_ns,
            obs_time_ns: now_ns - 10_000_000,
            frame_id,
            align,
            flash_phase: ctx.phase as u8,
            n_lanes: 1,
            n_agents: 0,
            n_elements: 0,
            channel,
            map_hash: 0,
            link_row: -1,
        };
        let extra = openpilot_worldviewd::encode_filter_state(tokens, ctx);
        u1::write_token_snapshot(path, &meta, &u1::zero_block(), &extra).unwrap();
    }

    #[test]
    fn turn_uses_filter_compat_curvature_and_smoothly_exits() {
        let dir = tempfile::tempdir().unwrap();
        let tok_path = dir.path().join("tokens.bin");
        let plan_path = dir.path().join("plan.bin");

        let mut tokens = openpilot_worldviewd::Tokens::default();
        tokens.ego[0] = 10.0;
        tokens.mask[160] = true;
        for j in 0..10 {
            tokens.lane[0][4 * j..4 * j + 4].copy_from_slice(&[j as f32 * 5.0, 0.0, 1.0, 0.0]);
        }
        tokens.lane[0][40] = 3.3;
        tokens.mask[0] = true;
        // Authorize left turn in route token so Filter::step treats it as a legal turn.
        tokens.route[0][5] = 1.0;
        tokens.route[0][8] = 20.0;
        tokens.mask[144] = true;
        let ctx = openpilot_worldviewd::stabilize::Stabilizer::default().step(&mut tokens);

        let now = 1_000_000_000u64;
        write_test_snapshot(&tok_path, now, 10, 0, 1, &tokens, &ctx);

        // Left turn intent (3) with positive WorldView Y (+1.5m at 1s -> left curvature > 0).
        let (row, slices) = make_row(10, 12, 3, 1.5, 0.0);
        let active_policy = crate::worldview::Policy {
            direct_control: true,
            allow_no_bsd: true,
        };
        // Default opt-in policy stays diagnostic-only without mutating prediction.
        let mut pred_off = empty_prediction([0.0, 0.0]);
        let mut proc_off = UnifiedProcessor::default();
        let d_off = proc_off.process_at(
            &tok_path,
            &plan_path,
            &mut pred_off,
            &row,
            slices,
            crate::worldview::Policy::default(),
            true,
            now,
            10_000,
            10.0,
            0.2,
            0.3,
            true,
            true,
            false,
            false,
            false,
            false,
            true,
        );
        assert_eq!(d_off, UnifiedDecision::default());
        assert_eq!(pred_off.direct_action, Some([0.0, 0.0]));

        let mut pred = empty_prediction([0.0, 0.0]);
        let mut proc = UnifiedProcessor::default();
        let d = proc.process_at(
            &tok_path,
            &plan_path,
            &mut pred,
            &row,
            slices,
            active_policy,
            true,
            now,
            10_000,
            10.0,
            0.2,
            0.3,
            true,
            true,
            false,
            false,
            false,
            false,
            true,
        );
        // WorldView left turn must emit a negative openpilot curvature_override!
        let k_turn = d.curvature_override.expect("turn must use filter_compat k");
        assert!(
            k_turn < -0.01,
            "expected negative left turn k, got {k_turn}"
        );
        assert!(pred.direct_action.unwrap()[0] < -1.0);

        // Exiting turn cleanly ramps back toward raw action[0]=0.0 rather than snapping.
        let now2 = now + 50_000_000;
        tokens.mask[144] = false;
        let ctx2 = openpilot_worldviewd::stabilize::Stabilizer::default().step(&mut tokens);
        write_test_snapshot(&tok_path, now2, 11, 1, 1, &tokens, &ctx2);
        let (row_keep, slices) = make_row(11, 0, 0, 0.0, 0.0);
        let mut pred2 = empty_prediction([0.0, 0.0]);
        let d2 = proc.process_at(
            &tok_path,
            &plan_path,
            &mut pred2,
            &row_keep,
            slices,
            active_policy,
            true,
            now2,
            10_000,
            10.0,
            0.2,
            0.3,
            true,
            true,
            false,
            false,
            false,
            false,
            true,
        );
        if let Some(k_exit) = d2.curvature_override {
            assert!(
                k_exit > k_turn && k_exit <= 0.0,
                "k_exit={k_exit} k_turn={k_turn}"
            );
        }
    }

    #[test]
    fn longitudinal_sync_works_when_map_lost_without_overriding_lateral() {
        let dir = tempfile::tempdir().unwrap();
        let tok_path = dir.path().join("tokens.bin");
        let plan_path = dir.path().join("plan.bin");

        let mut tokens = openpilot_worldviewd::Tokens::default();
        tokens.ego[0] = 15.0;
        tokens.mask[160] = true;
        // Red light 35m ahead at 15 m/s (required decel ~3.3 m/s^2 <= 3.9 -> stoppable!).
        tokens.element[0][0] = 1.0;
        tokens.element[0][6] = 35.0 + 3.845;
        tokens.element[0][13] = 0.9;
        tokens.mask[128] = true;
        tokens.element[1][2] = 1.0;
        tokens.element[1][6] = 35.0 + 3.845;
        tokens.element[1][8] = 1.0;
        tokens.element[1][13] = 0.9;
        tokens.mask[129] = true;
        let ctx = openpilot_worldviewd::stabilize::Stabilizer::default().step(&mut tokens);

        let now = 2_000_000_000u64;
        // align = 2 (LOST) -> can_actuate_lat is false, but active_lon is true!
        write_test_snapshot(&tok_path, now, 20, 0, 2, &tokens, &ctx);

        // All unified graphs use the same policy tail after the driving outputs.
        let (mut row, _) = make_row(20, 0, 0, 0.0, 0.0);
        let mut full = vec![0.; 18_469];
        full.extend_from_slice(&row.values);
        row.values = full;
        let mut reference = None;
        for bytes in [
            &include_bytes!("../../jetlink/data/dream_v2_4_1_xl.json")[..],
            include_bytes!("../../jetlink/data/dream_v3_0_dual_widefov.json"),
            include_bytes!("../../jetlink/data/native_v4_ultra_e2e_v2.json"),
            include_bytes!("../../jetlink/data/native_v4_v2_3.json"),
            include_bytes!("../../jetlink/data/native_v3_xl_e2e_v2.json"),
        ] {
            let spec = openpilot_jetlink::model_spec::ModelSpec::parse(bytes).unwrap();
            let slices = WorldViewSlices::from_spec(&spec).unwrap();
            assert_eq!(slices.traj[0], 18_469);
            assert_eq!(slices.ctrl[1], row.values.len());
            let plan_path = plan_path.with_extension(&spec.sha256);
            let mut pred = empty_prediction([2.25, 0.2]);
            let mut proc = UnifiedProcessor::default();
            let d = proc.process_at(
                &tok_path,
                &plan_path,
                &mut pred,
                &row,
                slices,
                crate::worldview::Policy {
                    direct_control: true,
                    allow_no_bsd: true,
                },
                true,
                now,
                10_000,
                15.0,
                0.2,
                0.3,
                true,
                true,
                false,
                false,
                false,
                false,
                true,
            );
            // Lateral must NOT be overridden while align == LOST.
            assert_eq!(d.curvature_override, None);
            assert!((pred.direct_action.unwrap()[0] - 2.25).abs() < 1e-4);
            // Longitudinal MUST reflect Filter::step braking in both direct_action[1] and SHM report!
            assert!(
                pred.direct_action.unwrap()[1] < -1.0,
                "act={:?}",
                pred.direct_action
            );
            let rep = u1::read_plan_report(&plan_path, now + 1_000_000, u1::SHM_TTL_NS).unwrap();
            assert!(!rep.active_lat && rep.active_lon);
            assert!(rep.desired_accel < -1.0);
            assert_eq!(reference.get_or_insert_with(|| rep.clone()), &rep);
        }
    }

    #[test]
    fn stay_fallback_and_duplicate_frame_dedup_work() {
        let dir = tempfile::tempdir().unwrap();
        let tok_path = dir.path().join("tokens.bin");
        let plan_path = dir.path().join("plan.bin");

        // Ego shifted right of lane center (lane at y=+1.0m left) with both BSD alerts on,
        // and every candidate tries to drift out of lane -> `stay_fallback = true`,
        // forcing `plan.k = r.follow(v) > 0` (steer left back to lane center -> negative openpilot k!).
        let mut tokens = openpilot_worldviewd::Tokens::default();
        tokens.ego[0] = 15.0;
        tokens.ego[60] = 1.0;
        tokens.ego[61] = 1.0;
        tokens.ego[62] = 1.0;
        tokens.mask[160] = true;
        for j in 0..10 {
            tokens.lane[0][4 * j..4 * j + 4].copy_from_slice(&[j as f32 * 5.0, 1.0, 1.0, 0.0]);
        }
        tokens.lane[0][40] = 3.3;
        tokens.mask[0] = true;
        // Authorize left turn in route token so Filter::step treats it as a legal turn.
        tokens.route[0][5] = 1.0;
        tokens.route[0][8] = 20.0;
        tokens.mask[144] = true;
        let ctx = openpilot_worldviewd::stabilize::Stabilizer::default().step(&mut tokens);

        let now = 3_000_000_000u64;
        write_test_snapshot(&tok_path, now, 30, 0, 1, &tokens, &ctx);

        // All 24 candidates veer sharply right (-2.5m*t^2) while BSD blocks right departure.
        let (row, slices) = make_row(30, 0, 0, -2.5, 0.0);
        let mut pred = empty_prediction([0.0, 0.0]);
        let mut proc = UnifiedProcessor::default();
        let active_policy = crate::worldview::Policy {
            direct_control: true,
            allow_no_bsd: true,
        };
        let d = proc.process_at(
            &tok_path,
            &plan_path,
            &mut pred,
            &row,
            slices,
            active_policy,
            true,
            now,
            10_000,
            15.0,
            0.2,
            0.3,
            true,
            true,
            false,
            false,
            false,
            false,
            true,
        );
        let k_stay = d
            .curvature_override
            .expect("stay_fallback must override curvature");
        // Lane center is to the left (+1.0m), so openpilot curvature must be negative (left)!
        assert!(k_stay < 0.0, "expected left recovery k < 0, got {k_stay}");
        let rep = u1::read_plan_report(&plan_path, now + 1_000_000, u1::SHM_TTL_NS).unwrap();
        assert_eq!(rep.reject_reason, "stay_fallback");

        // Re-processing the same snapshot frame_id (30) reuses cached Filter::Plan without double-stepping.
        let mut pred_dup = empty_prediction([0.0, 0.0]);
        let d_dup = proc.process_at(
            &tok_path,
            &plan_path,
            &mut pred_dup,
            &row,
            slices,
            active_policy,
            true,
            now + 20_000_000,
            10_000,
            15.0,
            0.2,
            0.3,
            true,
            true,
            false,
            false,
            false,
            false,
            true,
        );
        assert!(d_dup.curvature_override.is_some());
    }
}
