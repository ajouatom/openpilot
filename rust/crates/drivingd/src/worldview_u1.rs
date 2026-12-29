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
}

#[derive(Default)]
pub struct UnifiedProcessor {
    // Two alternating 10 Hz histories matching `worldviewd` and `planner_v2`.
    channels: [Channel; 2],
    channel_idx: usize,
    last_k_openpilot: Option<f64>,
    last_pick: Option<usize>,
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
        let snap =
            u1::read_token_snapshot(Path::new(u1::SHM_TOKENS_PATH), now_ns, u1::FILTER_TTL_NS)
                .and_then(|(meta, _, extra)| {
                    openpilot_worldviewd::decode_filter_state(&extra).map(|(t, c)| (meta, t, c))
                });

        let Some((meta, tokens, ctx)) = snap else {
            // Token snapshot missing/stale: keep WorldView-LS2's camera-only trajectory as-is.
            self.last_lc_intent = 0;
            return UnifiedDecision::default();
        };

        let idx = self.channel_idx;
        self.channel_idx ^= 1;
        let ch = &mut self.channels[idx];
        if now_ns.saturating_sub(ch.last_time) > u1::FILTER_TTL_NS {
            ch.filter = Filter::default();
        }
        ch.last_time = now_ns;
        ch.filter.allow_no_bsd = policy.allow_no_bsd;

        let plan = ch.filter.step(&tokens, &ctx, wv_traj, wv_mode, wv_costs);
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
        } else if plan.blocked {
            "filtered"
        } else {
            ""
        };

        // Re-synthesize plan & action from `wv_ctrl[plan.pick]` whenever the safety filter
        // switches away from argmax or clamps acceleration downward.
        let mut curvature_override: Option<f64> = None;
        let can_actuate_lat =
            active_lat && can_valid && lat_active && !steer_fault && !steering_pressed;

        let mut model_k_openpilot = prediction
            .direct_action
            .map(|a| f64::from(a[0]) / v_ego.max(V_FLOOR).powi(2))
            .unwrap_or(0.0);
        let raw_accel = prediction.direct_action.map_or(plan.a, |a| a[1]);
        let candidate_switched = plan.pick != raw_pick;
        let emergency_brake = plan.a < raw_accel - 0.5 || plan.a <= -2.5;

        if can_actuate_lat && (candidate_switched || plan.a < raw_accel - 0.15) {
            if let Some(ctrl_slice) = wv_ctrl.get(plan.pick * 17..(plan.pick + 1) * 17) {
                if let Ok(ctrl) = <[f32; 17]>::try_from(ctrl_slice) {
                    let a_cap = (plan.a < raw_accel - 0.15).then_some(f64::from(plan.a));
                    let (mut new_act, mut k_op) = synthesize_from_ctrl_with_cap(
                        &ctrl,
                        v_ego.max(f64::from(tokens.ego[0])),
                        lat_action_t,
                        long_action_t,
                        a_cap,
                        &mut prediction.plan,
                    );
                    if plan.a < new_act[1] {
                        new_act[1] = plan.a;
                    }
                    // Jerk-limited curvature ramp on candidate switch: j_max = 3 m/s^3 (5 on emergency).
                    if candidate_switched || self.last_pick.is_some_and(|p| p != plan.pick) {
                        if let Some(prev_k) = self.last_k_openpilot {
                            let j_max = if emergency_brake { 5.0 } else { 3.0 };
                            let v_sq = v_ego.max(V_FLOOR).powi(2);
                            let dk_max = (j_max * 0.05 / v_sq).max(0.002);
                            k_op = prev_k + (k_op - prev_k).clamp(-dk_max, dk_max);
                            new_act[0] = (-(-k_op) * v_sq) as f32;
                        }
                    }
                    k_op = k_op.clamp(-MAX_CURVATURE, MAX_CURVATURE);
                    prediction.direct_action = Some(new_act);
                    model_k_openpilot = k_op;
                    curvature_override = Some(k_op);
                }
            }
        }
        self.last_k_openpilot = Some(model_k_openpilot);
        self.last_pick = Some(plan.pick);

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
        let _ = u1::write_plan_report(Path::new(u1::SHM_PLAN_PATH), &report);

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
        for i in 8..17 {
            ctrl[i] = 0.02;
        }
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
}
