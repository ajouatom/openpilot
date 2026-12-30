//! Direct longitudinal & flashing-red stop/proceed adapter for `worldViewPlan`.
use crate::longitudinal_planner::LongitudinalPlanner;
use openpilot_cereal::log_capnp::event;
use openpilot_control_policy::drive::TIMES;
use openpilot_messaging::state::State;

/// Maximum age of a published `worldViewPlan` event (ns).
pub const PLAN_TTL_NS: u64 = 150_000_000;
/// Maximum age from camera/model capture to consumption in `plannerd` (ns).
pub const CAPTURE_TTL_NS: u64 = 250_000_000;
/// Hard acceleration bounds matching `worldviewd::filter`.
pub const MIN_ACCEL: f64 = -4.0;
pub const MAX_ACCEL: f64 = 2.0;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    pub desired_accel: f64,
    pub stop_reason: u8,
    pub traj_v: [f64; 16],
    pub traj_v_valid: bool,
}

/// Read a fresh, active longitudinal `worldViewPlan` sample from subscriber state.
pub fn read(state: &State, now_ns: u64) -> Option<Sample> {
    let topic = state.topic("worldViewPlan").ok()?;
    if !(topic.seen && topic.valid && topic.alive) {
        return None;
    }
    if now_ns.checked_sub(topic.log_mono_time)? > PLAN_TTL_NS {
        return None;
    }
    let event::WorldViewPlan(Ok(plan)) = topic.event().ok()?.which().ok()? else {
        return None;
    };
    if !plan.get_valid() || !plan.get_active_lon() {
        return None;
    }
    let capture_ns = plan.get_capture_ns();
    if capture_ns != 0 && now_ns.checked_sub(capture_ns)? > CAPTURE_TTL_NS {
        return None;
    }
    let desired_accel = f64::from(plan.get_desired_accel());
    if !desired_accel.is_finite() {
        return None;
    }
    let mut traj_v = [0.0; 16];
    let mut traj_v_valid = false;
    if let Ok(list) = plan.get_traj_v() {
        if list.len() == 16 {
            let mut ok = true;
            for (i, slot) in traj_v.iter_mut().enumerate() {
                let v = f64::from(list.get(i as u32));
                if !v.is_finite() {
                    ok = false;
                    break;
                }
                *slot = v.max(0.0);
            }
            traj_v_valid = ok;
        }
    }
    Some(Sample {
        desired_accel,
        stop_reason: plan.get_stop_reason(),
        traj_v,
        traj_v_valid,
    })
}

fn sample_speed(v_ego: f64, accel: f64, sample: &Sample, t: f64) -> f64 {
    if t <= 0.0 {
        return v_ego;
    }
    if !sample.traj_v_valid {
        return (v_ego + accel * t).max(0.0);
    }
    let idx_f = t / 0.5;
    if idx_f <= 1.0 {
        return (v_ego + (sample.traj_v[0] - v_ego) * idx_f).max(0.0);
    }
    let hi = (idx_f.ceil() as usize).min(16);
    let lo = hi - 1;
    let t_lo = lo as f64 * 0.5;
    let f = ((t - t_lo) / 0.5).clamp(0.0, 1.0);
    let v_lo = if lo == 0 {
        v_ego
    } else {
        sample.traj_v[lo - 1]
    };
    let v_hi = sample.traj_v[hi - 1];
    (v_lo + (v_hi - v_lo) * f).max(0.0)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Output {
    pub speed_trajectory: [f64; 17],
    pub accel_trajectory: [f64; 17],
    pub jerk_trajectory: [f64; 17],
    pub desired_acceleration: f64,
    pub target_acceleration: f64,
    pub base_acceleration: f64,
    pub target_speed: f64,
    pub target_jerk: f64,
    pub should_stop: bool,
    pub coasting_target: f64,
}

/// Compute longitudinal targets from a verified World-View sample,
/// respecting the user's set cruise speed ceiling and enabling flashing-red stop/resume.
pub fn compute(sample: &Sample, v_ego: f64, stopping_speed: f64, cruise_mps: f64) -> Output {
    let v_ego = if v_ego.is_finite() {
        v_ego.max(0.0)
    } else {
        0.0
    };
    let stopping_speed = if stopping_speed.is_finite() && stopping_speed > 0.05 {
        stopping_speed
    } else {
        0.5
    };
    let mut accel = sample.desired_accel.clamp(MIN_ACCEL, MAX_ACCEL);
    let cruise_cap = if cruise_mps.is_finite() && cruise_mps > 0.1 {
        let cap_accel = if v_ego >= cruise_mps {
            0.0
        } else {
            ((cruise_mps - v_ego) * 0.8).clamp(0.0, MAX_ACCEL)
        };
        accel = accel.min(cap_accel);
        cruise_mps
    } else {
        f64::INFINITY
    };

    let filtered_speed = |t: f64| -> f64 {
        let base = sample_speed(v_ego, accel, sample, t);
        let linear = (v_ego + accel * t).max(0.0);
        let shaped = if accel < 0.0 {
            base.min(linear)
        } else if accel > 0.15 {
            base.max(linear)
        } else {
            base
        };
        shaped.min(cruise_cap)
    };

    let v_half = filtered_speed(0.5);
    let v_one = filtered_speed(1.0);

    // Explicit positive departure command (e.g., flashing-red proceed +0.7 m/s^2)
    // clears `should_stop` so controlsd exits standstill hold and accelerates.
    let should_stop = if accel > 0.15 {
        false
    } else {
        v_ego < stopping_speed && accel <= 0.05 && v_half < stopping_speed && v_one < stopping_speed
    };

    let mut speed_trajectory = [0.0; 17];
    let mut accel_trajectory = [0.0; 17];
    let mut jerk_trajectory = [0.0; 17];
    for (i, &t) in TIMES[..17].iter().enumerate() {
        speed_trajectory[i] = if should_stop { 0.0 } else { filtered_speed(t) };
    }
    accel_trajectory[0] = accel;
    for i in 1..17 {
        let dt = (TIMES[i] - TIMES[i - 1]).max(1e-6);
        let a_i = (speed_trajectory[i] - speed_trajectory[i - 1]) / dt;
        accel_trajectory[i] = a_i.clamp(MIN_ACCEL, MAX_ACCEL);
    }
    for i in 1..17 {
        let dt = (TIMES[i] - TIMES[i - 1]).max(1e-6);
        let j_i = (accel_trajectory[i] - accel_trajectory[i - 1]) / dt;
        jerk_trajectory[i] = j_i.clamp(-10.0, 10.0);
    }
    jerk_trajectory[0] = jerk_trajectory[1];

    Output {
        speed_trajectory,
        accel_trajectory,
        jerk_trajectory,
        desired_acceleration: accel,
        target_acceleration: accel,
        base_acceleration: accel,
        target_speed: if should_stop { 0.0 } else { v_ego },
        target_jerk: jerk_trajectory[0],
        should_stop,
        coasting_target: 0.0,
    }
}

/// Apply a verified World-View longitudinal command directly onto the planner output.
pub fn apply(
    planner: &mut LongitudinalPlanner,
    sample: &Sample,
    v_ego: f64,
    stopping_speed: f64,
    cruise_mps: f64,
) {
    let out = compute(sample, v_ego, stopping_speed, cruise_mps);
    planner.speed_trajectory = out.speed_trajectory;
    planner.accel_trajectory = out.accel_trajectory;
    planner.jerk_trajectory = out.jerk_trajectory;
    planner.desired_acceleration = out.desired_acceleration;
    planner.target_acceleration = out.target_acceleration;
    planner.base_acceleration = out.base_acceleration;
    planner.target_speed = out.target_speed;
    planner.target_jerk = out.target_jerk;
    planner.should_stop = out.should_stop;
    planner.coasting_target = out.coasting_target;
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plan_event(
        stamp: u64,
        capture: u64,
        valid: bool,
        active_lon: bool,
        accel: f32,
        traj_v: &[f32],
    ) -> Vec<u8> {
        let mut msg = capnp::message::Builder::new_default();
        let mut root = msg.init_root::<event::Builder>();
        root.set_log_mono_time(stamp);
        root.set_valid(true);
        let mut plan = root.init_world_view_plan();
        plan.set_valid(valid);
        plan.set_active_lon(active_lon);
        plan.set_desired_accel(accel);
        plan.set_capture_ns(capture);
        let mut list = plan.init_traj_v(traj_v.len() as u32);
        for (i, &v) in traj_v.iter().enumerate() {
            list.set(i as u32, v);
        }
        capnp::serialize::write_message_to_words(&msg)
    }

    #[test]
    fn read_filters_inactive_stale_and_nonfinite_plans() {
        let mut state = State::new(&["worldViewPlan"], Default::default()).unwrap();
        let tv = [10.0f32; 16];
        let bytes = plan_event(1_000_000_000, 960_000_000, true, true, -2.5, &tv);
        state.update(1.0, &[bytes]).unwrap();
        let s = read(&state, 1_100_000_000).unwrap();
        assert!((s.desired_accel - (-2.5)).abs() < 1e-6);
        assert!(s.traj_v_valid);

        // Stale (>150ms) rejected.
        assert!(read(&state, 1_150_000_001).is_none());

        // Inactive lon rejected.
        let off = plan_event(2_000_000_000, 1_980_000_000, true, false, -2.5, &tv);
        state.update(2.0, &[off]).unwrap();
        assert!(read(&state, 2_010_000_000).is_none());

        // NaN accel rejected.
        let nan = plan_event(3_000_000_000, 2_980_000_000, true, true, f32::NAN, &tv);
        state.update(3.0, &[nan]).unwrap();
        assert!(read(&state, 3_010_000_000).is_none());
    }

    #[test]
    fn compute_handles_emergency_brake_cruise_cap_and_flashing_red_resume() {
        // 1. Emergency braking while cruising: speed & accel trajectories must track brake accel
        // even when unfiltered candidate traj_v stays near cruise speed!
        let brake = Sample {
            desired_accel: -3.8,
            stop_reason: 1,
            traj_v: [15.0; 16],
            traj_v_valid: true,
        };
        let out = compute(&brake, 15.0, 0.5, 22.0);
        assert!((out.target_acceleration - (-3.8)).abs() < 1e-6);
        assert!((out.desired_acceleration - (-3.8)).abs() < 1e-6);
        assert!(
            out.accel_trajectory[1] < -3.5,
            "a1={}",
            out.accel_trajectory[1]
        );
        assert!(
            out.speed_trajectory[4] < 15.0,
            "v4={}",
            out.speed_trajectory[4]
        );
        assert!(!out.should_stop);

        // 2. Cruise ceiling prevents accelerating past set speed.
        let fast = Sample {
            desired_accel: 1.5,
            stop_reason: 0,
            traj_v: [25.0; 16],
            traj_v_valid: true,
        };
        let out = compute(&fast, 22.0, 0.5, 22.0);
        assert!(out.target_acceleration <= 0.0);
        assert!(out.speed_trajectory.iter().all(|&v| v <= 22.0 + 1e-6));

        // 3. Stop-line hold engages `should_stop` even if raw candidate traj_v > stopping_speed!
        let hold = Sample {
            desired_accel: -0.5,
            stop_reason: 2,
            traj_v: [1.5; 16],
            traj_v_valid: true,
        };
        let out = compute(&hold, 0.2, 0.5, 16.0);
        assert!(out.should_stop);
        assert!((out.target_acceleration - (-0.5)).abs() < 1e-6);

        // 4. Flashing-red proceed (`+0.7 m/s^2`) clears `should_stop` and ramps speed up
        // even if raw candidate traj_v is still 0.0!
        let proceed = Sample {
            desired_accel: 0.7,
            stop_reason: 0,
            traj_v: [0.0; 16],
            traj_v_valid: true,
        };
        let out = compute(&proceed, 0.0, 0.5, 16.0);
        assert!(!out.should_stop);
        assert!((out.target_acceleration - 0.7).abs() < 1e-6);
        assert!((out.desired_acceleration - 0.7).abs() < 1e-6);
        assert!(
            out.speed_trajectory[4] > 0.1,
            "v4={}",
            out.speed_trajectory[4]
        );
        assert!(
            out.accel_trajectory[1] > 0.5,
            "a1={}",
            out.accel_trajectory[1]
        );
    }
}
