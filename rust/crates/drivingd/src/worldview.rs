//! Direct lateral & lane-change control adapter for `worldViewPlan`.
use openpilot_cereal::{custom_capnp::world_view_plan::Intent, log_capnp::event};
use openpilot_messaging::state::State;
use openpilot_params::Params;

/// Maximum age of a published `worldViewPlan` event (ns).
pub const PLAN_TTL_NS: u64 = 150_000_000;
/// Maximum age from camera/model capture to consumption in `drivingd` (ns).
pub const CAPTURE_TTL_NS: u64 = 250_000_000;
/// Hard physical curvature bound matching `worldviewd::filter`.
pub const MAX_CURVATURE: f64 = 0.2;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Policy {
    pub direct_control: bool,
    pub allow_no_bsd: bool,
}

impl Policy {
    pub fn read(params: &Params) -> Self {
        let flag = |key: &str| {
            params
                .get(key)
                .ok()
                .flatten()
                .filter(|v| !v.is_empty())
                .as_deref()
                .unwrap_or(b"0")
                == b"1"
        };
        Self {
            direct_control: flag("WorldViewDirectControl"),
            allow_no_bsd: flag("WorldViewAllowNoBsd"),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    pub valid: bool,
    pub active_lat: bool,
    pub active_lane_change: bool,
    pub intent: u8,
    pub desired_curvature: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Decision {
    pub curvature: Option<f64>,
    pub lane_change_cmd: Option<&'static str>,
}

/// Read a fresh, valid `worldViewPlan` sample from the subscriber state.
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
    let capture_ns = plan.get_capture_ns();
    if capture_ns != 0 && now_ns.checked_sub(capture_ns)? > CAPTURE_TTL_NS {
        return None;
    }
    let desired_curvature = f64::from(plan.get_desired_curvature());
    if !desired_curvature.is_finite() {
        return None;
    }
    let intent = match plan.get_intent().ok()? {
        Intent::Keep => 0,
        Intent::LcLeft => 1,
        Intent::LcRight => 2,
        Intent::TurnLeft => 3,
        Intent::TurnRight => 4,
        Intent::StopYield => 5,
    };
    Some(Sample {
        valid: plan.get_valid(),
        active_lat: plan.get_active_lat(),
        active_lane_change: plan.get_active_lane_change(),
        intent,
        desired_curvature,
    })
}

#[derive(Default)]
pub struct Controller {
    last_lc_intent: u8,
}

impl Controller {
    #[allow(clippy::too_many_arguments)]
    pub fn step(
        &mut self,
        policy: Policy,
        sample: Option<Sample>,
        can_valid: bool,
        lat_active: bool,
        steering_pressed: bool,
        steer_fault: bool,
        left_blinker: bool,
        right_blinker: bool,
        lane_change_off: bool,
    ) -> Decision {
        if !policy.direct_control || !can_valid || !lat_active || steer_fault || steering_pressed {
            self.last_lc_intent = 0;
            return Decision::default();
        }
        let Some(sample) = sample.filter(|s| s.valid && s.active_lat) else {
            self.last_lc_intent = 0;
            return Decision::default();
        };
        // WorldView curvature is left-positive; openpilot desiredCurvature is right-positive.
        let curvature = Some((-sample.desired_curvature).clamp(-MAX_CURVATURE, MAX_CURVATURE));
        let lc_intent = if sample.active_lane_change && matches!(sample.intent, 1 | 2) {
            sample.intent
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
        Decision {
            curvature,
            lane_change_cmd,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::custom_capnp::world_view_plan::Intent;

    fn sample_event(
        stamp: u64,
        capture: u64,
        valid: bool,
        active_lat: bool,
        active_lc: bool,
        intent: Intent,
        curvature: f32,
    ) -> Vec<u8> {
        let mut msg = capnp::message::Builder::new_default();
        let mut root = msg.init_root::<event::Builder>();
        root.set_log_mono_time(stamp);
        root.set_valid(true);
        let mut plan = root.init_world_view_plan();
        plan.set_valid(valid);
        plan.set_active_lat(active_lat);
        plan.set_active_lane_change(active_lc);
        plan.set_intent(intent);
        plan.set_desired_curvature(curvature);
        plan.set_capture_ns(capture);
        capnp::serialize::write_message_to_words(&msg)
    }

    #[test]
    fn read_enforces_freshness_and_finiteness() {
        let mut state = State::new(&["worldViewPlan"], Default::default()).unwrap();
        let bytes = sample_event(
            1_000_000_000,
            950_000_000,
            true,
            true,
            true,
            Intent::LcLeft,
            0.015,
        );
        state.update(1.0, &[bytes]).unwrap();

        let s = read(&state, 1_100_000_000).unwrap();
        assert!(s.valid && s.active_lat && s.active_lane_change);
        assert_eq!(s.intent, 1);
        assert!((s.desired_curvature - 0.015).abs() < 1e-6);

        // Stale publish (> 150 ms) is rejected.
        assert!(read(&state, 1_150_000_001).is_none());

        // Stale capture (> 250 ms) is rejected even with fresh publish.
        let old_cap = sample_event(
            2_000_000_000,
            1_700_000_000,
            true,
            true,
            false,
            Intent::Keep,
            0.01,
        );
        state.update(2.0, &[old_cap]).unwrap();
        assert!(read(&state, 2_010_000_000).is_none());

        // Non-finite curvature is rejected.
        let nan = sample_event(
            3_000_000_000,
            2_990_000_000,
            true,
            true,
            false,
            Intent::Keep,
            f32::NAN,
        );
        state.update(3.0, &[nan]).unwrap();
        assert!(read(&state, 3_010_000_000).is_none());
    }

    #[test]
    fn controller_applies_curvature_edges_lc_and_yields_to_driver() {
        let mut ctrl = Controller::default();
        let lc = Some(Sample {
            valid: true,
            active_lat: true,
            active_lane_change: true,
            intent: 1,
            desired_curvature: 0.04,
        });

        // Default opt-in policy (direct_control=false) disables all actuation.
        assert_eq!(
            ctrl.step(Policy::default(), lc, true, true, false, false, false, false, true),
            Decision::default()
        );

        let policy = Policy {
            direct_control: true,
            allow_no_bsd: false,
        };

        // First frame emits negated curvature (WorldView left+ -> openpilot right+) + one-shot laneLeft edge.
        let d1 = ctrl.step(policy, lc, true, true, false, false, false, false, true);
        assert_eq!(d1.curvature, Some(-0.04));
        assert_eq!(d1.lane_change_cmd, Some("laneLeft"));

        // Held intent keeps curvature but does not re-emit laneLeft every frame.
        let d2 = ctrl.step(policy, lc, true, true, false, false, false, false, true);
        assert_eq!(d2.curvature, Some(-0.04));
        assert_eq!(d2.lane_change_cmd, None);

        // Driver steering override immediately drops curvature and lane change.
        let d3 = ctrl.step(policy, lc, true, true, true, false, false, false, true);
        assert_eq!(d3, Decision::default());

        // DirectControl = false disables all actuation.
        let off = Policy {
            direct_control: false,
            allow_no_bsd: true,
        };
        let d4 = ctrl.step(off, lc, true, true, false, false, false, false, true);
        assert_eq!(d4, Decision::default());

        // Extreme curvature is clamped to physical bound.
        let big = Some(Sample {
            valid: true,
            active_lat: true,
            active_lane_change: false,
            intent: 3,
            desired_curvature: 0.9,
        });
        let d5 = ctrl.step(policy, big, true, true, false, false, false, false, true);
        assert_eq!(d5.curvature, Some(-MAX_CURVATURE));
        assert_eq!(d5.lane_change_cmd, None);
    }
}
