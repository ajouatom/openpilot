use super::values;
use crate::{
    carrot::{CarrotPlanner, TrafficState, XState},
    fast_radar::FastReason,
    longitudinal_planner::LongitudinalPlanner,
    number::float32,
    types::MpcSource,
    Error,
};
use capnp::{message::Builder, serialize};
use num_traits::ToPrimitive;
use openpilot_cereal::log_capnp::{
    event,
    longitudinal_plan::{FastLeadReason, LongitudinalPlanSource, PlanningTrigger},
    onroad_event::EventName,
};

#[derive(Clone, Copy)]
pub struct Metadata {
    pub now_ns: u64,
    pub valid: bool,
    pub model_ns: u64,
    pub radar_ns: u64,
    pub live_ns: u64,
    pub planner_seconds: f64,
    pub fast_seconds: f64,
    pub fast_mask: u8,
    pub fast_id: i32,
    pub trigger: PlanningTrigger,
    pub fast_reason: FastReason,
    pub lead_status: bool,
}

pub fn longitudinal(
    owner: &LongitudinalPlanner,
    carrot: &CarrotPlanner,
    meta: Metadata,
) -> Result<Vec<u8>, Error> {
    let mut message = Builder::new_default();
    let mut event = message.init_root::<event::Builder<'_>>();
    event.set_valid(meta.valid);
    event.set_log_mono_time(meta.now_ns);
    let mut plan = event.init_longitudinal_plan();
    plan.set_model_mono_time(meta.model_ns);
    plan.reborrow()
        .get_deprecated()
        .set_radar_state_mono_time(meta.radar_ns);
    let difference = (i128::from(meta.now_ns) - i128::from(meta.model_ns))
        .to_f64()
        .ok_or(Error::Contract("publication timestamp difference"))?;
    plan.set_processing_delay(float32(difference / 1e9)?);
    plan.set_solver_execution_time(float32(owner.mpc.times[0])?);
    plan.set_planner_execution_time(float32(meta.planner_seconds)?);
    plan.set_live_tracks_mono_time(meta.live_ns);
    plan.set_fast_lead_track_id(meta.fast_id);
    plan.set_fast_lead_mask(meta.fast_mask);
    plan.set_planning_trigger(meta.trigger);
    plan.set_fast_radar_execution_time(float32(meta.fast_seconds)?);
    plan.set_fast_lead_reason(reason(meta.fast_reason));
    values(plan.reborrow().init_speeds(17), &owner.speed_trajectory)?;
    values(plan.reborrow().init_accels(17), &owner.accel_trajectory)?;
    values(plan.reborrow().init_jerks(17), &owner.jerk_trajectory)?;
    plan.set_has_lead(meta.lead_status);
    plan.set_longitudinal_plan_source(source(owner.mpc.source));
    plan.set_fcw(owner.fcw);
    plan.set_a_target(float32(owner.target_acceleration)?);
    plan.set_a_target_base(float32(owner.base_acceleration)?);
    plan.set_lead_preview_seconds(float32(owner.lead_preview)?);
    plan.set_lead_preview_action_time(float32(owner.preview_action_time)?);
    plan.set_lead_preview_accel(float32(owner.preview_acceleration)?);
    plan.set_a_change_cost(float32(owner.mpc.change_cost)?);
    plan.set_traffic_stop_model_lead_offset(float32(carrot.traffic_stop_model_lead_offset)?);
    plan.set_v_target_now(float32(owner.target_speed)?);
    plan.set_j_target_now(float32(owner.target_jerk)?);
    plan.set_should_stop(owner.should_stop);
    plan.set_allow_brake(true);
    plan.set_allow_throttle(true);
    plan.set_signal_detection_suspended(carrot.signal_detection_suspended);
    plan.set_signal_observation_color(carrot.signal_observation_color);
    plan.set_signal_assist_action(crate::signal::longitudinal::action(
        carrot.start_decision.as_ref().is_some_and(|d| d.hold),
        carrot.prepare_decision.as_ref().is_some_and(|d| d.active),
        carrot.prepare_control_active,
        carrot.signal_green_active,
    ));
    plan.set_x_state(match carrot.x_state {
        XState::Lead => 0,
        XState::Cruise => 1,
        XState::E2eCruise => 2,
        XState::E2eStop => 3,
        XState::E2ePrepare => 4,
        XState::E2eStopped => 5,
        XState::E2eStopPrepare => 6,
    });
    plan.set_traffic_state(match carrot.traffic_state {
        TrafficState::Off => 0,
        TrafficState::Red => 1,
        TrafficState::Green => 2,
    });
    plan.set_cruise_target(float32(owner.cruise_kph)?);
    plan.set_cruise_coasting_target(float32(owner.coasting_target)?);
    plan.set_cruise_coasting_percent(
        u8::try_from(owner.coasting_percent)
            .map_err(|_| Error::Contract("coasting percentage publication"))?,
    );
    plan.set_t_follow(float32(owner.mpc.following_time)?);
    plan.set_desired_distance(float32(owner.mpc.desired_distance)?);
    let mut events = plan.reborrow().init_events(
        u32::try_from(carrot.events.len()).map_err(|_| Error::Contract("planning event count"))?,
    );
    for (index, name) in carrot.events.iter().enumerate() {
        if !carrot_event(*name) {
            return Err(Error::Contract("unrecognized Carrot planner event"));
        }
        let mut event = events
            .reborrow()
            .get(u32::try_from(index).map_err(|_| Error::Contract("planning event index"))?);
        event.set_name(*name);
        event.set_warning(true);
    }
    plan.set_my_driving_mode(i32::from(carrot.driving_mode));
    Ok(serialize::write_message_to_words(&message))
}

/// carrot `longitudinalPlan.events = carrot.events`: the signal events and the
/// Tesla CAN stop's (`update_tesla_traffic_stop`). A Tesla warning used to
/// fail the whole publication.
fn carrot_event(name: EventName) -> bool {
    matches!(
        name,
        EventName::AudioRefuse
            | EventName::TrafficStopping
            | EventName::TrafficSignGreen
            | EventName::TrafficSignChanged
            | EventName::TeslaTrafficStopTakeover
            | EventName::TeslaTrafficStopWarning
    )
}

fn source(source: MpcSource) -> LongitudinalPlanSource {
    match source {
        MpcSource::Lead0 => LongitudinalPlanSource::Lead0,
        MpcSource::Lead1 => LongitudinalPlanSource::Lead1,
        MpcSource::Cruise => LongitudinalPlanSource::Cruise,
        MpcSource::E2e => LongitudinalPlanSource::E2e,
    }
}

fn reason(reason: FastReason) -> FastLeadReason {
    match reason {
        FastReason::Inactive => FastLeadReason::Inactive,
        FastReason::NotRadarLead => FastLeadReason::NotRadarLead,
        FastReason::SelectionPending => FastLeadReason::SelectionPending,
        FastReason::SelectionUnstable => FastLeadReason::SelectionUnstable,
        FastReason::TrackMissing => FastLeadReason::TrackMissing,
        FastReason::TrackUnmeasured => FastLeadReason::TrackUnmeasured,
        FastReason::NonFinite => FastLeadReason::NonFinite,
        FastReason::InvalidDistance => FastLeadReason::InvalidDistance,
        FastReason::DistanceDiscontinuity => FastLeadReason::DistanceDiscontinuity,
        FastReason::VelocityDiscontinuity => FastLeadReason::VelocityDiscontinuity,
        FastReason::Active => FastLeadReason::Active,
        FastReason::RadarStateInvalid => FastLeadReason::RadarStateInvalid,
        FastReason::LiveTracksInvalid => FastLeadReason::LiveTracksInvalid,
        FastReason::SelectionStale => FastLeadReason::SelectionStale,
    }
}

/// `nooStop`: the NOO stop-line decision and its input, every cycle it runs.
pub fn noo_stop(owner: &LongitudinalPlanner, now_ns: u64) -> Result<Option<Vec<u8>>, Error> {
    let Some((car, decision)) = owner.noo.as_ref() else {
        return Ok(None);
    };
    let mut message = Builder::new_default();
    let mut event = message.init_root::<event::Builder<'_>>();
    event.set_valid(true);
    event.set_log_mono_time(now_ns);
    let mut m = event.init_noo_stop();
    m.set_enabled(true);
    m.set_active(decision.active);
    m.set_hold(decision.hold);
    m.set_warn(decision.warn);
    m.set_fault(decision.fault);
    m.set_distance(decision.distance as f32);
    m.set_required_decel(decision.required_decel as f32);
    m.set_reason(decision.reason.as_str());
    m.set_light(car.light);
    m.set_stop_line_distance(car.stop_line_distance as f32);
    m.set_v_ego(car.v_ego as f32);
    Ok(Some(serialize::write_message_to_words(&message)))
}

#[cfg(test)]
mod tests {
    use super::{carrot_event, EventName};

    #[test]
    fn tesla_stop_events_publish_with_the_signal_events() {
        for name in [
            EventName::AudioRefuse,
            EventName::TrafficStopping,
            EventName::TrafficSignGreen,
            EventName::TrafficSignChanged,
            EventName::TeslaTrafficStopTakeover,
            EventName::TeslaTrafficStopWarning,
        ] {
            assert!(carrot_event(name), "{name:?}");
        }
        assert!(!carrot_event(EventName::PandaCanFault));
    }
}
