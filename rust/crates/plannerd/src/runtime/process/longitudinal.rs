use super::super::inputs::Decoded;
use super::super::{views::Views, Output, Planner};
use crate::{
    fast_radar::{FastInput, FastReason},
    publication::{self, Metadata},
    radar::Radar,
    radar_decode,
    stopping_lead::StopInput,
    types::PlannerMode,
};
use crate::{parameters::Parameters, platform::Clock, Error};
use openpilot_cereal::{
    car_capnp::car_control::actuators::LongControlState,
    log_capnp::longitudinal_plan::PlanningTrigger,
};

impl Planner {
    pub(super) fn longitudinal_step(
        &mut self,
        views: &Views<'_>,
        decoded: &Decoded,
        radar: &Radar,
        radar_valid: bool,
        trigger: PlanningTrigger,
        started: f64,
        parameters: &mut impl Parameters,
        clock: &impl Clock,
        output: &mut impl Output,
    ) -> Result<f64, Error> {
        let state = views.0;
        let radar_topic = state.topic("radarState")?;
        let model_topic = state.topic("modelV2")?;
        let live = state.topic("liveTracks")?;
        let use_live = trigger == PlanningTrigger::LiveTracks;
        let experimental = views.selfdrive()?.get_experimental_mode();
        let fast_started = if use_live {
            Some(clock.monotonic())
        } else {
            None
        };
        let fast = if use_live {
            let points = radar_decode::selected_points(views.tracks()?, radar)?;
            Some(self.fast.build_selected(
                radar,
                points.each_ref().map(Option::as_ref),
                FastInput {
                    ego_speed: decoded.car.v_ego,
                    radar_mono_ns: radar_topic.log_mono_time,
                    live_mono_ns: live.log_mono_time,
                    radar_valid,
                    live_valid: live.valid && live.alive,
                },
            )?)
        } else {
            None
        };
        let fast_seconds = fast_started.map_or(0., |start| clock.monotonic() - start);
        let selected = fast.as_ref().map_or(radar, |fast| &fast.radar_state);
        let live_mask = fast.as_ref().map_or(0, |fast| fast.lead_mask);
        let stopping = self.stopping.update_with_live(
            selected,
            StopInput {
                stopping: self.config.longitudinal.longitudinal_control
                    && views.controls()?.get_long_control_state()? == LongControlState::Stopping
                    && !experimental
                    && self.carrot.mode == PlannerMode::Acc
                    && !decoded.car.gas_pressed,
                speed: decoded.car.v_ego,
                mono_time_ns: radar_topic.log_mono_time,
                valid: radar_valid
                    && views.available(&["carState", "controlsState"])?
                    && (!use_live || (live.valid && live.alive)),
            },
            live.log_mono_time,
            live_mask,
        )?;
        let input = decoded.longitudinal(views, &stopping, radar_valid, clock.monotonic())?;
        let mut signals = super::super::signals::Source::new(
            &mut self.signals,
            views,
            &decoded.model,
            clock,
            output,
        );
        let warning = self.longitudinal.update_with_signals(
            &input,
            &mut self.carrot,
            parameters,
            &mut || clock.wall(),
            &mut || clock.monotonic(),
            Some(&mut signals),
        )?;
        let reset = (if self.config.longitudinal.longitudinal_control {
            input.control_state == LongControlState::Off
        } else {
            !input.enabled
        }) || decoded.car.v_cruise == 255.
            || self.carrot.soft_hold_active != 0;
        if !reset
            && !decoded.car.gas_pressed
            && !decoded.car.brake_pressed
            && !input.force_deceleration
        {
            if let Some(sample) = crate::worldview::read(state, clock.message_time()?) {
                if parameters.integer("WorldViewDirectControl").unwrap_or(0) != 0 {
                    let cruise_mps =
                        (self.longitudinal.cruise_kph / 3.6) * self.longitudinal.cluster_ratio;
                    crate::worldview::apply(
                        &mut self.longitudinal,
                        &sample,
                        decoded.car.v_ego,
                        parameters.stopping_speed()?,
                        cruise_mps,
                    );
                }
            }
        }
        if let Some(status) = warning {
            output.warning(format!("Long mpc reset, solution_status: {status}"))?;
        }
        for fields in self.longitudinal.take_course_events() {
            output.event("signalModelCourse", fields)?;
        }
        if self.longitudinal.fcw {
            output.info("FCW triggered".into())?;
        }
        let planner_seconds = clock.monotonic() - started;
        let bytes = publication::longitudinal(
            &self.longitudinal,
            &self.carrot,
            Metadata {
                now_ns: clock.message_time()?,
                valid: self.longitudinal.mpc.solution_status == 0
                    && model_topic.valid
                    && model_topic.alive
                    && state.all_checks(&["carState", "controlsState", "selfdriveState"])?,
                model_ns: model_topic.log_mono_time,
                radar_ns: radar_topic.log_mono_time,
                live_ns: if live.seen { live.log_mono_time } else { 0 },
                planner_seconds,
                fast_seconds,
                fast_mask: live_mask,
                fast_id: fast.as_ref().map_or(-1, |fast| fast.lead_one_track_id),
                trigger,
                fast_reason: fast
                    .as_ref()
                    .map_or(FastReason::Inactive, |fast| fast.lead_one_reason),
                lead_status: stopping.lead_one.status,
            },
        )?;
        output.send("longitudinalPlan", &bytes)?;
        if let Some(bytes) = publication::noo_stop(&self.longitudinal, clock.message_time()?)? {
            output.send("nooStop", &bytes)?;
        }
        Ok((clock.monotonic() - started) * 1000.)
    }
}
