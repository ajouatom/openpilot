use super::{effects::Effects, steering_notice::LIMIT_DEG, views::Views, Controller, Error};
use openpilot_cereal::{
    car_capnp::car_state,
    log_capnp::{self, onroad_event::EventName as E},
};
use openpilot_messaging::state::State;

pub(super) fn lateral_flags(
    controls: log_capnp::controls_state::Reader<'_>,
) -> Result<(bool, bool), Error> {
    use log_capnp::controls_state::lateral_control_state::Which;
    Ok(match controls.get_lateral_control_state().which()? {
        Which::PidState(value) => {
            let value = value?;
            (value.get_active(), value.get_saturated())
        }
        Which::AngleState(value) => {
            let value = value?;
            (value.get_active(), value.get_saturated())
        }
        Which::DebugState(value) => {
            let value = value?;
            (value.get_active(), value.get_saturated())
        }
        Which::TorqueState(value) => {
            let value = value?;
            (value.get_active(), value.get_saturated())
        }
        Which::CurvatureStateDEPRECATED(value) => {
            let value = value?;
            (value.get_active(), value.get_saturated())
        }
        Which::LqrStateDEPRECATED(value) => {
            let value = value?;
            (value.get_active(), value.get_saturated())
        }
        Which::IndiStateDEPRECATED(value) => {
            let value = value?;
            (value.get_active(), value.get_saturated())
        }
    })
}
impl Controller {
    /// IONIQ 5 PE only: is the car really failing to follow? `saturated` starts
    /// at a 3 deg lag, which every ordinary turn has (at most 11.1 deg in the
    /// four "Take Control" warnings of drives 68 and 6b, all of them false).
    /// 20 deg alone would stay silent at 80 km/h with 1.5 m/s² missing, hence
    /// the lateral acceleration. Call it on every tick; it counts the 0.5 s.
    fn steering_falls_short(
        &mut self,
        wheel: f32,
        accel_gap: f64,
        state: &State,
    ) -> Result<bool, Error> {
        if !self.config.ioniq5_pe_angle {
            return Ok(true);
        }
        let (control, output) = (state.topic("carControl")?, state.topic("carOutput")?);
        // Unknown angles must not silence the warning.
        if !control.valid || !output.valid {
            return Ok(true);
        }
        let request = Views { state }
            .control()?
            .get_actuators()?
            .get_steering_angle_deg();
        let log_capnp::event::Which::CarOutput(output) = output.event()?.which()? else {
            return Err(Error::Contract("topic/event union mismatch"));
        };
        let sent = output?.get_actuators_output()?.get_steering_angle_deg();
        let apart = (sent - wheel).abs() >= 20.0 || accel_gap >= 1.0;
        self.steering_apart = if apart {
            self.steering_apart.saturating_add(1)
        } else {
            0
        };
        let capped = request.abs() > LIMIT_DEG + 0.5 && request.signum() * sent >= LIMIT_DEG - 0.01;
        Ok(capped || self.steering_apart >= 50)
    }

    pub(super) fn motion_events(
        &mut self,
        cs: car_state::Reader<'_>,
        state: &State,
        _effects: &mut impl Effects,
    ) -> Result<(), Error> {
        let views = Views { state };
        if !self.config.not_car {
            if state.topic("livePose")?.seen && !views.pose()?.get_posenet_o_k() {
                self.events.add(E::PosenetInvalid, false);
            }
            if state.topic("livePose")?.seen && !views.pose()?.get_inputs_o_k() {
                if self.model_starting_current
                    && views.pose()?.get_sensors_o_k()
                    && views.pose()?.get_posenet_o_k()
                {
                    if !self.events.names().contains(&E::SelfdriveInitializing) {
                        self.events.add(E::SelfdriveInitializing, false);
                    }
                } else {
                    self.events.add(E::LocationdTemporaryError, false);
                }
            }
            if state.topic("liveParameters")?.seen
                && !views.parameters()?.get_valid()
                && views.calibration()?.get_cal_status()?
                    == log_capnp::live_calibration_data::Status::Calibrated
                && !self.mode.testing_closet
                && (!self.mode.simulation || self.mode.replay)
            {
                self.events.add(E::ParamsdTemporaryError, false);
            }
        }
        if ["accelerometer", "gyroscope"].iter().any(|name| {
            state
                .topic(name)
                .is_ok_and(|topic| (state.frame() - topic.receive_frame) as f64 * 0.01 > 10.0)
        }) {
            self.events.add(E::SensorDataInvalid, false);
        }
        if !self.mode.replay {
            self.cruise_mismatch_counter = if cs.get_cruise_state()?.get_enabled() && !self.enabled
            {
                self.cruise_mismatch_counter + 1
            } else {
                0
            };
            if self.cruise_mismatch_counter > 600 {
                self.events.add(E::CruiseMismatch, false);
            }
        }
        if cs.get_steering_pressed() {
            self.last_steering_pressed_frame = state.frame();
        }
        self.steering_refused = if cs.get_steer_fault_temporary() {
            self.steering_refused
                .filter(|_| !self.enabled)
                .map(|ticks| ticks.saturating_add(1))
        } else {
            views.control()?.get_lat_active().then_some(0)
        };
        let recent = (state.frame() - self.last_steering_pressed_frame) as f64 * 0.01 < 2.0;
        let controls = views.controls()?;
        let (active, saturated) = lateral_flags(controls)?;
        let accel_gap = f64::from(controls.get_desired_curvature() - controls.get_curvature())
            .abs()
            * f64::from(cs.get_v_ego()).powi(2);
        let short = self.steering_falls_short(cs.get_steering_angle_deg(), accel_gap, state)?;
        if active && !recent && !self.config.not_car {
            let speed = if cs.get_v_ego() < 0.3 {
                0.3
            } else {
                f64::from(cs.get_v_ego())
            };
            let actual = f64::from(controls.get_curvature()) * speed.powi(2);
            let desired =
                f64::from(views.model()?.get_action()?.get_desired_curvature()) * speed.powi(2);
            let denominator = (1e-3 + actual).abs();
            if denominator == 0.0 {
                return Err(Error::ZeroDivision);
            }
            let undershooting = desired.abs() / denominator > 1.2;
            let turning = desired.abs() > 1.0;
            if undershooting && turning && saturated && short {
                self.events.add(E::SteerSaturated, false);
            }
        }
        let stock_braking = self.enabled
            && !self.config.car.openpilot_longitudinal_control
            && cs.get_a_ego() < -1.25;
        // A program that stopped sending must not keep BRAKE! up with its last word.
        let model_fcw = state.topic("modelV2")?.alive
            && views.model()?.get_meta()?.get_hard_brake_predicted()
            && !cs.get_brake_pressed()
            && !stock_braking;
        let planner_fcw =
            state.topic("longitudinalPlan")?.alive && views.plan()?.get_fcw() && self.enabled;
        if (planner_fcw || model_fcw) && !self.config.not_car {
            self.events.add(E::Fcw, false);
        }
        if !self.mode.simulation || self.mode.replay {
            let gps = state.topic(&self.gps_service)?;
            let gps_ok =
                gps.receive_frame > 0 && (state.frame() - gps.receive_frame) as f64 * 0.01 < 2.0;
            if !gps_ok
                && views.pose()?.get_inputs_o_k()
                && self.distance_traveled > 1500.0
                && self.distance_traveled < 1600.0
            {
                self.events.add(E::NoGps, false);
            }
            self.distance_traveled += f64::from(cs.get_v_ego()).abs() * 0.01;
            if views.model()?.get_frame_drop_perc() > 20.0 {
                self.events.add(E::ModeldLagging, false);
            }
        }
        Ok(())
    }

    pub(super) fn update_nnff_alert(
        &mut self,
        cs: car_state::Reader<'_>,
        state: &State,
        effects: &mut impl Effects,
    ) -> Result<(), Error> {
        // Startup can outlast 5.5 seconds, and the model name can arrive late.
        // Poll only at 2 Hz after ordinary alerts have been selected this frame.
        if self.nnff_alerted || state.frame() < 550 || state.frame() % 50 != 0 {
            return Ok(());
        }
        if !self.initialized
            || self.config.passive
            || !(Views { state }).device()?.get_started()
            || !cs.get_can_valid()
            || cs.get_can_timeout()
            || !state.all_checks(&[])?
            || self.events.contains(crate::state::EventType::NoEntry)
            || !self.alerts.current().alert_type.is_empty()
        {
            return Ok(());
        }
        if !effects.presence("NNFFModelName")? {
            return Ok(());
        }
        self.events.add(E::TorqueNNLoad, false);
        self.update_alerts(cs, state, effects)?;
        self.nnff_alerted = true;
        Ok(())
    }
}

#[cfg(test)]
mod tests;
