use super::{effects::Effects, views::Views, Controller, Error};
use crate::helpers::{ActuationInput, ExcessiveActuation, Measurement, Pose};
use openpilot_cereal::{
    car_capnp::car_state,
    log_capnp::{self, onroad_event::EventName as E},
};
use openpilot_messaging::state::State;

fn pre_lane_event(
    direction: log_capnp::LaneChangeDirection,
    left_blocked: bool,
    right_blocked: bool,
) -> Option<E> {
    use log_capnp::LaneChangeDirection as D;
    match direction {
        D::Left if left_blocked => Some(E::LaneChangeBlocked),
        D::Right if right_blocked => Some(E::LaneChangeBlocked),
        D::Left => Some(E::PreLaneChangeLeft),
        D::Right => Some(E::PreLaneChangeRight),
        D::None => None,
    }
}

impl Controller {
    pub(super) fn hardware_events(&mut self, state: &State) -> Result<(), Error> {
        let views = Views { state };
        let device = views.device()?;
        if u16::from(device.get_thermal_status()?)
            >= u16::from(log_capnp::device_state::ThermalStatus::Red)
        {
            self.events.add(E::Overheat, false);
        }
        if device.get_free_space_percent() < 7.0 && !self.mode.simulation {
            self.events.add(E::OutOfSpace, false);
        }
        if device.get_memory_usage_percent() > 90 && !self.mode.simulation {
            self.events.add(E::LowMemory, false);
        }
        let peripheral = views.peripheral()?;
        if peripheral.get_panda_type()? != log_capnp::panda_state::PandaType::Unknown {
            if peripheral.get_fan_speed_rpm() < 500 && device.get_fan_speed_percent_desired() > 50 {
                if (state.frame() - self.last_functional_fan_frame) as f64 * 0.01 > 15.0 {
                    self.events.add(E::FanMalfunction, false);
                }
            } else {
                self.last_functional_fan_frame = state.frame();
            }
        }
        Ok(())
    }

    pub(super) fn calibration_events(
        &mut self,
        cs: car_state::Reader<'_>,
        state: &State,
        effects: &mut impl Effects,
    ) -> Result<(), Error> {
        use log_capnp::live_calibration_data::Status;
        let views = Views { state };
        let calibration = views.calibration()?;
        let status = calibration.get_cal_status()?;
        match status {
            Status::Calibrated => (),
            Status::Uncalibrated => self.events.add(E::CalibrationIncomplete, false),
            Status::Recalibrating => {
                if !self.recalibrating_seen {
                    effects.offroad("Offroad_Recalibration", None)?;
                }
                self.recalibrating_seen = true;
                self.events.add(E::CalibrationRecalibrating, false);
            }
            Status::Invalid => self.events.add(E::CalibrationInvalid, false),
        }
        let assistance = state.topic("driverAssistance")?;
        if self.is_ldw_enabled && assistance.valid && assistance.alive {
            let assistance = views.assistance()?;
            if assistance.get_left_lane_departure() || assistance.get_right_lane_departure() {
                self.events.add(E::Ldw, false);
            }
        }
        if state.topic("liveCalibration")?.updated {
            let rpy = calibration.get_rpy_calib()?;
            if rpy.len() != 3 {
                return Err(Error::Contract("calibration rpy must contain three values"));
            }
            self.pose_calibrator.feed(
                [
                    f64::from(rpy.get(0)),
                    f64::from(rpy.get(1)),
                    f64::from(rpy.get(2)),
                ],
                status == Status::Calibrated,
            );
        }
        if state.topic("livePose")?.updated {
            let pose = views.pose()?;
            let measurement =
                |input: log_capnp::live_pose::x_y_z_measurement::Reader<'_>| Measurement {
                    xyz: [
                        f64::from(input.get_x()),
                        f64::from(input.get_y()),
                        f64::from(input.get_z()),
                    ],
                    xyz_std: [
                        f64::from(input.get_x_std()),
                        f64::from(input.get_y_std()),
                        f64::from(input.get_z_std()),
                    ],
                };
            let pose = Pose {
                orientation: measurement(pose.get_orientation_n_e_d()?),
                velocity: measurement(pose.get_velocity_device()?),
                acceleration: measurement(pose.get_acceleration_device()?),
                angular_velocity: measurement(pose.get_angular_velocity_device()?),
            };
            self.calibrated_pose = Some(self.pose_calibrator.build(&pose));
        }
        if let Some(pose) = &self.calibrated_pose {
            let control = views.control()?;
            let input = ActuationInput {
                longitudinal_active: control.get_long_active(),
                lateral_active: control.get_lat_active(),
                steering_pressed: cs.get_steering_pressed(),
                ego_acceleration: f64::from(cs.get_a_ego()),
                ego_speed: f64::from(cs.get_v_ego()),
                roll: f64::from(views.parameters()?.get_roll()),
            };
            if let Some(excessive) = self.excessive_actuation_check.update(&input, pose)? {
                if !self.excessive_actuation {
                    let text = match excessive {
                        ExcessiveActuation::Longitudinal => "longitudinal",
                        ExcessiveActuation::Lateral => "lateral",
                    };
                    effects.offroad("Offroad_ExcessiveActuation", Some(text))?;
                    self.excessive_actuation = true;
                }
            }
        }
        if self.excessive_actuation {
            self.events.add(E::ExcessiveActuation, false);
        }
        Ok(())
    }

    pub(super) fn lane_events(
        &mut self,
        cs: car_state::Reader<'_>,
        state: &State,
        effects: &mut impl Effects,
    ) -> Result<(), Error> {
        let views = Views { state };
        let now = effects.monotonic();
        // Announce an actual ATC lane start once, including preparation-distance
        // requests and later lanes; a navigation phase change is not a start
        // (carrot 563bcf440, 28827bbf9). Only a change the ATC itself started
        // is announced (carrot 1aebc9dc4).
        let model = state.topic("modelV2")?;
        if !model.alive || !model.valid {
            self.atc_lane_state_previous = None;
        } else if model.updated {
            let meta = views.model()?.get_meta()?;
            let lane_state = meta.get_lane_change_state()?;
            let carrot = state.topic("carrotMan")?;
            if lane_state == log_capnp::LaneChangeState::LaneChangeStarting
                && meta.get_atc_lane_change()
                && matches!(
                    self.atc_lane_state_previous,
                    Some(
                        log_capnp::LaneChangeState::Off | log_capnp::LaneChangeState::PreLaneChange
                    )
                )
                && carrot.fresh(now, 1.0)
            {
                let direction = match meta.get_lane_change_direction()? {
                    log_capnp::LaneChangeDirection::Left => "left",
                    log_capnp::LaneChangeDirection::Right => "right",
                    _ => "",
                };
                let kind = views.carrot()?.get_atc_type()?.to_str()?;
                let kind = kind.strip_suffix(" prepare").unwrap_or(kind);
                if !direction.is_empty()
                    && ["fork", "atc", "turn"]
                        .iter()
                        .any(|prefix| kind == format!("{prefix} {direction}"))
                {
                    self.events.add(E::AudioLaneChange, false);
                }
            }
            self.atc_lane_state_previous = Some(lane_state);
        }
        if state.topic("carrotMan")?.fresh(now, 1.0) {
            let kind = views.carrot()?.get_atc_type()?.to_str()?;
            if kind != self.atc_type_previous {
                // The lane change itself is announced above, when it starts.
                if !kind.contains("prepare")
                    && !self.atc_type_previous.contains("prepare")
                    && kind.contains("turn")
                    && !self.atc_type_previous.contains("turn")
                {
                    self.events.add(E::AudioTurn, false);
                    let direction = match kind {
                        "turn left" => Some(log_capnp::LaneChangeDirection::Left),
                        "turn right" => Some(log_capnp::LaneChangeDirection::Right),
                        _ => None,
                    };
                    if let Some(direction) = direction {
                        self.atc_turn_start = (now * 1e9) as u64;
                        self.atc_turn_direction = direction;
                    }
                }
                kind.clone_into(&mut self.atc_type_previous);
            }
        } else {
            self.atc_type_previous.clear();
        }
        let model = state.topic("modelV2")?;
        if !model.valid || !model.alive {
            return Ok(());
        }
        let meta = views.model()?.get_meta()?;
        match meta.get_lane_change_state()? {
            log_capnp::LaneChangeState::PreLaneChange => {
                // No push on the wheel starts a change where none can go: do not ask for one.
                let denied = super::lane_notice::denied(meta)?.is_some();
                if let Some(event) = pre_lane_event(
                    meta.get_lane_change_direction()?,
                    cs.get_left_blindspot(),
                    cs.get_right_blindspot(),
                )
                .filter(|event| !denied || *event == E::LaneChangeBlocked)
                {
                    self.events.add(event, false);
                }
            }
            log_capnp::LaneChangeState::LaneChangeStarting
            | log_capnp::LaneChangeState::LaneChangeFinishing => {
                self.events.add(E::LaneChange, false)
            }
            log_capnp::LaneChangeState::Off => (),
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::log_capnp::LaneChangeDirection as D;

    #[test]
    fn pre_lane_change_needs_a_direction_and_checks_only_that_side() {
        for (direction, left, right, expected) in [
            (D::None, false, false, None),
            (D::None, true, true, None),
            (D::Left, false, true, Some(E::PreLaneChangeLeft)),
            (D::Right, true, false, Some(E::PreLaneChangeRight)),
            (D::Left, true, false, Some(E::LaneChangeBlocked)),
            (D::Right, false, true, Some(E::LaneChangeBlocked)),
        ] {
            let actual = pre_lane_event(direction, left, right);
            assert_eq!(actual, expected);
        }
    }
}
