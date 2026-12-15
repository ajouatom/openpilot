use crate::{
    message::{Packet, Status},
    motion::Input,
    pose::{Measurement, Pose},
    Error,
};
use capnp::{dynamic_value, message::ReaderOptions};
use num_traits::ToPrimitive;
use openpilot_cereal::{
    car_capnp::car_params,
    log_capnp::{event, live_delay_data, live_pose},
};
use std::io::Cursor;
#[derive(Debug, serde::Serialize)]
pub struct Car {
    pub fingerprint: String,
    pub actuator_delay: f64,
}
pub fn car(bytes: &[u8]) -> Result<Car, Error> {
    let message = capnp::serialize::read_message(Cursor::new(bytes), ReaderOptions::new())?;
    let value = message.get_root::<car_params::Reader>()?;
    Ok(Car {
        fingerprint: value.get_car_fingerprint()?.to_str()?.into(),
        actuator_delay: f64::from(value.get_steer_actuator_delay()),
    })
}
pub fn saved(bytes: &[u8], previous: &[u8], current: &Car) -> Result<(f64, i32), Error> {
    let message = capnp::serialize::read_message(Cursor::new(bytes), ReaderOptions::new())?;
    let event = message.get_root::<event::Reader>()?;
    let event::LiveDelay(value) = event.which()? else {
        return Err(Error::Contract("cached Event is not liveDelay"));
    };
    let value = value?;
    if car(previous)?.fingerprint != current.fingerprint {
        return Err(Error::Contract("Car model mismatch"));
    }
    let count = value.get_valid_blocks();
    if !(0..=50).contains(&count) {
        return Err(Error::Contract("Invalid number of valid blocks"));
    }
    if !event.get_valid() || value.get_status()? == live_delay_data::Status::Invalid {
        return Err(Error::Contract("Lag estimate is invalid"));
    }
    // pin learnt from controlsState.desiredCurvatureTarget, before controlsd's
    // laneless smoothing; carrot measures after it, so start over.
    if value.get_from_controls_target() {
        return Err(Error::Contract(
            "Lag estimate learnt from desiredCurvatureTarget",
        ));
    }
    let estimate = f64::from(value.get_lateral_delay_estimate());
    // Completed blocks are means of delays searched in the 0.15..=1 s interval.
    // Without a block the packet may still contain the car's startup delay.
    if !estimate.is_finite() || estimate < 0. || (count > 0 && !(0.15..=1.).contains(&estimate)) {
        return Err(Error::Contract("Invalid cached lateral delay"));
    }
    Ok((estimate, count))
}
fn measurement(value: live_pose::x_y_z_measurement::Reader<'_>) -> Measurement {
    Measurement {
        xyz: [value.get_x(), value.get_y(), value.get_z()].map(f64::from),
        std: [value.get_x_std(), value.get_y_std(), value.get_z_std()].map(f64::from),
    }
}
pub fn input(value: event::Reader<'_>) -> Result<(f64, Input), Error> {
    let time = value
        .get_log_mono_time()
        .to_f64()
        .ok_or(Error::Contract("event timestamp conversion"))?
        * 1e-9;
    let input = match value.which()? {
        event::CarControl(value) => Input::Control {
            active: value?.get_lat_active(),
        },
        event::CarState(value) => {
            let value = value?;
            Input::State {
                speed: f64::from(value.get_v_ego()),
                pressed: value.get_steering_pressed(),
            }
        }
        event::ControlsState(value) => {
            let value = value?;
            let dynamic_value::Reader::Struct(union) = value.get_lateral_control_state().into()
            else {
                return Err(Error::Contract("lateral control union"));
            };
            let field = union
                .which()?
                .ok_or(Error::Contract("missing lateral control state"))?;
            let dynamic_value::Reader::Struct(state) = union.get(field)? else {
                return Err(Error::Contract("lateral control payload"));
            };
            let dynamic_value::Reader::Bool(saturated) = state.get_named("saturated")? else {
                return Err(Error::Contract("lateral saturation field"));
            };
            Input::Controls {
                saturated,
                // After controlsd's own smoothing, as carrot's lagd reads it;
                // controlsd and torqued use the delay as measured from here.
                curvature: f64::from(value.get_desired_curvature()),
            }
        }
        event::LiveCalibration(value) => {
            let value = value?;
            let rpy = value.get_rpy_calib()?;
            if rpy.len() != 3 {
                return Err(Error::Contract(
                    "calibration RPY must contain three entries",
                ));
            }
            Input::Calibration {
                rpy: [rpy.get(0), rpy.get(1), rpy.get(2)].map(f64::from),
                valid: value.get_cal_status()
                    == Ok(openpilot_cereal::log_capnp::live_calibration_data::Status::Calibrated),
            }
        }
        event::LivePose(value) => {
            let value = value?;
            let angular = value.get_angular_velocity_device()?;
            Input::Pose {
                pose: Pose {
                    orientation: measurement(value.get_orientation_n_e_d()?),
                    velocity: measurement(value.get_velocity_device()?),
                    acceleration: measurement(value.get_acceleration_device()?),
                    angular_velocity: measurement(angular),
                },
                valid: angular.get_valid()
                    && value.get_posenet_o_k()
                    && value.get_inputs_o_k()
                    && value.get_sensors_o_k(),
            }
        }
        _ => return Err(Error::Contract("unexpected lag estimator service")),
    };
    Ok((time, input))
}
fn float(value: f64) -> Result<f32, Error> {
    value.to_f32().ok_or(Error::Contract("Float32 conversion"))
}
pub fn encode(packet: &Packet, timestamp: u64, valid: bool) -> Result<Vec<u8>, Error> {
    let mut message = capnp::message::Builder::new_default();
    let mut event = message.init_root::<event::Builder>();
    event.set_log_mono_time(timestamp);
    event.set_valid(valid);
    let mut target = event.init_live_delay();
    target.set_lateral_delay(float(packet.delay)?);
    target.set_lateral_delay_estimate(float(packet.estimate)?);
    target.set_lateral_delay_estimate_std(float(packet.std)?);
    target.set_valid_blocks(packet.valid_blocks);
    target.set_cal_perc(packet.percent);
    target.set_status(match packet.status {
        Status::Unestimated => live_delay_data::Status::Unestimated,
        Status::Estimated => live_delay_data::Status::Estimated,
        Status::Invalid => live_delay_data::Status::Invalid,
    });
    if let Some(points) = &packet.points {
        let points: Vec<_> = points
            .iter()
            .copied()
            .map(float)
            .collect::<Result<_, _>>()?;
        target.set_points(points.as_slice())?;
    }
    Ok(capnp::serialize::write_message_to_words(&message))
}

#[cfg(test)]
mod tests {
    use super::{car, car_params, encode, event, input, saved, Error, Input, Packet, Status};

    #[test]
    fn pose_needs_sensor_validity_even_when_the_angular_rate_is_valid() -> Result<(), Error> {
        for sensors_ok in [false, true] {
            let mut message = capnp::message::Builder::new_default();
            let mut root = message.init_root::<event::Builder>();
            root.set_valid(true);
            let mut pose = root.init_live_pose();
            pose.set_inputs_o_k(true);
            pose.set_posenet_o_k(true);
            pose.set_sensors_o_k(sensors_ok);
            pose.init_angular_velocity_device().set_valid(true);
            let (_, sample) = input(message.get_root_as_reader::<event::Reader>()?)?;
            let Input::Pose { valid, .. } = sample else {
                panic!("expected a pose");
            };
            assert_eq!(valid, sensors_ok);
        }
        Ok(())
    }

    #[test]
    fn learns_after_controlsd_smoothing_and_drops_a_target_cache() -> Result<(), Error> {
        let mut message = capnp::message::Builder::new_default();
        let root = message.init_root::<event::Builder>();
        let mut controls = root.init_controls_state();
        controls.set_desired_curvature(0.01);
        controls.set_desired_curvature_target(0.03);
        controls
            .init_lateral_control_state()
            .init_torque_state()
            .set_saturated(false);
        let (_, sample) = input(message.get_root_as_reader::<event::Reader>()?)?;
        let Input::Controls { curvature, .. } = sample else {
            panic!("expected controls");
        };
        assert_eq!(curvature, f64::from(0.01_f32));

        let mut message = capnp::message::Builder::new_default();
        message
            .init_root::<car_params::Builder>()
            .set_car_fingerprint("test car");
        let previous = capnp::serialize::write_message_to_words(&message);
        let current = car(&previous)?;
        let cache = |from_target| {
            let mut message = capnp::message::Builder::new_default();
            let mut root = message.init_root::<event::Builder>();
            root.set_valid(true);
            let mut delay = root.init_live_delay();
            delay.set_lateral_delay_estimate(0.25);
            delay.set_valid_blocks(5);
            delay.set_status(super::live_delay_data::Status::Estimated);
            delay.set_from_controls_target(from_target);
            capnp::serialize::write_message_to_words(&message)
        };
        assert_eq!(saved(&cache(false), &previous, &current)?, (0.25, 5));
        assert!(saved(&cache(true), &previous, &current).is_err());
        Ok(())
    }

    #[test]
    fn only_valid_bounded_delay_seeds_are_restored() -> Result<(), Error> {
        let mut message = capnp::message::Builder::new_default();
        message
            .init_root::<car_params::Builder>()
            .set_car_fingerprint("test car");
        let previous = capnp::serialize::write_message_to_words(&message);
        let current = car(&previous)?;
        let mut packet = Packet {
            delay: 0.25,
            estimate: 0.25,
            std: 0.,
            valid_blocks: 5,
            percent: 100,
            status: Status::Estimated,
            points: None,
        };
        let read = |p: &Packet, valid| saved(&encode(p, 42, valid)?, &previous, &current);
        assert_eq!(read(&packet, true)?, (0.25, 5));
        assert!(read(&packet, false).is_err());
        for count in [-1, 51] {
            packet.valid_blocks = count;
            assert!(read(&packet, true).is_err());
        }
        packet.valid_blocks = 50;
        assert_eq!(read(&packet, true)?, (0.25, 50));
        for delay in [f64::NAN, f64::INFINITY, -1., 0., 1.5] {
            packet.estimate = delay;
            assert!(read(&packet, true).is_err());
        }
        packet.status = Status::Unestimated;
        packet.valid_blocks = 0;
        packet.estimate = 0.375;
        assert_eq!(read(&packet, true)?, (0.375, 0));
        packet.status = Status::Invalid;
        assert!(read(&packet, true).is_err());
        Ok(())
    }
}
