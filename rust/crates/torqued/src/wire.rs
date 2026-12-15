use crate::{
    estimator::{Car, Estimator, Identity, Packet},
    history::Input,
    Error,
};
use capnp::{
    message::{Builder, ReaderOptions},
    serialize,
};
use openpilot_cereal::{car_capnp::car_params, log_capnp::event};
use openpilot_runtime_core::filters::FirstOrderFilter;
use std::io::Cursor;

fn car_reader(cp: car_params::Reader<'_>) -> Result<Car, Error> {
    use car_params::lateral_tuning::Which;
    let (tuning, torque) = match cp.get_lateral_tuning().which()? {
        Which::Pid(_) => (0, None),
        Which::IndiDEPRECATED(_) => (1, None),
        Which::LqrDEPRECATED(_) => (2, None),
        Which::Torque(value) => {
            let value = value?;
            (
                3,
                Some([
                    f64::from(value.get_friction()),
                    f64::from(value.get_lat_accel_factor()),
                ]),
            )
        }
    };
    Ok(Car {
        identity: Identity {
            fingerprint: cp.get_car_fingerprint()?.to_str()?.to_owned(),
            tuning,
            torque,
        },
        allowed_brand: ["toyota", "hyundai", "rivian", "honda", "volkswagen"]
            .contains(&cp.get_brand()?.to_str()?),
    })
}
pub fn car(bytes: &[u8]) -> Result<Car, Error> {
    let reader = serialize::read_message(Cursor::new(bytes), ReaderOptions::new())?;
    car_reader(reader.get_root::<car_params::Reader<'_>>()?)
}
pub fn restore(
    estimator: &mut Estimator,
    previous: Option<&[u8]>,
    saved: Option<&[u8]>,
) -> Result<Option<Error>, Error> {
    let result = (|| -> Result<(), Error> {
        if let (Some(previous), Some(saved)) = (previous, saved) {
            let reader = serialize::read_message(Cursor::new(saved), ReaderOptions::new())?;
            let event::LiveTorqueParameters(message) =
                reader.get_root::<event::Reader<'_>>()?.which()?
            else {
                return Err(Error::Contract("cached Event is not liveTorqueParameters"));
            };
            let message = message?;
            let old = car(previous)?;
            if old.identity == estimator.car.identity && message.get_version() == 1 {
                let values = if message.get_live_valid() {
                    [
                        message.get_lat_accel_factor_filtered(),
                        message.get_lat_accel_offset_filtered(),
                        message.get_friction_coefficient_filtered(),
                    ]
                    .map(f64::from)
                } else {
                    std::array::from_fn(|i| estimator.filters[i].value())
                };
                let decay = f64::from(message.get_decay());
                if !decay.is_finite() || decay < 0. || !values.iter().all(|v| v.is_finite()) {
                    return Err(Error::Contract("invalid cached torque filter"));
                }
                let points = message.get_points()?;
                if points.len() as usize > crate::buckets::MAX_POINTS {
                    return Err(Error::Contract("too many cached torque points"));
                }
                // Decode into a temporary set. A corrupt tail must not leave
                // the first rows or a different decay in the live estimator.
                let mut buckets = estimator.buckets.clone();
                for point in points.iter() {
                    let point = point?;
                    if point.len() != 2 {
                        return Err(Error::Contract(
                            "cached torque point must contain two entries",
                        ));
                    }
                    let x = f64::from(point.get(0));
                    let y = f64::from(point.get(1));
                    if !x.is_finite() || !y.is_finite() || y.abs() > 1. {
                        return Err(Error::Contract("invalid cached torque point"));
                    }
                    buckets.add(x, y);
                }
                estimator.buckets = buckets;
                estimator.decay = decay;
                estimator.filters = values.map(|v| FirstOrderFilter::new(v, decay, 0.05, true));
            }
        }
        Ok(())
    })();
    Ok(result.err())
}
pub fn input(event: event::Reader<'_>) -> Result<Input, Error> {
    let time = event.get_log_mono_time() as f64 * 1e-9;
    Ok(match event.which()? {
        event::CarControl(value) => Input::Control {
            time,
            active: value?.get_lat_active(),
        },
        event::CarOutput(value) => Input::Output {
            time,
            torque: f64::from(value?.get_actuators_output()?.get_torque()),
        },
        event::CarState(value) => {
            let value = value?;
            Input::State {
                time,
                speed: f64::from(value.get_v_ego()),
                pressed: value.get_steering_pressed(),
            }
        }
        event::LiveDelay(value) => {
            let value = value?;
            let delay = f64::from(value.get_lateral_delay());
            // carOutput torque comes after controlsd's laneless smoothing, which
            // the delay now includes (lagd measures from before it).
            let adjust = delay.is_finite() && delay >= 0. && value.get_from_controls_target();
            Input::Delay(if adjust {
                (delay - crate::CONTROLS_LATERAL_SMOOTH_S).max(0.)
            } else {
                delay
            })
        }
        event::LiveCalibration(value) => {
            Input::Calibration(value?.get_rpy_calib()?.iter().map(f64::from).collect())
        }
        event::LivePose(value) => {
            let value = value?;
            let angular = value.get_angular_velocity_device()?;
            let orientation = value.get_orientation_n_e_d()?;
            Input::Pose {
                time: value.get_timestamp() as f64 * 1e-9,
                roll: f64::from(orientation.get_x()),
                angular: [angular.get_x(), angular.get_y(), angular.get_z()].map(f64::from),
                valid: angular.get_valid()
                    && orientation.get_valid()
                    && value.get_inputs_o_k()
                    && value.get_sensors_o_k()
                    && value.get_posenet_o_k(),
            }
        }
        _ => return Err(Error::Contract("unexpected torqued input service")),
    })
}
pub fn encode(packet: &Packet, timestamp: u64, valid: bool) -> Result<Vec<u8>, Error> {
    let mut builder = Builder::new_default();
    let mut event = builder.init_root::<event::Builder<'_>>();
    event.set_log_mono_time(timestamp);
    event.set_valid(valid);
    let mut message = event.init_live_torque_parameters();
    // Cereal Float32 assignments intentionally round f64 and preserve nonfinite values.
    message.set_version(1);
    message.set_use_params(packet.use_params);
    message.set_live_valid(packet.live_valid);
    message.set_lat_accel_factor_raw(packet.raw[0] as f32);
    message.set_lat_accel_offset_raw(packet.raw[1] as f32);
    message.set_friction_coefficient_raw(packet.raw[2] as f32);
    message.set_lat_accel_factor_filtered(packet.filtered[0] as f32);
    message.set_lat_accel_offset_filtered(packet.filtered[1] as f32);
    message.set_friction_coefficient_filtered(packet.filtered[2] as f32);
    message.set_total_bucket_points(packet.count as f32);
    message.set_cal_perc(packet.percent);
    message.set_decay(packet.decay as f32);
    message.set_max_resets(packet.resets as f32);
    if let Some(points) = &packet.points {
        let length =
            u32::try_from(points.len()).map_err(|_| Error::Contract("too many torque points"))?;
        let mut list = message.init_points(length);
        for (i, point) in (0..length).zip(points) {
            let mut row = list.reborrow().init(i, 2);
            row.set(0, point[0] as f32);
            row.set(1, point[2] as f32);
        }
    }
    Ok(serialize::write_message_to_words(&builder))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::random::RandomState;

    #[test]
    fn a_bad_cache_restores_neither_filters_nor_partial_points() -> Result<(), Error> {
        let mut cp = Builder::new_default();
        let _ = cp.init_root::<car_params::Builder>();
        let previous = serialize::write_message_to_words(&cp);
        let rng = RandomState::seeded(3);
        let mut estimator = Estimator::new(car(&previous)?, (false, false), rng);
        let mut packet = Packet {
            raw: [0.; 3],
            filtered: [2., -0.125, 0.25],
            live_valid: true,
            use_params: true,
            points: Some(vec![[0.1, 1., 0.2], [0.2, 1., f64::NAN]]),
            count: 2,
            percent: 0,
            decay: 100.,
            resets: 1.,
        };
        let mut apply = |packet: &Packet| {
            let bytes = encode(packet, 123, true)?;
            restore(&mut estimator, Some(&previous), Some(&bytes))
        };
        assert!(apply(&packet)?.is_some());
        packet.points.as_mut().unwrap()[1][2] = 0.3;
        packet.decay = f64::NAN;
        assert!(apply(&packet)?.is_some());
        packet.decay = 100.;
        packet.filtered[1] = f64::INFINITY;
        assert!(apply(&packet)?.is_some());
        assert!(estimator.buckets.is_empty());
        assert_eq!(estimator.decay, 50.);
        assert_eq!(estimator.filters[1].value(), 0.);
        packet.filtered[1] = -0.125;
        let bytes = encode(&packet, 456, true)?;
        let error = restore(&mut estimator, Some(&previous), Some(&bytes))?;
        assert!(error.is_none());
        assert_eq!(estimator.buckets.len(), 2);
        assert_eq!(estimator.decay, 100.);
        assert_eq!(estimator.filters[1].value(), -0.125);
        Ok(())
    }
}
