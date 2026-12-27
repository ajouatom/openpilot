use crate::decode::read_frame;
use crate::log_capnp::{event, live_calibration_data::Status};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Calibration {
    pub status: &'static str,
    pub pitch: Option<f32>,
    pub yaw: Option<f32>,
}

fn degrees(radians: f32) -> Option<f32> {
    let tenths = (f64::from(radians).to_degrees() * 10.0).round_ties_even();
    let value = (tenths / 10.0) as f32;
    value.is_finite().then_some(value)
}

/// Read one persisted CalibrationParams Event. Angles are in degrees rounded
/// to one decimal place. Uncalibrated devices have no angles.
pub fn parse_calibration(bytes: &[u8]) -> Option<Calibration> {
    let message = read_frame(bytes).ok()?;
    let root = message.get_root::<event::Reader>().ok()?;
    root.total_size().ok()?;
    let event::LiveCalibration(payload) = root.which().ok()? else {
        return None;
    };
    if !root.has_live_calibration() {
        return None;
    }
    let calibration = payload.ok()?;
    let status = match calibration.get_cal_status().ok()? {
        Status::Uncalibrated => {
            return Some(Calibration {
                status: "uncalibrated",
                pitch: None,
                yaw: None,
            });
        }
        Status::Calibrated => "calibrated",
        Status::Invalid => "invalid",
        Status::Recalibrating => "recalibrating",
    };
    let rpy = calibration.get_rpy_calib().ok()?;
    if rpy.len() < 3 {
        return None;
    }
    Some(Calibration {
        status,
        pitch: Some(degrees(rpy.get(1))?),
        yaw: Some(degrees(rpy.get(2))?),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use capnp::{message::Builder, serialize::write_message_to_words};

    fn frame(status: Status, angles: &[f32]) -> Vec<u8> {
        let mut message = Builder::new_default();
        let mut calibration = message
            .init_root::<event::Builder>()
            .init_live_calibration();
        calibration.set_cal_status(status);
        let mut rpy = calibration.init_rpy_calib(angles.len() as u32);
        for (index, angle) in angles.iter().enumerate() {
            rpy.set(index as u32, *angle);
        }
        write_message_to_words(&message)
    }

    #[test]
    fn preserves_status_and_rounds_pitch_and_yaw_in_degrees() {
        assert_eq!(
            parse_calibration(&frame(Status::Uncalibrated, &[])),
            Some(Calibration {
                status: "uncalibrated",
                pitch: None,
                yaw: None,
            })
        );
        for (status, name) in [
            (Status::Calibrated, "calibrated"),
            (Status::Invalid, "invalid"),
            (Status::Recalibrating, "recalibrating"),
        ] {
            assert_eq!(
                parse_calibration(&frame(status, &[0.3, 0.1, -0.2])),
                Some(Calibration {
                    status: name,
                    pitch: Some(5.7),
                    yaw: Some(-11.5),
                })
            );
        }
    }

    #[test]
    fn rejects_wrong_event_truncation_trailing_data_and_oversize() {
        let mut other = Builder::new_default();
        other.init_root::<event::Builder>().init_device_state();
        assert_eq!(parse_calibration(&write_message_to_words(&other)), None);
        let mut bytes = frame(Status::Calibrated, &[0.0; 3]);
        for end in 0..bytes.len() {
            assert_eq!(parse_calibration(&bytes[..end]), None);
        }
        bytes.extend([0; 8]);
        assert_eq!(parse_calibration(&bytes), None);
        bytes.resize(crate::MAX_FRAME_BYTES + 1, 0);
        assert_eq!(parse_calibration(&bytes), None);
    }

    #[test]
    fn rejects_incomplete_or_non_finite_angles() {
        assert_eq!(
            parse_calibration(&frame(Status::Calibrated, &[0.0; 2])),
            None
        );
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, f32::MAX] {
            for angles in [[0.0, bad, 0.0], [0.0, 0.0, bad]] {
                assert_eq!(parse_calibration(&frame(Status::Calibrated, &angles)), None);
            }
        }
    }
}
