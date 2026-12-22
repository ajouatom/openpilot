use super::{
    bus::CanBus,
    flags as f,
    wire::{boolean, crc8, get, remove_counter, set, values, CanWriter, Values},
    Error,
};
use openpilot_can::Frame;

#[derive(serde::Deserialize)]
pub struct SteeringInput {
    pub bus: CanBus,
    pub flags: u32,
    pub frame: u32,
    pub enabled: bool,
    pub lat_active: bool,
    pub cc_lat_active: bool,
    pub longitudinal: bool,
    pub torque: f64,
    pub angle: f64,
    pub max_torque: f64,
    pub angle_control: bool,
}

#[derive(Default, serde::Deserialize)]
pub struct SteeringMessages {
    pub mdps: Option<Values>,
    pub touch: Option<Values>,
    pub lfa: Option<Values>,
    pub lfa_alt: Option<Values>,
    pub adrv_161: Option<Values>,
}

pub fn steering(writer: &mut CanWriter, input: &SteeringInput) -> Result<Vec<Frame>, Error> {
    let i = input;
    let data = if i.angle_control {
        values(&[
            ("LKA_MODE", 0.),
            ("LKA_ICON", if i.enabled { 2. } else { 1. }),
            ("TORQUE_REQUEST", 0.),
            ("VALUE63", 0.),
            ("STEER_REQ", 0.),
            ("HAS_LANE_SAFETY", 0.),
            ("LKA_ACTIVE", if i.lat_active { 3. } else { 0. }),
            ("VALUE64", 0.),
            ("LKAS_ANGLE_CMD", -i.angle),
            ("LKAS_ANGLE_ACTIVE", if i.lat_active { 2. } else { 1. }),
            (
                "LKAS_ANGLE_MAX_TORQUE",
                if i.lat_active { i.max_torque } else { 0. },
            ),
            ("NEW_SIGNAL_1", 10.),
            ("DampingGain", 9.),
            ("VALUE231", 146.),
            ("VALUE239", 1.),
            ("VALUE247", 255.),
            ("VALUE255", 255.),
        ])
    } else {
        values(&[
            ("LKA_MODE", 2.),
            ("LKA_ICON", if i.enabled { 2. } else { 1. }),
            ("TORQUE_REQUEST", i.torque),
            ("DampingGain", 100.),
            ("STEER_REQ", boolean(i.lat_active)),
            ("HAS_LANE_SAFETY", 0.),
            ("VALUE63", 0.),
            ("VALUE64", 100.),
        ])
    };
    let mut frames = Vec::with_capacity(2);
    if i.flags & f::HDA2 != 0 {
        if i.longitudinal {
            frames.push(writer.frame("LFA", i.bus.ecan, &data, None)?);
        }
        if i.flags & f::CAMERA_SCC == 0 {
            frames.push(writer.frame(
                if i.flags & f::ALT_STEERING != 0 {
                    "LKAS_ALT"
                } else {
                    "LKAS"
                },
                i.bus.acan,
                &data,
                None,
            )?);
        }
    } else {
        frames.push(writer.frame("LFA", i.bus.ecan, &data, None)?);
    }
    Ok(frames)
}

/// The stock camera is braking or steering in an emergency: its own steering
/// frames pass through untouched.
fn stock_emergency(adrv_161: Option<&Values>) -> Result<bool, Error> {
    adrv_161.map_or(Ok(false), |data| {
        Ok([11., 12., 13., 14., 15., 21., 22., 23., 24., 25., 26.]
            .contains(&get(data, "ALERTS_1")?))
    })
}

/// The stock angle `camera_steering` leaves on the bus instead of ours, left
/// positive like steeringAngleDeg. For the log only.
pub fn stock_angle(
    lfa_alt: Option<&Values>,
    adrv_161: Option<&Values>,
) -> Result<Option<f64>, Error> {
    match lfa_alt {
        Some(lfa) if stock_emergency(adrv_161)? => Ok(Some(-get(lfa, "LKAS_ANGLE_CMD")?)),
        _ => Ok(None),
    }
}

pub fn camera_steering(
    writer: &mut CanWriter,
    input: &SteeringInput,
    source: &SteeringMessages,
) -> Result<Vec<Frame>, Error> {
    let i = input;
    let emergency = stock_emergency(source.adrv_161.as_ref())?;
    let mut frames = Vec::with_capacity(4);
    if let Some(original) = &source.mdps {
        let mut data = original.clone();
        let counter = remove_counter(&mut data)?;
        if i.angle_control {
            if let Some(lfa) = &source.lfa_alt {
                data.insert("LFA2_ACTIVE".into(), get(lfa, "LKAS_ANGLE_ACTIVE")?);
            }
        } else if let Some(lfa) = &source.lfa {
            data.insert("LKA_ACTIVE".into(), boolean(get(lfa, "STEER_REQ")? == 1.));
        }
        if i.frame % 1000 < 40 {
            data.insert(
                "STEERING_COL_TORQUE".into(),
                get(&data, "STEERING_COL_TORQUE")? + 220.,
            );
        }
        frames.push(writer.frame("MDPS", i.bus.cam, &data, counter)?);
    }
    if i.frame.is_multiple_of(10) {
        if let Some(original) = &source.touch {
            let mut data = original.clone();
            if i.frame % 1000 < 40 {
                set(
                    &mut data,
                    &[
                        ("TOUCH_DETECT", 3.),
                        ("TOUCH1", 50.),
                        ("TOUCH2", 50.),
                        ("CHECKSUM_", 0.),
                    ],
                );
                let frame = writer.frame("STEER_TOUCH_2AF", 0, &data, None)?;
                let checked = frame.data.get(1..8).ok_or(Error::Numeric)?;
                data.insert(
                    "CHECKSUM_".into(),
                    f64::from(crc8(checked, 0x2f, 0xff, 0xff)),
                );
            }
            frames.push(writer.frame("STEER_TOUCH_2AF", i.bus.cam, &data, None)?);
        }
    }
    if i.angle_control {
        if let Some(original) = &source.lfa_alt {
            let mut data = original.clone();
            let counter = remove_counter(&mut data)?;
            if !emergency {
                set(
                    &mut data,
                    &[
                        ("LKAS_ANGLE_ACTIVE", if i.cc_lat_active { 2. } else { 1. }),
                        ("LKAS_ANGLE_CMD", -i.angle),
                        (
                            "LKAS_ANGLE_MAX_TORQUE",
                            if i.cc_lat_active { i.max_torque } else { 0. },
                        ),
                    ],
                );
            }
            frames.push(writer.frame("LFA_ALT", i.bus.ecan, &data, counter)?);
        }
        if let Some(original) = &source.lfa {
            let mut data = original.clone();
            let counter = remove_counter(&mut data)?;
            if !emergency {
                set(
                    &mut data,
                    &[
                        ("LKA_MODE", 0.),
                        ("LKA_ICON", if i.cc_lat_active { 2. } else { 1. }),
                        ("TORQUE_REQUEST", -1024.),
                        ("VALUE63", 0.),
                        ("STEER_REQ", 0.),
                        ("HAS_LANE_SAFETY", 0.),
                        ("LKA_ACTIVE", if i.cc_lat_active { 3. } else { 0. }),
                        ("VALUE64", 0.),
                        ("LKAS_ANGLE_CMD", -25.6),
                        ("LKAS_ANGLE_ACTIVE", 0.),
                        ("LKAS_ANGLE_MAX_TORQUE", 0.),
                        ("NEW_SIGNAL_1", 10.),
                    ],
                );
            }
            frames.push(writer.frame("LFA", i.bus.ecan, &data, counter)?);
        }
    } else if source.lfa.is_some() {
        let data = values(&[
            ("LKA_MODE", 2.),
            ("LKA_ICON", if i.lat_active { 2. } else { 1. }),
            ("TORQUE_REQUEST", i.torque),
            ("STEER_REQ", boolean(i.lat_active)),
            ("VALUE64", 0.),
            ("HAS_LANE_SAFETY", 0.),
            ("LKA_ACTIVE", 0.),
            ("DampingGain", if i.lat_active { 0. } else { 100. }),
        ]);
        frames.push(writer.frame("LFA", i.bus.ecan, &data, None)?);
    }
    Ok(frames)
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_can::dbc::Dbc;

    #[test]
    fn the_logged_angle_is_the_one_on_the_bus() {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let mut writer = CanWriter::from_dbc(std::sync::Arc::new(Dbc::load(&path).unwrap()));
        let input = SteeringInput {
            bus: CanBus::with_offset(0, true, 2),
            flags: f::CAMERA_SCC | f::ANGLE_CONTROL,
            frame: 50,
            enabled: true,
            lat_active: true,
            cc_lat_active: true,
            longitudinal: true,
            torque: 0.,
            angle: 12.,
            max_torque: 200.,
            angle_control: true,
        };
        // 21 and 11: stock emergency steering and braking. 1 only warns.
        for (alert, sent) in [(0., 12.), (1., 12.), (21., -30.), (11., -30.)] {
            let source = SteeringMessages {
                lfa_alt: Some(values(&[
                    ("COUNTER", 7.),
                    ("LKAS_ANGLE_ACTIVE", 2.),
                    ("LKAS_ANGLE_CMD", 30.),
                    ("LKAS_ANGLE_MAX_TORQUE", 250.),
                ])),
                adrv_161: Some(values(&[("ALERTS_1", alert)])),
                ..SteeringMessages::default()
            };
            let frames = camera_steering(&mut writer, &input, &source).unwrap();
            assert_eq!((frames.len(), frames[0].address), (1, 0xcb));
            // LKAS_ANGLE_CMD : 32|14@1-, factor -0.1, right positive.
            let raw = i16::from_le_bytes([frames[0].data[4], frames[0].data[5]]) << 2 >> 2;
            assert_eq!(f64::from(raw) * 0.1, sent);
            let stock = stock_angle(source.lfa_alt.as_ref(), source.adrv_161.as_ref()).unwrap();
            assert_eq!(stock, (sent < 0.).then_some(sent));
            assert_eq!(stock.unwrap_or(input.angle), sent);
        }
        assert_eq!(stock_angle(None, None).unwrap(), None);
    }
}
