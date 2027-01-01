use super::{Error, AUTO_SPEED_LIMIT, FSD_14, HAS_VEHICLE_BUS, MISSING_DAS_SETTINGS};
use crate::{
    core::Message,
    firmware::{Ecu, Firmware},
    vehicle_params::{self, FinishOptions},
};
use openpilot_cereal::car_capnp::car_params::{self, SafetyModel, SteerControlType};
use openpilot_params::Params;

pub struct ParamsInput<'a> {
    pub candidate: &'a str,
    pub fingerprints: &'a [(u8, Vec<(u32, usize)>)],
    pub firmware: &'a [Firmware],
    pub alpha_long: bool,
    pub settings: &'a Params,
}
fn contains(fingerprints: &[(u8, Vec<(u32, usize)>)], bus: u8, address: u32) -> bool {
    size(fingerprints, bus, address).is_some()
}
fn size(fingerprints: &[(u8, Vec<(u32, usize)>)], bus: u8, address: u32) -> Option<usize> {
    fingerprints
        .iter()
        .filter(|(b, _)| *b == bus)
        .flat_map(|(_, frames)| frames.iter())
        .find(|(a, _)| *a == address)
        .map(|(_, len)| *len)
}
pub fn parameters(input: ParamsInput<'_>) -> Result<Message, Error> {
    let mut message = vehicle_params::baseline(input.candidate)?;
    let platform = vehicle_params::platform(input.candidate)?;
    let mut cp = message.get_root::<car_params::Builder>()?;
    cp.set_brand("tesla");
    cp.set_steer_limit_timer(0.4);
    cp.set_steer_actuator_delay(0.1);
    cp.set_steer_at_standstill(true);
    cp.set_steer_control_type(SteerControlType::Angle);
    let mut flags = cp.reborrow_as_reader().get_flags();
    let mut safety = 0;
    // carrot 9518ffdc: only the observed Model Y Gen2 body protocol. Other buses
    // reuse 0x399 with other lengths; a car with UI_warning (0x311, 7 bytes) stays legacy.
    let fp = input.fingerprints;
    let hw4_gen2 = input.candidate == "TESLA_MODEL_Y"
        && size(fp, 2, 0x399) == Some(8)
        && size(fp, 0, 0x1e5) == Some(8)
        && size(fp, 0, 0x311) != Some(7);
    if hw4_gen2 {
        flags |= super::HW4_GEN2;
        safety |= super::SAFETY_HW4_GEN2;
        if [0x3f5, 0x40a].iter().all(|&a| size(fp, 1, a) == Some(8)) {
            flags |= super::HW4_GEN2_VEHICLE_BUS;
        }
    } else if !contains(fp, 2, 0x293) {
        flags |= MISSING_DAS_SETTINGS;
    }
    cp.set_radar_unavailable(hw4_gen2 || !contains(fp, 1, 0x410) || platform.dbc_radar.is_none());
    let vehicle = contains(input.fingerprints, 1, 0x3df);
    if vehicle {
        flags |= HAS_VEHICLE_BUS;
    }
    cp.set_alpha_longitudinal_available(true);
    if input.alpha_long {
        cp.set_openpilot_longitudinal_control(true);
        safety |= 1;
        let supported = matches!(input.candidate, "TESLA_MODEL_3" | "TESLA_MODEL_Y");
        if supported && input.settings.get_bool("TeslaDashSpeed")? {
            flags |= super::DASH_SPEED;
        }
        // Only one may move the car's set speed: with both switched on it is the ring.
        if supported
            && size(fp, 1, 0x3df) == Some(8)
            && size(fp, 1, 0x3c2) == Some(8)
            && input.settings.get_bool("TeslaSpeedSync")?
        {
            flags |= super::SPEED_SYNC;
            safety |= super::SAFETY_SPEED_SYNC;
        } else if vehicle && input.settings.get_bool("TeslaAutoSpeedLimit")? {
            flags |= AUTO_SPEED_LIMIT;
            safety |= 4;
        }
        cp.set_v_ego_stopping(0.1);
        cp.set_v_ego_starting(0.1);
        cp.set_stopping_decel_rate(0.3);
    }
    let versions: &[&[u8]] = match input.candidate {
        "TESLA_MODEL_3" => &[
            b"TeMYG4_Main_0.0.0 (77),E4HP015.04.5",
            b"TeMYG4_Main_0.0.0 (78),E4HP015.05.0",
        ],
        "TESLA_MODEL_Y" => &[
            b"TeMYG4_Legacy3Y_0.0.0 (6),Y4003.04.0",
            b"TeMYG4_Main_0.0.0 (77),Y4003.05.4",
        ],
        _ => &[],
    };
    if input
        .firmware
        .iter()
        .any(|fw| fw.ecu == Ecu::Eps && versions.contains(&fw.fw_version.as_slice()))
    {
        flags |= FSD_14;
        safety |= 2;
    }
    if input.alpha_long
        && matches!(input.candidate, "TESLA_MODEL_3" | "TESLA_MODEL_Y")
        && input.settings.get_bool("TeslaCanTrafficStop")?
    {
        flags |= super::CAN_TRAFFIC_STOP;
    }
    if vehicle
        && matches!(input.candidate, "TESLA_MODEL_3" | "TESLA_MODEL_Y")
        && input.settings.get_bool("TeslaAutoTurnSignals")?
    {
        flags |= super::AUTO_TURN_SIGNALS;
        safety |= 8; // TeslaSafetyFlags.AUTO_TURN_SIGNALS
    }
    cp.set_flags(flags);
    cp.set_dashcam_only(input.candidate == "TESLA_MODEL_X");
    let mut config = cp.reborrow().init_safety_configs(1).get(0);
    config.set_safety_model(SafetyModel::Tesla);
    config.set_safety_param(safety);
    vehicle_params::finish(
        cp,
        input.settings,
        FinishOptions {
            firmware: input.firmware,
        },
    )?;
    Ok(message)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brands::tesla::{AUTO_TURN_SIGNALS, CAN_TRAFFIC_STOP};

    /// opendbc test_auto_turn_signals.py and test_traffic_control.py: the lamps
    /// need the vehicle bus, the signal stop openpilot longitudinal.
    #[test]
    fn a_switch_alone_sets_no_flag_without_its_bus_or_longitudinal() {
        let temp = tempfile::tempdir().unwrap();
        let settings = Params::open(temp.path(), "d").unwrap();
        for switch in [false, true] {
            settings.put_bool("TeslaAutoTurnSignals", switch).unwrap();
            settings.put_bool("TeslaCanTrafficStop", switch).unwrap();
            for (bus, alpha_long) in [(false, false), (false, true), (true, false), (true, true)] {
                let fingerprints = [(1, if bus { vec![(0x3df, 8)] } else { Vec::new() })];
                let message = parameters(ParamsInput {
                    candidate: "TESLA_MODEL_3",
                    fingerprints: &fingerprints,
                    firmware: &[],
                    alpha_long,
                    settings: &settings,
                })
                .unwrap();
                let cp = message.get_root_as_reader::<car_params::Reader>().unwrap();
                let (lamps, stop) = (switch && bus, switch && alpha_long);
                assert_eq!(cp.get_flags() & AUTO_TURN_SIGNALS != 0, lamps);
                assert_eq!(cp.get_flags() & CAN_TRAFFIC_STOP != 0, stop);
                let safety = cp.get_safety_configs().unwrap().get(0).get_safety_param();
                assert_eq!(safety, u16::from(alpha_long) | if lamps { 8 } else { 0 });
            }
        }
    }

    /// opendbc test_auto_turn_signals.py: the wheel needs the switch, the vehicle bus and alpha long.
    #[test]
    fn the_automatic_speed_wheel_needs_its_switch() {
        let temp = tempfile::tempdir().unwrap();
        let settings = Params::open(temp.path(), "d").unwrap();
        for (switch, bus, alpha_long) in [
            (true, true, true),
            (false, true, true),
            (true, false, true),
            (true, true, false),
        ] {
            settings.put_bool("TeslaAutoSpeedLimit", switch).unwrap();
            let fingerprints = [(1, if bus { vec![(0x3df, 8)] } else { Vec::new() })];
            let message = parameters(ParamsInput {
                candidate: "TESLA_MODEL_Y",
                fingerprints: &fingerprints,
                firmware: &[],
                alpha_long,
                settings: &settings,
            })
            .unwrap();
            let cp = message.get_root_as_reader::<car_params::Reader>().unwrap();
            let wheel = switch && bus && alpha_long;
            assert_eq!(cp.get_flags() & AUTO_SPEED_LIMIT != 0, wheel);
            let safety = cp.get_safety_configs().unwrap().get(0).get_safety_param();
            assert_eq!(safety, u16::from(alpha_long) | if wheel { 4 } else { 0 });
        }
    }
    /// carrot interface.py: both switches on, and only the ring moves the set speed.
    #[test]
    fn the_ring_goes_before_the_automatic_wheel_where_the_wheel_is_on_the_bus() {
        use crate::brands::tesla::{speed_sync::selected, DASH_SPEED, SPEED_SYNC};
        let temp = tempfile::tempdir().unwrap();
        let settings = Params::open(temp.path(), "d").unwrap();
        for key in ["TeslaSpeedSync", "TeslaAutoSpeedLimit", "TeslaDashSpeed"] {
            settings.put_bool(key, true).unwrap();
        }
        let both = vec![(0x3df, 8), (0x3c2, 8)];
        for (bus, alpha_long, flags, safety) in [
            (both.clone(), true, SPEED_SYNC | DASH_SPEED, 1 | 32),
            (vec![(0x3df, 8)], true, AUTO_SPEED_LIMIT | DASH_SPEED, 1 | 4),
            (Vec::new(), true, DASH_SPEED, 1),
            (both, false, 0, 0),
        ] {
            let message = parameters(ParamsInput {
                candidate: "TESLA_MODEL_Y",
                fingerprints: &[(1, bus)],
                firmware: &[],
                alpha_long,
                settings: &settings,
            })
            .unwrap();
            let cp = message.get_root_as_reader::<car_params::Reader>().unwrap();
            let mask = SPEED_SYNC | DASH_SPEED | AUTO_SPEED_LIMIT;
            assert_eq!(cp.get_flags() & mask, flags);
            let config = cp.get_safety_configs().unwrap().get(0);
            assert_eq!(config.get_safety_param(), safety);
            assert_eq!(selected(cp), flags & SPEED_SYNC != 0);
        }
    }
}
