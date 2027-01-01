use super::{
    cluster_hud::HudInput, controller_control::Command, controller_model::Model,
    controller_settings::Settings, lead, state::State, Error,
};
use openpilot_cereal::car_capnp::{car_control, car_state};

/// A setting of the cluster's pictures. While it cannot be read the pictures
/// stay as they are: the steering and the speed commands go out with them.
pub fn display_int(settings: &openpilot_params::Params, key: &str, last: i32) -> i32 {
    static REPORTED: std::sync::Once = std::sync::Once::new();
    super::parameters::setting_int(settings, key).unwrap_or_else(|error| {
        REPORTED.call_once(|| eprintln!("card: {key} not read: {error}"));
        last
    })
}

pub fn input(
    input: (car_control::Reader<'_>, &State, &Model),
    context: (&Settings, &Command, u32, i32),
) -> Result<HudInput, Error> {
    let (cc, state, model) = input;
    let (settings, command, frame, lane_check) = context;
    let candidate = state.config.candidate.as_str();
    let cs = state.out.get_root_as_reader::<car_state::Reader<'_>>()?;
    let hud = cc.get_hud_control()?;
    let display = lead::nearest(&model.leads);
    let hda = state
        .inputs
        .captured("lfahda_cluster")?
        .map(|data| super::wire::get(&data, "HDA_CntrlModSta"))
        .transpose()?
        .unwrap_or(0.);
    Ok(HudInput {
        frame,
        dm_alert: hud.get_driver_monitoring_alert(),
        enabled: cc.get_enabled(),
        active: cc.get_lat_active(),
        main_enabled: cs.get_cruise_state()?.get_available(),
        lat_enabled: cs.get_lat_enabled(),
        nav_active: hud.get_active_carrot() > 1,
        navi_available: cs.get_vehicle_navi_available(),
        hdp_use: display_int(&state.settings, "HDPuse", 0),
        set_speed: command.speed,
        gap: f64::from(hud.get_lead_distance_bars()),
        lead_visible: display.is_some(),
        lead_distance: display.map_or(0., |lead| lead.d_rel.clamp(0.1, 204.5)),
        paddle: state.paddle > 0,
        paddle_mode: settings.paddle,
        hda_mode: hda,
        steering_angle: f64::from(cs.get_steering_angle_deg()),
        soft_hold: u8::try_from(state.soft_hold).map_err(|_| Error::Numeric)?,
        trailer: state.trailer_connected,
        lane_check,
        lane_lines: [cs.get_left_lane_line(), cs.get_right_lane_line()],
        lane_visible: [hud.get_left_lane_visible(), hud.get_right_lane_visible()],
        lane_depart: [hud.get_left_lane_depart(), hud.get_right_lane_depart()],
        stock_lane_lines: pv5_stock_lane_lines(state, cs.get_can_valid())?,
        change_available: model.change_available,
        blindspot: [cs.get_left_blindspot(), cs.get_right_blindspot()],
        blinker: [cs.get_left_blinker(), cs.get_right_blinker()],
        desire: model.desire,
        standstill: cs.get_standstill(),
        ccnc: super::ccnc_display::CcncInput {
            // joongyu01/carrot-wip-dev has no key for these items and no
            // IONIQ 9 / EV9 lane exception: always on, every CCNC car.
            // CcncClusterDisplay only adds the cluster_extras items now.
            display: true,
            traffic_background: true,
            traffic_state: hud.get_traffic_state(),
            desired_distance: f64::from(hud.get_desired_distance()),
            visual_alert: hud.get_visual_alert()? != car_control::h_u_d_control::VisualAlert::None,
            alert_type: hud
                .get_alert_type()
                .ok()
                .and_then(|text| text.to_str().ok())
                .unwrap_or_default()
                .to_owned(),
            lat_hud: hud.get_lat_hud_state(),
            lane_probs: model.lane_probs,
            non_dbc_car: super::ccnc_display::non_dbc_car(candidate),
            engine_mode: state.virtual_shift.active(),
            gap_popup_without_hdp: candidate == "HYUNDAI_TUCSON_4TH_GEN",
            lane_wip_car: false,
        },
    })
}

/// carrot 6a9225b5: display only. The PV5 camera's own 0x161 lane-line states,
/// from a single newest frame at most 250 ms old; 0/1/2/4/6 are DBC display
/// states and 8 appears in PV5 captures. Never fed to lane control.
fn pv5_stock_lane_lines(state: &State, can_valid: bool) -> Result<Option<[Option<f64>; 2]>, Error> {
    if state.config.candidate != "KIA_PV5" || !can_valid {
        return Ok(None);
    }
    let parser = &state.inputs.cam;
    let Some(message) = parser
        .dbc
        .names
        .get("ADRV_0x161")
        .and_then(|address| parser.states.get(address))
    else {
        return Ok(None);
    };
    let Some(&stamp) = message.timestamps.back() else {
        return Ok(None);
    };
    // carrot's now_nanos is the CAN batch time: the newest parser update.
    let now = state.inputs.pt.last_update.max(parser.last_update);
    // An older packet delivered after a newer one, or a same-time batch, is ambiguous.
    if stamp == 0
        || now < stamp
        || now - stamp > 250_000_000
        || parser.last_update < stamp
        || message.timestamps.iter().any(|&t| t > stamp)
        || message.timestamps.iter().filter(|&&t| t == stamp).count() != 1
    {
        return Ok(None);
    }
    let Some(data) = state.inputs.captured("adrv_0x161")? else {
        return Ok(None);
    };
    let display = |name: &str| {
        data.get(name)
            .copied()
            .filter(|value| [0., 1., 2., 4., 6., 8.].contains(value))
    };
    Ok(Some([display("LANELINE_LEFT"), display("LANELINE_RIGHT")]))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_picture_setting_that_cannot_be_read_stays_as_it_was() {
        let root = tempfile::tempdir().unwrap();
        let params = openpilot_params::Params::open(root.path(), "d").unwrap();
        for key in [
            "LaneLineCheck",
            "CcncClusterDisplay",
            "CcncFrontRadarSide",
            "HDPuse",
        ] {
            assert_eq!(display_int(&params, key, 1), 0);
            params.put(key, b"2").unwrap();
            assert_eq!(display_int(&params, key, 1), 2);
        }
        let unreadable = tempfile::tempdir().unwrap();
        let params = openpilot_params::Params::open(unreadable.path(), "d").unwrap();
        for key in [
            "LaneLineCheck",
            "CcncClusterDisplay",
            "CcncFrontRadarSide",
            "HDPuse",
        ] {
            // A directory cannot be read, also by root.
            std::fs::create_dir(params.directory().join(key)).unwrap();
            assert_eq!(display_int(&params, key, 1), 1);
        }
    }
}
