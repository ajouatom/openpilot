//! joongyu01/carrot-wip-dev (hyundaicanfd.py `create_ccnc_messages`): what the
//! CCNC cluster shows while a lane change is held off or queued.
//! - `carState.naviRoundabout` (lane_hold.rs: Kick and automatic lane changes
//!   are held off after a roundabout sign): the flashing-red background,
//!   engaged or not. A traffic-light background still wins.
//! - `carState.naviTunnel`: a lane change asked for in a banned tunnel waits
//!   for driver torque, so the cluster says why, for at least 2 s.
//! - `modelV2.meta.laneChangeDouble`: a double one-touch queued a second lane
//!   change. Shown until that change starts.
//! - `modelV2.meta.desireLog` ends in `TOLD`: the lane change asked for goes nowhere, for want
//!   of a lane or because of its line. The C4 says which.
use super::{
    wire::{get, Values},
    Error,
};

/// 0x161 BACKGROUND 6 "FLASHING RED" (an active model turn uses it too).
const HOLD_BACKGROUND: f64 = 6.;
/// 0x161 ALERTS_4 215 "this tunnel is not operable" (cluster test 21, 10-29).
/// Not a DBC value: only clusters seen to draw it (`ccnc_display::non_dbc_car`).
const TUNNEL_REFUSAL_TEXT: (&str, f64) = ("ALERTS_4", 215.);
const TUNNEL_REFUSAL_FRAMES: u32 = 200;
/// 0x1ea AUTOLANECHANGE_MSG 3 "Analyzing driving lane" (DBC value): the
/// cluster has no text for a queued change, the user picked this one (11-09).
const DOUBLE_CHANGE_TEXT: f64 = 3.;
/// 10 "Not an operable lane" (DBC value).
const DENIED_TEXT: f64 = 10.;

/// What one 0x161 frame reads.
#[derive(Clone, Copy, Debug, Default)]
pub struct HoldInput {
    pub frame: u32,
    /// `carState.naviRoundabout`.
    pub roundabout: bool,
    /// `carState.naviTunnel`.
    pub tunnel: bool,
    pub lat_active: bool,
    pub blinker: [bool; 2],
    pub desire: u16,
    pub non_dbc_car: bool,
}

#[derive(Debug, Default)]
pub struct HoldDisplay {
    tunnel_refusal_until: u32,
}

impl HoldDisplay {
    /// Runs on the 0x161 frame `cluster_hud::hud` has filled: its background
    /// is a traffic light's 5 / 8 or one of 6 / 1 / 3 / 7, and the alert texts
    /// that beat this one are already in.
    pub fn adrv161(&mut self, data: &mut Values, i: &HoldInput) -> Result<(), Error> {
        if i.roundabout && !matches!(get(data, "BACKGROUND")?, 5. | 8.) {
            data.insert("BACKGROUND".into(), HOLD_BACKGROUND);
        }
        if matches!(i.desire, 3 | 4) {
            // The change started (driver torque): nothing refused any more.
            self.tunnel_refusal_until = 0;
        } else if i.tunnel && i.lat_active && i.blinker[0] != i.blinker[1] {
            // One side, not hazards.
            self.tunnel_refusal_until = i.frame + TUNNEL_REFUSAL_FRAMES;
        }
        let (field, value) = TUNNEL_REFUSAL_TEXT;
        if i.non_dbc_car && i.frame < self.tunnel_refusal_until && get(data, field)? == 0. {
            data.insert(field.into(), value);
        }
        Ok(())
    }
}

/// 0x1ea: the queued second change of a double one-touch, or a change that goes nowhere.
pub fn adrv1ea(data: &mut Values, lane_change_double: bool, denied: bool) {
    if denied {
        // The car's own message in this field stays.
        if data.get("AUTOLANECHANGE_MSG") == Some(&0.) {
            data.insert("AUTOLANECHANGE_MSG".into(), DENIED_TEXT);
        }
    } else if lane_change_double {
        data.insert("AUTOLANECHANGE_MSG".into(), DOUBLE_CHANGE_TEXT);
    }
}

#[cfg(test)]
mod tests {
    use super::super::wire::values;
    use super::*;

    fn frame161(background: f64) -> Values {
        values(&[("BACKGROUND", background), ("ALERTS_4", 0.)])
    }

    // test_ccnc_cluster.py test_model_turn_background_requires_active_steering
    #[test]
    fn roundabout_flashes_red_engaged_or_not_and_a_traffic_light_wins() {
        let mut display = HoldDisplay::default();
        let hold = HoldInput {
            roundabout: true,
            ..HoldInput::default()
        };
        // Engaged, steering only, turning, nothing on.
        for background in [1., 3., 6., 7.] {
            let mut data = frame161(background);
            display.adrv161(&mut data, &hold).unwrap();
            assert_eq!(data["BACKGROUND"], 6.);
        }
        for background in [5., 8.] {
            let mut data = frame161(background);
            display.adrv161(&mut data, &hold).unwrap();
            assert_eq!(data["BACKGROUND"], background);
        }
        let mut data = frame161(1.);
        display.adrv161(&mut data, &HoldInput::default()).unwrap();
        assert_eq!(data["BACKGROUND"], 1.);
    }

    // test_ccnc_cluster.py test_tunnel_lane_change_refusal_text
    #[test]
    fn a_lever_in_a_banned_tunnel_shows_the_refusal_for_two_seconds() {
        // 215 is not in the DBC: IONIQ 5 PE / GN7 / EV4 only.
        for (non_dbc_car, text) in [(true, 215.), (false, 0.)] {
            let mut display = HoldDisplay::default();
            let mut alerts_4 = |frame: u32, blinker: bool, tunnel: bool, desire: u16| {
                let mut data = frame161(1.);
                let input = HoldInput {
                    frame,
                    roundabout: false,
                    tunnel,
                    lat_active: true,
                    blinker: [blinker, false],
                    desire,
                    non_dbc_car,
                };
                display.adrv161(&mut data, &input).unwrap();
                data["ALERTS_4"]
            };
            assert_eq!(alerts_4(0, false, true, 0), 0.);
            assert_eq!(alerts_4(100, true, true, 0), text, "waiting: say why");
            assert_eq!(alerts_4(295, false, true, 0), text, "2 s after the lamp");
            assert_eq!(alerts_4(300, false, true, 0), 0.);
            assert_eq!(alerts_4(400, true, false, 0), 0., "outside a tunnel");
            assert_eq!(alerts_4(500, true, true, 0), text);
            assert_eq!(alerts_4(505, true, true, 3), 0., "driver torque started it");
        }
    }

    #[test]
    fn hazards_idle_steering_and_a_shown_text_get_no_refusal() {
        let ask = HoldInput {
            frame: 100,
            tunnel: true,
            lat_active: true,
            blinker: [false, true],
            non_dbc_car: true,
            ..HoldInput::default()
        };
        let hazards = HoldInput {
            blinker: [true, true],
            ..ask
        };
        let idle = HoldInput {
            lat_active: false,
            ..ask
        };
        for input in [hazards, idle] {
            let mut data = frame161(1.);
            HoldDisplay::default().adrv161(&mut data, &input).unwrap();
            assert_eq!(data["ALERTS_4"], 0.);
        }
        let mut data = values(&[("BACKGROUND", 1.), ("ALERTS_4", 83.)]);
        HoldDisplay::default().adrv161(&mut data, &ask).unwrap();
        assert_eq!(data["ALERTS_4"], 83.);
    }

    // test_ccnc_cluster.py test_double_lane_change_shows_analyzing_lane_on_the_cluster
    #[test]
    fn a_queued_double_lane_change_and_one_that_goes_nowhere_say_so() {
        for (double, denied, expected) in [
            (false, false, 0.),
            (true, false, 3.),
            (false, true, 10.),
            (true, true, 10.),
        ] {
            let mut data = values(&[("AUTOLANECHANGE_MSG", 0.)]);
            adrv1ea(&mut data, double, denied);
            assert_eq!(data["AUTOLANECHANGE_MSG"], expected);
        }
        let mut data = values(&[("AUTOLANECHANGE_MSG", 1.)]);
        adrv1ea(&mut data, false, true);
        assert_eq!(data["AUTOLANECHANGE_MSG"], 1.);
    }
}
