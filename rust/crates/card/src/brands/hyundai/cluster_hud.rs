use super::{
    ccnc_display::{self, CcncDisplay, CcncInput, LANE_LINE_UNSEEN},
    cluster_fields,
    wire::{set, Values},
    Error,
};

#[cfg_attr(test, derive(Default))]
pub struct HudInput {
    pub frame: u32,
    pub dm_alert: u8,
    pub enabled: bool,
    pub active: bool,
    pub main_enabled: bool,
    pub lat_enabled: bool,
    pub nav_active: bool,
    pub navi_available: bool,
    pub hdp_use: i32,
    pub set_speed: f64,
    pub gap: f64,
    pub lead_visible: bool,
    pub lead_distance: f64,
    pub paddle: bool,
    pub paddle_mode: i32,
    pub hda_mode: f64,
    pub steering_angle: f64,
    pub soft_hold: u8,
    pub trailer: bool,
    pub lane_check: i32,
    pub lane_lines: [i16; 2],
    pub lane_visible: [bool; 2],
    pub lane_depart: [bool; 2],
    /// carrot 6a9225b5: KIA_PV5 camera's own fresh lane-line display states.
    pub stock_lane_lines: Option<[Option<f64>; 2]>,
    pub change_available: [bool; 2],
    pub blindspot: [bool; 2],
    pub blinker: [bool; 2],
    pub desire: u16,
    pub standstill: bool,
    /// CcncClusterDisplay / CcncTrafficBackground inputs (carrot PR580).
    pub ccnc: CcncInput,
}

pub fn hud(data: &mut Values, i: &HudInput, display: &mut CcncDisplay) -> Result<(), Error> {
    let stock = data.clone();
    let hdp = match i.hdp_use {
        1 => i.enabled && i.nav_active,
        2 => i.enabled,
        _ => false,
    };
    let ccnc = &i.ccnc;
    // Steering pauses at standstill; keep the steering/lane-change icons as if
    // it were active.
    let lat_icon = i.active || (i.enabled && i.lat_enabled && i.standstill);
    let traffic_state = if ccnc.traffic_background {
        display.traffic_state(ccnc.traffic_state, i.frame)
    } else {
        0
    };
    set(
        data,
        &[
            (
                "SETSPEED",
                if i.main_enabled {
                    if hdp {
                        6.
                    } else if i.enabled {
                        3.
                    } else {
                        1.
                    }
                } else {
                    0.
                },
            ),
            (
                "SETSPEED_HUD",
                if i.main_enabled {
                    if hdp {
                        5.
                    } else if i.enabled {
                        3.
                    } else {
                        1.
                    }
                } else {
                    0.
                },
            ),
            ("vSetDis", (i.set_speed + 0.5).trunc()),
            // Real gap bars under the HDP colors too.
            ("DISTANCE", i.gap),
            (
                "DISTANCE_LEAD",
                if i.lead_visible {
                    if i.enabled {
                        2.
                    } else if i.main_enabled || ccnc.display {
                        1.
                    } else {
                        0.
                    }
                } else {
                    0.
                },
            ),
            (
                "DISTANCE_CAR",
                if hdp {
                    3.
                } else if i.enabled {
                    2.
                } else if i.main_enabled {
                    1.
                } else {
                    0.
                },
            ),
            (
                "DISTANCE_SPACING",
                if hdp && i.gap != 4. {
                    // HDP spacing style for gaps 1-3.
                    3.
                } else if hdp {
                    5.
                } else if i.enabled {
                    1.
                } else {
                    0.
                },
            ),
            (
                "BACKGROUND",
                ccnc_display::traffic_background(traffic_state).unwrap_or_else(|| {
                    background(
                        i.enabled,
                        i.active,
                        i.paddle,
                        i.paddle_mode,
                        [1, 2].contains(&i.desire),
                    )
                }),
            ),
            ("CENTERLINE", if i.hda_mode > 0. { 1. } else { 0. }),
            (
                "CAR_CIRCLE",
                if hdp {
                    2.
                } else if i.enabled {
                    1.
                } else {
                    0.
                },
            ),
            (
                "NAV_ICON",
                if i.nav_active || i.navi_available {
                    if i.enabled {
                        2.
                    } else if i.main_enabled {
                        1.
                    } else {
                        0.
                    }
                } else {
                    0.
                },
            ),
            (
                "HDA_ICON",
                if hdp {
                    5.
                } else if i.enabled {
                    2.
                } else if i.main_enabled {
                    1.
                } else {
                    0.
                },
            ),
            (
                "LFA_ICON",
                if hdp {
                    5.
                } else if lat_icon {
                    2.
                } else if i.lat_enabled {
                    1.
                } else {
                    0.
                },
            ),
            (
                "LKA_ICON",
                if lat_icon {
                    4.
                } else if i.lat_enabled {
                    3.
                } else {
                    0.
                },
            ),
            ("FCA_ALT_ICON", 0.),
        ],
    );
    if ccnc.display {
        // Blue when engaged, white otherwise; the ring marks the gap
        // openpilot keeps while engaged, else the stock value stays.
        data.insert(
            "TARGET".into(),
            if i.lead_visible {
                if i.enabled {
                    1.
                } else {
                    3.
                }
            } else {
                0.
            },
        );
        if i.enabled && ccnc.desired_distance > 0. {
            data.insert(
                "TARGET_DISTANCE".into(),
                ccnc.desired_distance.clamp(0.1, 204.5),
            );
        }
    } else {
        data.insert(
            "TARGET".into(),
            if i.lead_visible && i.enabled { 1. } else { 0. },
        );
        data.insert("TARGET_DISTANCE".into(), i.lead_distance);
    }
    cluster_fields::hide_alerts(data, true, i.soft_hold, i.trailer)?;
    if ccnc.display {
        display.alerts(data, ccnc, i.enabled, i.frame)?;
    }
    cluster_fields::driver_monitoring_alert(data, i.dm_alert, &stock)?;
    display.gap_popup(data, ccnc, (hdp, i.main_enabled), i.gap, i.frame);
    // An unseen line is drawn as nothing (14), a dashed camera line dashed.
    let lane_display = ccnc.display && !ccnc.lane_wip_car;
    let mut seen = i.lane_visible;
    if lane_display {
        for (index, seen) in seen.iter_mut().enumerate() {
            // Hide only when both miss: the model drops all lines for 2-3 s
            // mid lane change, the camera drops them in 26% of stops.
            let unseen = ccnc
                .lane_probs
                .is_some_and(|probs| display.lane_unseen(index, probs[index], i.frame));
            *seen = *seen && (!unseen || i.lane_lines[index].div_euclid(10) > 0);
        }
    }
    cluster_fields::lane_lines(data, (i.steering_angle, i.active, 0));
    for (side, index) in [("LEFT", 0), ("RIGHT", 1)] {
        let color = if i.change_available[index] { 6. } else { 2. };
        let warn = if i.lane_check >= 1 {
            !matches!(i.lane_lines[index].rem_euclid(10), 0 | 5)
        } else {
            i.lane_lines[index].div_euclid(10) == 2
        };
        let color = if warn || i.blindspot[index] {
            4.
        } else {
            color
        };
        let lane = if i.trailer {
            if i.lane_visible[index] {
                2.
            } else {
                0.
            }
        } else if i.lane_depart[index] {
            if (i.frame / 50).is_multiple_of(2) {
                4.
            } else {
                1.
            }
        } else if let Some(stock) = i
            .stock_lane_lines
            .and_then(|lines| lines[index])
            .filter(|stock| color == 2. || *stock == 4.)
        {
            // Departure/BSD/boundary and availability colors win; the camera's
            // orange also beats the green availability cue (carrot 6a9225b5).
            stock
        } else if lane_display {
            // An orange warning line stays.
            if seen[index] || color == 4. {
                ccnc_display::dashed_lane_line(color, i.lane_lines[index], ccnc.non_dbc_car)
            } else {
                LANE_LINE_UNSEEN
            }
        } else if i.lane_visible[index] {
            color
        } else {
            0.
        };
        data.insert(
            std::sync::Arc::<str>::from(format!("LANELINE_{side}")),
            lane,
        );
        data.insert(
            std::sync::Arc::<str>::from(format!("LCA_{side}_ARROW")),
            if i.blinker[index] { 2. } else { 0. },
        );
        data.insert(
            std::sync::Arc::<str>::from(format!("LCA_{side}_ICON")),
            if lat_icon {
                if i.trailer || i.blindspot[index] {
                    1.
                } else {
                    2.
                }
            } else {
                0.
            },
        );
        let desire = match index {
            0 => matches!(i.desire, 1 | 3),
            1 => matches!(i.desire, 2 | 4),
            _ => false,
        };
        data.insert(
            std::sync::Arc::<str>::from(format!("LANE_{side}")),
            if !i.trailer && desire { 1. } else { 0. },
        );
    }
    if ccnc.display {
        ccnc_display::highlight(data, ccnc.lat_hud, i.desire)?;
    }
    Ok(())
}

pub fn background(
    enabled: bool,
    active: bool,
    paddle: bool,
    paddle_mode: i32,
    turning: bool,
) -> f64 {
    if (active && turning) || (paddle_mode > 0 && paddle) {
        6.
    } else if enabled {
        1.
    } else if active {
        3.
    } else {
        7.
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn input(candidate: &str) -> HudInput {
        HudInput {
            gap: 4.,
            main_enabled: true,
            ccnc: CcncInput::for_car(candidate),
            ..Default::default()
        }
    }

    fn render(display: &mut CcncDisplay, i: &HudInput, stock: &[(&str, f64)]) -> Values {
        let mut data = super::super::wire::values(&[
            ("ALERTS_1", 0.),
            ("ALERTS_2", 0.),
            ("ALERTS_3", 0.),
            ("ALERTS_4", 0.),
            ("ALERTS_5", 0.),
            ("SOUNDS_3", 0.),
        ]);
        set(&mut data, stock);
        hud(&mut data, i, display).unwrap();
        data
    }

    #[test]
    fn tucson_gap_popup_follows_the_confirmed_bars_without_hdp() {
        let mut display = CcncDisplay::default();
        let mut i = input("HYUNDAI_TUCSON_4TH_GEN");
        // 0x161 is sent every five controller frames. A camera gap popup
        // alone must never trigger or extend our popup.
        for (frame, gap, popup) in [
            (0, 0., 0.),
            (5, 4., 0.),
            (10, 3., 9.),
            (15, 2., 8.),
            (20, 1., 7.),
            (215, 1., 7.),
            (220, 1., 0.),
            (225, 4., 10.),
        ] {
            i.frame = frame;
            i.gap = gap;
            let data = render(&mut display, &i, &[("ALERTS_3", 8.)]);
            assert_eq!(data["DISTANCE"], gap);
            assert_eq!(data["ALERTS_3"], popup, "frame {frame}");
        }
    }

    #[test]
    fn tucson_gap_popup_needs_cruise_main_on() {
        let mut display = CcncDisplay::default();
        let mut i = input("HYUNDAI_TUCSON_4TH_GEN");
        i.main_enabled = false;
        for (frame, gap) in [(0, 4.), (5, 3.), (10, 2.)] {
            i.frame = frame;
            i.gap = gap;
            assert_eq!(
                render(&mut display, &i, &[])["ALERTS_3"],
                0.,
                "frame {frame}"
            );
        }
        // Main on again: the next change pops up as before.
        i.main_enabled = true;
        i.frame = 15;
        i.gap = 1.;
        assert_eq!(render(&mut display, &i, &[])["ALERTS_3"], 7.);
    }

    #[test]
    fn gap_popup_clears_on_invalid_bars_and_restarts_from_a_baseline() {
        for invalid in [0., -1., 5., 2.5, f64::NAN, f64::INFINITY] {
            let mut display = CcncDisplay::default();
            let mut i = input("HYUNDAI_TUCSON_4TH_GEN");
            for (gap, popup) in [(4., 0.), (3., 9.), (invalid, 0.), (2., 0.), (1., 7.)] {
                i.gap = gap;
                assert_eq!(render(&mut display, &i, &[])["ALERTS_3"], popup);
                i.frame += 5;
            }
        }
    }

    #[test]
    fn gap_popup_yields_to_warnings_without_restarting_its_timer() {
        let mut display = CcncDisplay::default();
        let mut i = input("HYUNDAI_TUCSON_4TH_GEN");
        i.ccnc.display = true;
        render(&mut display, &i, &[]);
        i.gap = 2.;
        for (field, value) in [
            ("ALERTS_1", 1.),
            ("ALERTS_2", 9.),
            ("ALERTS_3", 18.),
            ("ALERTS_4", 83.),
            ("ALERTS_5", 7.),
        ] {
            i.frame += 5;
            let data = render(&mut display, &i, &[(field, value)]);
            assert_eq!(data[field], value);
            assert_eq!(
                data["ALERTS_3"],
                if field == "ALERTS_3" { value } else { 0. }
            );
        }
        i.frame = 30;
        i.dm_alert = 3;
        let data = render(&mut display, &i, &[]);
        assert_eq!(
            (data["ALERTS_2"], data["SOUNDS_2"], data["ALERTS_3"]),
            (2., 3., 0.)
        );
        i.frame = 35;
        i.dm_alert = 0;
        i.ccnc.visual_alert = true;
        assert_eq!(render(&mut display, &i, &[])["ALERTS_3"], 0.);
        i.frame = 40;
        i.ccnc.visual_alert = false;
        i.ccnc.alert_type = "steerSaturated/warning".into();
        let data = render(&mut display, &i, &[]);
        assert_eq!((data["ALERTS_3"], data["SOUNDS_4"]), (18., 2.));
        i.ccnc.alert_type.clear();
        i.frame = 200;
        assert_eq!(render(&mut display, &i, &[])["ALERTS_3"], 8.);
        i.frame = 205;
        assert_eq!(render(&mut display, &i, &[])["ALERTS_3"], 0.);
    }

    #[test]
    fn gap_popup_expires_across_frame_wrap_and_stays_expired() {
        let mut display = CcncDisplay::default();
        let mut i = input("HYUNDAI_TUCSON_4TH_GEN");
        i.frame = u32::MAX - 100;
        render(&mut display, &i, &[]);
        i.gap = 2.;
        let start = u32::MAX - 95;
        for (frame, popup) in [(start, 8.), (100, 8.), (105, 0.), (start, 0.)] {
            i.frame = frame;
            assert_eq!(render(&mut display, &i, &[])["ALERTS_3"], popup);
        }
    }

    #[test]
    fn gap_popup_still_requires_hdp_on_other_cars() {
        for candidate in ["KIA_EV4", "KIA_PV5", "HYUNDAI_IONIQ_5_PE"] {
            let mut display = CcncDisplay::default();
            let mut i = input(candidate);
            i.ccnc.display = true;
            i.enabled = true;
            i.hdp_use = 1;
            for (nav, gap, popup) in [
                (false, 4., 0.),
                (false, 3., 0.),
                (true, 3., 0.),
                (true, 2., 8.),
                (false, 2., 0.),
                (true, 2., 0.),
                (true, 1., 7.),
            ] {
                i.nav_active = nav;
                i.gap = gap;
                assert_eq!(
                    render(&mut display, &i, &[])["ALERTS_3"],
                    popup,
                    "{candidate}"
                );
                i.frame += 5;
            }
        }
    }
}
