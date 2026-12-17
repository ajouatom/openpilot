use super::{
    bus::CanBus,
    camera_sync::{CameraSync, SyncInput},
    cluster_fields,
    cluster_hud::{self, HudInput},
    flags as f,
    lead::Lead,
    wire::{get, remove_counter, set, CanWriter, Values},
    Error,
};
use openpilot_can::Frame;

#[derive(Default)]
pub struct ClusterMessages<'a> {
    pub lfahda: Option<&'a Values>,
    pub adrv161: Option<&'a Values>,
    pub adrv200: Option<&'a Values>,
    pub adrv1ea: Option<&'a Values>,
    pub ccnc162: Option<&'a Values>,
    pub buttons: Option<&'a Values>,
    pub buttons_alt2: Option<&'a Values>,
    pub scc: Option<&'a Values>,
}

/// Cluster state carrot keeps on `create_ccnc_messages`.
#[derive(Default)]
pub struct ClusterState {
    pub sync: CameraSync,
    pub display: super::ccnc_display::CcncDisplay,
    pub side_radar: super::side_radar::SideRadar,
    pub extras: super::cluster_extras::Extras,
}

pub struct ClusterInput<'a> {
    pub bus: CanBus,
    pub flags: u32,
    pub hud: HudInput,
    pub main_mode: bool,
    pub acc_mode: f64,
    pub speed: f64,
    pub stopping: bool,
    pub interlock: bool,
    pub button_name: &'a str,
    pub lane_changing: u8,
    pub corner_radar: i32,
    pub debug: i32,
    pub leads: &'a [Lead],
    pub path: (&'a [f64], &'a [f64]),
    pub hud_lateral: Option<f64>,
    pub lane_warnings: [bool; 2],
    pub scc_main_ready: bool,
    /// For the camera set-speed/gap sync (carrot PR580).
    pub set_kph: f64,
    pub v_ego_cluster: f64,
    pub metric: bool,
    /// CcncFrontRadarSide and the radar side leads it draws.
    pub front_radar_side: super::side_radar::Mode,
    pub side_leads: [Option<super::side_radar::SideLead>; 2],
    /// CcncClusterDisplay extras and the CanfdDebug probe.
    pub extras: &'a super::cluster_extras::ExtrasInput,
}

fn apply_lane_markings(data: &mut Values, hud: &HudInput) {
    use openpilot_carrot_state::lane_marking::Paint;
    if hud.trailer || matches!(hud.desire, 3 | 4) {
        return;
    }
    for (side, field) in ["LANELINE_LEFT", "LANELINE_RIGHT"].into_iter().enumerate() {
        let Some(marking) = hud.ccnc.lane_markings[side] else {
            continue;
        };
        if marking.paint == Paint::Yellow {
            let lca_icon = if side == 0 {
                "LCA_LEFT_ICON"
            } else {
                "LCA_RIGHT_ICON"
            };
            if data.get(lca_icon) == Some(&2.) {
                data.insert(lca_icon.into(), 4.);
            }
        }
        let Some(base) = data.get(field).copied() else {
            continue;
        };
        // Leave warnings, blind spots and missing boundaries to the stock overlay.
        if !(hud.lane_visible[side] && !hud.lane_depart[side] && !hud.blindspot[side])
            || ![2., 6., 8., 10.].contains(&base)
        {
            continue;
        }
        let value = match marking.paint {
            Paint::Yellow => 4., // Qualified4's yellow-line presentation uses OEM orange.
            Paint::White if hud.ccnc.non_dbc_car => {
                match (marking.dashed, base == 6. || base == 10.) {
                    (true, false) => 8.,
                    (true, true) => 10.,
                    (false, false) => 2.,
                    (false, true) => 6.,
                }
            }
            // A verified blue code is unavailable for the stock cluster.
            Paint::White | Paint::Blue => continue,
        };
        data.insert(field.into(), value);
    }
}

/// The camera's SCC output is replaced only with openpilot longitudinal control.
/// Keep its MAIN available for OEM display objects independently of engagement.
pub(super) fn keep_stock_scc_main(i: &ClusterInput<'_>, source: &ClusterMessages<'_>) -> bool {
    i.corner_radar > 0
        && source.scc.is_some()
        && source.lfahda.is_some()
        && i.scc_main_ready
        && i.speed.is_finite()
        && i.speed > 3.
        && !i.interlock
}

pub use super::cluster_buttons::alt2_request;

pub fn messages(
    writer: &mut CanWriter,
    state: &mut ClusterState,
    i: &ClusterInput<'_>,
    source: &ClusterMessages<'_>,
) -> Result<Vec<Frame>, Error> {
    if i.flags & f::CAMERA_SCC == 0 {
        return Ok(Vec::new());
    }
    let frame = i.hud.frame;
    let hda = match source.lfahda {
        Some(data) => get(data, "HDA_CntrlModSta")?,
        None => 0.,
    };
    let lfa = match source.lfahda {
        Some(data) => get(data, "HDA_LFA_SymSta")?,
        None => 0.,
    };
    let mut result = Vec::with_capacity(6);
    if frame.is_multiple_of(2) {
        if source.buttons_alt2.is_some() {
            result.push(alt2_request(writer, i, source)?);
        } else if let Some(original) = source.buttons {
            let mut data = original.clone();
            let driver_pressed = get(original, "LFA_BTN")? != 0.
                || get(original, "CRUISE_BUTTONS")? != 0.
                || original
                    .get("ADAPTIVE_CRUISE_MAIN_BTN")
                    .copied()
                    .unwrap_or(0.)
                    != 0.
                || original
                    .get("NORMAL_CRUISE_MAIN_BTN")
                    .copied()
                    .unwrap_or(0.)
                    != 0.;
            data.insert("NORMAL_CRUISE_MAIN_BTN".into(), 0.);
            state.sync.note_driver(frame, driver_pressed);
            if keep_stock_scc_main(i, source)
                && !i.hud.enabled
                && !i.main_mode
                && !driver_pressed
                && frame % 200 > 10
                && frame % 200 <= 16
            {
                data.insert("ADAPTIVE_CRUISE_MAIN_BTN".into(), 1.);
            }
            if lfa == 0. && !frame.is_multiple_of(200) && frame % 200 < 12 {
                data.insert("LFA_BTN".into(), 1.);
            }
            if i.hud.enabled && !i.interlock {
                if !i.main_mode {
                    if frame % 200 > 10 && frame % 200 <= 16 && i.speed > 3. {
                        data.insert("ADAPTIVE_CRUISE_MAIN_BTN".into(), 1.);
                    }
                } else if [0., 4.].contains(&i.acc_mode) {
                    if frame % 200 > 10 && frame % 200 <= 16 && i.speed > 3. {
                        data.insert("CRUISE_BUTTONS".into(), 2.);
                    }
                } else if source
                    .scc
                    .is_some_and(|data| data.get("InfoDisplay") == Some(&4.))
                {
                    if frame % 30 > 10 && frame % 30 <= 16 && !i.stopping {
                        data.insert("CRUISE_BUTTONS".into(), 2.);
                    }
                } else if let Some(button) = source
                    .scc
                    .map(|scc| {
                        Ok::<_, Error>(state.sync.button(
                            &SyncInput {
                                camera_set: get(scc, "VSetDis")?,
                                camera_gap: get(scc, "DISTANCE_SETTING")?,
                                acc_mode: i.acc_mode,
                                set_kph: i.set_kph,
                                v_ego: i.speed,
                                v_ego_cluster: i.v_ego_cluster,
                                metric: i.metric,
                                bars: i.hud.gap,
                            },
                            frame,
                        ))
                    })
                    .transpose()?
                    .filter(|button| *button != 0)
                {
                    // carrot PR580: keep the camera's stock SCC set speed and
                    // gap in step for a drop-out hand-over.
                    data.insert("CRUISE_BUTTONS".into(), f64::from(button));
                } else if source
                    .adrv1ea
                    .is_some_and(|data| data.get("HDA_MODE2") == Some(&0.))
                    && frame % 1000 > 10
                    && frame % 1000 <= 16
                    && i.speed > 3.
                {
                    data.insert("ADAPTIVE_CRUISE_MAIN_BTN".into(), 1.);
                }
            }
            result.push(writer.frame(i.button_name, i.bus.cam, &data, None)?);
        }
    }
    if frame.is_multiple_of(5) {
        if let Some(original) = source.adrv161 {
            let mut data = original.clone();
            let counter = remove_counter(&mut data)?;
            cluster_hud::hud(&mut data, &i.hud, &mut state.display)?;
            super::cluster_extras::adrv161(&mut data, i.extras)?;
            apply_lane_markings(&mut data, &i.hud);
            result.push(writer.frame("ADRV_0x161", i.bus.ecan, &data, counter)?);
        }
        if let Some(original) = source.adrv200 {
            let mut data = original.clone();
            let counter = remove_counter(&mut data)?;
            data.insert("TauGapSet".into(), i.hud.gap);
            result.push(writer.frame("ADRV_0x200", i.bus.ecan, &data, counter)?);
        }
        if let Some(original) = source.adrv1ea {
            let mut data = original.clone();
            let counter = remove_counter(&mut data)?;
            set(
                &mut data,
                &[
                    (
                        "LEFT_BLINK_HOLD",
                        if i.lane_changing == 3 { 1. } else { 0. },
                    ),
                    (
                        "RIGHT_BLINK_HOLD",
                        if i.lane_changing == 4 { 1. } else { 0. },
                    ),
                ],
            );
            cluster_fields::lane_lines(
                &mut data,
                (i.hud.steering_angle, i.hud.active, i.hud.desire),
            );
            cluster_fields::normalize_corner(&mut data, false)?;
            result.push(writer.frame("ADRV_0x1ea", i.bus.ecan, &data, counter)?);
        }
        if let Some(original) = source.ccnc162 {
            let mut data = original.clone();
            let counter = remove_counter(&mut data)?;
            cluster_fields::normalize_corner(&mut data, true)?;
            let front = get(&data, "FF_DETECT")?;
            if [1., 2.].contains(&front) {
                data.insert("FF_DETECT".into(), front + 2.);
            }
            cluster_fields::front_lead(&mut data, (i.leads, i.path, i.hud.enabled, i.hud_lateral))?;
            state
                .side_radar
                .apply(&mut data, i.front_radar_side, i.side_leads, i.speed)?;
            super::cluster_extras::ccnc162(&mut data, i.extras)?;
            if (i.lane_warnings[0] && !i.hud.blinker[0])
                || (i.lane_warnings[1] && !i.hud.blinker[1])
            {
                data.insert("VIBRATE".into(), 1.);
            }
            cluster_fields::hide_service_warning(&mut data);
            if i.debug > 0 {
                set(&mut data, &[("FAULT_LSS", 0.), ("FAULT_DAS", 0.)]);
            }
            let mut message = writer.frame("CCNC_0x162", i.bus.ecan, &data, counter)?;
            // CcncClusterDisplay: HDP icon while cruise or steering is engaged;
            // bit 188 has no DBC name, so checked clusters only.
            if i.hud.ccnc.display && i.hud.ccnc.non_dbc_car && (i.hud.enabled || i.hud.active) {
                super::ccnc_display::set_raw_bits(
                    &mut message,
                    &[super::ccnc_display::HDP_ICON_BIT],
                    1,
                );
            }
            result.push(message);
        }
    }
    if i.corner_radar > 0 && hda == 0. {
        let bytes = match frame % 500 {
            10 | 20 | 30 => Some([0., 0., 128., 138., 50., 48., 1., 0.]),
            40 | 50 | 60 => Some([255.; 8]),
            _ => None,
        };
        if let Some(bytes) = bytes {
            let data = bytes
                .into_iter()
                .enumerate()
                .map(|(index, value)| (format!("BYTE_{}", index + 1), value))
                .map(|(k, v)| (std::sync::Arc::<str>::from(k), v))
                .collect();
            result.push(writer.frame("NEW_MSG_4B9", i.bus.cam, &data, None)?);
        }
    }
    Ok(result)
}

pub struct LfaClusterAlert<'a> {
    pub dm_alert: u8,
    pub suppress: bool,
    pub lfa: Option<&'a Values>,
    pub mdps: Option<&'a Values>,
    pub scc: Option<&'a Values>,
    /// HDA_AutoSetSpdSta / UpdtSta / Val (cluster_extras).
    pub auto_set: Option<[f64; 3]>,
}

pub fn lfa_cluster(
    writer: &mut CanWriter,
    bus: CanBus,
    source: Option<&Values>,
    active: [bool; 2],
    alert: &LfaClusterAlert<'_>,
) -> Result<Vec<Frame>, Error> {
    let Some(original) = source else {
        return Ok(Vec::new());
    };
    let mut data = original.clone();
    let counter = remove_counter(&mut data)?;
    set(
        &mut data,
        &[
            ("HDA_CntrlModSta", if active[0] { 2. } else { 0. }),
            ("HDA_LFA_SymSta", if active[1] { 2. } else { 0. }),
        ],
    );
    if alert.suppress
        && active[1]
        && data.get("HDA_InfoPUDis") == Some(&3.)
        && data.get("HDA_InfoPUDis1") == Some(&0.)
        && data.get("HDA_LFA_WrnSnd") == Some(&0.)
        && alert
            .lfa
            .is_some_and(|v| v.get("FCA_SYSWARN") == Some(&1.) && v.get("VALUE63") == Some(&15.))
        && alert
            .mdps
            .is_some_and(|v| v.get("LKA_FAULT") == Some(&0.) && v.get("LFA2_FAULT") == Some(&0.))
        && alert
            .scc
            .is_some_and(|v| v.get("SysFailState") == Some(&0.))
    {
        data.insert("HDA_InfoPUDis".into(), 0.);
    }
    if (1..=3).contains(&alert.dm_alert)
        && data.get("HDA_InfoPUDis") == Some(&0.)
        && data.get("HDA_InfoPUDis1") == Some(&0.)
    {
        data.insert("HDA_InfoPUDis".into(), 5.);
    }
    super::cluster_extras::apply_auto_set(&mut data, alert.auto_set);
    Ok(vec![writer.frame(
        "LFAHDA_CLUSTER",
        bus.ecan,
        &data,
        counter,
    )?])
}

pub fn lfa_icon(
    writer: &mut CanWriter,
    bus: CanBus,
    source: Option<&Values>,
    active: [bool; 2],
    dm_alert: u8,
) -> Result<Vec<Frame>, Error> {
    let Some(original) = source else {
        return Ok(Vec::new());
    };
    let mut data = original.clone();
    let counter = remove_counter(&mut data)?;
    set(
        &mut data,
        &[
            (
                "LFA_ICON",
                if active[0] {
                    2.
                } else if active[1] {
                    1.
                } else {
                    0.
                },
            ),
            (
                "LKA_ICON",
                if active[0] {
                    4.
                } else if active[1] {
                    3.
                } else {
                    0.
                },
            ),
        ],
    );
    cluster_fields::hide_alerts(&mut data, false, 0, false)?;
    cluster_fields::driver_monitoring_alert(&mut data, dm_alert, original)?;
    Ok(vec![writer.frame(
        "ADRV_0x161",
        bus.ecan,
        &data,
        counter,
    )?])
}

#[cfg(test)]
mod lane_marking_tests {
    use super::*;
    use openpilot_carrot_state::lane_marking::{Marking, Paint};

    #[test]
    fn preserve_departure_bsd_and_unseen_lane_indications() {
        let mut hud = HudInput {
            lane_visible: [true, true],
            lane_depart: [true, false],
            blindspot: [false, true],
            ..Default::default()
        };
        hud.ccnc.lane_markings = [Some(Marking {
            paint: Paint::Yellow,
            dashed: true,
        }); 2];
        let mut data = Values::from([("LANELINE_LEFT".into(), 2.), ("LANELINE_RIGHT".into(), 6.)]);
        let stock = data.clone();
        apply_lane_markings(&mut data, &hud);
        assert_eq!(data, stock);
        hud.lane_depart = [false; 2];
        hud.blindspot = [false; 2];
        hud.lane_visible[0] = false;
        apply_lane_markings(&mut data, &hud);
        assert_eq!(data["LANELINE_LEFT"], 2.);
        assert_eq!(data["LANELINE_RIGHT"], 4.);
    }

    #[test]
    fn only_supported_clusters_show_white_dashes_and_none_show_blue() {
        let mut hud = HudInput {
            lane_visible: [true; 2],
            ..Default::default()
        };
        hud.ccnc.lane_markings = [Paint::White, Paint::Blue].map(|paint| {
            Some(Marking {
                paint,
                dashed: true,
            })
        });
        let mut data = Values::from([("LANELINE_LEFT".into(), 6.), ("LANELINE_RIGHT".into(), 2.)]);
        let stock = data.clone();
        apply_lane_markings(&mut data, &hud);
        assert_eq!(data, stock);
        hud.ccnc.non_dbc_car = true;
        hud.desire = 3;
        apply_lane_markings(&mut data, &hud);
        assert_eq!(data, stock);
        hud.desire = 0;
        apply_lane_markings(&mut data, &hud);
        assert_eq!(data["LANELINE_LEFT"], 10.);
        assert_eq!(data["LANELINE_RIGHT"], 2.);
    }
}
