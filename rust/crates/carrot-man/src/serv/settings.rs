use serde::{Deserialize, Serialize};

const fn default_true() -> bool {
    true
}
const fn default_one() -> f64 {
    1.0
}
const fn default_three() -> f64 {
    3.0
}
const fn default_camera_end() -> f64 {
    7.0
}

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Settings {
    pub bump_speed: f64,
    pub bump_time: f64,
    pub bump_end_distance: f64,
    pub control_end: f64,
    #[serde(default = "default_camera_end")]
    pub vehicle_control_end: f64,
    pub rear_hold_distance: f64,
    pub control_mode: i64,
    pub vehicle_can_control: i64,
    pub school_control: bool,
    #[serde(default)]
    pub vehicle_curve_control: bool,
    #[serde(default = "default_true")]
    pub vehicle_curve_mpp_control: bool,
    #[serde(default = "default_true")]
    pub vehicle_ramp_curve_control: bool,
    #[serde(default = "default_one")]
    pub vehicle_curve_speed_factor: f64,
    #[serde(default = "default_three")]
    pub vehicle_curve_control_end: f64,
    #[serde(default)]
    pub vehicle_junction_assist: bool,
    pub camera_control_mode: i64,
    pub safety_factor: f64,
    /// GpsSpeedCalib on: the learned true speed / vEgo (speed_calib.rs), so
    /// camera and section targets mean true speed. 0 = targets unchanged.
    #[serde(default)]
    pub gps_speed_ratio: f64,
    /// VehicleNaviSectionAvgControl: card already gives an unlocked section
    /// allowance in cluster speed, so gps_speed_ratio leaves the section alone.
    #[serde(default)]
    pub section_avg_control: bool,
    pub deceleration: f64,
    pub countdown_mode: i64,
    pub turn_speed_mode: i64,
    pub map_turn_factor: f64,
    pub auto_turn_speed: f64,
    pub auto_turn_map_change: i64,
    pub auto_turn_control: i64,
    pub auto_turn_end: f64,
    /// AtcLaneCount (default on): start ATC lane changes earlier on wide roads.
    #[serde(default)]
    pub atc_lane_count: bool,
    /// AtcTurnPointShift (default on): where the car turns, not TMAP's point
    /// (left turns start before it, right turns after it); see turn.rs.
    #[serde(default)]
    pub atc_turn_point_shift: bool,
    /// AtcLaneChangeTime (s per lane, default 8): travel allowed per ATC lane
    /// change before a turn or fork at the road limit; 0 when unset in tests
    /// means turn::LANE_CHANGE_S.
    #[serde(default)]
    pub atc_lane_change_time: f64,
    /// AtcGapSeek (default off): ease off while a blind-spot car blocks an
    /// ATC lane change toward a turn; see gap.rs.
    #[serde(default)]
    pub atc_gap_seek: bool,
    /// AtcMerge (default on): one ATC lane change from an on-ramp into the
    /// main line where the node-link's ramp meets it; see merge.rs.
    #[serde(default)]
    pub atc_merge: bool,
    /// UseHiPass (default off): no ATC slowdown at a tollgate.
    #[serde(default)]
    pub use_hipass: bool,
    /// VehicleNaviRouteDrive (default off): stock-navigation TBT drives ATC
    /// without an external navigation (vehicle_tbt.rs).
    #[serde(default)]
    pub vehicle_navi_route_drive: bool,
    /// VehicleNaviAtcSeparateSettings and the VehicleNaviAtc* values used
    /// instead of AutoTurnControl* while stock TBT drives ATC.
    #[serde(default)]
    pub vehicle_navi_atc_separate: bool,
    #[serde(default)]
    pub vehicle_navi_atc_mode: i64,
    #[serde(default)]
    pub vehicle_navi_atc_turn_speed: f64,
    #[serde(default)]
    pub vehicle_navi_atc_highway_speed: f64,
    #[serde(default)]
    pub vehicle_navi_atc_turn_end: f64,
    #[serde(default)]
    pub vehicle_navi_atc_map_change: bool,
    pub curve_lower_limit: f64,
    /// AutoCurveSpeedTurnLowerLimit (km/h, 0 = off): the vision and route
    /// curve floor near an intersection turn, in place of curve_lower_limit.
    #[serde(default)]
    pub turn_lower_limit: f64,
    pub is_metric: bool,
    pub road_limit_offset: f64,
    pub curve_factor: f64,
    pub language: String,
}

impl Settings {
    pub fn curve_factor(params: &openpilot_params::Params) -> Result<f64, crate::Error> {
        let raw = params.get("AutoCurveSpeedFactor")?.unwrap_or_default();
        let value = openpilot_beepd::integer(&raw)
            .map_err(|_| crate::Error::Contract("invalid curve factor"))?;
        Ok(f64::from(value) * 0.01)
    }
    pub fn read(params: &openpilot_params::Params) -> Result<Self, crate::Error> {
        let integer = |key: &str| -> Result<i64, crate::Error> {
            let bytes = params.get(key)?.unwrap_or_default();
            openpilot_beepd::integer(&bytes)
                .map(i64::from)
                .map_err(|_| crate::Error::Contract("invalid integer Params"))
        };
        let value = |key| -> Result<f64, crate::Error> {
            num_traits::ToPrimitive::to_f64(&integer(key)?)
                .ok_or(crate::Error::Contract("integer Params conversion"))
        };
        let camera_end = |key: &str| -> Result<f64, crate::Error> {
            let seconds = params.get_scalar_or_default(key, |raw| {
                std::str::from_utf8(raw).ok()?.trim().parse::<u8>().ok()
            })?;
            Ok(seconds
                .filter(|v| (3..=20).contains(v))
                .map_or_else(default_camera_end, f64::from))
        };
        let map_turn = params.get("MapTurnSpeedFactor")?.unwrap_or_default();
        let map_turn = openpilot_calibrationd::parameters::parse_float(&map_turn)
            .map_err(|_| crate::Error::Contract("invalid float Params"))?;
        let language = match params.get("LanguageSetting") {
            Ok(Some(value)) if !value.is_empty() => Some(value),
            Ok(_) => params.get("lang").ok().flatten(),
            Err(_) => None,
        };
        let language = match language.as_deref() {
            Some(b"main_ko") => "ko",
            Some(b"main_zh-CHS") => "zh",
            _ => "en",
        };
        let curve_lower = params
            .get("AutoCurveSpeedLowerLimit")?
            .filter(|v| !v.is_empty())
            .ok_or(crate::Error::Contract("missing curve lower limit"))?;
        let curve_lower = std::str::from_utf8(&curve_lower)
            .map_err(|_| crate::Error::Contract("invalid curve lower limit"))?
            .trim()
            .parse::<i64>()
            .map_err(|_| crate::Error::Contract("invalid curve lower limit"))?;
        Ok(Self {
            bump_speed: value("AutoNaviSpeedBumpSpeed")?,
            bump_time: value("AutoNaviSpeedBumpTime")?,
            bump_end_distance: value("AutoNaviSpeedBumpEndDistance")?.clamp(0., 5000.) * 0.01,
            control_end: camera_end("AutoNaviSpeedCtrlEnd")?,
            vehicle_control_end: camera_end("VehicleNaviSpeedCtrlEnd")?,
            rear_hold_distance: value("AutoNaviRearCameraHoldDistance")?.clamp(0., 300.),
            control_mode: integer("AutoNaviSpeedCtrlMode")?,
            vehicle_can_control: integer("VehicleNaviCanControl")?.clamp(0, 3),
            school_control: params.get_bool("VehicleNaviSchoolZoneControl")?,
            vehicle_curve_control: params.get_bool("VehicleNaviCurveControl")?,
            vehicle_curve_mpp_control: params
                .get("VehicleNaviCurveMppControl")?
                .is_none_or(|v| v.is_empty() || v.as_slice() != b"0"),
            vehicle_ramp_curve_control: params
                .get("VehicleNaviRampCurveControl")?
                .is_none_or(|v| v.is_empty() || v.as_slice() != b"0"),
            vehicle_curve_speed_factor: {
                let raw = integer("VehicleNaviCurveSpeedFactor")?;
                let factor = if raw <= 0 { 100 } else { raw };
                (factor as f64 * 0.01).clamp(0.5, 3.0)
            },
            vehicle_curve_control_end: {
                match params.get("VehicleNaviCurveCtrlEnd")? {
                    Some(v) if !v.is_empty() => value("VehicleNaviCurveCtrlEnd")?.max(0.),
                    _ => 3.0,
                }
            },
            vehicle_junction_assist: params.get_bool("VehicleNaviJunctionAssist")?,
            camera_control_mode: integer("VehicleSpeedCameraControlMode")?.clamp(0, 3),
            safety_factor: value("AutoNaviSpeedSafetyFactor")? * 0.01,
            gps_speed_ratio: if params.get_bool("GpsSpeedCalib")? {
                let raw = params.get("GpsSpeedRatio")?.unwrap_or_default();
                openpilot_calibrationd::parameters::parse_float(&raw).unwrap_or(0.)
            } else {
                0.
            },
            section_avg_control: params.get_bool("VehicleNaviSectionAvgControl")?,
            deceleration: value("AutoNaviSpeedDecelRate")? * 0.01,
            countdown_mode: integer("AutoNaviCountDownMode")?,
            turn_speed_mode: integer("TurnSpeedControlMode")?,
            map_turn_factor: map_turn * 0.01,
            auto_turn_speed: value("AutoTurnControlSpeedTurn")?,
            auto_turn_map_change: integer("AutoTurnMapChange")?,
            auto_turn_control: integer("AutoTurnControl")?,
            auto_turn_end: value("AutoTurnControlTurnEnd")?,
            // Rust-only ATC options: off unless set, as in joongyu01/carrot-wip-dev.
            atc_lane_count: params.get("AtcLaneCount")?.is_some() && integer("AtcLaneCount")? == 1,
            atc_turn_point_shift: params.get("AtcTurnPointShift")?.is_some()
                && integer("AtcTurnPointShift")? == 1,
            atc_lane_change_time: params
                .get("AtcLaneChangeTime")?
                .and_then(|v| std::str::from_utf8(&v).ok()?.trim().parse::<f64>().ok())
                .filter(|v| v.is_finite())
                .unwrap_or(8.)
                .clamp(3., 15.),
            atc_gap_seek: params.get("AtcGapSeek")?.is_some() && integer("AtcGapSeek")? == 1,
            atc_merge: params.get("AtcMerge")?.is_some() && integer("AtcMerge")? == 1,
            use_hipass: params.get_bool("UseHiPass")?,
            vehicle_navi_route_drive: params.get_bool("VehicleNaviRouteDrive")?,
            vehicle_navi_atc_separate: params.get_bool("VehicleNaviAtcSeparateSettings")?,
            // carrot_serv `_get_int_param(key, default)`: the default when unreadable.
            vehicle_navi_atc_mode: integer("VehicleNaviAtcMode").unwrap_or(0),
            vehicle_navi_atc_turn_speed: integer("VehicleNaviAtcTurnSpeed").unwrap_or(20) as f64,
            vehicle_navi_atc_highway_speed: (integer("VehicleNaviAtcHighwaySpeed").unwrap_or(0)
                as f64)
                .clamp(0., 120.),
            vehicle_navi_atc_turn_end: integer("VehicleNaviAtcTurnEnd").unwrap_or(6) as f64,
            vehicle_navi_atc_map_change: params.get_bool("VehicleNaviAtcMapChange")?,
            curve_lower_limit: num_traits::ToPrimitive::to_f64(&curve_lower)
                .ok_or(crate::Error::Contract("curve lower limit conversion"))?,
            // Unset or unreadable means off: the ordinary floor everywhere.
            turn_lower_limit: params
                .get("AutoCurveSpeedTurnLowerLimit")?
                .and_then(|v| std::str::from_utf8(&v).ok()?.trim().parse::<f64>().ok())
                .filter(|v| v.is_finite())
                .unwrap_or(0.)
                .clamp(0., 200.),
            is_metric: params.get_bool("IsMetric")?,
            road_limit_offset: value("AutoRoadSpeedLimitOffset")?,
            curve_factor: value("AutoCurveSpeedFactor")? * 0.01,
            language: language.into(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::Settings;

    #[test]
    fn camera_times_default_independently_for_missing_or_invalid_values() {
        let root = tempfile::tempdir().unwrap();
        let params = openpilot_params::Params::open(root.path(), "d").unwrap();
        params.put("AutoCurveSpeedLowerLimit", b"30").unwrap();
        let times = || {
            let s = Settings::read(&params).unwrap();
            (s.control_end, s.vehicle_control_end)
        };
        assert_eq!(times(), (7., 7.));
        params.put("AutoNaviSpeedCtrlEnd", b"3").unwrap();
        for raw in ["", "2", "21", "12s", "6.5", "999999999999"] {
            params
                .put("VehicleNaviSpeedCtrlEnd", raw.as_bytes())
                .unwrap();
            assert_eq!(times(), (3., 7.));
        }
        params.put("VehicleNaviSpeedCtrlEnd", b"20").unwrap();
        assert_eq!(times(), (3., 20.));
        params.put("AutoNaviSpeedCtrlEnd", b"\xff").unwrap();
        assert_eq!(times(), (7., 20.));
    }
}
