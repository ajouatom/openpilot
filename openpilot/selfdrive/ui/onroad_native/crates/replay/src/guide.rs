//! 길 안내와 신호, 속도를 바꾸는 이유.

use arrayvec::ArrayVec;
use model::{
    ActiveCarrot, AssistAction, AssistColor, Indicator, IndicatorStatus, LaneGuide, Navigation, Signal,
    SignalAssist, SpeedLimits, SpeedOverride, SpeedOverrideKind, TurnGuide,
};
use serde_json::Value;

use crate::frame::Origin;
use crate::json::{first_text, flag, integer_or, single, single_or, text};

pub fn read_navigation(raw: &Value, origin: Origin) -> Navigation {
    Navigation {
        signal: read_signal(&raw["trafficState"]),
        carrot_signal: read_signal(&raw["trafficStateCarrot"]),
        signal_paused: flag(&raw["signalDetectionPaused"]),
        signal_assist: read_signal_assist(&raw["signalAssist"], origin),
        speed_limits: SpeedLimits {
            camera_kph: single_or(&raw["speedLimit"]["camKph"], 0.0),
            camera_kind: integer_or(&raw["speedLimit"]["signType"], 0),
            road_kph: single_or(&raw["speedLimit"]["roadKph"], 0.0),
        },
        turn: read_turn(&raw["tbt"], origin),
        lanes: read_lanes(&raw["laneInfo"]),
        indicator: read_indicator(&raw["indicator"]),
        junction: text(&raw["junctionBadge"]),
        source: read_source(&raw["navi"]),
        vehicle_navi: flag(&raw["vehicleNaviAvailable"]),
        route_active: flag(&raw["routeActive"]),
        active_carrot: read_active_carrot(&raw["activeCarrot"]),
        road_name: match origin {
            Origin::Recording => String::new(),
            Origin::Scene => text(&raw["carrotRoadName"]),
        },
        curve_speed_kph: single(&raw["curveSpeedKph"]),
        curve_is_ramp: flag(&raw["curveIsRamp"]),
        speed_override: read_speed_override(&raw["override"]),
    }
}

fn read_signal(raw: &Value) -> Signal {
    match integer_or(raw, 0) {
        1 => Signal::Red,
        2 => Signal::Green,
        _ => Signal::None,
    }
}

fn read_signal_assist(raw: &Value, origin: Origin) -> Option<SignalAssist> {
    let assist = raw.is_object().then(|| SignalAssist {
        color: match integer_or(&raw["color"], 0) {
            ..=0 => AssistColor::None,
            1 => AssistColor::Red,
            2 => AssistColor::Green,
            3.. => AssistColor::Amber,
        },
        action: match integer_or(&raw["action"], 0) {
            ..=0 => AssistAction::None,
            1 => AssistAction::Stop,
            2 => AssistAction::Caution,
            3.. => AssistAction::Go,
        },
        stale: flag(&raw["stale"]),
    })?;
    // 근거도 개입도 없는 기록은 표시하지 않는다.
    (origin == Origin::Scene || assist != SignalAssist::default()).then_some(assist)
}

fn read_turn(raw: &Value, origin: Origin) -> Option<TurnGuide> {
    let mut guide = raw.is_object().then(|| TurnGuide {
        turn: integer_or(&raw["xTurnInfo"], 0).max(0),
        turn_distance: single_or(&raw["xDistToTurn"], 0.0),
        goal_distance: single_or(&raw["nGoPosDist"], 0.0),
        goal_seconds: single_or(&raw["nGoPosTime"], 0.0),
        atc: text(&raw["atcType"]),
        camera_text: text(&raw["sdiDescr"]),
        road_name: text(&raw["roadName"]),
        main_text: text(&raw["mainText"]),
    })?;
    if origin == Origin::Scene {
        return Some(guide);
    }
    // 회전도 목적지도 없는 안내는 기록할 때 넣은 자리표시 값이다.
    let has_goal = guide.goal_distance > 0.0 && guide.goal_seconds > 0.0;
    let known = guide.turn > 0 || has_goal || !guide.main_text.is_empty();
    for name in [&mut guide.camera_text, &mut guide.road_name, &mut guide.main_text] {
        name.clear();
    }
    known.then_some(guide)
}

fn read_lanes(raw: &Value) -> Option<LaneGuide> {
    let count = raw.is_object().then(|| integer_or(&raw["count"], 0).clamp(1, 16))?;
    let list = |key: &str| -> Option<ArrayVec<i32, 16>> {
        let lanes = raw[key].as_array().map_or(&[][..], Vec::as_slice);
        // 차로 수보다 많은 값은 서로 짝이 맞지 않는 안내다.
        (lanes.len() <= count as usize).then(|| lanes.iter().map(|lane| integer_or(lane, 0)).collect())
    };
    Some(LaneGuide {
        count: count as u8,
        turns: list("turnInfo")?,
        open: list("available")?,
        flags: list("etcInfo")?,
    })
}

fn read_indicator(raw: &Value) -> Option<Indicator> {
    let text1 = first_text([&raw["text1"], &raw["line1"]]);
    let status = match raw["status"].as_str() {
        Some("confirmed") => IndicatorStatus::Confirmed,
        Some("ended") => IndicatorStatus::Ended,
        _ => IndicatorStatus::Pending,
    };
    let text2 = first_text([&raw["text2"], &raw["line2"]]);
    (!text1.is_empty()).then_some(Indicator { text1, text2, status })
}

fn read_source(raw: &Value) -> String {
    if let Some(name) = raw.as_str() {
        return name.trim().to_owned();
    }
    match first_text([&raw["label"], &raw["type"]]) {
        name if !name.is_empty() => name,
        _ if flag(&raw["externalActive"]) => "NAVI".to_owned(),
        _ if flag(&raw["vehicleAvailable"]) => "vNAVI".to_owned(),
        _ => String::new(),
    }
}

fn read_active_carrot(raw: &Value) -> ActiveCarrot {
    if raw.is_object() {
        return match (flag(&raw["apn"]), flag(&raw["apm"])) {
            (true, _) => ActiveCarrot::Apn,
            (_, true) => ActiveCarrot::Apm,
            _ => ActiveCarrot::Off,
        };
    }
    match raw.as_f64() {
        Some(1.0) => ActiveCarrot::Apm,
        Some(level) if level >= 1.0 => ActiveCarrot::Apn,
        _ => ActiveCarrot::Off,
    }
}

fn read_speed_override(raw: &Value) -> Option<SpeedOverride> {
    flag(&raw["active"]).then(|| SpeedOverride {
        label: text(&raw["label"]),
        speed_kph: single(&raw["speedKph"]),
        kind: match integer_or(&raw["colorMode"], 0) {
            1 => SpeedOverrideKind::Eco,
            2 => SpeedOverrideKind::Slowdown,
            3 => SpeedOverrideKind::VehicleNavi,
            4 => SpeedOverrideKind::ExternalNavi,
            _ => SpeedOverrideKind::Normal,
        },
    })
}
