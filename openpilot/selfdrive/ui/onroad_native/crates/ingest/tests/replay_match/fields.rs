use model::{
    ActiveCarrot, AlertSize, AlertStatus, AssistAction, Blindspot, ControlState, DrivingMode, Lead,
    LeadSource, Line, Signal, SpeedOverrideKind, UiSnapshot,
};
use serde_json::Value;

/// 견줄 값 하나.
pub struct Field {
    pub name: &'static str,
    /// 이보다 낮으면 실패한다(%). 100 이 아니면 까닭을 적는다
    pub floor: f64,
    pub same: fn(&UiSnapshot, &Value) -> bool,
}

const fn field(name: &'static str, same: fn(&UiSnapshot, &Value) -> bool) -> Field {
    Field { name, floor: 100.0, same }
}

/// 기록과 늘 같지는 않은 값. 추출기가 레거시와 다르게 어림했거나(`valid`가 거짓인 메시지도 그대로 쓴다) 떨림을 줄인 것이다.
const fn loose(name: &'static str, floor: f64, same: fn(&UiSnapshot, &Value) -> bool) -> Field {
    Field { name, floor, same }
}

pub const FIELDS: &[Field] = &[
    field("drive.started", |s, f| s.drive.started == f["started"]),
    field("drive.ignition", |s, f| s.drive.ignition == f["ignition"]),
    field("drive.engaged", |s, f| s.drive.engaged == f["engaged"]),
    field("drive.state", |s, f| control(s.drive.state) == f["state"]),
    field("drive.engageable", |s, f| s.drive.engageable == f["engageable"]),
    field("drive.lat_active", |s, f| s.drive.lat_active == f["latActive"]),
    field("drive.long_active", |s, f| s.drive.long_active == f["longActive"]),
    field("drive.experimental_mode", |s, f| s.drive.experimental_mode == f["experimentalMode"]),
    field("drive.x_state", |s, f| s.drive.x_state == f["xState"]),
    field("drive.alert", alert),
    field("car.speed_kph", |s, f| near(s.car.speed_kph, &f["speedKph"])),
    field("car.set_speed_kph", |s, f| near_opt(s.car.set_speed_kph, &f["setSpeedKph"])),
    field("car.v_ego_mps", |s, f| near(s.car.v_ego_mps, &f["vEgo"])),
    field("car.gear", |s, f| s.car.gear.as_str() == f["gear"]),
    field("car.steering_angle_deg", |s, f| near(s.car.steering_angle_deg, &f["steeringAngleDeg"])),
    field("car.steering_pressed", |s, f| s.car.steering_pressed == f["steeringPressed"]),
    field("car.blinker", |s, f| {
        s.car.blinker.left == f["leftBlinker"] && s.car.blinker.right == f["rightBlinker"]
    }),
    // 모델이 아직 안 왔으면 레거시(C4)는 옆 차도 그리지 않는다.
    field("car.blindspot", |s, f| {
        s.road.path.is_empty()
            || blindspot(s.car.blindspot.left, f, "left") && blindspot(s.car.blindspot.right, f, "right")
    }),
    field("car.brake_lights", |s, f| s.car.brake_lights == f["brakeLights"]),
    field("car.brake_hold", |s, f| s.car.brake_hold == f["brakeHoldActive"]),
    field("car.soft_hold", |s, f| s.car.soft_hold == f["softHoldActive"]),
    field("car.driving_mode", |s, f| {
        s.car.driving_mode.map_or("", mode) == f["drivingMode"] || f["drivingMode"].is_null()
    }),
    field("car.gap", |s, f| s.car.gap.map(i64::from) == f["gap"].as_i64()),
    field("car.tires", tires),
    field("car.obd", |s, f| s.car.obd.is_some() == f["obd"].is_object()),
    field("lateral.angle_control", |s, f| (f["lateralState"] == "angleState") == s.lateral.angle_control),
    field("lateral.torque", |s, f| near(s.lateral.torque, &f["torque"])),
    field("lateral.curvature", |s, f| near(s.lateral.curvature.unwrap_or(0.0), &f["curvature"])),
    field("lateral.desired_curvature", |s, f| {
        near(s.lateral.desired_curvature.unwrap_or(0.0), &f["desiredCurvature"])
    }),
    field("lateral.roll", |s, f| near_or_missing(s.lateral.roll, &f["roll"])),
    field("lateral.steer_ratio", |s, f| near_opt(s.lateral.steer_ratio, &f["borderInfo"]["steerRatio"])),
    field("lateral.brake_disengage", |s, f| {
        near_opt(s.lateral.brake_disengage, &f["disengageProbs"]["brake"])
    }),
    field("lateral.steer_override", |s, f| {
        near_opt(s.lateral.steer_override, &f["disengageProbs"]["steerOverride"])
    }),
    // 떨림을 줄인 선은 기록의 선을 뒤따라간다. 차선을 바꾸거나 크게 돌 때만 벌어지므로 가까운 곳이 대체로 겹치는지 본다.
    loose("road.path", 92.0, |s, f| line(&s.road.path, &f["path"], 0.5)),
    loose("road.lanes", 95.0, |s, f| lines(&s.road.lanes, &f["laneLines"], 0.5)),
    loose("road.lane_probs", 98.0, |s, f| {
        let theirs = f["laneLineProbs"].as_array().expect("숫자 목록");
        let close = |(mine, theirs): (&f32, &Value)| within(*mine, theirs, 0.3);
        s.road.path.is_empty() || s.road.lane_probs.iter().zip(theirs).all(close)
    }),
    // 도로 끝은 모델이 두 자리를 오가며 튀는 일이 잦아 일부러 따라가지 않는다.
    loose("road.edges", 80.0, |s, f| lines(&s.road.edges, &f["roadEdges"], 1.0)),
    field("road.edge_stds", |s, f| s.road.path.is_empty() || floats(&s.road.edge_stds, &f["roadEdgeStds"])),
    field("road.lane_kinds", |s, f| {
        s.road.lane_kinds[0] == f["leftLaneLine"] && s.road.lane_kinds[1] == f["rightLaneLine"]
    }),
    field("road.lane_mode", |s, f| s.road.lane_mode == f["activeLaneLine"]),
    // 놓친 앞차를 0.4초 이어 두므로 기록에 없는 앞차가 잠깐씩 더 있다.
    loose("road.lead", 97.0, |s, f| lead(s.road.lead, &f["leadOne"], true)),
    field("road.second_lead", |s, f| lead(s.road.second_lead, &f["leadTwo"], false)),
    field("road.radar", radar),
    field("road.stop_object", stop_object),
    loose("road.calibration", 99.5, calibration),
    field("plan.follow_distance", |s, f| {
        near_or_missing(s.plan.follow_distance.unwrap_or(0.0), &f["desiredDistance"])
    }),
    field("plan.traffic_state", |s, f| s.plan.traffic_state == f["longTrafficState"]),
    field("navigation.signal", |s, f| signal(s.navigation.signal) == f["trafficState"]),
    field("navigation.signal_paused", |s, f| s.navigation.signal_paused == f["signalDetectionPaused"]),
    field("navigation.signal_assist.action", |s, f| {
        let action = s.navigation.signal_assist.map_or(AssistAction::None, |assist| assist.action);
        f["signalAssist"].is_null() || action as i64 == f["signalAssist"]["action"]
    }),
    field("navigation.speed_limits", speed_limits),
    field("navigation.turn", turn),
    field("navigation.lanes", lanes),
    field("navigation.junction", |s, f| s.navigation.junction == f["junctionBadge"]),
    field("navigation.source", |s, f| s.navigation.source == f["navi"].as_str().unwrap_or_default()),
    field("navigation.vehicle_navi", |s, f| s.navigation.vehicle_navi == f["vehicleNaviAvailable"]),
    field("navigation.route_active", |s, f| s.navigation.route_active == f["externalRouteActive"]),
    field("navigation.active_carrot", |s, f| {
        let level = match s.navigation.active_carrot {
            ActiveCarrot::Off => 0,
            ActiveCarrot::Apm => 1,
            ActiveCarrot::Apn => 2,
        };
        f["activeCarrot"].as_i64().map(|raw| raw.clamp(0, 2)) == Some(level)
    }),
    field("navigation.road_name", |s, f| road_name(&s.navigation.road_name, &f["tbt"]["roadName"])),
    field("navigation.curve", |s, f| {
        near_opt(s.navigation.curve_speed_kph, &f["curveSpeedKph"])
            && s.navigation.curve_is_ramp == f["curveIsRamp"]
    }),
    field("navigation.speed_override", speed_override),
    field("device", device),
    field("gps_fix", |s, f| s.gps_fix == f["gpsHasFix"]),
];

/// 필드마다 맞은 수와 견준 수.
#[derive(Default)]
pub struct Tally(Vec<(u64, u64)>);

impl Tally {
    pub fn add(&mut self, field: usize, same: bool) {
        self.0.resize(FIELDS.len(), (0, 0));
        self.0[field].0 += u64::from(same);
        self.0[field].1 += 1;
    }

    pub fn merge(&mut self, other: &Self) {
        self.0.resize(FIELDS.len(), (0, 0));
        for (mine, theirs) in self.0.iter_mut().zip(&other.0) {
            mine.0 += theirs.0;
            mine.1 += theirs.1;
        }
    }

    fn rate(&self, field: usize) -> f64 {
        let (same, all) = self.0[field];
        100.0 * same as f64 / all as f64
    }

    pub fn print(&self) {
        for (i, field) in FIELDS.iter().enumerate() {
            println!("{:<34} {:>8.3}%", field.name, self.rate(i));
        }
    }

    pub fn below_floor(&self) -> Vec<&'static str> {
        let low = |(i, field): (usize, &Field)| (self.rate(i) < field.floor).then_some(field.name);
        FIELDS.iter().enumerate().filter_map(low).collect()
    }
}

/// 추출기는 소수 둘째나 셋째, 넷째 자리에서 반올림한다.
fn near(mine: f32, theirs: &Value) -> bool {
    within(mine, theirs, 0.0051)
}

fn within(mine: f32, theirs: &Value, gap: f64) -> bool {
    theirs.as_f64().is_some_and(|theirs| (f64::from(mine) - theirs).abs() < gap)
}

/// 그 메시지를 아직 받지 못한 프레임은 견줄 값이 없다.
fn near_or_missing(mine: f32, theirs: &Value) -> bool {
    theirs.is_null() || near(mine, theirs)
}

fn near_opt(mine: Option<f32>, theirs: &Value) -> bool {
    mine.map_or(theirs.is_null(), |mine| near(mine, theirs))
}

const fn control(state: ControlState) -> &'static str {
    match state {
        ControlState::Disengaged => "disengaged",
        ControlState::Engaged => "engaged",
        ControlState::Override => "override",
    }
}

/// 기록에는 이름 뒤에 붙은 개발용 글(`60,turn,left`, `route=54.3`)까지 있고, 화면 값에는 이름만 있다.
fn road_name(mine: &str, theirs: &Value) -> bool {
    let rest = theirs.as_str().and_then(|text| text.trim().strip_prefix(mine)).map(str::trim_start);
    rest.is_some_and(|rest| {
        let next = rest.split_whitespace().next().unwrap_or_default();
        next.is_empty() || next.starts_with("route=") || next.contains(',')
    })
}

const fn mode(mode: DrivingMode) -> &'static str {
    match mode {
        DrivingMode::Eco => "eco",
        DrivingMode::Safe => "safe",
        DrivingMode::Normal => "norm",
        DrivingMode::High => "high",
    }
}

const fn signal(signal: Signal) -> i64 {
    match signal {
        Signal::None => 0,
        Signal::Red => 1,
        Signal::Green => 2,
    }
}

fn alert(s: &UiSnapshot, f: &Value) -> bool {
    let raw = &f["alert"];
    let Some(mine) = &s.drive.alert else {
        return raw.is_null() || (raw["text1"] == "" && raw["text2"] == "");
    };
    let size = match mine.size {
        AlertSize::Small => 1,
        AlertSize::Mid => 2,
        AlertSize::Full => 3,
    };
    let status = match mine.status {
        AlertStatus::Normal => 0,
        AlertStatus::UserPrompt => 1,
        AlertStatus::Critical => 2,
    };
    let first = if raw["text1"] == "" { &raw["text2"] } else { &raw["text1"] };
    mine.text1 == *first
        && size == raw["size"]
        && status == raw["status"]
        && mine.kind == raw["type"]
        && mine.steer_required == (raw["visual"] == 2)
}

fn blindspot(mine: Blindspot, f: &Value, side: &str) -> bool {
    let active = f[format!("{side}Blindspot")] == true;
    let raw = &f["blindspot"][side];
    if active { mine.oem == raw["oem"] && mine.vision == raw["vision"] } else { !mine.any() }
}

fn tires(s: &UiSnapshot, f: &Value) -> bool {
    s.car.tires.is_some_and(|tires| {
        let raw = &f["tpms"];
        near(tires.front.left, &raw["fl"])
            && near(tires.front.right, &raw["fr"])
            && near(tires.rear.left, &raw["rl"])
            && near(tires.rear.right, &raw["rr"])
    })
}

fn floats(mine: &[f32], theirs: &Value) -> bool {
    let theirs = theirs.as_array().expect("숫자 목록");
    mine.len() == theirs.len() && mine.iter().zip(theirs).all(|(mine, theirs)| near(*mine, theirs))
}

/// 앞뒤 자리는 같고, 30 m 안의 좌우와 높이는 `gap`(m)보다 가깝다.
fn line(mine: &Line, theirs: &Value, gap: f64) -> bool {
    let theirs = theirs.as_array().expect("점 목록");
    mine.len() == theirs.len()
        && mine.iter().zip(theirs).all(|(mine, theirs)| {
            let close = within(mine.y, &theirs[1], gap) && within(mine.z, &theirs[2], gap);
            near(mine.x, &theirs[0]) && (close || mine.x > 30.0)
        })
}

fn lines(mine: &[Line], theirs: &Value, gap: f64) -> bool {
    let theirs = theirs.as_array().expect("선 목록");
    mine.len() == theirs.len() && mine.iter().zip(theirs).all(|(mine, theirs)| line(mine, theirs, gap))
}

/// `borrows_side`면 옆 자리를 모르는(0) 레이더의 앞차에 카메라가 본 자리를 넣은 것이라 옆 자리는 견주지 않는다.
fn lead(mine: Option<Lead>, raw: &Value, borrows_side: bool) -> bool {
    mine.map_or(raw.is_null(), |mine| {
        let borrowed = borrows_side && raw["radar"] == true && raw["yRel"].as_f64() == Some(0.0);
        near(mine.distance, &raw["dRel"])
            && (borrowed || near(mine.lateral, &raw["yRel"]))
            && near_opt(mine.relative_speed, &raw["vRel"])
            && near_opt(mine.speed, &raw["vLeadK"])
            && (mine.source != LeadSource::Vision) == raw["radar"]
    })
}

fn radar(s: &UiSnapshot, f: &Value) -> bool {
    let raw = f["radarLeads"].as_array().expect("레이더 목록");
    s.road.radar.len() == raw.len()
        && s.road.radar.iter().zip(raw).all(|(mine, raw)| {
            near(mine.distance, &raw["dRel"])
                && near(mine.lateral, &raw["yRel"])
                && near(mine.speed, &raw["vLeadK"])
                && near(mine.lateral_speed, &raw["vLat"])
        })
}

fn stop_object(s: &UiSnapshot, f: &Value) -> bool {
    let all = |names: &[&str]| names.iter().all(|name| f[*name] == true);
    let none = |names: &[&str]| names.iter().all(|name| f[*name] == false);
    let shown = all(&["carControlEnabled", "longActive", "stopObjectActive", "signalStopObject", "canValid"])
        && none(&["canTimeout", "gasPressed", "brakePressed"])
        && f["leadOne"].is_null()
        && f["leadTwo"].is_null();
    s.road.stop_object.is_some() == shown
}

fn calibration(s: &UiSnapshot, f: &Value) -> bool {
    let calibration = s.road.calibration;
    let three = |mine: Option<[f32; 3]>, raw: &Value| mine.is_some_and(|mine| floats(&mine, raw));
    three(calibration.rpy, &f["calib"]["rpy"])
        && three(calibration.wide_from_device, &f["calib"]["wideFromDeviceEuler"])
}

fn speed_limits(s: &UiSnapshot, f: &Value) -> bool {
    let (mine, raw) = (s.navigation.speed_limits, &f["speedLimit"]);
    near(mine.camera_kph, &raw["camKph"])
        && mine.camera_kind == raw["signType"]
        && near(mine.road_kph, &raw["roadKph"])
}

fn turn(s: &UiSnapshot, f: &Value) -> bool {
    let raw = &f["tbt"];
    let positive = |name: &str| raw[name].as_i64().is_some_and(|value| value > 0);
    let shown = positive("xTurnInfo") || (positive("nGoPosDist") && positive("nGoPosTime"));
    let Some(mine) = &s.navigation.turn else { return !shown };
    shown
        && mine.turn == raw["xTurnInfo"]
        && near(mine.turn_distance, &raw["xDistToTurn"])
        && near(mine.goal_distance, &raw["nGoPosDist"])
        && near(mine.goal_seconds, &raw["nGoPosTime"])
        && mine.atc == raw["atcType"]
        && mine.camera_text == raw["sdiDescr"]
        && road_name(&mine.road_name, &raw["roadName"])
        && mine.main_text == raw["mainText"]
}

fn lanes(s: &UiSnapshot, f: &Value) -> bool {
    let raw = &f["laneInfo"];
    let same = |mine: &[i32], raw: &Value| {
        raw.as_array().is_some_and(|raw| mine.len() == raw.len() && mine.iter().zip(raw).all(|(a, b)| a == b))
    };
    s.navigation.lanes.as_ref().map_or(raw.is_null(), |mine| {
        i64::from(mine.count) == raw["count"]
            && same(&mine.turns, &raw["turnInfo"])
            && same(&mine.open, &raw["available"])
            && same(&mine.flags, &raw["etcInfo"])
    })
}

fn speed_override(s: &UiSnapshot, f: &Value) -> bool {
    let raw = &f["override"];
    let Some(mine) = &s.navigation.speed_override else { return raw["active"] == false };
    let kind = match mine.kind {
        SpeedOverrideKind::Normal => 0,
        SpeedOverrideKind::Eco => 1,
        SpeedOverrideKind::Slowdown => 2,
        SpeedOverrideKind::VehicleNavi => 3,
        SpeedOverrideKind::ExternalNavi => 4,
    };
    raw["active"] == true
        && mine.label == raw["label"]
        && near_opt(mine.speed_kph, &raw["speedKph"])
        && kind == raw["colorMode"]
}

fn device(s: &UiSnapshot, f: &Value) -> bool {
    s.device.is_some_and(|mine| {
        let raw = &f["device"];
        near_opt(mine.cpu_temp_c, &raw["cpuTempC"])
            && near_opt(mine.memory_pct, &raw["memoryPct"])
            && near_opt(mine.free_space_pct, &raw["freeSpacePct"])
            && near_opt(mine.voltage, &raw["voltage"])
    })
}
