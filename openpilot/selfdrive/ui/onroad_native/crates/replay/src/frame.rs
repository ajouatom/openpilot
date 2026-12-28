//! 기록의 프레임 하나를 [`UiSnapshot`]으로 읽는다.
//! 값 이름은 원시 기록과 `normalize.mjs` 를 거친 프레임 둘 다 알아본다.

use arrayvec::ArrayString;
use model::{
    Alert, AlertSize, AlertStatus, Blindspot, Car, CarrotCruiseState, Clock, Compute, ComputeState,
    ControlState, DeviceStatus, Drive, DrivingMode, Lateral, Light, Monitor, MonitorState, Obd, ObdProfile,
    Plan, RoadSensor, Settings, Sides, SystemAlert, TirePressure, TireReading, UiSnapshot, Vehicle, Vision,
};
use serde_json::Value;

use crate::guide::read_navigation;
use crate::json::{first_text, flag, flag_or, integer_or, number, single, single_or, text};
use crate::road::{count_radar, read_road};

/// 기록과 케이스에는 시각이 없을 수 있다. 디자인 시스템이 그때 쓰는 14:32, 12-23(수).
pub const DESIGN_CLOCK: Clock = Clock { hour: 14, minute: 32, month: 12, day: 23, weekday: 3 };

/// 프레임이 온 곳.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Origin {
    /// 원시 기록. 자리표시 값을 거르고 실제 도로 이름을 지운다
    Recording,
    /// 이미 걸러 장면까지 꾸민 프레임. 디자인 시스템이 그리는 그대로 읽는다
    Scene,
}

/// 주행 내내 바뀌지 않는 값.
pub struct Trip {
    vehicle: Vehicle,
    metric: bool,
    show_debug_ui: bool,
    obd_paired: bool,
    clock: Clock,
}

impl Trip {
    pub fn new(vehicle: &Value, params: &Value, clock: Clock) -> Self {
        Self {
            vehicle: read_vehicle(vehicle),
            metric: flag_or(params, "IsMetric", true),
            show_debug_ui: integer_or(&params["ShowDebugUI"], 0) != 0,
            obd_paired: !text(&params["ObdBleAddress"]).is_empty(),
            clock,
        }
    }
}

pub fn read(raw: &Value, origin: Origin, trip: &Trip) -> UiSnapshot {
    let drive = read_drive(raw, origin);
    UiSnapshot {
        car: read_car(raw, origin),
        lateral: read_lateral(raw),
        road: read_road(raw, drive.started),
        plan: read_plan(raw),
        navigation: read_navigation(raw, origin),
        monitor: Monitor { state: read_monitor(&raw["dm"]) },
        device: read_device(&raw["device"]),
        compute: read_compute(raw),
        vision: read_vision(&raw["vision"]),
        gps_fix: flag(&raw["gpsHasFix"]),
        recording: flag(&raw["recording"]),
        light: read_light(&raw["light"]),
        clock: trip.clock,
        vehicle: trip.vehicle,
        settings: read_settings(raw, trip),
        drive,
        ..UiSnapshot::default()
    }
}

fn read_vehicle(raw: &Value) -> Vehicle {
    let road_sensor = match text(&raw["roadSensor"]).to_lowercase().as_str() {
        // 디자인 시스템의 투영은 `unknown` 이라고 적힌 센서를 AR 카메라로 본다. 값이 없는 것과 다르다.
        "ar0231" | "unknown" => RoadSensor::Ar0231,
        "ox03c10" => RoadSensor::Ox03c10,
        "os04c10" => RoadSensor::Os04c10,
        _ => RoadSensor::Unknown,
    };
    Vehicle { road_sensor, max_lateral_accel: single(&raw["maxLateralAccel"]) }
}

fn read_drive(raw: &Value, origin: Origin) -> Drive {
    let started = flag_or(raw, "started", true);
    // 기록에서는 주행 화면이 아니면 늘 꺼진 상태다.
    let off = origin == Origin::Recording && !started;
    let state = if off { ControlState::Disengaged } else { read_control_state(raw) };
    let by_state = state == ControlState::Engaged;
    let engaged = match origin {
        Origin::Recording => by_state,
        Origin::Scene => flag_or(raw, "engaged", by_state),
    };
    Drive {
        started,
        ignition: flag_or(raw, "ignition", started),
        engaged,
        state,
        engageable: flag(&raw["engageable"]),
        lat_active: flag_or(raw, "latActive", engaged),
        long_active: flag_or(raw, "longActive", engaged),
        experimental_mode: flag(&raw["experimentalMode"]),
        x_state: integer_or(&raw["xState"], 0),
        alert: read_alert(&raw["alert"]),
    }
}

fn read_control_state(raw: &Value) -> ControlState {
    match text(&raw["state"]).trim().to_lowercase().as_str() {
        "engaged" => ControlState::Engaged,
        "override" => ControlState::Override,
        "disengaged" => ControlState::Disengaged,
        _ if !flag_or(raw, "engaged", true) => ControlState::Disengaged,
        _ if flag(&raw["steeringPressed"]) => ControlState::Override,
        _ => ControlState::Engaged,
    }
}

fn read_alert(raw: &Value) -> Option<Alert> {
    let size = match integer_or(&raw["size"], 1) {
        ..=0 => return None,
        1 => AlertSize::Small,
        2 => AlertSize::Mid,
        3.. => AlertSize::Full,
    };
    let status = match integer_or(&raw["status"], 0) {
        ..=0 => AlertStatus::Normal,
        1 => AlertStatus::UserPrompt,
        2.. => AlertStatus::Critical,
    };
    let lines = [&raw["text1"], &raw["text2"]].map(|line| text(line).trim().to_owned());
    let [text1, text2] = match lines {
        [first, second] if first.is_empty() => [second, String::new()],
        both => both,
    };
    let system = match text(&raw["system"]).as_str() {
        "startup_pending" => Some(SystemAlert::StartupPending),
        "take_control" => Some(SystemAlert::TakeControl),
        "unresponsive" => Some(SystemAlert::Unresponsive),
        "blindspot" => Some(SystemAlert::Blindspot),
        _ => None,
    };
    if text1.is_empty() && system.is_none() {
        return None;
    }
    let kind = text(&raw["type"]);
    let steer_required = integer_or(&raw["visual"], 0) == 1 || kind.contains("steerRequired");
    Some(Alert { system, text1, text2, size, status, kind, steer_required })
}

fn read_car(raw: &Value, origin: Origin) -> Car {
    let speed_kph = single_or(&raw["speedKph"], 0.0);
    let v_ego = single(&raw["vEgoMps"]).or_else(|| single(&raw["vEgo"]));
    Car {
        speed_kph,
        set_speed_kph: single(&raw["setSpeedKph"]),
        v_ego_mps: v_ego.unwrap_or(speed_kph / 3.6),
        lost: flag(&raw["carLost"]),
        gear: read_gear(&raw["gear"]),
        steering_angle_deg: single_or(&raw["steeringAngleDeg"], 0.0),
        steering_pressed: flag(&raw["steeringPressed"]),
        blinker: Sides::new(flag(&raw["leftBlinker"]), flag(&raw["rightBlinker"])),
        blindspot: Sides::new(
            read_blindspot(&raw["blindspot"]["left"], &raw["leftBlindspot"]),
            read_blindspot(&raw["blindspot"]["right"], &raw["rightBlindspot"]),
        ),
        corner_blocked: [flag(&raw["cornerBlockedLeft"]), flag(&raw["cornerBlockedRight"])],
        lane_changing: flag(&raw["laneChanging"]),
        brake_lights: flag(&raw["brakeLights"]),
        brake_hold: flag(&raw["brakeHoldActive"]),
        soft_hold: flag(&raw["softHoldActive"]),
        carrot_cruise_state: read_carrot_cruise(raw),
        driving_mode: read_driving_mode(&raw["drivingMode"], origin),
        // 막대는 `칸 번호 < 값` 이면 켜지므로 소수는 올린 수와 같다.
        gap: number(&raw["gap"]).map(|gap| gap.ceil() as u8),
        tires: read_tires(&raw["tpms"]),
        obd: read_obd(&raw["obd"]),
    }
}

fn read_gear(raw: &Value) -> ArrayString<4> {
    let name = text(raw);
    let short = match name.trim().to_lowercase().as_str() {
        "" | "drive" => "D",
        "reverse" => "R",
        "park" => "P",
        "neutral" => "N",
        "brake" => "B",
        "low" => "L",
        "sport" => "S",
        "manual" => "M",
        _ => &name.trim().to_uppercase(),
    };
    let mut gear = ArrayString::new();
    for letter in short.chars().take(3) {
        if gear.try_push(letter).is_err() {
            break;
        }
    }
    gear
}

/// 어느 센서인지 모르는 신호는 차량 센서가 잡은 것으로 본다.
fn read_blindspot(raw: &Value, on: &Value) -> Blindspot {
    let vision = flag(&raw["vision"]);
    Blindspot { oem: flag(&raw["oem"]) || (!vision && flag(on)), vision }
}

/// 디자인 시스템의 프레임에는 켜졌는지만 있다. 그때는 작동하는 것으로 본다.
fn read_carrot_cruise(raw: &Value) -> CarrotCruiseState {
    match text(&raw["carrotCruiseState"]).as_str() {
        "waiting" => CarrotCruiseState::Waiting,
        "active" => CarrotCruiseState::Active,
        "none" => CarrotCruiseState::None,
        _ if flag(&raw["carrotCruise"]) => CarrotCruiseState::Active,
        _ => CarrotCruiseState::None,
    }
}

/// `normalize.mjs` 는 기록에 없는 모드를 일반으로 채우고, 화면은 모르는 모드를 비워 둔다.
fn read_driving_mode(raw: &Value, origin: Origin) -> Option<DrivingMode> {
    match text(raw).trim().to_lowercase().as_str() {
        "1" | "eco" => Some(DrivingMode::Eco),
        "2" | "safe" => Some(DrivingMode::Safe),
        "3" | "norm" | "normal" => Some(DrivingMode::Normal),
        "4" | "high" => Some(DrivingMode::High),
        _ => (origin == Origin::Recording).then_some(DrivingMode::Normal),
    }
}

/// 네 바퀴가 모두 있을 때만 쓴다.
fn read_tires(raw: &Value) -> Option<TirePressure> {
    let [fl, fr, rl, rr] = match raw.as_array() {
        Some(_) => [0, 1, 2, 3].map(|wheel| single(&raw[wheel])),
        None => ["fl", "fr", "rl", "rr"].map(|wheel| single(&raw[wheel])),
    };
    Some(TirePressure { front: Sides::new(fl?, fr?), rear: Sides::new(rl?, rr?) })
}

fn read_obd(raw: &Value) -> Option<Obd> {
    raw.is_object().then(|| {
        let either = |name: &str, other: &str| single(&raw[name]).or_else(|| single(&raw[other]));
        Obd {
            profile: if raw["profile"] == "ev" { ObdProfile::Electric } else { ObdProfile::Other },
            pack_voltage: either("packVoltage", "packVoltageV"),
            pack_power_kw: either("packPower", "powerKw"),
            available_charge_kw: either("availChargePower", "availChargeKw"),
            available_discharge_kw: either("availDischargePower", "availDischargeKw"),
            battery_temp_c: either("battTempMax", "battTempC"),
            tires: std::array::from_fn(|wheel| {
                let tire = &raw["tires"][wheel];
                TireReading {
                    pressure_psi: single(tire).or_else(|| single(&tire["pressurePsi"])),
                    temperature_c: single(&tire["temperatureC"]),
                }
            }),
        }
    })
}

fn read_lateral(raw: &Value) -> Lateral {
    Lateral {
        angle_control: raw["lateralState"] == "angleState",
        torque: single_or(&raw["torque"], 0.0),
        curvature: single(&raw["curvature"]),
        desired_curvature: single(&raw["desiredCurvature"]),
        roll: single_or(&raw["roll"], 0.0),
        steer_ratio: single(&raw["borderInfo"]["steerRatio"]),
        brake_disengage: single(&raw["disengageProbs"]["brake"]),
        steer_override: single(&raw["disengageProbs"]["steerOverride"]),
    }
}

fn read_plan(raw: &Value) -> Plan {
    let follow_distance = single(&raw["desiredDistance"]).or_else(|| single(&raw["tFollowM"]));
    Plan {
        follow_distance: follow_distance.filter(|distance| *distance > 0.0),
        traffic_state: integer_or(&raw["longTrafficState"], integer_or(&raw["trafficState"], 0)),
        slowdown_kph: single(&raw["slowdownKph"]),
    }
}

fn read_monitor(raw: &Value) -> MonitorState {
    let name = if raw.is_object() { &raw["state"] } else { raw };
    match text(name).trim().to_lowercase().as_str() {
        "tracking" | "face" | "ok" => MonitorState::Tracking,
        "eyes_unknown" => MonitorState::EyesUnknown,
        "lockout" => MonitorState::Lockout,
        "warning" | "alert" | "limit" => MonitorState::Warning,
        "wheel" | "hands" => MonitorState::Wheel,
        "waiting" | "check" => MonitorState::Waiting,
        "searching" => MonitorState::Searching,
        _ => MonitorState::None,
    }
}

fn read_device(raw: &Value) -> Option<DeviceStatus> {
    raw.is_object().then(|| DeviceStatus {
        cpu_temp_c: single(&raw["cpuTempC"]),
        memory_pct: single(&raw["memoryPct"]),
        free_space_pct: single(&raw["freeSpacePct"]),
        voltage: single(&raw["voltage"]),
    })
}

/// 장치는 `이름` 이거나 `{label, state}` 다. 이름만 있으면 상태는 프레임의 `egpuState` 에 있다.
fn read_compute(raw: &Value) -> Option<Compute> {
    let unit = &raw["egpu"];
    let label = if unit.is_object() {
        first_text([&unit["label"], &unit["text"], &unit["status"], &Value::from("eGPU")])
    } else {
        unit.as_str()?.trim().to_owned()
    };
    let state = match first_text([&unit["state"], &unit["status"], &raw["egpuState"]]).as_str() {
        "ready" => ComputeState::Ready,
        "loading" => ComputeState::Loading,
        "compile_pending" => ComputeState::CompilePending,
        "not_compiled" => ComputeState::NotCompiled,
        "error" => ComputeState::Error,
        _ => ComputeState::Active,
    };
    (!label.is_empty()).then_some(Compute { label, state })
}

fn read_vision(raw: &Value) -> Option<Vision> {
    let state = if raw.is_object() {
        first_text([&raw["state"], &Value::from("waiting")])
    } else {
        raw.as_str()?.to_owned()
    };
    Some(Vision { state })
}

fn read_light(raw: &Value) -> Option<Light> {
    let value = |name| single_or(&raw[name], 0.0);
    raw.is_object().then(|| Light { sky: value("sky"), ground: value("ground"), exposure: value("exposure") })
}

fn read_settings(raw: &Value, trip: &Trip) -> Settings {
    let device = &raw["device"];
    let has_device = number(&device["cpuTempC"]).or_else(|| number(&device["memoryPct"])).is_some();
    let radar = if count_radar(raw) > 0 { 3 } else { 0 };
    Settings {
        metric: trip.metric,
        show_device_state: integer_or(&raw["showDeviceState"], i32::from(has_device)).clamp(0, 2),
        show_date_time: integer_or(&raw["showDateTime"], 1).clamp(0, 3),
        show_tpms: integer_or(&raw["showTpms"], 1).clamp(0, 3),
        show_radar_info: integer_or(&raw["showRadarInfo"], radar).clamp(0, 3),
        show_model_view: integer_or(&raw["showModelView"], 0).clamp(0, 3),
        show_debug_ui: trip.show_debug_ui,
        // 기록한 프레임에는 그래프에 그릴 값이 없다.
        show_plot_mode: 0,
        show_tire_trajectory: flag(&raw["tireTrajectory"]),
        obd_paired: trip.obd_paired,
        share_data: flag(&raw["shareData"]),
    }
}
