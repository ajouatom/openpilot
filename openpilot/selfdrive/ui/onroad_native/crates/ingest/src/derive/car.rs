use core::fmt::Write;

use arrayvec::ArrayString;
use model::{Car, CarrotCruiseState, ControlState, Drive, DrivingMode, Lateral, Plan, Sides, TirePressure};

use super::Frame;
use crate::decode::{CarState, Gear, finite};
use crate::service::Service as S;

const KPH: f32 = 3.6;
/// 이 값부터는 설정속도가 없다는 뜻이다.
const SET_SPEED_NA: f32 = 255.0;

/// `ui_state.py` `_update_state` · `_update_status`
pub(crate) fn drive(out: &mut Drive, frame: &Frame) {
    let (msg, started) = (frame.msg, frame.session.started);
    out.started = started;
    out.ignition = msg.ignition.on;
    // 앞 주행의 마지막 상태가 켜짐이었어도 새 주행까지 이어지지 않는다.
    let heard = frame.this_drive(S::SelfdriveState);
    out.engaged = started && heard && msg.selfdrive.enabled;
    out.state = if started { frame.session.state } else { ControlState::Disengaged };
    out.engageable = msg.selfdrive.engageable;
    out.experimental_mode = msg.selfdrive.experimental_mode;
    // openpilot 이 한 번도 나타나지 않았으면 조향하고 있다고 하지 않는다.
    out.lat_active = msg.control.lat_active && heard;
    out.long_active = msg.control.long_active;
    out.x_state = msg.plan.x_state;
}

/// `onroad/hud_renderer.py` `_update_state` · `_get_gear_text` · `_draw_tpms`
pub(crate) fn update(out: &mut Car, frame: &Frame) {
    let (car, plan) = (&frame.msg.car, &frame.msg.plan);
    let heard = frame.this_drive(S::CarState);
    out.speed_kph = if heard { shown_speed(car, frame.session.cluster_speed) } else { 0.0 };
    out.set_speed_kph = set_speed(frame);
    out.v_ego_mps = car.v_ego;
    out.lost = !frame.link.alive(S::CarState);
    out.gear = gear_text(car.gear, car.gear_step);
    out.steering_angle_deg = car.steering_angle_deg;
    out.steering_pressed = car.steering_pressed;
    out.blinker = car.blinker;
    out.brake_lights = car.brake_lights;
    out.brake_hold = car.brake_hold;
    out.soft_hold = car.soft_hold;
    out.carrot_cruise_state = carrot_cruise(frame);
    out.driving_mode = driving_mode(plan.driving_mode);
    // selfdrived 가 설정(LongitudinalPersonality)을 그대로 실어 보내므로 파일을 따로 읽지 않는다.
    out.gap = frame.link.seen(S::SelfdriveState).then(|| frame.msg.selfdrive.personality as u8 + 1);
    out.tires = tires(car.tires);
}

fn shown_speed(car: &CarState, cluster: bool) -> f32 {
    let speed = if cluster { car.v_ego_cluster } else { car.v_ego };
    finite(speed * KPH).unwrap_or_default().max(0.0)
}

/// `onroad/hud_renderer.py` `_update_state`. 켜 둔 설정속도가 없으면 없다.
pub(super) fn set_speed(frame: &Frame) -> Option<f32> {
    let cluster = frame.msg.car.v_cruise_cluster;
    let speed = if cluster == 0.0 { frame.msg.controls.v_cruise } else { cluster };
    let known = speed > 0.0 && speed < SET_SPEED_NA;
    (known && frame.this_drive(S::CarState)).then_some(speed)
}

fn gear_text(gear: Gear, step: i16) -> ArrayString<4> {
    let letter = match gear {
        Gear::Drive => "D",
        Gear::Park => "P",
        Gear::Reverse => "R",
        Gear::Neutral => "N",
        Gear::Sport => "S",
        Gear::Low => "L",
        Gear::Brake => "B",
        Gear::Eco => "E",
        Gear::Unknown => "U",
        Gear::Manual => "M",
    };
    let mut text = ArrayString::new();
    // 단수는 한두 자리라 네 칸을 넘지 않는다. 넘으면 비워 둔다.
    let _ = match gear {
        Gear::Drive if step > 0 => write!(text, "{step}"),
        _ => write!(text, "{letter}"),
    };
    text
}

/// `onroad/hud_renderer.py` `_get_driving_mode_text`
const fn driving_mode(raw: i32) -> Option<DrivingMode> {
    match raw {
        1 => Some(DrivingMode::Eco),
        2 => Some(DrivingMode::Safe),
        3 => Some(DrivingMode::Normal),
        4 => Some(DrivingMode::High),
        _ => None,
    }
}

/// `mici/onroad/hud_renderer.py` `_get_driving_mode_text_and_color`. 구간 번호는 `car/parallax_auto.py`
fn carrot_cruise(frame: &Frame) -> CarrotCruiseState {
    let car = &frame.msg.car;
    if !frame.link.healthy(S::CarState) || car.brake_hold || car.soft_hold {
        return CarrotCruiseState::None;
    }
    let applied = frame.link.healthy(S::CarControl) && frame.msg.control.carrot_applied;
    match car.carrot_section {
        0 if car.carrot_cruise => CarrotCruiseState::Active,
        // 구간이 정해져도 제어가 받아 쓰기 전에는 작동이 아니다.
        1 | 3
            if applied
                && frame.msg.control.lat_active
                && frame.link.healthy(S::ControlsState)
                && frame.msg.controls.parallax_steering =>
        {
            CarrotCruiseState::Steering
        }
        1 | 3 | 4 | 5 | 7 | 8 if applied => CarrotCruiseState::Active,
        1 | 3 | 4 | 5 | 6 | 7 | 8 => CarrotCruiseState::Waiting,
        _ => CarrotCruiseState::None,
    }
}

/// 하나라도 모르면 모두 비운다.
fn tires([front_left, front_right, rear_left, rear_right]: [Option<f32>; 4]) -> Option<TirePressure> {
    Some(TirePressure {
        front: Sides::new(front_left?, front_right?),
        rear: Sides::new(rear_left?, rear_right?),
    })
}

/// `mici/onroad/torque_bar.py` · `mici/onroad/confidence_ball.py` 가 읽는 값
pub(crate) fn lateral(frame: &Frame) -> Lateral {
    let msg = frame.msg;
    Lateral {
        angle_control: msg.controls.angle_control,
        torque: msg.output.torque,
        curvature: msg.controls.curvature,
        desired_curvature: msg.controls.desired_curvature,
        roll: msg.live_parameters.roll,
        steer_ratio: msg.live_parameters.steer_ratio,
        brake_disengage: msg.model.brake_disengage,
        steer_override: msg.model.steer_override,
    }
}

/// `onroad/model_renderer.py` `_update_path_end_carrot`
pub(crate) fn plan(frame: &Frame) -> Plan {
    let plan = &frame.msg.plan;
    Plan {
        follow_distance: (plan.desired_distance > 0.0).then_some(plan.desired_distance),
        traffic_state: plan.traffic_state,
        slowdown_kph: slowdown(frame),
    }
}

/// 멈추기 직전에는 줄일 속도가 늘 남아 있어 뜻이 없다(m/s).
const SLOWEST: f32 = 2.5;

/// 당근이 2.5초 안에 줄이려는 속도(km/h).
fn slowdown(frame: &Frame) -> Option<f32> {
    let (msg, link) = (frame.msg, frame.link);
    let mine = msg.control.long_active && link.alive(S::CarControl) && link.alive(S::CarState);
    let known = link.healthy(S::LongitudinalPlan) && frame.this_drive(S::LongitudinalPlan);
    if !mine || !known || msg.car.v_ego <= SLOWEST {
        return None;
    }
    msg.plan.speed_ahead.map(|ahead| ((msg.car.v_ego - ahead) * KPH).max(0.0))
}
