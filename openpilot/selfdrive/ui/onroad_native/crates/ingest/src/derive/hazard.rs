use model::{Blindspot, Sides};

use super::Frame;
use crate::decode::LeadCar;
use crate::link::seconds_between;
use crate::service::Service as S;

/// 신호에 설 때 앞에 세워 보이는 물체까지의 거리(m). `opendbc/car/hyundai/stop_object.py`
const STOP_OBJECT_DISTANCE: f32 = 3.0;
const STOP_OBJECT_MAX_AGE: f64 = 0.2;
const BLINDSPOT_MAX_AGE: f64 = 1.5;
const LANE_CHANGE_ASSIST_SECONDS: f64 = 3.0;

/// `stop_object.py` `stop_object_visible`
pub(crate) fn stop_object(frame: &Frame) -> Option<f32> {
    let fresh = [S::CarOutput, S::CarControl, S::CarState, S::RadarState].into_iter().all(|service| {
        let young = |age: f64| (0.0..=STOP_OBJECT_MAX_AGE).contains(&age);
        frame.link.healthy(service)
            && frame.this_drive(service)
            && young(frame.link.received_age(service))
            && young(frame.link.logged_age(service))
    });
    let (msg, car) = (frame.msg, &frame.msg.car);
    let sent = msg.output.stop_object_sent && msg.control.stop_object_requested;
    let controlling = msg.control.enabled && msg.control.long_active;
    let car_ready = car.can_valid && !car.can_timeout && !car.gas_pressed && !car.brake_pressed;
    let no_lead = !msg.radar.lead_one.present && !msg.radar.lead_two.present;
    (fresh && sent && controlling && car_ready && no_lead).then_some(STOP_OBJECT_DISTANCE)
}

/// `mici/onroad/model_renderer.py` `_draw_blindspots` · `vision_status.py` `blindspot_sources`
pub(crate) fn blindspot(frame: &Frame) -> Sides<Blindspot> {
    let car = &frame.msg.car;
    if !frame.link.healthy(S::CarState) || !frame.link.healthy(S::ModelV2) {
        return Sides::default();
    }
    let (oem, vision) = sources(frame);
    let side = |active: bool, oem: bool, vision: bool| match active {
        // 어디서 왔는지 몰라도 켜진 것은 알린다. 기존 UI 처럼 차량 센서로 본다.
        true => Blindspot { oem: oem || !vision, vision },
        false => Blindspot::default(),
    };
    Sides::new(
        side(car.blindspot.left, oem.left, vision.left),
        side(car.blindspot.right, oem.right, vision.right),
    )
}

/// `onroad/model_renderer.py` `_blind_spot_draw_state_carrot` · `_draw_blind_spot_carrot`
///
/// 옆 차가 3초 안에 닿을 거리이고 사각지대에는 없을 때만 초록 장벽을 세운다.
pub(crate) fn lane_change_assist(frame: &Frame) -> Sides<bool> {
    let trusted = [S::ModelV2, S::CarState, S::RadarState]
        .into_iter()
        .all(|service| frame.link.valid(service) && frame.this_drive(service));
    if !trusted {
        return Sides::default();
    }
    let (car, beside) = (&frame.msg.car, &frame.msg.radar.beside);
    let near = f64::from(car.v_ego) * LANE_CHANGE_ASSIST_SECONDS;
    let side = |blindspot: bool, other: &LeadCar, preparing: bool| {
        !blindspot && other.present && f64::from(other.distance) < near && preparing
    };
    let preparing = frame.msg.model.preparing_lane_change;
    Sides::new(
        side(car.blindspot.left, &beside.left, preparing.left),
        side(car.blindspot.right, &beside.right, preparing.right),
    )
}

/// 나눠 적은 값이 있으면 그것을, 없으면 꾸러미를, 그것도 없으면 차량 센서가 잡은 것으로 본다.
fn sources(frame: &Frame) -> (Sides<bool>, Sides<bool>) {
    let car = &frame.msg.car;
    if car.blindspot_split {
        return (car.blindspot_oem, car.blindspot_vision);
    }
    let packet = frame.msg.blindspot.packet.filter(|packet| {
        let age = seconds_between(frame.link.now_ns(), packet.received_ns);
        frame.link.valid(S::BlindspotSources) && (0.0..=BLINDSPOT_MAX_AGE).contains(&age)
    });
    packet.map_or((car.blindspot, Sides::default()), |packet| (packet.oem, packet.vision))
}
