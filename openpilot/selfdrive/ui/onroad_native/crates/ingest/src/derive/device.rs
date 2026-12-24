use model::{
    Compute, DeviceStatus, Indicator, IndicatorStatus, Light, Obd, ObdProfile, TireReading, UiSnapshot,
    Vehicle, Vision,
};

use super::alert::set_text;
use super::{Frame, blinker};
use crate::inputs::Brightness;
use crate::link::seconds_between;
use crate::service::Service as S;

const TIRES_MAX_AGE: f64 = 30.0;
/// 외부 비전의 차선은 이만큼까지 쓴다(초).
const VISION_MAX_AGE: f64 = 4.0;

/// 기기와 설정처럼 주행과 따로 도는 값.
pub(crate) fn update(out: &mut UiSnapshot, frame: &Frame) {
    let inputs = frame.inputs;
    out.device = status(frame);
    out.gps_fix = frame.msg.gps.fix;
    out.vehicle = vehicle(frame);
    out.light = light(frame);
    vision(&mut out.vision, frame);
    out.recording = inputs.recording;
    out.clock = inputs.files.clock;
    out.settings = inputs.files.settings;
    copy_compute(&mut out.compute, inputs.files.compute.as_ref());
    indicator(&mut out.navigation.indicator, frame);
}

/// `onroad/hud_renderer.py` `_update_device_info`
fn status(frame: &Frame) -> Option<DeviceStatus> {
    let (device, link) = (&frame.msg.device, frame.link);
    link.seen(S::DeviceState).then(|| DeviceStatus {
        cpu_temp_c: device.cpu_temp_c,
        memory_pct: Some(device.memory_pct.into()),
        free_space_pct: device.free_space_pct,
        voltage: link.seen(S::PeripheralState).then(|| frame.msg.peripheral.millivolts as f32 / 1000.0),
    })
}

/// 이번에 켠 차의 값이 먼저다. 아직 안 왔으면 지난번에 저장해 둔 값을 쓴다.
fn vehicle(frame: &Frame) -> Vehicle {
    let live = frame.msg.params.max_lateral_accel;
    Vehicle {
        road_sensor: frame.msg.road_camera.sensor,
        max_lateral_accel: if live > 0.0 { Some(live) } else { frame.inputs.files.saved_max_lateral_accel },
    }
}

/// `ui_state.py` `_update_state` 의 `light_sensor`. 하늘과 바닥의 밝기는 카메라 화면에서 재어 온다.
fn light(frame: &Frame) -> Option<Light> {
    let (Brightness { sky, ground }, exposure) = (frame.inputs.brightness?, frame.msg.exposure.percent?);
    let known = frame.link.healthy(S::WideRoadCameraState);
    known.then_some(Light { sky, ground, exposure })
}

/// `vision_status.py` `vision_display_state`
fn vision(out: &mut Option<Vision>, frame: &Frame) {
    if !frame.inputs.files.settings.share_data || !frame.session.started {
        *out = None;
        return;
    }
    let lane = frame.msg.vision.lane.filter(|_| frame.link.valid(S::VisionResult));
    let state = lane.map_or("waiting", |lane| {
        let age = seconds_between(frame.link.now_ns(), lane.received_ns);
        let fresh = lane.valid && lane.received_ns > 0 && (0.0..=VISION_MAX_AGE).contains(&age);
        if fresh { "running" } else { "stale" }
    });
    set_text(&mut out.get_or_insert_default().state, state);
}

/// `mici/onroad/hud_renderer.py` `draw_obd_tires_side` · `obd_side_rows`
pub(crate) fn obd(frame: &Frame) -> Option<Obd> {
    if !frame.inputs.files.settings.obd_paired || !frame.link.seen(S::ObdData) {
        return None;
    }
    let read = &frame.msg.obd;
    let age = seconds_between(frame.link.now_ns(), read.tires_ns);
    let tires_fresh = read.tires.len() == 4 && (0.0..=TIRES_MAX_AGE).contains(&age);
    let mut out = Obd::default();
    if tires_fresh {
        out.tires = core::array::from_fn(|i| read.tires.get(i).copied().unwrap_or(TireReading::default()));
    }
    if read.electric && frame.link.healthy(S::ObdData) {
        out.profile = ObdProfile::Electric;
        out.pack_voltage = read.pack_voltage;
        out.pack_power_kw = read.pack_power_kw;
        out.available_charge_kw = read.available_charge_kw;
        out.available_discharge_kw = read.available_discharge_kw;
        out.battery_temp_c = read.battery_temp_c;
    }
    Some(out)
}

fn copy_compute(out: &mut Option<Compute>, from: Option<&Compute>) {
    if out.as_ref() != from {
        *out = from.cloned();
    }
}

/// 자동 방향지시등 안내. 비어 있는 동안에는 운전자가 켠 방향지시등을 알아봤다고 적는다.
/// 기존 C4 는 경고로 띄우지만, 여기서는 경고가 속도를 치우므로 도는 내내 속도가 사라진다.
fn indicator(out: &mut Option<Indicator>, frame: &Frame) {
    let from = frame.inputs.files.indicator.as_ref();
    let is_free = from.is_none_or(|from| from.text1.is_empty());
    if is_free && blinker::notice(frame) == Some(blinker::Notice::Seen) {
        let out = out.get_or_insert_default();
        set_text(&mut out.text1, "Blinker seen");
        out.text2.clear();
        out.status = IndicatorStatus::Pending;
        return;
    }
    if out.as_ref() != from {
        *out = from.cloned();
    }
}
