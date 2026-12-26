use model::{Alert, AlertSize, AlertStatus, Device, SystemAlert};

use super::{Frame, blinker};
use crate::link::seconds_between;
use crate::service::Service as S;

/// 시작하고 이만큼 소식이 없으면 못 켜진 것으로 본다(초).
const STARTUP_WAIT: f64 = 5.0;
/// 오던 소식이 이만큼 끊기면 알린다(초).
const LOST_AFTER: f64 = 5.0;
/// 끊긴 뒤 이만큼은 운전대를 잡으라고 하고, 그 뒤에는 다시 켜라고 한다(초).
const TAKE_CONTROL_FOR: f64 = 10.0;

/// 지금 띄울 경고가 어디서 왔는지.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum AlertSource {
    None,
    Message,
    System(SystemAlert),
}

/// `onroad/alert_renderer.py` `get_alert`. 꺼져 있을 때는 레거시가 경고를 그리지 않는다.
fn source(frame: &Frame) -> AlertSource {
    if !frame.session.started {
        return AlertSource::None;
    }
    let heard = frame.this_drive(S::SelfdriveState);
    if !frame.link.updated(S::SelfdriveState) {
        let driving = seconds_between(frame.link.now_ns(), frame.session.started_ns);
        let silent = frame.link.received_age(S::SelfdriveState);
        if !heard && driving > STARTUP_WAIT {
            return AlertSource::System(SystemAlert::StartupPending);
        }
        if heard && silent > LOST_AFTER {
            let urgent = frame.msg.selfdrive.enabled && silent - LOST_AFTER < TAKE_CONTROL_FOR;
            let alert = if urgent { SystemAlert::TakeControl } else { SystemAlert::Unresponsive };
            return AlertSource::System(alert);
        }
    }
    let selfdrive = &frame.msg.selfdrive;
    let has_text = !selfdrive.alert_text1.is_empty() || !selfdrive.alert_text2.is_empty();
    if heard && selfdrive.alert_size != 0 && has_text {
        return AlertSource::Message;
    }
    let blocked = blinker::notice(frame) == Some(blinker::Notice::Blocked);
    if blocked { AlertSource::System(SystemAlert::Blindspot) } else { AlertSource::None }
}

pub(crate) fn update(out: &mut Option<Alert>, frame: &Frame) {
    let source = source(frame);
    if source == AlertSource::None {
        *out = None;
        return;
    }
    let alert = out.get_or_insert_default();
    match source {
        AlertSource::None => {}
        AlertSource::Message => from_message(alert, frame),
        AlertSource::System(kind) => from_system(alert, kind, frame.inputs.device),
    }
}

/// 문구는 화면이 제 언어로 적는다.
fn from_system(alert: &mut Alert, kind: SystemAlert, device: Device) {
    let (size, status) = match kind {
        SystemAlert::StartupPending => (AlertSize::Mid, AlertStatus::Normal),
        SystemAlert::TakeControl => (AlertSize::Full, AlertStatus::Critical),
        SystemAlert::Blindspot => (AlertSize::Small, AlertStatus::UserPrompt),
        SystemAlert::Unresponsive => match device {
            Device::C3 => (AlertSize::Mid, AlertStatus::Normal),
            Device::C4 => (AlertSize::Full, AlertStatus::Critical),
        },
    };
    fill(alert, "", "", size, status);
    alert.system = Some(kind);
}

fn from_message(alert: &mut Alert, frame: &Frame) {
    let selfdrive = &frame.msg.selfdrive;
    let (first, second) = match selfdrive.alert_text1.is_empty() {
        true => (selfdrive.alert_text2.as_str(), ""),
        false => (selfdrive.alert_text1.as_str(), selfdrive.alert_text2.as_str()),
    };
    let size = match selfdrive.alert_size {
        1 => AlertSize::Small,
        2 => AlertSize::Mid,
        _ => AlertSize::Full,
    };
    fill(alert, first, second, size, selfdrive.alert_status);
    set_text(&mut alert.kind, &selfdrive.alert_kind);
    alert.steer_required = selfdrive.steer_required;
}

fn fill(alert: &mut Alert, text1: &str, text2: &str, size: AlertSize, status: AlertStatus) {
    set_text(&mut alert.text1, text1);
    set_text(&mut alert.text2, text2);
    alert.system = None;
    alert.kind.clear();
    alert.size = size;
    alert.status = status;
    alert.steer_required = false;
}

/// 잡아 둔 자리를 그대로 쓰며 글자를 바꾼다.
pub(super) fn set_text(into: &mut String, text: &str) {
    if into != text {
        into.clear();
        into.push_str(text);
    }
}
