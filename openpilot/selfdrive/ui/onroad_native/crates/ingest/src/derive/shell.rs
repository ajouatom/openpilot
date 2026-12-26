use model::{AlertStatus, ImpactNotice, ServerLink, Shell, SidebarStatus};

use super::Frame;
use crate::link::seconds_between;
use crate::service::Service as S;

/// 화면을 다 덮는 경고의 크기 번호
const FULL_ALERT: u16 = 3;
/// 주행 상태를 받은 지 이만큼 지나면 믿지 않는다(초).
const STATE_MAX_AGE: f64 = 0.5;
/// 서버가 이만큼 답하지 않으면 끊긴 것이다(초).
const PING_MAX_AGE: f64 = 80.0;
/// 판다가 이만큼 조용하면 없는 것이다(초).
const PANDA_MAX_AGE: f64 = 5.0;

pub(crate) fn update(out: &mut Shell, frame: &Frame) {
    let files = &frame.inputs.files;
    out.impact = files.impact.map(|notice| ImpactNotice { blocked: impact_blocked(frame), ..notice });
    out.bridge = files.bridge;
    out.hide_road = files.hide_road;
    // 기존 UI 와 같이 기기 상태가 올 때만 고친다.
    if frame.link.updated(S::DeviceState) {
        out.sidebar = sidebar(frame);
    }
}

/// `impact_dashcam.py` `render`. 화면에서 고친 경고가 아니라 받은 그대로를 본다.
fn impact_blocked(frame: &Frame) -> bool {
    let (link, selfdrive) = (frame.link, &frame.msg.selfdrive);
    !link.healthy(S::SelfdriveState)
        || link.received_age(S::SelfdriveState) > STATE_MAX_AGE
        || selfdrive.alert_size == FULL_ALERT
        || selfdrive.alert_status == AlertStatus::Critical
}

/// `layouts/sidebar.py` `_update_state`
fn sidebar(frame: &Frame) -> SidebarStatus {
    let (link, device) = (frame.link, &frame.msg.device);
    let server = match device.last_ping_ns {
        0 => ServerLink::Offline,
        ping if seconds_between(link.now_ns(), ping) < PING_MAX_AGE => ServerLink::Online,
        _ => ServerLink::Lost,
    };
    SidebarStatus {
        network: device.network,
        signal: device.signal,
        thermal: device.thermal,
        // `ui_state.py` `panda_type`
        panda_missing: !frame.msg.ignition.panda_known || link.received_age(S::PandaStates) > PANDA_MAX_AGE,
        server,
        recording_audio: frame.inputs.files.record_audio && frame.session.started,
    }
}
