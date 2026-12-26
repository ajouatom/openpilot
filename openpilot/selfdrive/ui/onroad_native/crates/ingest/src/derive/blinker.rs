//! 패럴랙스가 조향하는 동안 방향지시등을 알아봤다는 C4 안내.

use model::Device;

use super::Frame;
use crate::service::Service as S;

/// 이보다 묵은 소식으로는 알리지 않는다(초).
const FRESH: f64 = 0.15;
/// 옆 차를 알리는 가장 느린 속도(m/s). `desire_lib/constants.py` `LANE_CHANGE_SPEED_MIN`
const LANE_CHANGE_SPEED: f32 = 30.0 / 3.6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Notice {
    /// 알아봤다
    Seen,
    /// 가려는 쪽 사각지대에 차가 있다
    Blocked,
}

/// `mici/onroad/alert_renderer.py` `parallax_blinker_alert`. 다른 경고가 있으면 늘 그쪽이 먼저다.
pub(super) fn notice(frame: &Frame) -> Option<Notice> {
    let (msg, link) = (frame.msg, frame.link);
    let (car, selfdrive) = (&msg.car, &msg.selfdrive);
    let one_side = car.blinker.left != car.blinker.right;
    let silent = selfdrive.alert_size == 0 && selfdrive.alert_kind.is_empty() && selfdrive.quiet;
    let steering = msg.controls.parallax_steering && msg.model.parallax_steers && !msg.model.changing_lane;
    let fresh = |service| {
        link.seen(service) && link.healthy(service) && (0.0..FRESH).contains(&link.logged_age(service))
    };
    let shown = frame.inputs.device == Device::C4
        && frame.session.started
        && selfdrive.enabled
        && selfdrive.active
        && one_side
        && silent
        && steering
        && [S::SelfdriveState, S::ControlsState, S::CarState, S::ModelV2].into_iter().all(fresh);
    let beside = if car.blinker.left { car.blindspot.left } else { car.blindspot.right };
    let blocked = beside && car.v_ego >= LANE_CHANGE_SPEED;
    shown.then_some(if blocked { Notice::Blocked } else { Notice::Seen })
}
