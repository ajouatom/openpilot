//! 카메라. 화면의 바탕이고 어떤 표시도 이것을 가리지 않는다.

use model::Device;
use scene::{Axis, CameraView, Painter, Rect, RoadProjection};

use crate::Ui;
use crate::state::DriveState;
use crate::tokens::{camera, color};

/// `area`는 영상을 채울 자리다. 영상이 아직 없으면 하늘과 땅만 옅게 나눈다.
pub fn draw(ui: &Ui<'_>, projection: &RoadProjection, area: Rect, has_video: bool, p: &mut Painter<'_>) {
    let t = camera::get(ui.device);
    if !has_video {
        let stops =
            [(0.0, color::CANVAS), (t.horizon, t.sky), (t.horizon + 0.03, t.ground), (1.0, color::SCRIM)];
        p.fade_rect(area, Axis::Down, &stops);
        return;
    }
    let plain = CameraView {
        rect: projection.video_rect(area),
        clip: area,
        gamma: t.gamma,
        saturation: 1.0,
        contrast: 1.0,
        offset: 0.0,
        brightness: 1.0,
    };
    let idle = matches!(ui.drive, DriveState::Off | DriveState::Waiting);
    p.set_camera(match (ui.device, idle) {
        (Device::C3, _) => plain,
        (Device::C4, true) => CameraView { gamma: 1.0, brightness: camera::c4::IDLE_BRIGHTNESS, ..plain },
        (Device::C4, false) => CameraView {
            saturation: camera::c4::SATURATION,
            contrast: camera::c4::CONTRAST,
            offset: camera::c4::CONTRAST_OFFSET,
            ..plain
        },
    });
}
