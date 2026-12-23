//! 도로 위.

pub mod camera;
pub mod follow_line;
pub mod lane_line;
pub mod lead_box;
pub mod path;
pub mod phase_label;
pub mod radar_target;
pub mod road_edge;
pub mod scrim;
pub mod second_lead;
pub mod stop_cone;
mod surface;
pub mod tire_trajectory;

use model::{Device, Road, RoadSensor, UiSnapshot};
use scene::{Lens, Rect, RoadProjection, View};

use crate::layout::Layout;
use crate::tokens::layout;
use crate::{Shown, Taken};
use lead_box::{LeadPlace, LeadText};
pub use surface::PathSurface;
use tire_trajectory::Drift;

/// 도로 컴포넌트가 함께 쓰는 한 화면의 장면. 앞에 그린 컴포넌트가 뒤에 그릴 쪽에 자리를 알린다.
pub struct RoadScene<'a> {
    pub road: &'a Road,
    pub layout: &'a Layout,
    pub projection: RoadProjection,
    /// 도로 그림이 놓이는 자리. 화면보다 조금 작고 [`zoom`]만큼 키워 화면을 채운다
    pub view: Rect,
    /// 차선을 보고 달리는 중이고 당근이 운전 중
    pub lane_mode: bool,
    /// 당근이 운전 중인지에 따라 길에 색이 드는 정도
    pub driving: Shown,
    /// 경고 문구와 겹칠 자리라 도로 위 표시가 물러난다. 경로·차선·BSD 는 남는다
    pub yielding: bool,
    pub surface: Option<PathSurface>,
    /// 앞차 박스 자리. 앞차가 없으면 `None`
    pub lead: Option<LeadPlace>,
    /// 앞차 거리를 적은 자리. 박스를 그린 뒤에 정해진다
    pub lead_text: Option<LeadText>,
    pub drift: Option<Drift>,
    /// 다른 글자가 이미 쓰는 자리
    pub taken: Taken,
}

/// 도로 그림을 놓는 자리.
pub fn view(device: Device) -> Rect {
    match device {
        Device::C3 => {
            Rect::new(layout::c3::VIEW_X, layout::c3::VIEW_Y, layout::c3::VIEW_WIDTH, layout::c3::VIEW_HEIGHT)
        }
        Device::C4 => Rect::new(0.0, 0.0, layout::c4::CONTENT_WIDTH, layout::c4::HEIGHT),
    }
}

/// 도로 그림을 키우는 배율. 화면 가운데가 기준이다.
pub fn zoom(device: Device) -> f32 {
    match device {
        Device::C3 => layout::c3::HEIGHT / layout::c3::VIEW_HEIGHT,
        Device::C4 => 1.0,
    }
}

/// C3 에서 실험 모드로 이보다 느리게 달리면 광각 카메라를 쓴다(m/s).
const WIDE_CAMERA_BELOW: f32 = 10.0;

/// 지금 보여줄 카메라가 광각인지.
pub fn uses_wide_camera(now: &UiSnapshot, device: Device) -> bool {
    device == Device::C3 && now.drive.experimental_mode && now.car.v_ego_mps < WIDE_CAMERA_BELOW
}

/// 카메라가 달린 자세와 화면 크기로 정한 도로 좌표 변환.
pub fn projection(now: &UiSnapshot, device: Device) -> RoadProjection {
    let wide = uses_wide_camera(now, device);
    let small_sensor = match now.vehicle.road_sensor {
        RoadSensor::Os04c10 => true,
        RoadSensor::Ar0231 | RoadSensor::Ox03c10 => false,
        RoadSensor::Unknown => device == Device::C4,
    };
    let lens = match (small_sensor, wide) {
        (true, false) => Lens { width: 1344.0, height: 760.0, focal: 1141.5 },
        (true, true) => Lens { width: 1344.0, height: 760.0, focal: 425.25 },
        (false, false) => Lens { width: 1928.0, height: 1208.0, focal: 2648.0 },
        (false, true) => Lens { width: 1928.0, height: 1208.0, focal: 567.0 },
    };
    let speed = f64::from(now.car.v_ego_mps);
    let zoom = match (device, wide) {
        (Device::C3, false) => 1.1,
        (Device::C3, true) => 2.0,
        (Device::C4, _) => (0.8 + (speed - 10.0) / 100.0).clamp(0.8, 1.0),
    };
    let calibration = now.road.calibration;
    RoadProjection::new(View {
        lens,
        zoom,
        shift_y: if device == Device::C4 { 20.0 } else { 0.0 },
        content: view(device),
        rpy: calibration.rpy.unwrap_or_default(),
        wide_from_device: calibration.wide_from_device.filter(|_| wide),
    })
}
