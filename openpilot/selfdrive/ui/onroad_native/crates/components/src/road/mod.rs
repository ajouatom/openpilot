//! 도로 위.

mod band;
pub mod camera;
mod car_frame;
pub mod curve_wall;
pub mod cut_in;
pub mod follow_line;
pub mod lane_line;
pub mod lead_box;
mod lead_place;
mod lead_tight;
pub mod path;
mod path_tint;
pub mod phase_label;
pub mod radar_target;
pub mod road_edge;
pub mod scrim;
pub mod second_lead;
pub mod stop_cone;
mod surface;
pub mod tire_trajectory;

use model::{Device, Road, RoadSensor, UiSnapshot};
use scene::{Lens, Point, Rect, Rgba, RoadProjection, View};

use crate::layout::Layout;
use crate::tokens::{layout, path as path_tokens};
use crate::{Room, Shown, Taken, Ui, beside};
pub(crate) use band::joined;
use lead_box::{LeadPlace, LeadText};
pub use path_tint::{PathTint, TintMemory};
pub use surface::PathSurface;
pub(crate) use surface::Reach;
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
    /// 운전자 개입과 곧 줄일 속도에 따라 길에 드는 색
    pub tint: PathTint,
    /// 스스로 차선을 옮기는 정도 0 ~ 1. 차선에 기대는 표시가 물러나고 갈 길을 따른다
    pub leaving: f32,
    /// 경고 문구와 겹칠 자리라 도로 위 표시가 물러난다. 경로·차선·BSD 는 남는다
    pub yielding: bool,
    /// 앞차에 맞춰 다듬은 길이 뻗는 거리(m)
    pub reach: f32,
    pub surface: Option<PathSurface>,
    /// 앞차 박스 자리. 앞차가 없으면 `None`
    pub lead: Option<LeadPlace>,
    /// 앞차 거리를 적은 자리. 박스를 그린 뒤에 정해진다
    pub lead_text: Option<LeadText>,
    pub drift: Option<Drift>,
    /// 정지 콘이 가리는 자리. 콘을 그린 뒤에 정해진다
    pub cone: Option<Rect>,
    /// 다른 글자가 이미 쓰는 자리
    pub taken: Taken,
}

impl RoadScene<'_> {
    /// 경로를 따라 `x` 미터 앞에서 길과 직각으로 `side`, 바닥에서 위로 `height` 미터인 점. 화면 밖이어도 돌려준다.
    pub(crate) fn on_path(&self, x: f32, side: f32, height: f32) -> Option<Point> {
        let at = beside(&self.road.path, x, side);
        self.projection.project(at.x, at.y, at.z + path_tokens::C3.lift - height)
    }

    /// 지금 길 색. 길이 당근색이면 길 위 표시도 당근색이고, 꺼져 있으면 함께 회색이 된다.
    /// 감속 예고의 붉은색은 따라가지 않는다.
    pub(crate) fn path_ink(&self, ui: &Ui<'_>) -> Rgba {
        let t = path_tokens::get(ui.device);
        if ui.now.car.brake_lights {
            return t.brake;
        }
        t.override_.mix(t.off.mix(t.on, self.driving.k), self.tint.share())
    }
}

/// 도로 그림을 놓는 자리.
pub fn view(ui: &Ui<'_>) -> Rect {
    match ui.device {
        Device::C3 => {
            // 짧은 변에 맞춰야 [`zoom`]만큼 키웠을 때 네 변이 모두 찬다.
            let inset = layout::c3::VIEW_Y * ui.width().min(ui.height()) / layout::c3::HEIGHT;
            Rect::new(inset, inset, ui.width() - inset * 2.0, ui.height() - inset * 2.0)
        }
        Device::C4 => Rect::new(0.0, 0.0, ui.width(), ui.height()),
    }
}

/// 도로 그림을 키우는 배율. 화면 가운데가 기준이다.
pub fn zoom(device: Device) -> f32 {
    match device {
        Device::C3 => layout::c3::HEIGHT / layout::c3::VIEW_HEIGHT,
        Device::C4 => 1.0,
    }
}

/// 도로를 보는 두 카메라.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Eye {
    Road,
    Wide,
}

impl Eye {
    /// 다음에 보여줄 카메라. 실험 모드로 천천히 달리면 광각이다.
    /// 두 속도 사이에서는 `shown`(지금 카메라)을 그대로 두어 화면이 오가지 않게 한다.
    pub fn wanted(now: &UiSnapshot, device: Device, shown: Self) -> Self {
        let (wide_below, road_above) = match device {
            Device::C3 => (10.0, 15.0),
            Device::C4 => (5.0, 10.0),
        };
        match now.car.v_ego_mps {
            _ if !now.drive.experimental_mode => Self::Road,
            v if v < wide_below => Self::Wide,
            v if v > road_above => Self::Road,
            _ => shown,
        }
    }
}

/// 영상이 화면을 채우도록 더 키우는 배율. 기기에서는 1 이다.
fn cover(ui: &Ui<'_>, view: Rect) -> f64 {
    if !ui.is_c3() || ui.room == Room::of(ui.device) {
        return 1.0;
    }
    f64::from((view.w / layout::c3::VIEW_WIDTH).max(view.h / layout::c3::VIEW_HEIGHT))
}

/// 작은 센서(1344 x 760)도 `view`를 다 덮는 가장 작은 배율. 모자라면 영상 끝줄이 번진다.
fn fill(lens: Lens, view: Rect) -> f64 {
    const EDGE: f64 = 10.0; // scene::projection 의 MARGIN 을 양쪽에
    ((f64::from(view.w) + EDGE) / lens.width).max((f64::from(view.h) + EDGE) / lens.height)
}

/// 카메라가 달린 자세와 화면 크기로 정한 도로 좌표 변환. `eye`는 지금 깔린 영상의 카메라다.
pub fn projection(ui: &Ui<'_>, eye: Eye) -> RoadProjection {
    let (now, device) = (ui.now, ui.device);
    let wide = eye == Eye::Wide;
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
        (Device::C4, true) => 1.05,
        (Device::C4, false) => (0.8 + (speed - 10.0) / 100.0).clamp(0.8, 1.0),
    };
    let content = view(ui);
    let calibration = now.road.calibration;
    RoadProjection::new(View {
        lens,
        zoom: (zoom * cover(ui, content)).max(fill(lens, content)),
        shift_y: if device == Device::C4 { 20.0 } else { 0.0 },
        content,
        rpy: calibration.rpy.unwrap_or_default(),
        wide_from_device: calibration.wide_from_device.filter(|_| wide),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_sensor_covers_the_view() {
        let content = Rect::new(30.0, 30.0, 2100.0, 1020.0);
        for (width, height, focal, zoom, kept) in [
            (1928.0, 1208.0, 2648.0, 1.1, true),
            (1344.0, 760.0, 1141.5, 1.1, false),
            (1344.0, 760.0, 425.25, 2.0, true),
        ] {
            let lens = Lens { width, height, focal };
            let fitted = f64::max(zoom, fill(lens, content));
            assert_eq!(fitted == zoom, kept, "{width} {zoom}");
            for rpy in [[0.0; 3], [0.0, 0.05, 0.05], [0.0, -0.05, -0.05]] {
                let view = View { lens, zoom: fitted, shift_y: 0.0, content, rpy, wide_from_device: None };
                let video = RoadProjection::new(view).video_rect(content);
                assert!(video.x <= content.x && video.right() >= content.right(), "{width} {video:?}");
                assert!(video.y <= content.y && video.bottom() >= content.bottom(), "{width} {video:?}");
            }
            let old = View { lens, zoom, shift_y: 0.0, content, rpy: [0.0; 3], wide_from_device: None };
            println!("old {width} zoom {zoom}: {:?}", RoadProjection::new(old).video_rect(content));
        }
    }

    #[test]
    fn the_camera_does_not_flip_between_the_two_speeds() {
        let mut now = UiSnapshot::default();
        now.drive.experimental_mode = true;
        let mut eye = Eye::Road;
        for (speed, expected) in
            [(20.0, Eye::Road), (12.0, Eye::Road), (9.0, Eye::Wide), (12.0, Eye::Wide), (15.5, Eye::Road)]
        {
            now.car.v_ego_mps = speed;
            eye = Eye::wanted(&now, Device::C3, eye);
            assert_eq!(eye, expected, "{speed}");
        }
        now.car.v_ego_mps = 2.0;
        assert_eq!(Eye::wanted(&now, Device::C4, Eye::Road), Eye::Wide);
        now.drive.experimental_mode = false;
        assert_eq!(Eye::wanted(&now, Device::C3, Eye::Wide), Eye::Road);
    }
}
