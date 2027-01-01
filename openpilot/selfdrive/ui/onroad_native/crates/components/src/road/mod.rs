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
use crate::screen::road::from_screen;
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
    /// 카메라 영상이 보이는 자리. 길과 차선은 이 밖으로도 이어진다.
    pub(crate) fn picture(&self) -> Rect {
        self.projection.content()
    }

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

/// 기기와 같게 놓을 때 도로 그림을 놓는 자리.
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

/// 카메라 영상을 화면에 놓는 크기. 도로 그림도 같은 배율을 따른다.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Framing {
    /// 기기와 같다
    #[default]
    Device,
    /// 앞 카메라 영상 전체가 보이는 크기의 몇 배
    Whole(f32),
    /// 화면이 꽉 차는 가장 작은 크기
    Fill,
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

/// 화면이 큰 두 카메라의 배율. 앞과 광각
const C3_ZOOM: [f64; 2] = [1.1, 2.0];
const LARGE: Lens = Lens { width: 1928.0, height: 1208.0, focal: 2648.0 };
const SMALL: Lens = Lens { width: 1344.0, height: 760.0, focal: 1141.5 };

/// 작은 센서(1344 x 760)도 `view`를 다 덮는 가장 작은 배율. 모자라면 영상 끝줄이 번진다.
fn fill(lens: Lens, view: Rect) -> f64 {
    const EDGE: f64 = 10.0; // MARGIN 을 양쪽에
    ((f64::from(view.w) + EDGE) / lens.width).max((f64::from(view.h) + EDGE) / lens.height)
}

/// 기기와 같게 놓을 때 영상 가장자리가 `content` 안으로 들어오지 않게 남기는 폭
const MARGIN: f64 = 5.0;

/// 영상이 화면의 어디에 얼마나 크게 놓이는지.
struct Placed {
    /// 앞 카메라 영상 1px 이 차지하는 화면 px
    scale: f64,
    /// 앞 카메라 영상이 보이는 자리(화면 px). 늘 화면 가운데다
    area: Rect,
}

impl Placed {
    /// 기기와 같게 놓을 때는 `None`
    fn new(ui: &Ui<'_>, lens: Lens) -> Option<Self> {
        let (w, h) = (ui.width(), ui.height());
        let (fit_x, fit_y) = (f64::from(w) / lens.width, f64::from(h) / lens.height);
        let scale = match ui.framing {
            Framing::Device => return None,
            Framing::Whole(share) => fit_x.min(fit_y) * f64::from(share),
            Framing::Fill => fit_x.max(fit_y),
        };
        let size = Point::new((lens.width * scale) as f32, (lens.height * scale) as f32);
        let (seen_w, seen_h) = (size.x.min(w), size.y.min(h));
        Some(Self { scale, area: Rect::new((w - seen_w) / 2.0, (h - seen_h) / 2.0, seen_w, seen_h) })
    }
}

fn is_small_sensor(ui: &Ui<'_>) -> bool {
    match ui.now.vehicle.road_sensor {
        RoadSensor::Os04c10 => true,
        RoadSensor::Ar0231 | RoadSensor::Ox03c10 => false,
        RoadSensor::Unknown => ui.device == Device::C4,
    }
}

/// 도로 그림이 기기의 C3 화면보다 몇 배 큰지. 도로 위 표시의 크기 한계가 따른다.
fn enlarged(ui: &Ui<'_>) -> f64 {
    let lens = if is_small_sensor(ui) { SMALL } else { LARGE };
    let whole = C3_ZOOM[0] * LARGE.focal;
    match Placed::new(ui, lens) {
        Some(placed) => placed.scale * lens.focal / (whole * f64::from(zoom(Device::C3))),
        None if ui.is_c3() => {
            let content = view(ui);
            (C3_ZOOM[0] * cover(ui, content)).max(fill(lens, content)) * lens.focal / whole
        }
        None => 1.0,
    }
}

/// 카메라가 달린 자세와 화면 크기로 정한 도로 좌표 변환. `eye`는 지금 깔린 영상의 카메라다.
pub fn projection(ui: &Ui<'_>, eye: Eye) -> RoadProjection {
    let (now, device) = (ui.now, ui.device);
    let wide = eye == Eye::Wide;
    let small_sensor = is_small_sensor(ui);
    let lens = match (small_sensor, wide) {
        (true, false) => SMALL,
        (true, true) => Lens { focal: 425.25, ..SMALL },
        (false, false) => LARGE,
        (false, true) => Lens { focal: 567.0, ..LARGE },
    };
    let speed = f64::from(now.car.v_ego_mps);
    let own_zoom = match (device, wide) {
        (Device::C3, false) => C3_ZOOM[0],
        (Device::C3, true) => C3_ZOOM[1],
        (Device::C4, true) => 1.05,
        (Device::C4, false) => (0.8 + (speed - 10.0) / 100.0).clamp(0.8, 1.0),
    };
    let calibration = now.road.calibration;
    let placed = Placed::new(ui, lens).map(|Placed { scale, area }| {
        // 광각은 앞 카메라 영상의 자리에서 기기만큼 더 키운다. 카메라가 바뀌어도 자리는 그대로다.
        let closer = match (wide, small_sensor) {
            (false, _) => 1.0,
            (true, false) => C3_ZOOM[1] / C3_ZOOM[0],
            (true, true) => 1.05 / 0.8,
        };
        (scale * closer / f64::from(zoom(device)), from_screen(ui, area), 0.0)
    });
    let (zoom, content, margin) = placed.unwrap_or_else(|| {
        let content = view(ui);
        ((own_zoom * cover(ui, content)).max(fill(lens, content)), content, MARGIN)
    });
    RoadProjection::new(View {
        lens,
        zoom,
        shift_y: if device == Device::C4 { 20.0 } else { 0.0 },
        content,
        margin,
        rpy: calibration.rpy.unwrap_or_default(),
        wide_from_device: calibration.wide_from_device.filter(|_| wide),
    })
}

#[cfg(test)]
mod tests {
    use scene::Transform;

    use super::*;
    use crate::ui::testing::{fonts, ui};

    const PHONES: [Room; 3] = [
        Room { width: 1300.0, height: 2333.0 },
        Room { width: 2337.0, height: 1080.0 },
        Room { width: 1300.0, height: 650.0 },
    ];

    /// 어느 크기에서나 영상은 화면 가운데에 있고, 전체를 보일 때는 네 변이 모두 화면 안이다.
    #[test]
    fn the_camera_is_seen_whole_or_fills_the_screen() {
        let (fonts, mut now) = (fonts(), UiSnapshot::default());
        now.road.calibration.rpy = Some([0.0, 0.03, 0.02]);
        for sensor in [RoadSensor::Ox03c10, RoadSensor::Os04c10] {
            now.vehicle.road_sensor = sensor;
            for room in PHONES {
                let shape = if sensor == RoadSensor::Os04c10 { SMALL } else { LARGE };
                let shape = (shape.width / shape.height) as f32;
                for (framing, share) in
                    [(Framing::Whole(0.94), 0.94), (Framing::Whole(1.0), 1.0), (Framing::Fill, 1.0)]
                {
                    let ui = ui(&now, Device::C3, 1.0, &fonts).within(room).framed(framing);
                    let shown = |eye| {
                        let screen = Rect::new(0.0, 0.0, room.width, room.height);
                        Transform::around(screen.center(), zoom(Device::C3))
                            .rect(projection(&ui, eye).content())
                    };
                    let (road, wide) = (shown(Eye::Road), shown(Eye::Wide));
                    assert!((road.w - wide.w).abs() < 0.1 && (road.h - wide.h).abs() < 0.1);
                    assert!((road.center().x - room.width / 2.0).abs() < 0.1);
                    assert!((road.center().y - room.height / 2.0).abs() < 0.1);
                    let wanted = match framing {
                        Framing::Fill => (room.width, room.height),
                        _ => {
                            let w = room.width.min(room.height * shape) * share;
                            (w, w / shape)
                        }
                    };
                    assert!((road.w - wanted.0).abs() < 0.2 && (road.h - wanted.1).abs() < 0.2, "{road:?}");
                }
            }
        }
    }

    /// 기기의 크기는 그대로다.
    #[test]
    fn the_device_keeps_its_own_size() {
        let (fonts, now) = (fonts(), UiSnapshot::default());
        let ui = ui(&now, Device::C3, 1.0, &fonts);
        assert_eq!(projection(&ui, Eye::Road).content(), view(&ui));
        assert_eq!(enlarged(&ui), 1.0);
        let mut now = now.clone();
        now.vehicle.road_sensor = RoadSensor::Os04c10;
        // 작은 센서는 더 넓게 보여서 길이 작다.
        assert!((enlarged(&crate::ui::testing::ui(&now, Device::C3, 1.0, &fonts)) - 0.615).abs() < 0.001);
        assert_eq!(enlarged(&crate::ui::testing::ui(&now, Device::C4, 1.0, &fonts)), 1.0);
    }

    /// 센서가 작아도 기기 크기의 영상이 화면을 다 덮는다. 모자라면 가장자리 색이 화면 끝까지 번진다.
    #[test]
    fn every_sensor_fills_the_device_screen() {
        let (fonts, mut now) = (fonts(), UiSnapshot::default());
        let sensors = [RoadSensor::Ar0231, RoadSensor::Ox03c10, RoadSensor::Os04c10];
        for (sensor, rpy) in sensors.into_iter().flat_map(|s| [(s, [0.0; 3]), (s, [0.0, 0.03, 0.02])]) {
            now.vehicle.road_sensor = sensor;
            now.road.calibration.rpy = Some(rpy);
            for room in
                [Room::of(Device::C3), Room { width: 2611.0, height: 1080.0 }].into_iter().chain(PHONES)
            {
                let ui = ui(&now, Device::C3, 1.0, &fonts).within(room);
                for eye in [Eye::Road, Eye::Wide] {
                    let p = projection(&ui, eye);
                    let (video, seen) = (p.video_rect(), p.content());
                    assert!(
                        video.x <= seen.x && video.right() >= seen.right(),
                        "{sensor:?} {eye:?} {video:?} {seen:?}"
                    );
                    assert!(
                        video.y <= seen.y && video.bottom() >= seen.bottom(),
                        "{sensor:?} {eye:?} {video:?}"
                    );
                }
            }
        }
    }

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
                let view = View {
                    lens,
                    zoom: fitted,
                    shift_y: 0.0,
                    content,
                    margin: MARGIN,
                    rpy,
                    wide_from_device: None,
                };
                let video = RoadProjection::new(view).video_rect();
                assert!(video.x <= content.x && video.right() >= content.right(), "{width} {video:?}");
                assert!(video.y <= content.y && video.bottom() >= content.bottom(), "{width} {video:?}");
            }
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
