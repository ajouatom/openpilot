//! 레이더 표시. 레이더가 잡은 주변 차의 속도를 차 지붕 위에 적는다.
//! 판을 깔지 않아 그 차가 가려지지 않는다.

use core::f32::consts::PI;
use core::fmt::Write;

use arrayvec::{ArrayString, ArrayVec};
use model::{Lead, RadarTarget};
use scene::{Painter, Point, Rect, Rgba, Ribbon};

use super::RoadScene;
use super::lead_place::bound;
use crate::tokens::color::status;
use crate::tokens::font::weight;
use crate::tokens::radar_target::{self, Tokens};
use crate::{Look, Ui, point_at, round, state};

/// 설정 `ShowRadarInfo`의 단계.
const WITH_DISTANCE: i32 = 2;
const WITH_STILL: i32 = 3;

/// 적을 문구와 색.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mark {
    pub text: ArrayString<24>,
    pub color: Rgba,
}

fn is_still(target: &RadarTarget, t: &Tokens) -> bool {
    target.speed.hypot(target.lateral_speed) <= t.still_speed
}

/// 앞차 박스가 이미 감싼 차.
fn is_lead(target: &RadarTarget, lead: Option<&Lead>) -> bool {
    lead.is_some_and(|lead| {
        (lead.distance - target.distance).abs() < 4.5 && (lead.lateral - target.lateral).abs() < 1.5
    })
}

/// 이 대상을 보여줄지, 보여주면 무엇을 적을지. 마주 오는 차는 기존 UI 처럼 빼기 부호와 빨강이다.
pub fn resolve(ui: &Ui<'_>, target: &RadarTarget) -> Option<Mark> {
    let t = radar_target::get(ui.device);
    let mode = ui.now.settings.show_radar_info;
    let in_range = target.distance > 2.5 && target.distance <= 110.0;
    let still = is_still(target, t);
    if mode <= 0 || !in_range || is_lead(target, state::lead(ui.now)) {
        return None;
    }
    if still && ui.is_c3() && mode < WITH_STILL {
        return None;
    }
    let oncoming = target.speed < 0.0;
    let speed = round(ui.speed(target.speed * 3.6).abs());
    let sign = if oncoming && speed > 0 { "-" } else { "" };
    let mut text = ArrayString::new();
    let _ = if still {
        text.try_push('*').map_err(|_| core::fmt::Error)
    } else if ui.is_c3() && mode == WITH_DISTANCE {
        write!(text, "{sign}{speed}·{}m", round(target.distance))
    } else {
        write!(text, "{sign}{speed}")
    };
    let color = if still {
        t.color
    } else if oncoming {
        status::DANGER
    } else if target.speed < ui.now.car.v_ego_mps - t.closing {
        t.caution
    } else {
        t.color
    };
    Some(Mark { text, color })
}

struct Seen {
    distance: f32,
    at: Point,
    mark: Mark,
}

/// 화면 안에 있는 대상들. 가까운 차가 먼저 자리를 갖는다.
fn visible(ui: &Ui<'_>, scene: &RoadScene<'_>, t: &Tokens) -> ArrayVec<Seen, 48> {
    let lane = &scene.road.lanes[2];
    // 차선 점은 이미 도로 바닥 높이다.
    let (ground, lift) = if lane.len() > 1 { (lane, 0.0) } else { (&scene.road.path, 1.22) };
    let view = scene.view;
    let see = |target: &RadarTarget| {
        let mark = resolve(ui, target)?;
        let height = if is_still(target, t) { t.still_height } else { t.car_height };
        let z = point_at(ground, target.distance).z + lift - height;
        let (x, y) = (target.distance, -target.lateral);
        let (at, area) = match ui.is_c3() {
            true => {
                let area = Rect::new(view.x + 56.0, 190.0, view.w - 112.0, view.h - 440.0);
                (scene.projection.visible(x, y, z)?, area)
            }
            false => {
                let area = Rect::new(-360.0, -40.0, view.w + 720.0, view.h + 80.0);
                (scene.projection.project(x, y, z)?, area)
            }
        };
        let inside = at.x >= area.x && at.x <= area.right() && at.y >= area.y && at.y <= area.bottom();
        inside.then_some(Seen { distance: target.distance, at, mark })
    };
    let mut out: ArrayVec<Seen, 48> = scene.road.radar.iter().filter_map(see).collect();
    out.sort_unstable_by(|a, b| a.distance.total_cmp(&b.distance));
    out
}

pub fn draw(ui: &Ui<'_>, scene: &mut RoadScene<'_>, p: &mut Painter<'_>) {
    let t = radar_target::get(ui.device);
    let view = scene.view;
    let lowest = view.h - t.row_height;
    // 옆 여백 · 지붕과의 사이 · 처음 자리의 위아래 한계 · 옮긴 자리의 위아래 한계
    let (margin, above, first, moved) = match ui.is_c3() {
        true => (28.0, 6.0, [190.0, lowest - 250.0], [186.0, lowest - 248.0]),
        false => (10.0, 2.0, [80.0, lowest - 94.0], [78.0, lowest - 92.0]),
    };
    for Seen { at, mark, .. } in visible(ui, scene, t) {
        let width = ui.text_width(&mark.text, t.size, weight::VALUE);
        let rect = Rect::new(
            bound(at.x - width / 2.0, view.x + margin, view.right() - width - margin),
            bound(at.y - t.row_height - above, first[0], first[1]),
            width + 12.0,
            t.row_height,
        );
        let Some(spot) = scene.taken.claim(rect, t.gap, moved[0], moved[1], -1.0) else { continue };
        let x = spot.center().x;
        let bar = Point::new(x, spot.bottom() + t.bar);
        draw_bar(bar, (width * 0.55).max(t.bar_min), mark.color, t, p);
        let look = Look::value(t.size, mark.color).centered();
        ui.text(p, &mark.text, x, spot.y + t.row_height * 0.78, look);
    }
}

/// 숫자 밑의 짧은 빛. 양끝이 사라져 도로에 녹아든다.
fn draw_bar(center: Point, half: f32, color: Rgba, t: &Tokens, p: &mut Painter<'_>) {
    let stops = [(-1.0, 0.0), (-0.56, t.bar_mid), (0.0, 1.0), (0.56, t.bar_mid), (1.0, 0.0)];
    let rows = stops.map(|(k, _)| {
        let x = center.x + half * k;
        [Point::new(x, center.y - t.bar / 2.0), Point::new(x, center.y + t.bar / 2.0)]
    });
    p.ribbon(Ribbon::new(&rows).ends(false, false), |at| color.alpha(t.bar_alpha * stops[at.row].1));
    draw_halo(center, half * 0.95, t.bar * 3.2, color.alpha(t.bar_alpha * t.halo_alpha), p);
}

/// 막대 둘레로 번지는 납작한 타원. 가운데 높이에서 가장 진하다.
fn draw_halo(center: Point, radius_x: f32, reach: f32, color: Rgba, p: &mut Painter<'_>) {
    const STEPS: usize = 24;
    let radius_y = reach * 0.65;
    let rows: [[Point; 2]; STEPS + 1] = core::array::from_fn(|i| {
        let (sin, cos) = (PI * i as f32 / STEPS as f32).sin_cos();
        // 양끝 줄에도 폭이 조금은 있어야 변의 방향이 정해진다.
        let half = radius_y * sin.max(0.01);
        let x = center.x - radius_x * cos;
        [Point::new(x, center.y - half), Point::new(x, center.y + half)]
    });
    p.ribbon(Ribbon::new(&rows).columns(&[0.0, 0.5, 1.0]).ends(false, false), |at| {
        color.faded(1.0 - (at.point.y - center.y).abs() / reach)
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, UiSnapshot};

    const CAR: RadarTarget = RadarTarget { distance: 42.4, lateral: 3.0, speed: 20.0, lateral_speed: 0.0 };

    fn text(device: Device, mode: i32, target: RadarTarget) -> Option<String> {
        let fonts = fonts();
        let mut now = UiSnapshot::default();
        now.settings.show_radar_info = mode;
        now.car.v_ego_mps = 20.0;
        now.road.lead = Some(Lead { distance: 60.0, ..Lead::default() });
        resolve(&ui(&now, device, 0.0, &fonts), &target).map(|mark| mark.text.to_string())
    }

    #[test]
    fn each_level_shows_more() {
        let still = RadarTarget { speed: 0.5, ..CAR };
        assert_eq!(text(Device::C3, 0, CAR), None);
        assert_eq!(text(Device::C3, 1, CAR).as_deref(), Some("72"));
        assert_eq!(text(Device::C3, 2, CAR).as_deref(), Some("72·42m"));
        assert_eq!(text(Device::C4, 2, CAR).as_deref(), Some("72"));
        assert_eq!(text(Device::C3, 2, still), None);
        assert_eq!(text(Device::C3, 3, still).as_deref(), Some("*"));
        assert_eq!(text(Device::C4, 1, still).as_deref(), Some("*"));
    }

    #[test]
    fn the_lead_car_and_far_cars_are_left_out() {
        assert_eq!(text(Device::C3, 3, RadarTarget { distance: 58.0, lateral: 0.5, ..CAR }), None);
        assert_eq!(text(Device::C3, 3, RadarTarget { distance: 111.0, ..CAR }), None);
        assert_eq!(text(Device::C3, 3, RadarTarget { distance: 2.0, ..CAR }), None);
    }

    #[test]
    fn slower_cars_are_marked_with_caution() {
        let fonts = fonts();
        let mut now = UiSnapshot::default();
        now.settings.show_radar_info = 1;
        now.car.v_ego_mps = 20.0;
        let ui = ui(&now, Device::C3, 0.0, &fonts);
        let color = |speed| resolve(&ui, &RadarTarget { speed, ..CAR }).unwrap().color;
        assert_eq!(color(17.6), radar_target::C3.color);
        assert_eq!(color(17.4), radar_target::C3.caution);
    }

    #[test]
    fn oncoming_cars_have_a_minus_and_are_red() {
        let oncoming = RadarTarget { speed: -20.0, ..CAR };
        assert_eq!(text(Device::C3, 1, oncoming).as_deref(), Some("-72"));
        assert_eq!(text(Device::C3, 2, oncoming).as_deref(), Some("-72·42m"));
        assert_eq!(text(Device::C4, 1, oncoming).as_deref(), Some("-72"));
        let fonts = fonts();
        let mut now = UiSnapshot::default();
        now.settings.show_radar_info = 3;
        now.car.v_ego_mps = 20.0;
        for device in [Device::C3, Device::C4] {
            let ui = ui(&now, device, 0.0, &fonts);
            let color = |speed| resolve(&ui, &RadarTarget { speed, ..CAR }).unwrap().color;
            assert_eq!(color(-20.0), status::DANGER);
            // 거의 멈춘 것은 방향을 믿지 않는다.
            assert_eq!(color(-1.0), radar_target::get(device).color);
        }
    }
}
