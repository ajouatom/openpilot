//! 앞차 박스의 자리. 노면 요철에는 움직이지 않고 차가 실제로 움직일 때만 따라간다.
//! 네 변은 늘 온전하다. 글자나 표지판과 부딪히면 자르지 않고 박스를 옮기거나 줄인다.

use model::Lead;
use scene::{Point, Rect};

use super::RoadScene;
use crate::layout::SpeedBlock;
use crate::screen::road::from_screen;
use crate::tokens::font::weight;
use crate::tokens::lead_box::{self, Tokens, c3, c4};
use crate::tokens::{junction_badge, layout, speed};
use crate::{Ui, lerp, point_at};

/// 앞차를 감싼 네 변.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LeadPlace {
    /// 가운데
    pub x: f32,
    /// 아랫변
    pub y: f32,
    pub half: f32,
    /// 윗변
    pub top: f32,
}

impl LeadPlace {
    pub fn rect(&self) -> Rect {
        Rect::new(self.x - self.half, self.top, self.half * 2.0, self.y - self.top)
    }

    pub(super) fn mix(self, to: Self, k: f32) -> Self {
        Self {
            x: lerp(self.x, to.x, k),
            y: lerp(self.y, to.y, k),
            half: lerp(self.half, to.half, k),
            top: lerp(self.top, to.top, k),
        }
    }
}

/// 좁은 화면에서는 한계가 뒤집힐 수 있다. 그때는 아래 한계를 따른다.
pub(super) fn bound(value: f32, low: f32, high: f32) -> f32 {
    value.min(high).max(low)
}

/// 좁은 화면에서 박스와 화면 끝 사이
const EDGE_GAP: f32 = 24.0;

/// 카메라에 보이는 차 뒷면. 아주 가까워 바닥이 화면 아래로 나가도 화면 안에 머문다.
fn project(ui: &Ui<'_>, scene: &RoadScene<'_>, lead: &Lead, t: &Tokens) -> Option<LeadPlace> {
    let z = point_at(&scene.road.path, lead.distance).z + t.lift;
    let side = |shift: f32| scene.projection.project(lead.distance, shift - lead.lateral, z);
    let (left, right) = (side(-t.car_half)?, side(t.car_half)?);
    let limit = match ui.is_c3() {
        true => Point::new(ui.across(c3::MAX_X), ui.near_bottom(c3::MAX_Y)),
        false => Point::new(scene.view.w - c4::MAX_INSET, scene.view.h - c4::MAX_INSET_Y),
    };
    let middle = left.mix(right, 0.5);
    let widest = t.max_half * super::enlarged(ui) as f32;
    let half = bound((right.x - left.x).abs() / 2.0, t.min_half, widest);
    // 바퀴 아래까지 조금 더 내린다.
    let drop = if ui.is_c3() { half * c3::DROP } else { 0.0 };
    let y = bound(middle.y + drop, t.min_y, limit.y.min(scene.picture().bottom()));
    Some(LeadPlace {
        // 좁은 화면에서는 가운데를 옮기지 않고 넘친 쪽 변만 들인다.
        x: if ui.is_tight() { middle.x } else { bound(middle.x, ui.across(t.min_x), limit.x) },
        y,
        half,
        top: bound(y - half * t.ratio, t.min_top, y - t.min_height),
    })
}

/// C4 왼쪽 숫자가 끝나는 자리.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct TextEnds {
    /// 현재속도 · 설정속도. 속도 이유는 앞차 뒤에 그리므로 자리를 비우지 않는다.
    pub upper: f32,
    /// 아랫줄까지 모두
    pub all: f32,
}

/// 숫자와 박스 사이
const TEXT_GAP: f32 = 9.0;

impl TextEnds {
    pub fn new(ui: &Ui<'_>, block: &SpeedBlock) -> Self {
        let digits = |size: f32| f32::from(block.slots) * ui.digit_width(size, weight::VALUE);
        let reserved = digits(if block.slots == 3 { speed::c4::SIZE_WIDE } else { speed::C4.size });
        let upper = (block.speed.x + reserved - 4.0).max(block.set_speed.right()) + TEXT_GAP;
        let gap = block.gap.map_or(0.0, |gap| gap.rect.right());
        let lower = block.speed.right().max(block.gear.right()).max(block.mode.right()).max(gap) + TEXT_GAP;
        Self { upper, all: upper.max(lower) }
    }
}

/// 글자와 표지판을 피해 앉힌 자리.
fn fit(ui: &Ui<'_>, scene: &RoadScene<'_>, raw: LeadPlace, t: &Tokens) -> LeadPlace {
    if ui.is_c3() {
        // 아래쪽 안내는 박스 위에 그려지므로 피하지 않고 그 뒤로 들어간다.
        // 위쪽 글자와 신호등은 화면 좌표라 도로 좌표로 되돌린다.
        let center = ui.height() / 2.0;
        let ceiling = (scene.layout.road_top - center) / super::zoom(ui.device) + center;
        let place = fit_between(raw, ceiling, floor(ui, t), t);
        // 좁은 화면에서도 글자를 피해 차에서 떨어지지 않는다.
        return if ui.is_tight() { fit_edges(ui, place, t) } else { place };
    }
    let left = TextEnds::new(ui, &scene.layout.speed).upper;
    fit_beside(raw, left, scene.view.w - c4::RIGHT_INSET, t)
}

/// C3: 위쪽 글자와 바닥 사이.
fn fit_between(raw: LeadPlace, ceiling: f32, floor: f32, t: &Tokens) -> LeadPlace {
    let y = raw.y.min(floor);
    let top = (y - (raw.half * (t.ratio + c3::DROP)).max(t.min_height)).max(ceiling);
    LeadPlace { y, top: top.min(y - t.min_height), ..raw }
}

/// 아랫변이 내려갈 수 있는 한계. 위아래로 긴 화면에서는 아래 글자 위에서 멈춘다.
fn floor(ui: &Ui<'_>, t: &Tokens) -> f32 {
    let badge = junction_badge::C3;
    let words = ui.foot() - layout::c3::BOTTOM - badge.lift - badge.size;
    let floor = ui.near_bottom(t.floor);
    if ui.height() > ui.width() {
        floor.min(from_screen(ui, Rect::new(0.0, words, 0.0, 0.0)).y - EDGE_GAP)
    } else {
        floor
    }
}

/// 화면의 양 끝 사이.
fn fit_edges(ui: &Ui<'_>, place: LeadPlace, t: &Tokens) -> LeadPlace {
    let screen = from_screen(ui, Rect::new(0.0, 0.0, ui.width(), ui.height()));
    let (low, high) = (screen.x + EDGE_GAP, screen.right() - EDGE_GAP);
    let left = bound(place.x - place.half, low, high - t.min_half * 2.0);
    let right = bound(place.x + place.half, left + t.min_half * 2.0, high);
    LeadPlace { x: (left + right) / 2.0, half: (right - left) / 2.0, ..place }
}

/// C4: 왼쪽 숫자와 오른쪽 표지판 사이.
fn fit_beside(raw: LeadPlace, left: f32, right: f32, t: &Tokens) -> LeadPlace {
    let y = raw.y.min(t.floor);
    let x0 = bound(raw.x - raw.half, left, right - c4::MIN_WIDTH);
    let x1 = bound(raw.x + raw.half, x0 + c4::MIN_WIDTH, right);
    let top = (raw.top - raw.y + y).max(t.min_top).min(y - t.min_height);
    LeadPlace { x: (x0 + x1) / 2.0, y, half: (x1 - x0) / 2.0, top }
}

/// 이보다 오래 끊겼으면 따라가지 않고 새 자리에서 시작한다(초).
pub(super) const RESTART: f64 = 0.35;
/// 다른 차로 바뀐 것으로 볼 거리 차이(m)
const OTHER_CAR: f32 = 8.0;
/// 정해 둔 폭을 벗어난 만큼에서 한 화면에 옮기는 비율
const EASE: f32 = 0.16;

#[derive(Clone, Copy, Debug)]
struct Seen {
    time: f64,
    distance: f32,
    place: LeadPlace,
}

/// 앞차를 따라다니는 자리의 기억.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct LeadFollower {
    seen: Option<Seen>,
    settled: Option<(f64, LeadPlace)>,
}

impl LeadFollower {
    /// 앞차가 없어졌다.
    pub fn forget(&mut self) {
        self.seen = None;
    }

    pub fn follow(&mut self, ui: &Ui<'_>, scene: &RoadScene<'_>, lead: &Lead) -> Option<LeadPlace> {
        let t = lead_box::get(ui.device);
        let raw = project(ui, scene, lead, t)?;
        let steady = self.smooth(ui.time, lead.distance, raw, t);
        Some(self.settle(ui.time, fit(ui, scene, steady, t), t))
    }

    /// 화면마다 조금씩 따라가 추정값의 떨림을 없앤다.
    fn smooth(&mut self, time: f64, distance: f32, raw: LeadPlace, t: &Tokens) -> LeadPlace {
        let same_car = |seen: &Seen| {
            (-0.02..=RESTART).contains(&(time - seen.time)) && (distance - seen.distance).abs() <= OTHER_CAR
        };
        let place = match self.seen.filter(same_car) {
            Some(seen) if time - seen.time < 0.0005 => return seen.place,
            Some(seen) => seen.place.mix(raw, t.smoothing),
            None => raw,
        };
        self.seen = Some(Seen { time, distance, place });
        place
    }

    /// 정해 둔 폭 안의 흔들림은 무시하고 벗어난 만큼만 천천히 옮긴다.
    fn settle(&mut self, time: f64, want: LeadPlace, t: &Tokens) -> LeadPlace {
        let near = |(last, place): &(f64, LeadPlace)| {
            (0.0..=RESTART).contains(&(time - last))
                && (want.y - place.y).abs() <= t.snap_y
                && (want.x - place.x).abs() <= t.snap_x
        };
        let place = match self.settled.filter(near) {
            Some((last, place)) if time == last => return place,
            Some((_, place)) => LeadPlace {
                x: ease(place.x, want.x, t.band_x),
                y: ease(place.y, want.y, t.band_y),
                half: ease(place.half, want.half, t.band_w),
                top: ease(place.top, want.top, t.band_y),
            },
            None => want,
        };
        self.settled = Some((time, place));
        place
    }
}

fn ease(from: f32, to: f32, band: f32) -> f32 {
    let gap = to - from;
    if gap.abs() > band { from + (gap - gap.signum() * band) * EASE } else { from }
}

#[cfg(test)]
mod tests {
    use super::*;

    const PLACE: LeadPlace = LeadPlace { x: 1000.0, y: 700.0, half: 100.0, top: 540.0 };

    #[test]
    fn changing_the_speed_reason_never_steers_the_box_or_distance() {
        use crate::layout::SpeedMemory;
        use crate::ui::testing::{fonts, ui};
        use model::{Device, SpeedOverride, SpeedOverrideKind, UiSnapshot};

        let fonts = fonts();
        for speed in [93.0, 111.0] {
            let mut now = UiSnapshot::default();
            (now.drive.started, now.drive.engaged) = (true, true);
            now.car.speed_kph = speed;
            now.car.set_speed_kph = Some(111.0);
            let measure = |now: &UiSnapshot| {
                let ui = ui(now, Device::C4, 0.0, &fonts);
                let block = SpeedBlock::new(&ui, &mut SpeedMemory::default(), false);
                let ends = TextEnds::new(&ui, &block);
                let raw = LeadPlace { x: ui.width() / 2.0, y: 120.0, half: 30.0, top: 70.0 };
                let place = fit_beside(raw, ends.upper, ui.width() - c4::RIGHT_INSET, &lead_box::C4);
                (place, ends)
            };
            let base = measure(&now);
            for label in ["section", "cam", "vNAVI", "curve"] {
                now.navigation.speed_override = Some(SpeedOverride {
                    label: label.into(),
                    speed_kph: Some(110.0),
                    kind: SpeedOverrideKind::Slowdown,
                });
                assert_eq!(measure(&now), base, "{speed} {label}");
            }
        }
    }

    #[test]
    fn small_shakes_do_not_move_the_box() {
        let mut follower = LeadFollower::default();
        let t = &lead_box::C3;
        assert_eq!(follower.settle(1.0, PLACE, t), PLACE);
        let shaken = LeadPlace { y: 708.0, ..PLACE };
        assert_eq!(follower.settle(1.05, shaken, t), PLACE);
        let moved = follower.settle(1.1, LeadPlace { y: 719.0, ..PLACE }, t);
        assert!((moved.y - 701.6).abs() < 1e-3);
    }

    #[test]
    fn far_jumps_and_long_gaps_start_over() {
        let t = &lead_box::C3;
        let far = LeadPlace { x: 1300.0, ..PLACE };
        let mut follower = LeadFollower::default();
        follower.settle(1.0, PLACE, t);
        assert_eq!(follower.settle(1.05, far, t), far);
        let near = LeadPlace { x: 1320.0, ..PLACE };
        assert_eq!(follower.settle(2.0, near, t), near);
    }

    #[test]
    fn another_car_is_not_blended_with_the_last() {
        let t = &lead_box::C3;
        let mut follower = LeadFollower::default();
        let next = LeadPlace { x: 1100.0, ..PLACE };
        follower.smooth(1.0, 30.0, PLACE, t);
        assert!((follower.smooth(1.05, 30.5, next, t).x - 1028.0).abs() < 1e-3);
        assert_eq!(follower.smooth(1.1, 50.0, next, t), next);
    }

    #[test]
    fn the_box_stays_between_text_and_floor() {
        let t = &lead_box::C3;
        let tall = LeadPlace { y: 1000.0, half: 400.0, ..PLACE };
        let placed = fit_between(tall, 330.0, t.floor, t);
        assert_eq!((placed.y, placed.top), (t.floor, 330.0));
        let squeezed = fit_between(LeadPlace { y: 300.0, ..PLACE }, 280.0, t.floor, t);
        assert_eq!(squeezed.top, 300.0 - t.min_height);
    }

    #[test]
    fn a_compact_box_keeps_its_width_beside_the_numbers() {
        let t = &lead_box::C4;
        let raw = LeadPlace { x: 100.0, y: 200.0, half: 40.0, top: 136.0 };
        let placed = fit_beside(raw, 150.0, 392.0, t);
        assert_eq!((placed.x - placed.half, placed.half * 2.0), (150.0, c4::MIN_WIDTH));
        assert_eq!((placed.y, placed.top), (184.0, 120.0));
    }
}
