//! 사각지대. 옆 차가 있는 쪽 차선에서 빛이 피어오른다. 위로 갈수록 사라져 옆 차가 그대로 보인다.

use arrayvec::ArrayVec;
use model::{Blindspot as Source, Device, Point3};
use scene::{At, Painter, Point, Rgba, Ribbon, StrokeStyle};

use crate::road::{RoadScene, joined};
use crate::state::blindspot_color;
use crate::tokens::blindspot::{self, Tokens};
use crate::tokens::path;
use crate::{Linger, Settle, Shown, Stay, Ui, beside, ease_out, far_end, lerp, share};

/// 잠깐 끊긴 옆 차를 이어 두는 시간(초). 새로 잡힌 것은 늦추지 않는다
const HOLD: f32 = 0.5;

/// 한쪽 옆 차의 기억. 도로 위의 빛과 화면 옆의 빛이 같은 것을 쓴다.
#[derive(Debug, Default)]
pub(super) struct Spot {
    oem: Settle<bool>,
    vision: Settle<bool>,
}

impl Spot {
    /// 지금 알릴 옆 차. 없으면 `None`
    pub fn follow(&mut self, ui: &Ui<'_>, now: Source) -> Option<Source> {
        let wait = |seen: bool| if seen { 0.0 } else { HOLD };
        let held = |memory: &mut Settle<bool>, seen: bool| memory.follow(ui, seen, wait, 0.0).value;
        let seen = Source { oem: held(&mut self.oem, now.oem), vision: held(&mut self.vision, now.vision) };
        seen.any().then_some(seen)
    }
}

/// 모델이 이만큼은 자신 있어야 차선에 붙인다
const LANE_SEEN: f32 = 0.25;
/// 차선과 길 사이를 옮겨 가는 시간(초)과, 다시 보인 차선을 믿기까지의 시간(초)
const MOVE: f32 = 0.35;
const TRUST: f32 = 0.3;
/// 위로 갈수록 성긴 빛의 겹
const SPREAD: f32 = 1.7;
/// 빛을 높이로 나누는 자리. 겹 수보다 하나 많으면 겹마다 놓인다
const COLUMNS: usize = 17;
/// 바닥을 따라 진하기를 재는 자리
const STOPS: usize = 15;

/// 빛이 서는 바닥 선.
///
/// 차선을 놓치거나 스스로 옮기는 동안에는 길을 따라 선다. 넘어가는 차선에 붙이면 내 앞을 가로지르고, 넘는 순간
/// 모델이 차선 번호를 바꿔 옆 차선으로 튄다.
struct Wall<'a> {
    scene: &'a RoadScene<'a>,
    lane: &'a [Point3],
    /// 왼쪽 -1, 오른쪽 1
    outward: f32,
    /// 차선에 서면 0, 길을 따라 서면 1
    on_path: f32,
    t: &'a Tokens,
    lift: f32,
    near: f32,
    end: f32,
}

impl<'a> Wall<'a> {
    fn new(scene: &'a RoadScene<'a>, side: usize, on_path: f32, t: &'a Tokens, device: Device) -> Self {
        let (lane, outward) = (&scene.road.lanes[side + 1], [-1.0, 1.0][side]);
        let reach = |line: &[Point3]| far_end(line).clamp(12.0, 38.0).min(t.far);
        let along_path = reach(&scene.road.path);
        let end = if on_path < 1.0 { lerp(reach(lane), along_path, on_path) } else { along_path };
        Self { scene, lane, outward, on_path, t, lift: path::get(device).lift, near: t.near, end }
    }

    /// `distance` 앞에서 빛이 선 바닥.
    fn foot(&self, distance: f32) -> Point3 {
        let p = beside(&self.scene.road.path, distance, self.outward * self.t.path_offset);
        let p = Point3 { z: p.z + self.lift, ..p };
        if self.on_path >= 1.0 {
            return p;
        }
        let q = beside(self.lane, distance, self.outward * self.t.lane_offset);
        let mix = |from: f32, to: f32| lerp(from, to, self.on_path);
        Point3 { x: mix(q.x, p.x), y: mix(q.y, p.y), z: mix(q.z, p.z) }
    }

    /// `distance` 앞에서 바닥 위 `height` 미터. 화면 한 장보다 더 벗어나면 버린다.
    fn at(&self, distance: f32, height: f32) -> Option<Point> {
        let foot = self.foot(distance);
        let (w, h) = (self.scene.view.w, self.scene.view.h);
        let at = self.scene.projection.project(foot.x, foot.y, foot.z - height)?;
        ((-w..=w * 2.0).contains(&at.x) && (-h..=h * 2.0).contains(&at.y)).then_some(at)
    }

    /// 가까운 곳부터 바닥과 그 위 `rise` 미터.
    fn rows(&self, rise: f32) -> ArrayVec<[Option<Point>; 2], 48> {
        self.distances().map(|d| [self.at(d, 0.0), self.at(d, rise)]).take(48).collect()
    }

    /// 가까운 곳은 촘촘하게 끝까지.
    fn distances(&self) -> impl Iterator<Item = f32> {
        let mut next = Some(self.near);
        let end = self.end;
        core::iter::from_fn(move || {
            let d = next?;
            let step = match d {
                _ if d < 6.0 => 0.35,
                _ if d < 12.0 => 0.8,
                _ => 1.6,
            };
            next = (d < end).then_some(d + step);
            Some(d.min(end))
        })
    }
}

/// 바닥을 따라 바뀌는 진하기. 화면에서는 바닥 선의 양 끝을 잇는 방향으로 흐른다.
struct Along {
    from: Point,
    /// 그 방향으로 온 만큼의 비율을 주는 벡터
    axis: Point,
    stops: ArrayVec<(f32, f32), STOPS>,
}

impl Along {
    fn new(wall: &Wall<'_>, strength: impl Fn(f32) -> f32) -> Option<Self> {
        let ground: ArrayVec<(f32, Point), STOPS> = (0..STOPS)
            .map(|i| lerp(wall.near, wall.end, (i as f32 / (STOPS - 1) as f32).powf(1.8)))
            .filter_map(|d| Some((d, wall.at(d, 0.0)?)))
            .collect();
        let [(_, from), .., (_, to)] = ground[..] else { return None };
        let way = to - from;
        let axis = way * (1.0 / way.dot(way).max(1e-3));
        let place = |at: Point| (at - from).dot(axis).clamp(0.0, 1.0);
        let mut stops: ArrayVec<_, STOPS> = ground.iter().map(|(d, at)| (place(*at), strength(*d))).collect();
        // 굽은 길에서는 자리가 되돌아올 수 있다.
        stops.sort_by(|a, b| a.0.total_cmp(&b.0));
        Some(Self { from, axis, stops })
    }

    fn at(&self, point: Point) -> f32 {
        let u = (point - self.from).dot(self.axis);
        match self.stops.iter().position(|(at, _)| u < *at) {
            None => self.stops[self.stops.len() - 1].1,
            Some(0) => self.stops[0].1,
            Some(i) => {
                let ((from, a), (to, b)) = (self.stops[i - 1], self.stops[i]);
                lerp(a, b, share(u, from, to))
            }
        }
    }
}

/// 바닥에서 위로 사라지는 빛. 높이가 다른 겹들을 한 번에 셈한다.
fn draw_veil(rows: &[[Point; 2]], along: &Along, color: Rgba, shown: f32, t: &Tokens, p: &mut Painter<'_>) {
    let layers = t.steps as f32;
    let columns: [f32; COLUMNS] = core::array::from_fn(|i| (i as f32 / (COLUMNS - 1) as f32).powf(SPREAD));
    let covering = columns.map(|u| (layers * (1.0 - u.powf(1.0 / SPREAD)) + 0.5).clamp(1.0, layers));
    p.ribbon(Ribbon::new(rows).columns(&columns), |At { column, point, .. }| {
        let layer = t.veil_alpha * shown * along.at(point);
        color.alpha(1.0 - (1.0 - layer).powf(covering[column]))
    });
}

fn draw_side(wall: &Wall<'_>, color: Rgba, shown: Shown, t: &Tokens, p: &mut Painter<'_>) {
    // 켜지는 동안 빛의 앞머리가 내 차 옆에서 앞으로 나아간다. 멀수록 옅다.
    let grow = shown.flow.filter(|_| shown.on).map_or(1.0, ease_out);
    let reach = wall.end - wall.near;
    let front = wall.near + reach * grow * 1.6;
    let strength =
        |d: f32| (1.0 - ((d - wall.near) / reach).powf(2.2)) * ((front - d) / (0.45 * front)).clamp(0.0, 1.0);
    let Some(along) = Along::new(wall, strength) else { return };
    let presence = shown.presence();
    let rows = wall.rows(t.rise);
    let ground: ArrayVec<Point, 48> = rows.iter().filter_map(|[at, _]| *at).collect();
    draw_veil(&joined(rows), &along, color, presence, t, p);
    p.stroke(&ground, StrokeStyle::round(t.under_line), |_| t.under.alpha(t.under_alpha * grow * presence));
    p.stroke(&ground, StrokeStyle::round(t.line), |at| color.alpha(along.at(at) * presence));
}

#[derive(Debug, Default)]
struct Side {
    spot: Spot,
    stay: Stay<Rgba>,
    /// 차선을 놓친 정도
    lost: Linger,
}

#[derive(Debug, Default)]
pub struct Blindspot {
    sides: [Side; 2],
}

// Preserve the ordinary BSD colors and the side lights' original inputs.
fn lane_warning(spot: Option<Source>, corner_blocked: bool) -> Option<Rgba> {
    spot.map(blindspot_color).or_else(|| corner_blocked.then_some(Rgba::hex(0xFF861C)))
}

impl Blindspot {
    pub fn draw(&mut self, ui: &Ui<'_>, scene: &RoadScene<'_>, p: &mut Painter<'_>) {
        let t = blindspot::get(ui.device);
        let (road, car) = (scene.road, &ui.now.car);
        for (i, (side, now)) in
            self.sides.iter_mut().zip([car.blindspot.left, car.blindspot.right]).enumerate()
        {
            let seen = road.lanes[i + 1].len() >= 4;
            let lost = side.lost.follow(ui, !seen || road.lane_probs[i + 1] < LANE_SEEN, TRUST, MOVE);
            let on_path = if seen { scene.leaving.max(lost) } else { 1.0 };
            let lit = lane_warning(side.spot.follow(ui, now), car.corner_blocked[i]);
            let Some((color, shown)) = side.stay.follow(ui, lit) else { continue };
            if road.path.len() >= 3 {
                draw_side(&Wall::new(scene, i, on_path, t, ui.device), *color, shown, t, p);
            }
        }
    }
}

#[test]
fn corner_is_lane_only_and_yields_to_bsd() {
    assert_eq!(lane_warning(None, false), None);
    assert_eq!(lane_warning(None, true), Some(Rgba::hex(0xFF861C)));
    for vision in [true, false] {
        let spot = Source { oem: true, vision };
        assert_eq!(lane_warning(Some(spot), true), Some(blindspot_color(spot)));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tokens::color::status::{CAUTION, DANGER};
    use crate::ui::testing::{fonts, ui};
    use model::UiSnapshot;

    const NONE: Source = Source { oem: false, vision: false };
    const OEM: Source = Source { oem: true, vision: false };
    const VISION: Source = Source { oem: false, vision: true };
    const BOTH: Source = Source { oem: true, vision: true };

    #[test]
    fn any_source_lights_it_and_both_mean_danger() {
        let (now, fonts) = (UiSnapshot::default(), fonts());
        let color =
            |source| Spot::default().follow(&ui(&now, Device::C3, 0.0, &fonts), source).map(blindspot_color);
        assert_eq!([NONE, OEM, VISION, BOTH].map(color), [None, Some(CAUTION), Some(CAUTION), Some(DANGER)]);
    }

    #[test]
    fn a_short_break_does_not_restart_the_light() {
        let (now, fonts) = (UiSnapshot::default(), fonts());
        let mut spot = Spot::default();
        let mut at =
            |frame: u32, source| spot.follow(&ui(&now, Device::C3, f64::from(frame) * 0.05, &fonts), source);
        assert_eq!([at(0, NONE), at(1, OEM)], [None, Some(OEM)], "새로 잡힌 것은 늦추지 않는다");
        assert!((2..=10).all(|frame| at(frame, NONE) == Some(OEM)));
        assert_eq!(at(11, BOTH), Some(BOTH));
        // 한쪽만 놓쳐도 색이 바로 바뀌지 않는다.
        assert!((12..=20).all(|frame| at(frame, OEM) == Some(BOTH)));
        assert_eq!(at(24, OEM), Some(OEM));
        for frame in 25..34 {
            at(frame, NONE);
        }
        assert_eq!(at(36, NONE), None);
    }
}
