//! 사각지대. 옆 차가 있는 쪽 차선에서 빛이 피어오른다. 위로 갈수록 사라져 옆 차가 그대로 보인다.

use arrayvec::ArrayVec;
use model::{Blindspot as Source, Device, Point3, Sides, UiSnapshot};
use scene::{At, Painter, Point, Rgba, Ribbon, StrokeStyle};

use crate::road::{RoadScene, joined};
use crate::state::blindspot_color;
use crate::tokens::blindspot::{self, Tokens};
use crate::tokens::{color, path};
use crate::{Shown, Stay, Ui, ease_out, far_end, lerp, point_at, share};

/// 쪽마다 켜졌으면 그 색. 차량 센서와 카메라 어느 쪽이 잡아도 켜진다.
///
/// 차선 변경을 준비할 때 가까운 옆 차를 초록으로 알리는 것은 기존 UI 와 같이 C3 에만 있다(디자인 원본에는 없다).
pub fn resolve(now: &UiSnapshot, device: Device) -> Sides<Option<Rgba>> {
    let lit = |source: Source, assist: bool| match source.any() {
        true => Some(blindspot_color(source)),
        false => (assist && device == Device::C3).then_some(color::status::GO),
    };
    let (seen, assist) = (now.car.blindspot, now.car.lane_change_assist);
    Sides::new(lit(seen.left, assist.left), lit(seen.right, assist.right))
}

/// 모델이 이만큼은 자신 있어야 차선에 붙인다. 아니면 길 가운데에서 띄운다
const LANE_SEEN: f32 = 0.25;
/// 위로 갈수록 성긴 빛의 겹
const SPREAD: f32 = 1.7;
/// 빛을 높이로 나누는 자리. 겹 수보다 하나 많으면 겹마다 놓인다
const COLUMNS: usize = 17;
/// 바닥을 따라 진하기를 재는 자리
const STOPS: usize = 15;

/// 빛이 서는 바닥 선.
struct Wall<'a> {
    scene: &'a RoadScene<'a>,
    line: &'a [Point3],
    /// 선에서 옆으로(m)
    offset: f32,
    lift: f32,
    near: f32,
    end: f32,
}

impl<'a> Wall<'a> {
    fn new(scene: &'a RoadScene<'a>, side: usize, t: &Tokens, device: Device) -> Self {
        let road = scene.road;
        let (lane, outward) = [(1, -1.0), (2, 1.0)][side];
        let on_lane = road.lanes[lane].len() >= 4 && road.lane_probs[lane] >= LANE_SEEN;
        let (line, offset, lift) = match on_lane {
            true => (&road.lanes[lane], t.lane_offset, 0.0),
            false => (&road.path, t.path_offset, path::get(device).lift),
        };
        let end = far_end(line).clamp(12.0, 38.0).min(t.far);
        Self { scene, line, offset: offset * outward, lift, near: t.near, end }
    }

    /// `distance` 앞에서 바닥 위 `height` 미터. 화면 한 장보다 더 벗어나면 버린다.
    fn at(&self, distance: f32, height: f32) -> Option<Point> {
        let p = point_at(self.line, distance);
        let (w, h) = (self.scene.view.w, self.scene.view.h);
        let at = self.scene.projection.project(distance, p.y + self.offset, p.z + self.lift - height)?;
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
pub struct Blindspot {
    sides: [Stay<Rgba>; 2],
}

impl Blindspot {
    pub fn draw(&mut self, ui: &Ui<'_>, scene: &RoadScene<'_>, p: &mut Painter<'_>) {
        let t = blindspot::get(ui.device);
        let lit = resolve(ui.now, ui.device);
        for (side, (stay, lit)) in self.sides.iter_mut().zip(lit.each()).enumerate() {
            let Some((color, shown)) = stay.follow(ui, *lit) else { continue };
            if scene.road.path.len() >= 3 {
                draw_side(&Wall::new(scene, side, t, ui.device), *color, shown, t, p);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tokens::color::status::{CAUTION, DANGER, GO};

    fn car(left: (bool, bool), right: (bool, bool)) -> UiSnapshot {
        let source = |(oem, vision)| Source { oem, vision };
        let mut now = UiSnapshot::default();
        now.car.blindspot = Sides::new(source(left), source(right));
        now
    }

    fn resolved(left: (bool, bool), right: (bool, bool)) -> [Option<Rgba>; 2] {
        let now = car(left, right);
        assert_eq!(resolve(&now, Device::C3), resolve(&now, Device::C4));
        let Sides { left, right } = resolve(&now, Device::C3);
        [left, right]
    }

    #[test]
    fn any_source_lights_its_own_side() {
        assert_eq!(resolved((false, false), (false, false)), [None, None]);
        assert_eq!(resolved((true, false), (false, false)), [Some(CAUTION), None]);
        assert_eq!(resolved((false, false), (false, true)), [None, Some(CAUTION)]);
    }

    #[test]
    fn both_sources_together_mean_danger() {
        assert_eq!(resolved((true, true), (false, true)), [Some(DANGER), Some(CAUTION)]);
    }

    #[test]
    fn a_near_car_beside_shows_green_on_c3_only() {
        let mut now = car((false, false), (true, false));
        now.car.lane_change_assist = Sides::new(true, true);
        assert_eq!(resolve(&now, Device::C3), Sides::new(Some(GO), Some(CAUTION)));
        assert_eq!(resolve(&now, Device::C4), Sides::new(None, Some(CAUTION)));
    }

    /// 전체 화면 경고도 사각지대를 가리지 않는다.
    #[test]
    fn a_full_alert_does_not_hide_it() {
        let mut now = car((false, false), (true, false));
        now.drive.alert = Some(model::Alert { size: model::AlertSize::Full, ..Default::default() });
        assert_eq!(resolve(&now, Device::C3).right, Some(CAUTION));
    }
}
