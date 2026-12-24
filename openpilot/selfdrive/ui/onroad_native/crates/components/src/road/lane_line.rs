//! 차선. 실선·점선·겹선·노란선을 실제 도로와 같게 그린다.

use model::Line;
use scene::{Painter, Point, Rgba, Ribbon, RoadProjection};

use super::RoadScene;
use super::band::{Fade, Rows, band, heights};
use crate::state::DriveState;
use crate::tokens::lane_line::{self, Tokens};
use crate::tokens::path;
use crate::{Ambient, Ui, dashes, far_end};

/// 중간 진하기를 지키는 자리
const MIDDLE: f32 = 0.68;
/// 겹선 둘째 줄의 진하기
const SECOND: f32 = 0.98;

/// 차선 하나의 칠.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Marking {
    pub yellow: bool,
    pub dashed: bool,
    pub double: bool,
}

impl Marking {
    /// 종류 번호: 20 이상 노랑, 끝자리 0 점선, 왼쪽만 끝자리 4 겹선. 모르면 흰 실선
    pub fn of(kind: i32, left: bool) -> Self {
        if kind < 0 {
            return Self::default();
        }
        Self { yellow: kind >= 20, dashed: kind % 10 == 0, double: left && kind % 10 == 4 }
    }
}

/// 화면에 그릴 차선 하나.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lane {
    pub marking: Marking,
    /// 내 차로의 차선
    pub ego: bool,
    pub color: Rgba,
    /// 반폭(m)
    pub half: f32,
    pub strength: f32,
}

/// `index`는 왼쪽 옆 차로부터 센 줄 번호다. 모델이 자신 없으면 `None`
pub fn resolve(probability: f32, kinds: [i32; 2], index: usize, t: &Tokens) -> Option<Lane> {
    if probability < t.min_probability {
        return None;
    }
    let (ego, marking) = match index {
        1 => (true, Marking::of(kinds[0], true)),
        2 => (true, Marking::of(kinds[1], false)),
        // 옆 차로는 종류를 알 수 없다.
        _ => (false, Marking::default()),
    };
    let half = match (ego, marking.yellow) {
        (false, _) => t.half_side,
        (true, true) => t.half_ego_yellow,
        (true, false) => t.half_ego,
    };
    let side = if ego { 1.0 } else { t.side_strength };
    Some(Lane {
        marking,
        ego,
        color: if marking.yellow { t.yellow } else { t.white },
        half,
        strength: (side * (0.86 + 0.14 * probability)).clamp(0.78, 1.0) * t.strength,
    })
}

/// 먼 점선 조각은 몇 px 뿐이라, 끝에서 1px 안에 든 가운데 줄이 부드러운 끝과 겹쳐 반짝인다. 그런 줄을 뺀다.
fn apart(rows: &[[Point; 2]]) -> Rows {
    let [first, middle @ .., last] = rows else { return rows.iter().copied().collect() };
    let mut out: Rows = [*first].into_iter().collect();
    for row in middle {
        let clear = |other: &[Point; 2]| (row[0].y - other[0].y).abs() >= 1.0;
        if out.last().is_some_and(clear) && clear(last) {
            let _ = out.try_push(*row);
        }
    }
    let _ = out.try_push(*last);
    out
}

/// 차선 하나를 그리는 데 드는 것.
struct Stripe<'a> {
    lane: Lane,
    projection: &'a RoadProjection,
    line: Line,
    max_distance: f32,
    ambient: Ambient,
    t: &'a Tokens,
}

impl Stripe<'_> {
    /// 선에서 옆으로 `sides` 미터만큼 벌어진 띠.
    fn band(&self, sides: [f32; 2]) -> Rows {
        band(self.projection, &self.line, sides, 0.0)
    }

    /// 멀어질수록 옅어지는 띠. 진하기는 `span` 높이를 따라 바뀐다.
    fn paint(&self, rows: &Rows, span: [f32; 2], color: Rgba, near: f32, p: &mut Painter<'_>) {
        let [bottom, top] = span;
        let stops = [(0.0, near), (MIDDLE, near * self.t.mid), (1.0, self.t.far)];
        let fade = Fade { near: bottom, far: top, stops };
        p.ribbon(Ribbon::new(&fade.split(rows)), |at| color.alpha(fade.at(at.point.y)));
    }

    /// lanemode: 이 차선을 따라 달리는 중이라는 색 띠.
    fn draw_lock(&self, color: Rgba, p: &mut Painter<'_>) {
        let half = self.lane.half * self.t.lock_scale;
        let rows = self.band([-half, half]);
        self.paint(&rows, heights(&rows), color, self.t.lock_alpha, p);
    }

    fn draw_dashes(&self, p: &mut Painter<'_>) {
        let (t, lane) = (self.t, &self.lane);
        let under = (lane.half * t.under_scale, t.under.alpha(self.ambient.under(t.under_alpha)));
        for dash in dashes(&self.line, self.max_distance, t.dash_offset, t.dash, t.gap) {
            for (half, color) in [under, (lane.half, lane.color.alpha(lane.strength))] {
                let rows = apart(&band(self.projection, &dash, [-half, half], 0.0));
                p.even_ribbon(Ribbon::new(&rows), |_| color);
            }
        }
    }

    fn draw_solid(&self, p: &mut Painter<'_>) {
        let (t, Lane { half, color, strength, .. }) = (self.t, self.lane);
        let core = self.band([-half, half]);
        let span = heights(&core);
        let under = half * t.under_scale;
        let under_alpha = self.ambient.under(if self.lane.ego { t.under_alpha } else { t.under_alpha_side });
        self.paint(&self.band([-under, under]), span, t.under, under_alpha, p);
        self.paint(&core, span, color, strength, p);
        if self.lane.marking.double {
            let second = self.band([-half - t.double_shift, half - t.double_shift]);
            self.paint(&second, span, color, strength * SECOND, p);
        }
    }
}

pub fn draw(ui: &Ui<'_>, scene: &RoadScene<'_>, p: &mut Painter<'_>) {
    let (t, colors, road) = (lane_line::get(ui.device), path::get(ui.device), scene.road);
    if road.lanes[0].len() < 2 {
        return;
    }
    let farthest = far_end(&road.lanes[0]).clamp(10.0, 95.0);
    let lock = match ui.drive {
        _ if ui.now.car.brake_lights => colors.brake,
        DriveState::Override => colors.override_,
        _ => colors.on,
    };
    for (index, source) in road.lanes.iter().enumerate() {
        let Some(lane) = resolve(road.lane_probs[index], road.lane_kinds, index, t) else { continue };
        let line: Line =
            source.iter().filter(|p| p.x >= t.near_distance && p.x <= farthest).copied().collect();
        if line.len() < 2 {
            continue;
        }
        let max_distance = far_end(&line).max(10.0).min(farthest);
        let stripe =
            Stripe { lane, projection: &scene.projection, line, max_distance, ambient: ui.ambient, t };
        if lane.ego && scene.lane_mode {
            stripe.draw_lock(lock, p);
        }
        if lane.marking.dashed {
            stripe.draw_dashes(p);
        } else {
            stripe.draw_solid(p);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const T: &Tokens = &lane_line::C3;

    #[test]
    fn kind_numbers_become_real_markings() {
        let marking = |yellow, dashed, double| Marking { yellow, dashed, double };
        for (kind, left, expected) in [
            (-1, true, marking(false, false, false)),
            (0, true, marking(false, true, false)),
            (10, false, marking(false, true, false)),
            (11, true, marking(false, false, false)),
            (20, true, marking(true, true, false)),
            (21, false, marking(true, false, false)),
            (24, true, marking(true, false, true)),
            (24, false, marking(true, false, false)),
        ] {
            assert_eq!(Marking::of(kind, left), expected, "{kind} {left}");
        }
    }

    #[test]
    fn side_lanes_are_thin_white_solid_lines() {
        let lane = resolve(1.0, [20, 20], 0, T).unwrap();
        assert_eq!((lane.marking, lane.ego, lane.half), (Marking::default(), false, T.half_side));
        assert!((lane.strength - 0.88 * T.strength).abs() < 1e-6);
        let ego = resolve(1.0, [20, 20], 1, T).unwrap();
        assert_eq!((ego.color, ego.half, ego.strength), (T.yellow, T.half_ego_yellow, T.strength));
    }

    #[test]
    fn rows_too_close_to_the_ends_are_dropped() {
        let row = |y| [Point::new(0.0, y), Point::new(9.0, y)];
        let ys = |rows: &[[Point; 2]]| apart(rows).iter().map(|row| row[0].y).collect::<Vec<_>>();
        assert_eq!(ys(&[row(9.0), row(8.5), row(6.0), row(3.2), row(3.0)]), [9.0, 6.0, 3.0]);
        assert_eq!(ys(&[row(9.0), row(8.9)]), [9.0, 8.9]);
        assert!(ys(&[]).is_empty());
    }

    #[test]
    fn an_unsure_lane_is_hidden() {
        assert!(resolve(0.24, [0, 0], 1, T).is_none());
        assert!(resolve(0.25, [0, 0], 1, T).is_some());
    }
}
