//! 차선. 실선·점선·겹선·점 표지와 그 색을 실제 도로와 같게 그린다.

use model::Line;
use scene::{Painter, Point, Rgba, Ribbon, RoadProjection};

use super::RoadScene;
use super::band::{Fade, Rows, heights, stripe};
use crate::state::DriveState;
use crate::tokens::lane_line::{self, Tokens};
use crate::tokens::path;
use crate::{Ambient, Settle, Ui, dashes, far_end, smooth_line};

/// 중간 진하기를 지키는 자리
const MIDDLE: f32 = 0.68;
/// 겹선 바깥 줄의 진하기
const SECOND: f32 = 0.98;
/// 종류를 모르는 차선
const UNKNOWN: i32 = -1;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Ink {
    #[default]
    White,
    Yellow,
    /// 버스 전용차로
    Blue,
}

/// 겹선이면 내 차 쪽 줄의 모양이다. 바깥 줄은 늘 실선이다.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Shape {
    #[default]
    Solid,
    Dashed,
    /// 점 표지
    Dots,
}

/// 차선 하나의 칠.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Marking {
    pub ink: Ink,
    pub shape: Shape,
    pub double: bool,
}

impl Marking {
    /// 차선 종류 번호(`leftLaneLine`·`rightLaneLine`). 음수면 종류를 몰라 흰 실선이다.
    ///
    /// 끝자리: 0 점선 · 1 실선 · 2 모름 · 3 도로 끝 · 4 겹선(안쪽 실선) · 5 겹선(안쪽 점선) · 6 겹선(안쪽 모름) ·
    /// 7 점 표지 · 8 방호벽. 앞자리: 1 흰색 · 2 노란색 · 3 파란색
    pub fn of(kind: i32) -> Self {
        if kind < 0 {
            return Self::default();
        }
        Self {
            ink: match kind / 10 {
                2 => Ink::Yellow,
                3 => Ink::Blue,
                _ => Ink::White,
            },
            shape: match kind % 10 {
                0 | 5 => Shape::Dashed,
                7 => Shape::Dots,
                _ => Shape::Solid,
            },
            double: matches!(kind % 10, 4..=6),
        }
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

/// 옆 차로는 종류를 알 수 없어 `kind`를 보지 않는다.
pub fn resolve(probability: f32, kind: i32, ego: bool, t: &Tokens) -> Lane {
    let marking = if ego { Marking::of(kind) } else { Marking::default() };
    let half = match (ego, marking.ink) {
        (false, _) => t.half_side,
        (true, Ink::White) => t.half_ego,
        (true, Ink::Yellow | Ink::Blue) => t.half_ego_yellow,
    };
    let side = if ego { 1.0 } else { t.side_strength };
    Lane {
        marking,
        ego,
        color: match marking.ink {
            Ink::White => t.white,
            Ink::Yellow => t.yellow,
            Ink::Blue => t.blue,
        },
        half,
        strength: (side * (0.86 + 0.14 * probability)).clamp(0.78, 1.0) * t.strength,
    }
}

/// 먼 점선 조각은 몇 px 뿐이라, 끝에서 1px 안에 든 가운데 줄이 부드러운 끝과 겹쳐 반짝인다. 그런 줄을 뺀다.
fn apart(rows: &[[Point; 2]]) -> Rows {
    let [first, middle @ .., last] = rows else { return rows.iter().copied().collect() };
    let mut out: Rows = [*first].into_iter().collect();
    for row in middle {
        let clear = |other: &[Point; 2]| (0..2).all(|side| (row[side] - other[side]).length() >= 1.0);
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
    /// 지금 보일 정도 0 ~ 1
    shown: f32,
    /// 내 차 반대쪽. 왼쪽 -1, 오른쪽 1
    outward: f32,
    projection: &'a RoadProjection,
    line: &'a Line,
    ambient: Ambient,
    t: &'a Tokens,
}

impl Stripe<'_> {
    /// 선에서 옆으로 `sides` 미터만큼 벌어진 띠.
    fn band(&self, sides: [f32; 2]) -> Rows {
        stripe(self.projection, self.line, sides, 0.0)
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

    /// 겹선의 바깥 줄. 내 차 반대쪽에 선다.
    fn draw_outer(&self, p: &mut Painter<'_>) {
        let (half, shift) = (self.lane.half, self.outward * self.t.double_shift);
        let rows = self.band([shift - half, shift + half]);
        self.paint(&rows, heights(&rows), self.lane.color, self.lane.strength * SECOND, p);
    }

    /// 끊어진 칠. `parts`는 첫 칠의 자리, 칠, 빈칸의 길이(m)다.
    fn draw_dashes(&self, parts: [f32; 3], p: &mut Painter<'_>) {
        let (t, lane, [offset, dash, gap]) = (self.t, &self.lane, parts);
        let under = (lane.half * t.under_scale, t.under.alpha(self.ambient.under(t.under_alpha)));
        for dash in dashes(self.line, offset, dash, gap) {
            for (half, color) in [under, (lane.half, lane.color.alpha(lane.strength))] {
                let rows = apart(&stripe(self.projection, &dash, [-half, half], 0.0));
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
    }

    /// `lock`은 lanemode 일 때의 색 띠와 그 띠가 보일 정도다.
    fn draw(&self, lock: Option<(Rgba, f32)>, p: &mut Painter<'_>) {
        let p = &mut p.faded(self.shown);
        if let Some((lock, seen)) = lock.filter(|_| self.lane.ego) {
            self.draw_lock(lock, &mut p.faded(seen));
        }
        if self.lane.marking.double {
            self.draw_outer(p);
        }
        let t = self.t;
        match self.lane.marking.shape {
            Shape::Solid => self.draw_solid(p),
            Shape::Dashed => self.draw_dashes([t.dash_offset, t.dash, t.gap], p),
            Shape::Dots => self.draw_dashes([0.0, t.dot, t.dot_gap], p),
        }
    }
}

#[derive(Debug, Default)]
pub struct LaneLine {
    /// 내 차로 왼쪽·오른쪽 차선의 종류
    kinds: [Settle<i32>; 2],
}

impl LaneLine {
    pub fn draw(&mut self, ui: &Ui<'_>, scene: &RoadScene<'_>, p: &mut Painter<'_>) {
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
        let locked = scene.lane_mode && scene.leaving < 1.0;
        let lock = locked.then_some((lock, 1.0 - scene.leaving));
        for (index, source) in road.lanes.iter().enumerate() {
            let shown = road.lane_show[index];
            let line: Line =
                source.iter().filter(|p| p.x >= t.near_distance && p.x <= farthest).copied().collect();
            let line = smooth_line(&line);
            if shown <= 0.0 || line.len() < 2 {
                continue;
            }
            let side = index.wrapping_sub(1);
            // 종류가 바뀌면 옛 모양이 물러나며 새 모양이 나온다.
            let paints = match self.kinds.get_mut(side) {
                Some(kind) => {
                    let turn = kind.follow(ui, road.lane_kinds[side], |_| 0.0, t.blend);
                    [(turn.from, 1.0 - turn.k), (turn.value, turn.k)]
                }
                None => [(UNKNOWN, 0.0), (UNKNOWN, 1.0)],
            };
            for (kind, part) in paints.into_iter().filter(|(_, part)| *part > 0.0) {
                let stripe = Stripe {
                    lane: resolve(road.lane_probs[index], kind, side < 2, t),
                    shown: shown * part,
                    outward: if index < 2 { -1.0 } else { 1.0 },
                    projection: &scene.projection,
                    line: &line,
                    ambient: ui.ambient,
                    t,
                };
                stripe.draw(lock, p);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const T: &Tokens = &lane_line::C3;

    #[test]
    fn kind_numbers_become_real_markings() {
        use Ink::*;
        use Shape::*;
        for (kind, ink, shape, double) in [
            (-1, White, Solid, false),
            (0, White, Dashed, false),
            (10, White, Dashed, false),
            (11, White, Solid, false),
            (12, White, Solid, false),
            (13, White, Solid, false),
            (17, White, Dots, false),
            (18, White, Solid, false),
            (20, Yellow, Dashed, false),
            (24, Yellow, Solid, true),
            (25, Yellow, Dashed, true),
            (26, Yellow, Solid, true),
            (30, Blue, Dashed, false),
            (31, Blue, Solid, false),
        ] {
            assert_eq!(Marking::of(kind), Marking { ink, shape, double }, "{kind}");
        }
    }

    #[test]
    fn side_lanes_are_thin_white_solid_lines() {
        let lane = resolve(1.0, 20, false, T);
        assert_eq!((lane.marking, lane.ego, lane.half), (Marking::default(), false, T.half_side));
        assert!((lane.strength - 0.88 * T.strength).abs() < 1e-6);
        let ego = resolve(1.0, 20, true, T);
        assert_eq!((ego.color, ego.half, ego.strength), (T.yellow, T.half_ego_yellow, T.strength));
        assert_eq!(resolve(1.0, 31, true, T).color, T.blue);
    }

    #[test]
    fn rows_too_close_to_the_ends_are_dropped() {
        let row = |y| [Point::new(0.0, y), Point::new(9.0, y)];
        let ys = |rows: &[[Point; 2]]| apart(rows).iter().map(|row| row[0].y).collect::<Vec<_>>();
        assert_eq!(ys(&[row(9.0), row(8.5), row(6.0), row(3.2), row(3.0)]), [9.0, 6.0, 3.0]);
        assert_eq!(ys(&[row(9.0), row(8.9)]), [9.0, 8.9]);
        assert!(ys(&[]).is_empty());
    }
}
