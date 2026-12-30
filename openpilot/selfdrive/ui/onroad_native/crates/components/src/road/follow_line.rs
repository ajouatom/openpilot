//! 유지할 앞차 거리(TF). 길을 가로지르는 선과 가운데 숫자다. 선은 길 양쪽 선에 닿고, 도로에 칠한 것처럼
//! 가까우면 굵고 멀면 가늘다. 앞차 박스와 글자에 겹치면 물러난다. C3 에만 있다.

use core::fmt::Write;

use arrayvec::{ArrayString, ArrayVec};
use scene::{Painter, Point, Rect, Rgba, Ribbon, StrokeStyle};

use super::RoadScene;
use crate::layout::spare;
use crate::screen::road::from_screen;
use crate::tokens::follow_line::C3 as T;
use crate::tokens::font::weight;
use crate::{Latch, Look, Phase, Settle, Ui, far_end, lerp, round};

/// 이보다 오래 끊겼으면 미끄러지지 않고 새 자리에서 시작한다(초)
const RESTART: f64 = 0.35;
/// 숫자를 바꿀 만큼 달라지지 않은 차이(m)
const SAME: f32 = 0.8;
/// 앞차 거리 숫자 아래와 박스 위로 띄우는 거리
const BELOW_TEXT: f32 = 30.0;
const ABOVE_BOX: f32 = 20.0;
/// 물러난 뒤에는 이만큼 더 떨어져야 돌아온다
const RETURN: f32 = 24.0;
/// 화면 아래 글자 자리
const BOTTOM: f32 = 200.0;
/// 숫자와 그 옆의 빈 곳
const LABEL_HALF: f32 = 110.0;
/// 숫자 양옆으로 남아야 하는 선의 길이. 켤 때와 끌 때
const ROOM: [f32; 2] = [56.0, 40.0];
/// 선 앞의 빛을 나누는 줄 수
const GLOW_ROWS: usize = 8;

/// 보여줄 목표 거리.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Target {
    on: bool,
    distance: f32,
    /// 숫자로 적는 거리
    label: f32,
}

/// 목표 거리의 기억. 값이 한두 화면씩 끊겨도 깜박이지 않고, 숫자는 정한 간격으로만 바뀐다.
#[derive(Debug, Default)]
struct Goal {
    on: Settle<bool>,
    last: Option<f32>,
    label: Option<(f64, f32)>,
}

impl Goal {
    fn follow(&mut self, ui: &Ui<'_>, distance: Option<f32>) -> Option<Target> {
        let wait = |on: bool| if on { T.show_after } else { T.hide_after };
        let on = self.on.follow(ui, distance.is_some(), wait, 0.0).value;
        if let Some(distance) = distance {
            let label = match self.label.filter(|(at, _)| ui.time >= *at) {
                Some((at, shown))
                    if ui.time - at < f64::from(T.interval) && (distance - shown).abs() <= T.jump =>
                {
                    (at, shown)
                }
                Some((_, shown)) if (distance - shown).abs() < SAME => (ui.time, shown),
                _ => (ui.time, distance),
            };
            (self.last, self.label) = (Some(distance), Some(label));
        }
        let (distance, (_, label)) = self.last.zip(self.label)?;
        Some(Target { on, distance, label })
    }
}

#[derive(Debug, Default)]
pub struct FollowLine {
    goal: Goal,
    shown: Phase,
    /// 선이 놓인 거리(m)
    place: Option<(f64, f32)>,
    /// 다른 표시에 자리를 내주고 물러나 있음
    crowded: bool,
    free: Phase,
    roomy: Latch,
    label: Phase,
}

impl FollowLine {
    pub fn draw(&mut self, ui: &Ui<'_>, scene: &RoadScene<'_>, p: &mut Painter<'_>) {
        if !ui.is_c3() {
            return;
        }
        let wanted = ui.now.plan.follow_distance.filter(|distance| *distance > 2.0);
        let Some(target) = self.goal.follow(ui, wanted) else { return };
        if scene.road.path.len() < 2 {
            return;
        }
        let distance = self.slide(ui, scene, target.distance);
        let shown = self.shown.follow(ui, target.on).k;
        let ends = [-T.half, T.half].map(|side| scene.on_path(distance, side, 0.0));
        let [Some(left), Some(right)] = ends else { return };
        if shown < 0.01 {
            return;
        }
        let margin = if self.crowded { RETURN } else { 0.0 };
        self.crowded = !is_free(scene, left.mix(right, 0.5).y, margin, ui.is_tight())
            || crosses_words(ui, scene, [left, right], margin);
        let seen = shown * self.free.follow(ui, !self.crowded).k;
        if seen < 0.01 {
            return;
        }
        let p = &mut p.faded(seen);
        let ink = scene.path_ink(ui);
        draw_glow(scene, distance, ink, p);
        self.draw_line(ui, [left, right], distance, target.label, ink.mix(T.text, T.ink_mix), p);
    }

    /// 목표가 조금씩 바뀌어도 미끄러지듯 옮긴다. 길이 끝나는 곳을 넘지 않는다.
    fn slide(&mut self, ui: &Ui<'_>, scene: &RoadScene<'_>, distance: f32) -> f32 {
        let farthest = far_end(&scene.road.path).min(scene.reach) - 1.0;
        let want = distance.min(farthest).max(4.0);
        let place = match self.place {
            Some((last, place)) if ui.time == last => place,
            Some((last, place)) if (0.0..=RESTART).contains(&(ui.time - last)) => lerp(place, want, 0.1),
            _ => {
                self.crowded = false;
                want
            }
        };
        self.place = Some((ui.time, place));
        place
    }

    fn draw_line(
        &mut self,
        ui: &Ui<'_>,
        [left, right]: [Point; 2],
        distance: f32,
        label: f32,
        ink: Rgba,
        p: &mut Painter<'_>,
    ) {
        let (middle, wide) = (left.mix(right, 0.5), (right - left).length());
        let mut text = ArrayString::<16>::new();
        let _ = write!(text, "TF {}", round(label));
        let size = (wide * T.text_scale).clamp(T.text_min, T.text_max);
        let gap = ui.text_width(&text, size, weight::TEXT) / 2.0 + T.text_gap;
        let [on, off] = ROOM.map(|room| gap * 2.0 + room);
        let roomy = self.roomy.follow(wide > on, wide <= off);
        let opened = self.label.follow(ui, roomy).k;

        let thick = (T.stroke_scale / distance).clamp(T.stroke_far, T.stroke_near);
        // 선은 도로 기울기를 따라 눕는다.
        let along = (right - left).unit().unwrap_or(Point::new(1.0, 0.0));
        let mut stroke = |from: f32, to: f32| {
            let points = [from, to].map(|at| middle + along * at);
            let under = T.under.alpha(T.under_alpha);
            p.stroke(&points, StrokeStyle::round(thick + T.under_grow), |_| under);
            p.stroke(&points, StrokeStyle::round(thick), |_| ink);
        };
        let edge = wide / 2.0 - 1.0;
        if opened < 0.02 {
            stroke(-edge, edge);
            return;
        }
        let inner = (gap * opened).min(edge);
        stroke(-edge, -inner);
        stroke(inner, edge);
        let look = Look::text(size, ink).centered().faded(opened);
        ui.text(p, &text, middle.x, middle.y + size * 0.36, look);
    }
}

/// 그 높이에 앞차 박스와 글자, 정지 콘, 화면 아래 글자가 없는지.
fn is_free(scene: &RoadScene<'_>, y: f32, margin: f32, is_tight: bool) -> bool {
    let beside_lead = scene.lead.zip(scene.lead_text).is_none_or(|(place, text)| {
        // 좁은 화면에서는 숫자가 박스 안이나 위에 있을 수 있다.
        let (top, bottom) = match is_tight {
            true => (place.top.min(text.y - text.size), place.y.max(text.y)),
            false => (place.top, text.y),
        };
        y > bottom + BELOW_TEXT + margin || y < top - ABOVE_BOX - margin
    });
    let beside_cone = scene.cone.is_none_or(|cone| y <= cone.y || y >= cone.bottom());
    beside_lead && beside_cone && y < scene.view.bottom() - BOTTOM
}

/// 기기보다 좁은 화면에서 선이 화면의 글자를 지나거나 숫자가 영상을 벗어나는지.
fn crosses_words(ui: &Ui<'_>, scene: &RoadScene<'_>, [left, right]: [Point; 2], margin: f32) -> bool {
    let (top, bottom) = (left.y.min(right.y), left.y.max(right.y));
    let line = Rect::new(left.x, top, right.x - left.x, bottom - top).grown(T.text_max * 0.5 + margin);
    let words = spare::words(ui, scene.layout);
    let (middle, picture) = (left.mix(right, 0.5), scene.picture());
    let is_out = middle.x < picture.x + LABEL_HALF + margin
        || middle.x > picture.right() - LABEL_HALF - margin
        || middle.y > picture.bottom() - T.text_max * 0.5 - margin;
    ui.is_tight() && (is_out || words.iter().any(|area| from_screen(ui, *area).overlaps(&line)))
}

/// 선 바로 앞 길에 깔리는 옅은 빛. 선이 길과 이어져 보인다.
fn draw_glow(scene: &RoadScene<'_>, distance: f32, ink: Rgba, p: &mut Painter<'_>) {
    let along = |row: usize| row as f32 / (GLOW_ROWS - 1) as f32;
    let row_at = |row: usize| {
        let x = distance * lerp(1.0 - T.glow_reach, 1.0, along(row));
        Some([scene.on_path(x, -T.half, 0.0)?, scene.on_path(x, T.half, 0.0)?])
    };
    let rows: ArrayVec<[Point; 2], GLOW_ROWS> = (0..GLOW_ROWS).filter_map(row_at).collect();
    if rows.len() < GLOW_ROWS {
        return;
    }
    p.even_ribbon(Ribbon::new(&rows).ends(false, false), |row| {
        let u = along(row);
        ink.alpha(T.glow_alpha * (u * u * (3.0 - 2.0 * u)).powf(1.5))
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, UiSnapshot};

    #[test]
    fn a_target_that_flickers_neither_comes_nor_goes() {
        let (now, fonts) = (UiSnapshot::default(), fonts());
        let mut goal = Goal::default();
        let mut on = |time: f64, distance| {
            let target = goal.follow(&ui(&now, Device::C3, time, &fonts), distance);
            target.is_some_and(|target| target.on)
        };
        for (time, distance) in
            [(1.0, None), (1.1, Some(20.0)), (1.2, None), (1.3, Some(20.0)), (1.6, Some(20.0))]
        {
            assert!(!on(time, distance), "{time}");
        }
        for (time, distance) in [(1.75, Some(20.0)), (1.8, None), (2.3, None), (2.4, Some(20.0))] {
            assert!(on(time, distance), "{time}");
        }
        assert!(on(2.5, None) && on(2.9, None) && !on(3.35, None));
    }

    #[test]
    fn the_number_changes_only_now_and_then() {
        let (now, fonts) = (UiSnapshot::default(), fonts());
        let mut goal = Goal::default();
        let mut label = |time: f64, distance| {
            goal.follow(&ui(&now, Device::C3, time, &fonts), Some(distance)).unwrap().label
        };
        assert_eq!(label(1.0, 20.0), 20.0);
        assert_eq!(label(1.25, 21.5), 20.0);
        assert_eq!(label(1.5, 21.5), 21.5);
        // 크게 바뀌면 바로, 조금 바뀌면 간격이 지나도 그대로다.
        assert_eq!(label(1.75, 24.0), 24.0);
        assert_eq!(label(2.5, 24.5), 24.0);
    }
}
