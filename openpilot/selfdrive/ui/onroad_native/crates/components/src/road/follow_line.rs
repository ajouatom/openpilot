//! 차간 유지 거리 선(TF). 앞차 박스와 겹치면 물러난다. C3 에만 있다.

use core::fmt::Write;

use arrayvec::{ArrayString, ArrayVec};
use scene::{Painter, Point, Rect, StrokeStyle};

use super::RoadScene;
use crate::tokens::font::weight;
use crate::tokens::{follow_line::C3 as T, path};
use crate::{Look, Ui, point_at, round, share};

/// 차체가 흔들려도 선이 떨리지 않게, 크게 벗어났을 때만 천천히 옮긴다.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Still {
    time: f64,
    at: Point,
    moving: bool,
}

impl Still {
    fn new(time: f64, at: Point) -> Self {
        Self { time, at, moving: false }
    }

    fn follow(self, time: f64, want: Point) -> Self {
        let off = (want - self.at).length();
        if !(0.0..=0.35).contains(&(time - self.time)) || off > T.hold * 6.0 {
            return Self::new(time, want);
        }
        let moving = off > T.hold || (self.moving && off >= 3.0);
        let k = if moving && time > self.time { 0.12 } else { 0.0 };
        Self { time, at: self.at.mix(want, k), moving }
    }
}

/// 앞차 박스의 아랫변과 거리 숫자의 기준선.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Lead {
    edge: f32,
    text: f32,
}

impl Lead {
    fn hides(&self, y: f32) -> bool {
        y >= self.edge - 48.0 && y <= self.text + 34.0
    }

    fn leaves_room(&self, y: f32) -> bool {
        y < self.edge - 70.0 || y > self.text + 34.0
    }
}

type Pieces = ArrayVec<[f32; 2], 2>;

/// 콘을 피해 나눈 선. 토막만 남을 때는 콘에 맡긴다.
fn around_cone([x0, x1]: [f32; 2], y: f32, cone: Option<Rect>) -> Pieces {
    let behind = |c: &Rect| y > c.y && y < c.bottom() && x0 < c.x && x1 > c.right();
    let Some(cone) = cone.filter(behind) else { return [[x0, x1]].into_iter().collect() };
    if (cone.x - x0).min(x1 - cone.right()) <= T.stroke * 3.0 {
        return Pieces::new();
    }
    [[x0, cone.x], [cone.right(), x1]].into_iter().collect()
}

#[derive(Debug, Default)]
pub struct FollowLine {
    still: Option<Still>,
}

impl FollowLine {
    pub fn draw(&mut self, ui: &Ui<'_>, scene: &mut RoadScene<'_>, p: &mut Painter<'_>) {
        let line = &scene.road.path;
        let Some(distance) = ui.now.plan.follow_distance.filter(|distance| *distance > 2.0) else { return };
        if !ui.is_c3() || line.len() < 2 {
            return;
        }
        let distance = distance.min(100.0);
        let middle = point_at(line, distance);
        let z = middle.z + path::C3.lift;
        let side = |shift: f32| scene.projection.visible(distance, middle.y + shift, z);
        let (Some(a), Some(b)) = (side(-T.half), side(T.half)) else { return };
        let want = a.mix(b, 0.5);
        let still = self.still.map_or_else(|| Still::new(ui.time, want), |still| still.follow(ui.time, want));
        self.still = Some(still);
        let lead = scene.lead.zip(scene.lead_text).map(|(place, text)| Lead { edge: place.y, text: text.y });
        if lead.is_some_and(|lead| lead.hides(still.at.y)) {
            return;
        }
        draw_line(ui, scene, Line { at: still.at, half: (b.x - a.x).abs() / 2.0, meters: distance }, lead, p);
    }
}

struct Line {
    at: Point,
    half: f32,
    meters: f32,
}

fn draw_line(ui: &Ui<'_>, scene: &RoadScene<'_>, line: Line, lead: Option<Lead>, p: &mut Painter<'_>) {
    let Line { at: Point { x, y }, half, meters } = line;
    let cone = scene.cone;
    // lanemode 글자와 겹치면 선이 옅어진다.
    let label = scene.layout.dock.label_y - scene.view.y - 20.0;
    let seen = share((y - label).abs(), 44.0, 88.0);
    let mut stroke = |ends: [f32; 2]| {
        for piece in around_cone(ends, y, cone).iter().filter(|_| seen > 0.0) {
            let points = piece.map(|x| Point::new(x, y));
            p.stroke(&points, StrokeStyle::round(T.under_stroke), |_| T.under.alpha(T.under_alpha * seen));
            p.stroke(&points, StrokeStyle::round(T.stroke), |_| T.color.alpha(T.alpha * seen));
        }
    };
    let size = T.size / super::zoom(ui.device);
    let mut text = ArrayString::<16>::new();
    let _ = write!(text, "TF {}", round(meters));
    let gap = ui.text_width(&text, size, weight::TEXT) / 2.0 + 12.0;
    let on_cone = cone.is_some_and(|c| y > c.y && y < c.bottom() && x + gap > c.x && x - gap < c.right());
    let roomy = !on_cone
        && half > gap + 30.0
        && y < scene.view.h - 120.0
        && lead.is_none_or(|lead| lead.leaves_room(y));
    if !roomy {
        stroke([x - half, x + half]);
        return;
    }
    stroke([x - half, x - gap]);
    stroke([x + gap, x + half]);
    ui.text(p, &text, x, y + size * 0.36, Look::text(size, T.color).centered());
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn small_shakes_are_ignored() {
        let still = Still::new(1.0, Point::new(100.0, 600.0));
        assert_eq!(still.follow(1.05, Point::new(100.0, 609.0)).at.y, 600.0);
        let moving = still.follow(1.05, Point::new(100.0, 620.0));
        assert!(moving.moving && (moving.at.y - 602.4).abs() < 1e-3);
        // 한 번 움직이기 시작하면 거의 닿을 때까지 간다.
        assert!(moving.follow(1.1, Point::new(100.0, 606.4)).at.y > 602.4);
        assert_eq!(still.follow(1.05, Point::new(100.0, 700.0)).at.y, 700.0);
        assert_eq!(still.follow(2.0, Point::new(100.0, 605.0)).at.y, 605.0);
    }

    #[test]
    fn the_line_goes_around_a_cone() {
        let cone = Some(Rect::new(90.0, 500.0, 40.0, 100.0));
        assert_eq!(around_cone([0.0, 200.0], 550.0, cone)[..], [[0.0, 90.0], [130.0, 200.0]]);
        assert_eq!(around_cone([0.0, 200.0], 650.0, cone)[..], [[0.0, 200.0]]);
        assert!(around_cone([80.0, 200.0], 550.0, cone).is_empty());
    }

    #[test]
    fn the_line_gives_way_to_the_lead_box() {
        let lead = Lead { edge: 700.0, text: 720.0 };
        assert!(lead.hides(652.0) && lead.hides(754.0) && !lead.hides(651.0));
        assert!(!lead.leaves_room(640.0) && lead.leaves_room(629.0) && lead.leaves_room(755.0));
    }
}
