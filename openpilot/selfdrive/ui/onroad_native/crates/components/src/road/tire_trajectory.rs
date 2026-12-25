//! 타이어 궤적. 바퀴가 지나갈 옅은 두 줄. 차선에 가까워진 쪽만 색이 들어온다.

use core::fmt::Write;

use arrayvec::{ArrayString, ArrayVec};
use model::{Point3, Road};
use scene::{Lay, Painter, Point, Rect, Rgba, Ribbon};

use super::RoadScene;
use super::band::{Fade, band};
use super::lead_box::LeadText;
use crate::tokens::tire_trajectory::{self, Tokens};
use crate::tokens::{color, layout, path};
use crate::{Look, Stay, Ui, lerp, point_at};

/// 이보다 낮으면 그 차선을 믿지 않고 반대쪽에서 셈한다
const TRUSTED: f32 = 0.3;

/// 차선 안에서 얼마나 쏠렸는지.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Drift {
    /// 왼쪽으로 쏠리면 양수(m)
    pub meters: f32,
    /// 눈금에서의 자리 -1 ~ 1
    pub ratio: f32,
    /// 차선에 가까워졌을 때만 색이 있다
    pub color: Option<Rgba>,
}

impl Drift {
    /// 양쪽 차선까지의 거리로 셈한다.
    pub fn of(road: &Road, t: &Tokens) -> Self {
        let distance = |index: usize| {
            let lane = &road.lanes[index];
            if lane.is_empty() { t.lane_width / 2.0 } else { point_at(lane, 0.0).y.abs() }
        };
        let trust = |index: usize| road.lane_probs[index];
        let (mut left, mut right) = (distance(1), distance(2));
        if trust(1) < TRUSTED && trust(2) > TRUSTED {
            left = (t.lane_width - right).max(0.4);
        } else if trust(2) < TRUSTED && trust(1) > TRUSTED {
            right = (t.lane_width - left).max(0.4);
        }
        let half = (left + right).max(1.8) / 2.0;
        let meters = (right - left) / 2.0;
        let used = meters.abs() / (half - t.car_half).max(0.15);
        let color = match used {
            _ if used > t.danger_at => Some(t.danger),
            _ if used > t.caution_at => Some(t.caution),
            _ => None,
        };
        Self { meters, ratio: (meters / (half - 0.85).max(0.35)).clamp(-1.0, 1.0), color }
    }

    /// 그쪽 차선에 가까워졌을 때의 색. `side`는 왼쪽 -1, 오른쪽 1 이다.
    fn leaning(&self, side: f32, t: &Tokens) -> Option<Rgba> {
        self.color.filter(|_| -side * self.meters > t.min_drift)
    }

    /// `L 0.12m`. 가운데면 `C`
    fn label(&self) -> ArrayString<16> {
        let direction = match self.meters {
            m if m > 0.04 => 'L',
            m if m < -0.04 => 'R',
            _ => 'C',
        };
        let mut out = ArrayString::new();
        // 차로 폭 안의 값이라 열여섯 칸이면 늘 들어간다.
        let _ = write!(out, "{direction} {:.2}m", self.meters.abs());
        out
    }
}

/// 두 겹이 겹친 가운데가 정한 진하기가 되게 하는 한 겹의 진하기.
fn layer(alpha: f32) -> f32 {
    1.0 - (1.0 - alpha.min(0.95)).sqrt()
}

#[derive(Debug, Default)]
pub struct TireTrajectory {
    leans: [Stay<Rgba>; 2],
}

impl TireTrajectory {
    pub fn draw(&mut self, ui: &Ui<'_>, scene: &mut RoadScene<'_>, p: &mut Painter<'_>) {
        if !ui.now.settings.show_tire_trajectory {
            return;
        }
        let Some(surface) = scene.surface.as_ref().filter(|surface| surface.segment.len() >= 3) else {
            return;
        };
        let (t, lift) = (tire_trajectory::get(ui.device), path::get(ui.device).lift);
        let mut drift = Drift::of(scene.road, t);
        if scene.leaving > 0.0 {
            drift.color = None; // 스스로 차선을 넘는 것은 쏠린 것이 아니다.
        }
        scene.drift = Some(drift);

        let reach = surface.max_distance.min(t.reach);
        let end = point_at(&surface.segment, reach);
        let seen = scene.projection.visible(reach, end.y, end.z + lift);
        let top = seen.map_or(surface.top, |p| p.y).min(surface.bottom - 1.0).max(surface.top);
        let nearer = surface.segment.iter().filter(|p| p.x < reach).copied();
        let line: ArrayVec<Point3, 41> = nearer.chain([end]).collect();
        for (side, lean) in [-1.0, 1.0].into_iter().zip(&mut self.leans) {
            let (color, boost) = match lean.follow(ui, drift.leaning(side, t)) {
                Some((color, shown)) => (t.color.mix(*color, shown.k), lerp(1.0, t.lean_boost, shown.k)),
                None => (t.color, 1.0),
            };
            let stops = [(0.0, layer(t.near * boost)), (0.55, layer(t.mid * boost)), (1.0, 0.0)];
            let fade = Fade { near: surface.bottom, far: top, stops };
            let middle = side * t.offset;
            for half in [t.half + t.feather, t.half] {
                let rows = band(&scene.projection, &line, [middle - half, middle + half], lift);
                p.ribbon(Ribbon::new(&fade.split(&rows)), |at| color.alpha(fade.at(at.point.y)));
            }
        }
    }
}

/// 도로 자리의 아래 끝에서 글자 밑줄까지
const GAUGE_UP: f32 = 188.0;
/// 글자 기준선에서 눈금까지. 눕히기 전 길이
const GAUGE_DROP: f32 = 16.0;
/// 글자가 차지하는 폭
const GAUGE_ROOM: f32 = 176.0;
/// 길이 이만큼 왼쪽이나 오른쪽으로 가면 속도와 표지판에 닿으므로 `GAUGE_FADE` px 에 걸쳐 사라진다
const GAUGE_ENDS: [f32; 2] = [640.0, 1700.0];
const GAUGE_FADE: f32 = 80.0;

/// C3: 얼마나 쏠렸는지 숫자와 눈금으로. 길 안에 옅게 눕혀 앞차 거리 아래 빈자리에 놓는다.
pub fn draw_gauge(ui: &Ui<'_>, scene: &mut RoadScene<'_>, p: &mut Painter<'_>) {
    use tire_trajectory::c3::{LABEL_ALPHA, LABEL_BASE, LABEL_DEPTH, LABEL_HEIGHT, LABEL_SIZE};
    let Some(drift) = scene.drift.filter(|_| ui.is_c3()) else { return };
    let Some((spot, shown)) = claim_gauge(ui, scene) else { return };
    // 위아래 폭이 같아 길을 따라 옮겨 다녀도 글자를 새로 굽지 않는다.
    let lay = Lay {
        middle: (spot.x + spot.w / 2.0).round(),
        top: spot.y.round(),
        depth: LABEL_DEPTH,
        height: LABEL_HEIGHT,
        far: 1.0,
        near: 1.0,
    };
    let ink = tire_trajectory::C3.color;
    let p = &mut p.faded(LABEL_ALPHA * shown);
    ui.text(&mut p.laid(lay), &drift.label(), 0.0, LABEL_BASE, Look::text(LABEL_SIZE, ink).centered());
    draw_scale(&drift, &lay, ink, p);
}

/// 글자 자리와 보일 정도.
fn claim_gauge(ui: &Ui<'_>, scene: &mut RoadScene<'_>) -> Option<(Rect, f32)> {
    let (view, dock) = (scene.view, &scene.layout.dock);
    let wanted = view.h - GAUGE_UP;
    let lowest = dock.label_y - view.y - if dock.count > 0 { 76.0 } else { 92.0 };
    let below = |text: LeadText| match scene.lead.filter(|_| ui.is_tight()) {
        Some(lead) => text.y.max(lead.y),
        None => text.y,
    };
    let y = scene.lead_text.map_or(wanted, |text| wanted.max(below(text) + 62.0));
    if y > lowest + 4.0 {
        return None;
    }
    let bottom = y.min(lowest) + 22.0;
    let x = middle_at(&scene.surface.as_ref()?.rows, bottom)?;
    let last = GAUGE_ENDS[1] + (ui.room.width - layout::c3::WIDTH);
    let inside = 1.0 - (GAUGE_ENDS[0] - x).max(x - last).max(0.0) / GAUGE_FADE;
    // 차선을 넘는 동안에는 재는 차선이 바뀌어 숫자가 튄다.
    let shown = inside * (1.0 - scene.leaving);
    if shown <= 0.0 {
        return None;
    }
    let height = tire_trajectory::c3::LABEL_HEIGHT;
    let rect = Rect::new(x - GAUGE_ROOM / 2.0, bottom - height, GAUGE_ROOM, height);
    Some((scene.taken.claim(rect, 8.0, ui.near_bottom(680.0), lowest, 1.0)?, shown))
}

/// 화면 높이 `y`에서 길 한가운데의 x. 길보다 아래나 위면 가까운 끝이다.
fn middle_at(rows: &[[Point; 2]], y: f32) -> Option<f32> {
    let middle = |[a, b]: [Point; 2]| Point::new((a.x + b.x) / 2.0, (a.y + b.y) / 2.0);
    let next = rows.iter().position(|row| middle(*row).y <= y).unwrap_or(rows.len().checked_sub(1)?);
    let (a, b) = (middle(rows[next.saturating_sub(1)]), middle(rows[next]));
    let share = if a.y > b.y { ((a.y - y) / (a.y - b.y)).clamp(0.0, 1.0) } else { 1.0 };
    Some(lerp(a.x, b.x, share))
}

/// 눕힌 글자 아래의 눈금. 도형은 눕힐 수 없어 같은 비율로 눌러 그린다.
fn draw_scale(drift: &Drift, lay: &Lay, ink: Rgba, p: &mut Painter<'_>) {
    use tire_trajectory::c3::{
        GAUGE_ALPHA, GAUGE_CENTER_ALPHA, GAUGE_DOT, GAUGE_HEIGHT, GAUGE_WIDTH, LABEL_BASE,
    };
    let flat = lay.height / lay.depth;
    let Point { x, y } = lay.point(Point::new(0.0, LABEL_BASE + GAUGE_DROP));
    let mut mark = |x: f32, half: f32, tall: f32, color: Rgba| {
        let h = tall * flat;
        p.fill_rounded(Rect::new(x - half, y - h / 2.0, half * 2.0, h), half.min(h / 2.0), color);
    };
    mark(x, GAUGE_WIDTH / 2.0, GAUGE_HEIGHT, ink.alpha(GAUGE_ALPHA));
    mark(x, 1.5, 12.0, ink.alpha(GAUGE_CENTER_ALPHA));
    let dot = x - drift.ratio * GAUGE_WIDTH * 0.44;
    mark(dot, GAUGE_DOT, GAUGE_DOT * 2.0, drift.color.unwrap_or(color::text::SECONDARY));
}

#[cfg(test)]
mod tests {
    use super::*;

    const T: &Tokens = &tire_trajectory::C3;

    /// 왼쪽·오른쪽 차선까지의 거리와 확신
    fn drift(left: (f32, f32), right: (f32, f32)) -> Drift {
        let mut road = Road { lane_probs: [0.0, left.1, right.1, 0.0], ..Road::default() };
        road.lanes[1].push(Point3 { y: -left.0, ..Point3::default() });
        road.lanes[2].push(Point3 { y: right.0, ..Point3::default() });
        Drift::of(&road, T)
    }

    #[test]
    fn color_comes_in_as_the_wheel_nears_the_line() {
        assert_eq!(drift((1.5, 0.9), (1.5, 0.9)), Drift::default());
        let caution = drift((1.2, 0.9), (1.8, 0.9));
        assert_eq!((caution.color, caution.label().as_str()), (Some(T.caution), "L 0.30m"));
        let danger = drift((2.1, 0.9), (0.9, 0.9));
        assert_eq!((danger.color, danger.label().as_str()), (Some(T.danger), "R 0.60m"));
        assert_eq!(danger.leaning(1.0, T), Some(T.danger));
        assert_eq!(danger.leaning(-1.0, T), None);
    }

    #[test]
    fn a_missing_line_is_guessed_from_the_other_one() {
        let guessed = drift((9.0, 0.1), (1.3, 0.9));
        assert!((guessed.meters + 0.2).abs() < 1e-5);
        // 둘 다 믿을 수 없으면 본 대로 쓴다.
        assert!((drift((1.0, 0.1), (1.4, 0.1)).meters - 0.2).abs() < 1e-5);
    }

    #[test]
    fn the_gauge_follows_the_middle_of_the_road() {
        let row = |x: f32, y: f32| [Point::new(x - 100.0, y), Point::new(x + 100.0, y)];
        let rows = [row(1000.0, 1000.0), row(1040.0, 900.0), row(1200.0, 800.0)];
        let at = |y| middle_at(&rows, y).unwrap();
        assert_eq!([at(1100.0), at(950.0), at(850.0), at(700.0)], [1000.0, 1020.0, 1120.0, 1200.0]);
        assert_eq!(middle_at(&[], 900.0), None);
    }
}
