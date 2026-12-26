//! 도로 경계. 차선과 헷갈리지 않게 줄이 아니라 바깥으로 사라지는 번짐으로 그린다.

use arrayvec::ArrayVec;
use model::{Line, Point3};
use scene::{At, Painter, Point, Ribbon, StrokeStyle};

use super::RoadScene;
use super::band::{Fade, MAX_ROWS, joined};
use crate::tokens::motion;
use crate::tokens::road_edge::{self, Tokens};
use crate::{Ui, aside, far_end, lerp, smooth_line};

/// 먼 끝에서 사라지는 정도
const ALONG: [(f32, f32); 5] = [(0.0, 1.0), (0.6, 0.94), (0.82, 0.66), (0.94, 0.24), (1.0, 0.0)];
/// 겹마다 넓어지는 정도. 바깥 겹일수록 성기다
const SPREAD: f32 = 1.5;
/// 번짐을 가로로 나누는 자리. 겹 수보다 하나 많으면 겹마다 놓인다
const COLUMNS: usize = 15;
// 경계에서 바깥으로 잰 자리(m)
const UNDER: [f32; 2] = [-0.05, 0.11];
const CORE: [f32; 2] = [-0.01, 0.07];
const RIM: f32 = 0.03;

/// 모델이 자신 없는 쪽은 옅게.
fn confidence(deviation: f32, t: &Tokens) -> f32 {
    (t.confidence_base - t.confidence_slope * deviation).clamp(t.confidence_min, 1.0)
}

/// 천천히 따라가 깜박이지 않는 진하기.
#[derive(Clone, Copy, Debug, Default)]
struct Settled(Option<(f64, f32)>);

impl Settled {
    fn follow(&mut self, time: f64, goal: f32, settle: f32) -> f32 {
        let value = match self.0 {
            Some((before, value)) if (-0.02..=f64::from(motion::GAP)).contains(&(time - before)) => {
                let dt = (time - before).max(0.0) as f32;
                lerp(value, goal, 1.0 - (-dt / settle).exp())
            }
            _ => goal,
        };
        self.0 = Some((time, value));
        value
    }
}

#[derive(Debug, Default)]
pub struct RoadEdge {
    sides: [Settled; 2],
}

impl RoadEdge {
    pub fn draw(&mut self, ui: &Ui<'_>, scene: &RoadScene<'_>, p: &mut Painter<'_>) {
        let t = road_edge::get(ui.device);
        let under_alpha = ui.ambient.under(t.under_alpha);
        for (side, outward) in [-1.0, 1.0].into_iter().enumerate() {
            let (line, shown) = (&scene.road.edges[side], scene.road.edge_show[side]);
            if line.len() < 2 || shown <= 0.01 {
                continue;
            }
            let goal = confidence(scene.road.edge_stds[side], t);
            let strength = self.sides[side].follow(ui.time, goal, t.settle);
            draw_edge(scene, line, outward, [strength * shown, under_alpha], t, p);
        }
    }
}

fn draw_edge(
    scene: &RoadScene<'_>,
    line: &[Point3],
    outward: f32,
    [strength, under_alpha]: [f32; 2],
    t: &Tokens,
    p: &mut Painter<'_>,
) {
    let far = far_end(line).clamp(10.0, 95.0);
    let line: Line = line.iter().take_while(|p| p.x <= far).filter(|p| p.x >= 0.0).copied().collect();
    let line = smooth_line(&line);
    let points = || 0..line.len();
    let shifted = |i: usize, by: f32| {
        let p = aside(&line, i, outward * by);
        scene.projection.visible(p.x, p.y, p.z)
    };
    let haze: ArrayVec<_, MAX_ROWS> =
        points().map(|p| [shifted(p, 0.0), shifted(p, t.reach)]).take(MAX_ROWS).collect();
    let mut base = haze.iter().filter_map(|[at, _]| *at);
    let Some(near) = base.next() else { return };
    let fade = Fade { near: near.y, far: base.next_back().unwrap_or(near).y, stops: ALONG };
    let between =
        |[from, to]: [f32; 2]| fade.split(&joined(points().map(|p| [shifted(p, from), shifted(p, to)])));

    draw_haze(&fade.split(&joined(haze)), &fade, strength, t, p);
    for (sides, color, alpha) in [(UNDER, t.under, under_alpha), (CORE, t.color, t.core_alpha)] {
        p.ribbon(Ribbon::new(&between(sides)), |at| color.alpha(alpha * strength * fade.at(at.point.y)));
    }
    let rim = fade.split(&joined(points().map(|p| [shifted(p, RIM); 2])));
    let rim: ArrayVec<Point, MAX_ROWS> = rim.iter().map(|row| row[0]).collect();
    p.stroke(&rim, StrokeStyle::round(t.rim), |at| t.color.alpha(t.rim_alpha * strength * fade.at(at.y)));
}

/// 안쪽에서 시작해 폭이 다른 겹들을 한 번에 셈한 번짐.
fn draw_haze(
    rows: &[[Point; 2]],
    fade: &Fade<{ ALONG.len() }>,
    strength: f32,
    t: &Tokens,
    p: &mut Painter<'_>,
) {
    let layers = t.steps as f32;
    let columns: [f32; COLUMNS] = core::array::from_fn(|i| (i as f32 / (COLUMNS - 1) as f32).powf(SPREAD));
    let covering = columns.map(|u| (layers * (1.0 - u.powf(1.0 / SPREAD)) + 0.5).clamp(1.0, layers));
    p.ribbon(Ribbon::new(rows).columns(&columns), |At { column, point, .. }| {
        let layer = t.fade_alpha * strength * fade.at(point.y);
        t.color.alpha(1.0 - (1.0 - layer).powf(covering[column]))
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_unsure_edge_is_faint_but_visible() {
        let t = &road_edge::C3;
        assert_eq!(confidence(0.0, t), 1.0);
        assert!((confidence(1.0, t) - 0.73).abs() < 1e-5);
        assert_eq!(confidence(9.0, t), t.confidence_min);
    }

    #[test]
    fn strength_follows_slowly_but_starts_settled() {
        let mut side = Settled::default();
        assert_eq!(side.follow(1.0, 0.9, 0.5), 0.9);
        let next = side.follow(1.05, 0.3, 0.5);
        assert!(next < 0.9 && next > 0.8);
        assert_eq!(side.follow(3.0, 0.3, 0.5), 0.3);
        assert_eq!(side.follow(1.0, 0.7, 0.5), 0.7);
    }
}
