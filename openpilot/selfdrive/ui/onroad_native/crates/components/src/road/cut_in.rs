//! 끼어들 차의 길. 옆 차로에서 노랗게 자라나 내 길에 합쳐진다. 어느 쪽에서 어디쯤 들어오는지만 알린다.

use arrayvec::ArrayVec;
use model::CutIn;
use scene::{At, Painter, Point, Rgba, Ribbon};

use super::RoadScene;
use super::curve_wall::{HALF, smooth};
use crate::tokens::cut_in::COMMON as T;
use crate::{Stay, Ui, lerp, point_at};

/// 길이 보이기 시작하는 곳(m)
const START: f32 = 3.5;
const ROWS: usize = 48;
/// 켜진 첫 화면부터 조금은 자라 있게(초)
const HEAD_START: f32 = 0.05;
/// 진하기가 바뀌는 자리. 내 길처럼 가장자리로 갈수록 두 번 진해진다
const COLUMNS: [f32; 10] = [0.0, 0.149, 0.151, 0.299, 0.301, 0.699, 0.701, 0.849, 0.851, 1.0];
/// 자리마다 가장자리 겹의 수
const LAYERS: [usize; 10] = [2, 2, 1, 1, 0, 0, 1, 1, 2, 2];

/// 옆 차로에서 내 길로 합쳐지는 모양. 거리는 모두 앞으로 m 다.
#[derive(Clone, Copy, Debug)]
struct Merge {
    /// 처음에 옆으로 떨어진 거리(m). 오른쪽이 양수
    from: f32,
    meet: f32,
    end: f32,
    bend: f32,
    /// 지금까지 자라난 곳
    reach: f32,
}

impl Merge {
    /// `line`은 내 길에서 그쪽 차선까지의 거리, `speed`는 m/s, `age`는 켜진 뒤 지난 시간이다.
    fn new(cut_in: CutIn, line: f32, speed: f32, age: f32) -> Self {
        let side = if cut_in.from_right { 1.0 } else { -1.0 };
        let meet = cut_in.distance.max(15.0);
        let end = meet + 1.0;
        Self {
            from: side * line.clamp(1.4, 2.1) * 1.8,
            meet,
            end,
            // 빠를수록, 멀수록 완만하게 합쳐진다. 가까우면 휘는 앞부분이 내 뒤로 가서 완만한 끝만 보인다.
            bend: (speed * 1.7).max(cut_in.distance * 0.95).clamp(20.0, 46.0),
            reach: lerp(START + 4.0, end, smooth(age / T.grow)),
        }
    }

    /// 길 가운데가 내 길에서 옆으로 떨어진 거리.
    fn offset(&self, x: f32) -> f32 {
        let u = ((x - self.meet + self.bend) / self.bend).clamp(0.0, 1.0);
        self.from * (1.0 - u.powi(3) * (u * (6.0 * u - 15.0) + 10.0))
    }

    fn half(&self, x: f32) -> f32 {
        HALF * lerp(0.86, 1.0, smooth((x - START) / (self.meet - START)))
    }

    fn seen(&self, x: f32) -> f32 {
        let near = smooth((x - START) / ((self.meet - START) * 0.5));
        near * smooth((self.reach - x) / ((self.end - START) * 0.34))
    }

    /// 앞으로 흐르는 빛. 앞머리는 짧고 꼬리는 길다.
    fn wave(&self, x: f32, age: f32) -> f32 {
        let front = (age / T.flow).fract() * 1.4 - 0.1;
        let d = (x - START) / (self.end - START) - front;
        (-(d / if d > 0.0 { 0.06 } else { 0.22 }).powi(2)).exp()
    }

    /// 가까울수록 촘촘한 자리들.
    fn distances(&self) -> impl Iterator<Item = f32> {
        let long = self.reach - START;
        (0..ROWS).map(move |i| START + long * (i as f32 / (ROWS - 1) as f32).powf(1.35))
    }
}

/// 줄마다 앞으로의 거리와 두 변.
type Band = (ArrayVec<f32, ROWS>, ArrayVec<[Point; 2], ROWS>);

/// `sides`는 길 반폭에 대한 비율이다.
fn band(merge: &Merge, sides: [f32; 2], at: impl Fn(f32, f32) -> Option<Point>) -> Band {
    let row = |x: f32| {
        let [left, right] = sides.map(|side| at(x, merge.offset(x) + side * merge.half(x)));
        Some((x, [left?, right?]))
    };
    merge.distances().filter_map(row).unzip()
}

/// `flowing`은 흐르는 빛이 지금 어디쯤인지 정하는 시간이다. 멈춰 있으면 `None`
fn paint(merge: &Merge, flowing: Option<f32>, at: impl Fn(f32, f32) -> Option<Point>, p: &mut Painter<'_>) {
    let shine = T.color.mix(T.light, T.light_mix);
    // 양 끝 줄은 늘 투명해 따로 다듬지 않는다.
    let (xs, rows) = band(merge, [-1.0, 1.0], &at);
    let colors: ArrayVec<[Rgba; 3], ROWS> = xs
        .iter()
        .map(|&x| {
            let seen = merge.seen(x);
            let edge = T.color.alpha(T.edge_alpha * seen);
            let flow = shine.alpha(flowing.map_or(0.0, |age| T.flow_alpha * merge.wave(x, age) * seen));
            let base = T.color.alpha(T.alpha * seen);
            [base, base.under(edge), base.under(edge).under(edge)].map(|color| color.under(flow))
        })
        .collect();
    p.ribbon(Ribbon::new(&rows).columns(&COLUMNS).ends(false, false), |At { row, column, .. }| {
        colors[row][LAYERS[column]]
    });
    for side in [-1.0, 1.0] {
        let (xs, rows) = band(merge, [side - T.rail_half, side + T.rail_half], &at);
        p.even_ribbon(Ribbon::new(&rows).ends(false, false), |row| {
            shine.alpha(T.rail_alpha * merge.seen(xs[row]))
        });
    }
}

#[derive(Debug, Default)]
pub struct CutInPath {
    shown: Stay<CutIn>,
    on: bool,
    /// 켜진 때
    since: f64,
}

impl CutInPath {
    pub fn draw(&mut self, ui: &Ui<'_>, scene: &RoadScene<'_>, p: &mut Painter<'_>) {
        let Some((&cut_in, shown)) = self.shown.follow(ui, scene.road.cut_in) else {
            self.on = false;
            return;
        };
        if shown.on && !self.on {
            // 처음부터 있었으면 이미 다 자라 있다.
            self.since = if shown.k >= 1.0 { ui.time - 60.0 } else { ui.time };
        }
        self.on = shown.on;
        let road = scene.road;
        if road.path.len() < 2 {
            return;
        }
        let lane = &road.lanes[if cut_in.from_right { 2 } else { 1 }];
        let line = match lane.len() {
            0 | 1 => 1.75,
            _ => (point_at(lane, cut_in.distance).y - point_at(&road.path, cut_in.distance).y).abs(),
        };
        let age = (ui.time - self.since).max(0.0) as f32 + HEAD_START;
        let merge = Merge::new(cut_in, line, ui.now.car.v_ego_mps, age);
        let flowing = (!ui.calm).then_some(age);
        paint(&merge, flowing, |x, side| scene.on_path(x, side, 0.0), &mut p.faded(shown.presence()));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use scene::Scene;

    fn merge(from_right: bool, age: f32) -> Merge {
        Merge::new(CutIn { from_right, distance: 40.0 }, 1.8, 25.0, age)
    }

    #[test]
    fn it_comes_from_its_side_and_joins_my_path() {
        for (from_right, side) in [(true, 1.0), (false, -1.0)] {
            let merge = merge(from_right, 2.0);
            assert!(merge.offset(START) * side > 1.5);
            assert!(merge.offset(merge.end).abs() < 1e-3);
        }
    }

    #[test]
    fn it_grows_forward() {
        assert!(merge(true, HEAD_START).reach < 10.0);
        let grown = merge(true, 1.0);
        assert_eq!(grown.reach, grown.end);
        assert_eq!((grown.seen(START), grown.seen(grown.reach)), (0.0, 0.0));
    }

    #[test]
    fn the_flowing_light_stops_when_calm() {
        let mut scene = Scene::default();
        let merge = merge(false, 1.0);
        let at = |x: f32, side: f32| Some(Point::new(1000.0 + side * 1400.0 / x, 400.0 + 1680.0 / x));
        let mut draw = |flowing| {
            scene.begin(2160.0, 1080.0, Rgba::default());
            paint(&merge, flowing, at, &mut Painter::new(&mut scene));
            scene.vertices.clone()
        };
        let (still, flowing) = (draw(None), draw(Some(0.6)));
        assert_eq!(still.len(), flowing.len());
        assert!(still != flowing && still.len() < 1200);
    }
}
