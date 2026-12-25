//! 커브 벽. 몸이 쏠릴 커브 바깥에 붉은 벽이 서고 꺾는 쪽 화살이 지나간다. 많이 쏠릴수록 높고 진하다.

use arrayvec::ArrayVec;
use model::Curve;
use scene::{At, Painter, Point, Ribbon};

use super::RoadScene;
use crate::tokens::curve_wall::COMMON as T;
use crate::{Ui, lerp, share};

/// 경로 반폭(m). 벽은 길 바깥 선 바로 위에 선다
pub(crate) const HALF: f32 = 0.89;
/// 벽이 서는 가장 가까운 곳과 먼 곳(m)
const START: f32 = 4.4;
const REACH: f32 = 74.0;
const MAX_ROWS: usize = 52;
/// 벽 높이에 대한 화살의 아래와 위
const ARROW: [f32; 2] = [0.18 / 1.15, 1.0 / 1.15];
/// 화살이 꺾이는 데까지의 길이(m)
const ARROW_LONG: f32 = 1.5;

/// 차선을 옮기며 스스로 만드는 쏠림(m/s²). 그만큼은 커브로 보지 않는다
const OWN_CHANGE: f32 = 0.7;

/// 0 과 1 에서 부드럽게 멈추는 비율.
pub(crate) fn smooth(u: f32) -> f32 {
    let u = u.clamp(0.0, 1.0);
    u * u * (3.0 - 2.0 * u)
}

/// 앞으로의 쏠림과 벽이 닿는 거리.
struct Bend<'a> {
    curve: &'a Curve,
    /// 달린 거리에서 1 m 칸을 넘은 만큼
    offset: f32,
    /// 교차로처럼 좁게 돌면 0
    open: f32,
    end: f32,
    /// 벽이 서기 시작하는 쏠림(m/s²)
    from: f32,
}

impl<'a> Bend<'a> {
    /// `speed`는 m/s, `reach`는 길이 그려지는 거리, `leaving`은 스스로 차선을 옮기는 정도다.
    fn new(curve: &'a Curve, speed: f32, reach: f32, leaving: f32) -> Option<Self> {
        let end = reach.min(REACH);
        if curve.lateral.len() < 2 || end < START + 0.1 {
            return None;
        }
        // 좁게 도는 것은 교차로 회전이다. 운전자가 이미 아는 일이라 띄우지 않는다.
        let most = curve.lateral.iter().skip(5).take(35).fold(0.0f32, |most, v| most.max(v.abs()));
        let sharp = most / speed.max(3.0).powi(2);
        let open = 1.0 - smooth((sharp - T.sharpest) / T.sharpest_over);
        let (offset, from) = (curve.travelled.rem_euclid(1.0), T.from + OWN_CHANGE * leaving);
        (open >= 0.03).then_some(Self { curve, offset, open, end, from })
    }

    /// 칸 사이를 이어 읽어야 달리는 동안 벽 높이가 떨리지 않는다.
    fn lateral(&self, x: f32) -> f32 {
        let list = &self.curve.lateral;
        let at = (x + self.offset).clamp(0.0, list.len() as f32 - 1.01);
        let i = at as usize;
        lerp(list[i], list[i + 1], at - i as f32)
    }

    /// `sign`이 1 이면 오른쪽 커브에서만 0 보다 크다.
    fn power(&self, x: f32, sign: f32) -> f32 {
        smooth((sign * self.lateral(x) - self.from) / T.over) * self.open
    }

    /// 먼 끝에서 서서히 사라지는 정도.
    fn tip(&self, x: f32) -> f32 {
        smooth((self.end - x) / (self.end * 0.4).min(18.0))
    }

    /// 벽은 내 차 쪽에서도 서서히 나타난다.
    fn fade(&self, x: f32) -> f32 {
        smooth((x - START) / 4.2) * self.tip(x)
    }

    /// 바로 앞에서는 화살이 크게 일그러져 보인다. 벽보다 먼저 사라진다.
    fn arrow_fade(&self, x: f32) -> f32 {
        smooth((x - 9.0) / 4.0) * self.tip(x + 1.0)
    }

    /// 벽을 나누는 자리. 내 차 기준으로 고정한다. 도로에 붙이면 나눈 자리가 지나가며 벽이 일렁인다.
    fn distances(&self) -> ArrayVec<f32, MAX_ROWS> {
        let mut out = ArrayVec::new();
        let mut x = START;
        while x < self.end - 0.05 && out.len() + 1 < MAX_ROWS {
            out.push(x);
            x += match x {
                _ if x < 9.0 => 0.35,
                _ if x < 15.0 => 0.8,
                _ if x < 30.0 => 1.6,
                _ => 3.5,
            };
        }
        out.push(self.end);
        out
    }

    /// 화살이 놓이는 자리. 도로에 붙어 있어 달리면 다가온다.
    fn arrows(&self) -> impl Iterator<Item = f32> {
        let first = 6.0 + (-(self.curve.travelled + 6.0)).rem_euclid(T.arrow_step);
        let end = self.end - 2.0;
        (0..16).map(move |i| first + i as f32 * T.arrow_step).take_while(move |x| *x < end)
    }
}

/// 벽과 바닥이 함께 쓰는 한 줄.
#[derive(Clone, Copy, Debug)]
struct Cut {
    x: f32,
    power: f32,
    floor: [Point; 2],
    /// 아래와 위
    wall: [Point; 2],
}

/// 벽이 선 곳만. 양 끝에는 높이가 0 인 줄이 하나씩 남아 서서히 솟는다.
fn cuts(bend: &Bend<'_>, sign: f32, at: impl Fn(f32, f32, f32) -> Option<Point>) -> ArrayVec<Cut, MAX_ROWS> {
    let distances = bend.distances();
    let powers: ArrayVec<f32, MAX_ROWS> = distances.iter().map(|x| bend.power(*x, sign)).collect();
    let stands = |power: &f32| *power > 0.0;
    let Some(first) = powers.iter().position(stands) else { return ArrayVec::new() };
    let last = powers.iter().rposition(stands).unwrap_or(first);
    (first.saturating_sub(1)..=(last + 1).min(powers.len() - 1))
        .filter_map(|i| {
            let (x, power) = (distances[i], powers[i]);
            let floor = [at(x, -HALF, 0.0)?, at(x, HALF, 0.0)?];
            // 오른쪽 커브면 몸은 왼쪽으로 쏠린다. 벽은 화면에서 곧게 선다.
            let foot = if sign > 0.0 { floor[0] } else { floor[1] };
            let top = at(x, -sign * HALF, T.height * power)?;
            Some(Cut { x, power, floor, wall: [foot, Point::new(foot.x, top.y)] })
        })
        .collect()
}

fn paint(bend: &Bend<'_>, at: impl Fn(f32, f32, f32) -> Option<Point>, p: &mut Painter<'_>) {
    let deep = T.floor.mix(T.color, T.floor_mix);
    for sign in [1.0, -1.0] {
        let cuts = cuts(bend, sign, &at);
        let floor: ArrayVec<_, MAX_ROWS> = cuts.iter().map(|cut| cut.floor).collect();
        p.even_ribbon(Ribbon::new(&floor), |row| {
            deep.alpha(T.floor_alpha * cuts[row].power * bend.tip(cuts[row].x))
        });
        // 양 끝 줄은 늘 투명하거나 높이가 0 이라 따로 다듬지 않는다.
        let wall: ArrayVec<_, MAX_ROWS> = cuts.iter().map(|cut| cut.wall).collect();
        p.ribbon(Ribbon::new(&wall).ends(false, false), |At { row, u, .. }| {
            let seen = cuts[row].power * bend.fade(cuts[row].x);
            T.color.alpha(lerp(T.low_alpha, T.top_alpha, u) * seen)
        });
        for x in bend.arrows() {
            let power = bend.power(x, sign);
            if power < 0.2 {
                continue;
            }
            // 벽은 앞뒤로 놓여 있어, 앞쪽을 가리키면 화면에서는 꺾는 쪽을 가리킨다.
            let tall = T.height * bend.power(x + ARROW_LONG, sign);
            let [low, high] = ARROW;
            let row = |ahead: f32, level: f32| {
                let on_wall = |ahead: f32| at(x + ahead * ARROW_LONG, -sign * HALF, level * tall);
                Some([on_wall(ahead)?, on_wall(ahead + 0.75)?])
            };
            let rows = [row(0.0, low), row(1.0, (low + high) / 2.0), row(0.0, high)];
            let [Some(a), Some(b), Some(c)] = rows else { continue };
            let shown = share(power, 0.2, 0.45);
            let alpha = T.arrow_alpha * power * smooth(shown) * bend.arrow_fade(x);
            p.even_ribbon(Ribbon::new(&[a, b, c]), |_| T.arrow.alpha(alpha));
        }
    }
}

#[derive(Debug, Default)]
pub struct CurveWall;

impl CurveWall {
    pub fn draw(&mut self, ui: &Ui<'_>, scene: &RoadScene<'_>, p: &mut Painter<'_>) {
        let Some(surface) = &scene.surface else { return };
        let speed = ui.now.car.v_ego_mps;
        let Some(bend) = Bend::new(&scene.road.curve, speed, surface.max_distance, scene.leaving) else {
            return;
        };
        paint(&bend, |x, side, height| scene.on_path(x, side, height), p);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use scene::Scene;

    /// 곧게 뻗은 길을 1.2 m 높이에서 본 자리.
    fn at(x: f32, side: f32, height: f32) -> Option<Point> {
        Some(Point::new(1000.0 + side * 1400.0 / x, 400.0 + (1.2 - height) * 1400.0 / x))
    }

    fn curve(lateral: f32) -> Curve {
        Curve { travelled: 120.4, lateral: core::iter::repeat_n(lateral, 80).collect() }
    }

    fn vertices(curve: &Curve, speed: f32, reach: f32) -> usize {
        vertices_while(curve, speed, reach, 0.0)
    }

    fn vertices_while(curve: &Curve, speed: f32, reach: f32, leaving: f32) -> usize {
        let mut scene = Scene::default();
        if let Some(bend) = Bend::new(curve, speed, reach, leaving) {
            paint(&bend, at, &mut Painter::new(&mut scene));
        }
        scene.vertices.len()
    }

    #[test]
    fn only_a_real_curve_raises_a_wall() {
        assert_eq!(vertices(&Curve::default(), 25.0, 80.0), 0);
        assert_eq!(vertices(&curve(0.8), 25.0, 80.0), 0);
        assert_eq!(vertices(&curve(2.5), 25.0, 4.0), 0);
        // 반지름 40 m 를 10 m/s 로 도는 교차로
        assert_eq!(vertices(&curve(2.5), 10.0, 80.0), 0);
        let drawn = vertices(&curve(2.5), 25.0, 80.0);
        assert!((400..800).contains(&drawn), "{drawn}");
        // 차선을 옮기며 생긴 쏠림에는 서지 않고, 옮기는 중에도 진짜 커브에는 선다.
        assert!(vertices(&curve(1.4), 25.0, 80.0) > 0);
        assert_eq!(vertices_while(&curve(1.4), 25.0, 80.0, 1.0), 0);
        assert!(vertices_while(&curve(2.5), 25.0, 80.0, 1.0) > 0);
    }

    #[test]
    fn the_wall_stands_outside_the_curve() {
        for (lateral, outside) in [(2.5, -1.0), (-2.5, 1.0)] {
            let curve = curve(lateral);
            let bend = Bend::new(&curve, 25.0, 80.0, 0.0).unwrap();
            assert!(cuts(&bend, -lateral.signum(), at).is_empty());
            for cut in cuts(&bend, lateral.signum(), at) {
                let [foot, top] = cut.wall;
                assert!((foot.x - 1000.0) * outside > 0.0 && foot.x == top.x && top.y < foot.y);
            }
        }
    }

    #[test]
    fn arrows_stay_on_the_road() {
        let first = |travelled: f32| {
            let curve = Curve { travelled, ..curve(2.5) };
            Bend::new(&curve, 25.0, 80.0, 0.0).unwrap().arrows().next().unwrap()
        };
        assert!((first(100.0) - first(102.0) - 2.0).abs() < 1e-3);
        assert!((0..70).map(|i| first(i as f32 / 5.0)).all(|x| (6.0..=13.0).contains(&x)));
    }
}
