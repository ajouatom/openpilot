//! 타이어 궤적. 바퀴가 지나갈 옅은 두 줄. 차선에 가까워진 쪽만 색이 들어온다.

use model::Road;
use scene::{Painter, Rgba, Ribbon};

use super::RoadScene;
use super::band::{Fade, stripe};
use crate::tokens::path;
use crate::tokens::tire_trajectory::{self, Tokens};
use crate::{Stay, Ui, lerp, point_at, within_reach};

/// 이보다 낮으면 그 차선을 믿지 않고 반대쪽에서 셈한다
const TRUSTED: f32 = 0.3;

/// 차선 안에서 얼마나 쏠렸는지.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Drift {
    /// 왼쪽으로 쏠리면 양수(m)
    pub meters: f32,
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
        Self { meters, color }
    }

    /// 그쪽 차선에 가까워졌을 때의 색. `side`는 왼쪽 -1, 오른쪽 1 이다.
    fn leaning(&self, side: f32, t: &Tokens) -> Option<Rgba> {
        self.color.filter(|_| -side * self.meters > t.min_drift)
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
    pub fn draw(&mut self, ui: &Ui<'_>, scene: &RoadScene<'_>, p: &mut Painter<'_>) {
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

        let reach = surface.max_distance.min(t.reach);
        let line = within_reach(&surface.segment, reach);
        let seen = line.last().and_then(|p| scene.projection.visible(p.x, p.y, p.z + lift));
        let top = seen.map_or(surface.top, |p| p.y).min(surface.bottom - 1.0).max(surface.top);
        for (side, lean) in [-1.0, 1.0].into_iter().zip(&mut self.leans) {
            let (color, boost) = match lean.follow(ui, drift.leaning(side, t)) {
                Some((color, shown)) => (t.color.mix(*color, shown.k), lerp(1.0, t.lean_boost, shown.k)),
                None => (t.color, 1.0),
            };
            let stops = [(0.0, layer(t.near * boost)), (0.55, layer(t.mid * boost)), (1.0, 0.0)];
            let fade = Fade { near: surface.bottom, far: top, stops };
            let middle = side * t.offset;
            for half in [t.half + t.feather, t.half] {
                let rows = stripe(&scene.projection, &line, [middle - half, middle + half], lift);
                p.ribbon(Ribbon::new(&fade.split(&rows)), |at| color.alpha(fade.at(at.point.y)));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use model::Point3;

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
        assert_eq!(caution.color, Some(T.caution));
        assert!((caution.meters - 0.3).abs() < 1e-5);
        let danger = drift((2.1, 0.9), (0.9, 0.9));
        assert_eq!(danger.color, Some(T.danger));
        assert!((danger.meters + 0.6).abs() < 1e-5);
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
}
