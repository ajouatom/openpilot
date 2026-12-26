use model::Line;
use scene::{Point, RoadProjection};

use super::band::{Rows, stripe};
use crate::tokens::path;
use crate::{Ui, extend, lerp, smooth_line, within_reach};

/// 경로와 타이어 궤적이 함께 쓰는 길 모양.
#[derive(Clone, Debug, PartialEq)]
pub struct PathSurface {
    /// 길 가운데 선. 앞차 앞에서 멈춘다
    pub segment: Line,
    /// 내 차에서 곧게 잰 길 끝까지의 거리(m)
    pub max_distance: f32,
    /// 가까운 곳부터 왼쪽 변과 오른쪽 변
    pub rows: Rows,
    /// 화면에서 가장 높은 곳과 낮은 곳
    pub top: f32,
    pub bottom: f32,
}

/// 앞차가 바로 앞이어도 이만큼은 그린다(m)
const SHORTEST: f32 = 3.0;

impl PathSurface {
    /// `reach`는 [`Reach`]가 다듬은 거리다.
    pub(crate) fn new(ui: &Ui<'_>, projection: &RoadProjection, reach: f32) -> Option<Self> {
        let t = path::get(ui.device);
        let line = &ui.now.road.path;
        if line.len() < 2 {
            return None;
        }
        let farthest = line.iter().map(|p| p.x.hypot(p.y)).fold(0.0, f32::max);
        let max_distance = (reach - t.lead_gap).max(SHORTEST).min(farthest.clamp(10.0, 95.0) - 2.0);
        let mut segment = smooth_line(&within_reach(line, max_distance));
        extend(&mut segment, max_distance - farthest);
        // 높이에 따라 폭을 넓히는 openpilot 규칙을 따른다.
        let band = |width: f32| {
            let half = (t.lift.abs().min(3.0) / 3.0 + 0.5) * width;
            stripe(projection, &segment, [-half, half], t.lift)
        };
        let (rows, outer) = (band(t.width), band(t.outer_width));
        if rows.len() < 2 || outer.len() < 2 {
            return None;
        }
        let heights = || outer.iter().flatten().map(|p| p.y);
        Some(Self {
            segment,
            max_distance,
            rows,
            top: heights().fold(f32::INFINITY, f32::min),
            bottom: heights().fold(f32::NEG_INFINITY, f32::max),
        })
    }
}

/// 앞차가 없을 때 길이 닿는다고 보는 거리(m)
const FARTHEST: f32 = 110.0;
/// 이보다 오래 끊겼으면 다듬지 않는다(초)
const RESTART: f64 = 0.3;
/// 한 화면에 옮기는 비율. 가까워질 때는 빠르고 멀어질 때는 느리다
const NEARER: f32 = 0.4;
const FARTHER: f32 = 0.16;

/// 길이 뻗는 거리의 기억. 앞차가 잡히거나 사라져도 길 끝이 한 번에 바뀌지 않고 미끄러진다.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Reach {
    /// 시각과 1/거리. 멀수록 화면에서 작게 움직이므로 1/거리로 다듬는다
    last: Option<(f64, f32)>,
}

impl Reach {
    /// `lead`는 앞차까지의 거리다.
    pub fn follow(&mut self, time: f64, lead: Option<f32>) -> f32 {
        let want = 1.0 / lead.filter(|distance| *distance > 2.0).unwrap_or(FARTHEST).min(FARTHEST);
        let near = match self.last {
            Some((last, near)) if time == last => near,
            Some((last, near)) if (0.0..=RESTART).contains(&(time - last)) => {
                lerp(near, want, if want > near { NEARER } else { FARTHER })
            }
            _ => want,
        };
        self.last = Some((time, near));
        1.0 / near
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_far_end_slides_instead_of_jumping() {
        let mut reach = Reach::default();
        assert!((reach.follow(1.0, None) - FARTHEST).abs() < 0.1);
        let nearer = reach.follow(1.05, Some(20.0));
        assert!((1.0 / nearer - lerp(1.0 / FARTHEST, 1.0 / 20.0, NEARER)).abs() < 1e-5);
        // 같은 화면을 다시 그려도 더 가지 않는다.
        assert_eq!(reach.follow(1.05, Some(20.0)), nearer);
        let farther = reach.follow(1.1, None);
        assert!(farther > nearer && farther < FARTHEST);
        // 오래 끊기면 바로 그 거리다. 너무 가까운 값은 앞차로 보지 않는다.
        assert!((reach.follow(3.0, Some(20.0)) - 20.0).abs() < 1e-3);
        assert!((reach.follow(5.0, Some(1.0)) - FARTHEST).abs() < 0.1);
    }
}
