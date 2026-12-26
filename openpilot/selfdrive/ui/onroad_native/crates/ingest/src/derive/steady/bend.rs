//! 급커브에서 차선과 도로 끝의 굽음을 맞춘다. 디자인 시스템의 `core/bend.js`와 같은 셈이다.
//!
//! 모델은 갈 길은 잘 맞히면서도 차선과 도로 끝은 실제보다 덜 굽게 볼 때가 있어, 멀리서 선이 방호벽 위로 올라간다.
//! 갈 길과 차가 실제로 도는 정도가 함께 "더 굽었다"고 할 때만 그쪽으로 옮긴다. 완만한 길에서는 아무것도 하지 않는다.

use model::{Line, Point3};

use super::line::smooth;
use crate::decode::Motion;

/// 굽음을 재는 자리(m)
const SPAN: [f32; 2] = [3.0, 20.0];
/// 이보다(m) 짧은 선은 굽음을 재지 않는다.
const SHORTEST: f32 = 14.0;
/// 여기부터 고치고 여기서 다 고친다(1/m). 반지름 110 m 와 55 m
const SHARP: [f32; 2] = [0.009, 0.018];
/// 차이를 믿는 몫과, 본래 굽음에서 바꿀 수 있는 한계
const TRUST: f32 = 0.6;
const MOST: f32 = 0.4;
/// 새 값을 믿는 몫
const CALM: f32 = 0.2;
/// 가까운 곳은 이미 맞는다(m). 먼 곳까지 더 굽히면 도리어 지나쳐, 끝에서 돌린 방향을 그대로 잇는다.
const START: f32 = 4.0;
const END: f32 = 16.0;
/// 앞으로 갈수록 `x`가 커지는 선이어야 한다. 80도
const TURNED: f32 = 1.4;
/// 이보다(m/s) 느리면 도는 정도를 굽음으로 바꿀 수 없다.
const SLOWEST: f32 = 4.0;

/// 차선과 도로 끝에 더하는 굽음(1/m). 이어지지 않는 장면이면 비어 있다.
#[derive(Debug, Default)]
pub(super) struct Correction(Option<f32>);

impl Correction {
    pub fn follow(&mut self, path: &Line, lanes: &[Line; 4], motion: Option<&Motion>) {
        let want = motion.and_then(|motion| wanted(path, lanes, motion)).unwrap_or(0.0);
        self.0 = Some(self.0.map_or(want, |before| before + (want - before) * CALM));
    }

    /// 토막의 길이는 그대로 두고 방향만 돌린다.
    pub fn apply(&self, line: &mut Line) {
        let extra = self.0.unwrap_or(0.0);
        let Some(first) = line.first().copied().filter(|_| extra.abs() >= 1e-5) else { return };
        let (mut before, mut at, mut along) = (first, first, 0.0);
        for p in line.iter_mut().skip(1) {
            let (dx, dy) = (p.x - before.x, p.y - before.y);
            let (length, heading) = (dx.hypot(dy), dy.atan2(dx));
            let turned = heading + extra * ((along + length / 2.0).clamp(START, END) - START);
            let (sin, cos) = turned.clamp(heading.min(-TURNED), heading.max(TURNED)).sin_cos();
            before = *p;
            along += length;
            at = Point3 { x: at.x + cos * length, y: at.y + sin * length, z: p.z };
            *p = at;
        }
    }
}

fn wanted(path: &Line, lanes: &[Line; 4], motion: &Motion) -> Option<f32> {
    let speed = motion.velocity[0];
    let (plan, left, right) = (curvature(path)?, curvature(&lanes[1])?, curvature(&lanes[2])?);
    let sign = plan.signum();
    let lane = (left + right) / 2.0 * sign;
    // `speed`나 굽음이 숫자가 아니어도 걸러진다.
    if !(speed > SLOWEST && lane > 0.0) {
        return None;
    }
    let turning = motion.turning[2] / speed * sign;
    let more = (plan.abs().min(turning) - lane).max(0.0);
    let sharp = smooth((plan.abs() - SHARP[0]) / (SHARP[1] - SHARP[0]));
    let extra = sign * (TRUST * more * sharp).min(MOST * lane);
    extra.is_finite().then_some(extra)
}

/// 1 m 가는 동안 도는 정도(1/m). 오른쪽으로 굽으면 양수다.
fn curvature(line: &Line) -> Option<f32> {
    let piece = |pair: &[Point3]| (pair[1].x - pair[0].x, pair[1].y - pair[0].y);
    let length: f32 = line.windows(2).map(piece).map(|(dx, dy)| dx.hypot(dy)).sum();
    if !(SHORTEST..=1e4).contains(&length) {
        return None;
    }
    let to = SPAN[1].min(length - 1.0);
    // 토막마다 가운데에서 향한 방향을 재고 그 사이를 잇는다.
    let heading = |s: f32| {
        let mut along = 0.0;
        let mut last: Option<(f32, f32)> = None;
        for (dx, dy) in line.windows(2).map(piece) {
            let length = dx.hypot(dy);
            let (at, heading) = (along + length / 2.0, dy.atan2(dx));
            along += length;
            if length <= 0.02 {
                continue;
            }
            match last {
                Some((from, was)) if at >= s => {
                    return Some(was + (heading - was) * ((s - from) / (at - from)).clamp(0.0, 1.0));
                }
                _ => last = Some((at, heading)),
            }
        }
        last.map(|(_, heading)| heading)
    };
    Some((heading(to)? - heading(SPAN[0])?) / (to - SPAN[0]))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 굽음이 `bend`(1/m)인 길에서 차 오른쪽으로 `side` 떨어진 선. 모델처럼 멀수록 성기다.
    fn arc(bend: f32, side: f32) -> Line {
        let on = |s: f32| match bend {
            0.0 => Point3 { x: s, y: side, z: 1.2 },
            _ => {
                let radius = 1.0 / bend;
                let turned = s * bend;
                Point3 {
                    x: (radius - side) * turned.sin(),
                    y: radius - (radius - side) * turned.cos(),
                    z: 1.2,
                }
            }
        };
        (0..20).map(|i| on(192.0 * (i as f32 / 32.0).powi(2))).collect()
    }

    fn lanes(bend: f32) -> [Line; 4] {
        [-5.0, -1.7, 1.7, 5.0].map(|side| arc(bend, side))
    }

    fn moving(bend: f32) -> Motion {
        Motion { seen_ns: 0, velocity: [14.0, 0.0, 0.0], turning: [0.0, 0.0, 14.0 * bend] }
    }

    /// 오래 이어 본 뒤 더하는 굽음.
    fn settled(plan: f32, lane: f32, turning: f32) -> f32 {
        let mut correction = Correction::default();
        for _ in 0..40 {
            correction.follow(&arc(plan, 0.0), &lanes(lane), Some(&moving(turning)));
        }
        correction.0.unwrap()
    }

    #[test]
    fn the_bend_of_a_line_is_measured() {
        for bend in [0.0, 0.004, -0.02, 0.03] {
            assert!((curvature(&arc(bend, 0.0)).unwrap() - bend).abs() < 0.03 * bend.abs() + 1e-5, "{bend}");
        }
        assert!(curvature(&Line::new()).is_none());
        assert!(curvature(&arc(0.01, 0.0).into_iter().take(5).collect()).is_none());
    }

    #[test]
    fn lines_bend_only_when_the_plan_and_the_car_both_turn_more() {
        // 실제 기록의 나들목. 갈 길 0.022, 차 0.020, 차선 0.013
        for sign in [1.0, -1.0] {
            let extra = settled(0.022 * sign, 0.013 * sign, 0.020 * sign) * sign;
            assert!((extra - 0.0042).abs() < 0.0004, "{extra}");
        }
        assert_eq!(settled(0.022, 0.013, 0.010), 0.0, "차는 아직 그만큼 돌지 않는다");
        assert_eq!(settled(0.013, 0.022, 0.022), 0.0, "차선이 더 굽었으면 그대로 둔다");
        assert_eq!(settled(0.022, -0.013, 0.022), 0.0, "서로 다른 쪽이면 모른다");
        assert_eq!(settled(0.008, 0.004, 0.008), 0.0, "완만한 길은 건드리지 않는다");
        assert!(settled(0.06, 0.012, 0.06) <= 0.012 * MOST * 1.05);
    }

    #[test]
    fn near_points_stay_and_far_points_turn_inward() {
        let before = lanes(-0.013);
        let mut line = before[2].clone();
        Correction(Some(-0.005)).apply(&mut line);
        for (a, b) in line.iter().zip(&before[2]) {
            let moved = (a.x - b.x).hypot(a.y - b.y);
            let past = (b.x - START).max(0.0);
            let bending = past.min(END - START);
            let expected = 0.0025 * bending.powi(2) + 0.005 * bending * (past - bending);
            assert!((moved - expected).abs() < 0.15 * expected + 0.03 || b.x > 25.0, "{} m: {moved}", b.x);
            assert!(a.y <= b.y + 1e-4);
        }
        assert!(line.is_sorted_by(|a, b| a.x < b.x));
        let mut same = before[1].clone();
        Correction::default().apply(&mut same);
        assert_eq!(same, before[1]);
    }

    #[test]
    fn broken_numbers_change_nothing() {
        let mut correction = Correction::default();
        let broken: Line = (0..20).map(|i| Point3 { x: i as f32, y: f32::MAX, z: 0.0 }).collect();
        let nan = Motion { velocity: [f32::NAN; 3], ..moving(0.02) };
        correction.follow(&broken, &lanes(0.013), Some(&moving(0.02)));
        correction.follow(&arc(0.022, 0.0), &lanes(0.013), Some(&nan));
        correction.follow(&arc(0.022, 0.0), &lanes(0.013), None);
        assert_eq!(correction.0, Some(0.0));
    }
}
