//! 두 장면 사이에 차가 움직인 만큼 도로 위 선을 옮긴다.
//! 모델이 본 장면보다 나중에 찍은 장면 위에 그릴 때와, 앞 모델의 선을 새 모델의 선과 섞을 때 쓴다.

use model::{Line, Point3};

use crate::decode::Motion;
use crate::link::seconds_between;

/// 이보다 오래된 모델의 선은 옮기지 않는다(초). 멈춘 모델의 움직임을 믿고 멀리 끌고 가지 않게 한다.
const LONGEST: f64 = 0.25;

pub(super) struct Step {
    turn: [[f32; 3]; 3],
    moved: [f32; 3],
    pub seconds: f32,
}

impl Step {
    /// 모델이 본 순간부터 `shown_ns`에 찍은 장면까지. 같은 장면이면 없다.
    pub fn until(motion: &Motion, shown_ns: u64) -> Option<Self> {
        let seconds = seconds_between(shown_ns, motion.seen_ns);
        if seconds <= 0.0 || seconds > LONGEST {
            return None;
        }
        Some(Self::over(motion.velocity, motion.turning, seconds as f32))
    }

    /// 그 속도(m/s)와 돌기(rad/s)로 `seconds` 동안.
    pub fn over(velocity: [f32; 3], turning: [f32; 3], seconds: f32) -> Self {
        let over = |rates: [f32; 3]| rates.map(|rate| rate * seconds);
        Self { turn: rotation(over(turning)), moved: over(velocity), seconds }
    }

    /// 앞으로 나아간 거리(m). 뒤로 간 것은 치지 않는다.
    pub fn ahead(&self) -> f32 {
        self.moved[0].max(0.0)
    }

    pub fn apply(&self, line: &mut Line) {
        let (turn, moved) = (&self.turn, &self.moved);
        for p in line {
            let [x, y, z] = [p.x - moved[0], p.y - moved[1], p.z - moved[2]];
            // 차가 돈 것과 거꾸로 돌리므로 행과 열을 바꿔 곱한다.
            let back = |axis: usize| turn[0][axis] * x + turn[1][axis] * y + turn[2][axis] * z;
            *p = Point3 { x: back(0), y: back(1), z: back(2) };
        }
    }
}

/// Rz(yaw) · Ry(pitch) · Rx(roll). `common/transformations/orientation.py`
fn rotation([roll, pitch, yaw]: [f32; 3]) -> [[f32; 3]; 3] {
    let ((sx, cx), (sy, cy), (sz, cz)) = (roll.sin_cos(), pitch.sin_cos(), yaw.sin_cos());
    [
        [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
        [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
        [-sy, cy * sx, cy * cx],
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    const SEEN: u64 = 5_000_000_000;

    fn moved(motion: Motion, after_ms: u64, point: [f32; 3]) -> [f32; 3] {
        let step = Step::until(&motion, SEEN + after_ms * 1_000_000).unwrap();
        let [x, y, z] = point;
        let mut line: Line = [Point3 { x, y, z }].into_iter().collect();
        step.apply(&mut line);
        [line[0].x, line[0].y, line[0].z]
    }

    fn close(a: [f32; 3], b: [f32; 3]) -> bool {
        a.iter().zip(b).all(|(a, b)| (a - b).abs() < 0.01)
    }

    #[test]
    fn the_road_comes_closer_when_driving_straight() {
        let motion = Motion { seen_ns: SEEN, velocity: [20.0, 0.0, 0.0], turning: [0.0; 3] };
        assert!(close(moved(motion, 50, [30.0, 1.8, 1.2]), [29.0, 1.8, 1.2]));
    }

    #[test]
    fn the_road_swings_left_when_turning_right() {
        let motion = Motion { seen_ns: SEEN, velocity: [0.0; 3], turning: [0.0, 0.0, 0.2] };
        assert!(close(moved(motion, 50, [60.0, 0.0, 1.2]), [59.997, -0.6, 1.2]));
    }

    #[test]
    fn the_road_drops_when_the_nose_rises() {
        let motion = Motion { seen_ns: SEEN, velocity: [0.0; 3], turning: [0.0, 0.2, 0.0] };
        assert!(moved(motion, 50, [60.0, 0.0, 0.0])[2] > 0.5);
    }

    #[test]
    fn the_same_scene_and_a_stopped_model_are_left_alone() {
        let motion = Motion { seen_ns: SEEN, velocity: [20.0, 0.0, 0.0], turning: [0.0; 3] };
        for shown in [SEEN, SEEN - 50_000_000, SEEN + 300_000_000, 0, u64::MAX] {
            assert!(Step::until(&motion, shown).is_none(), "{shown}");
        }
    }
}
