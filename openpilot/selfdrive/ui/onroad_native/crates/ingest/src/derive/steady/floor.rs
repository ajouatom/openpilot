//! 갈 길을 차선이 놓인 바닥에 붙이고, 차선을 칠한 선의 가운데로 옮긴다. 디자인 시스템의 `core/floor.js`와 같은 셈이다.
//!
//! 갈 길의 높이는 '카메라가 지나갈 자리'라서 카메라 높이를 빼야 바닥이 되는데, 그 높이는 차와 거치 자리마다 다르고
//! 언덕과 요철에서도 차선 바닥과 어긋난다. 모델이 따로 본 차선의 높이를 쓰면 길과 차선이 늘 한 바닥에 놓인다.
//! 차선이 안 보이거나, 길이 차선을 벗어나거나, 차선 높이가 튀면 그동안 배운 카메라 높이로 길의 제 높낮이를 따른다.

use arrayvec::ArrayVec;
use model::{Line, Point3};

use super::line::{Walk, is_sound, smooth};

/// 화면이 갈 길 아래로 내려 그리는 양(m). `path` 토큰의 `lift`와 같다.
const CAMERA: f32 = 1.22;
/// 차선 확률이 여기부터 높이를 믿고 여기서 다 믿는다.
const SURE: [f32; 2] = [0.3, 0.7];
/// 길이 차선 밖으로 이만큼(m) 벗어나면 덜 믿고, 더 벗어나면 믿지 않는다.
const BESIDE: [f32; 2] = [0.5, 4.0];
/// 길이 옆으로 이만큼 꺾이면(기울기) 같은 거리의 차선이 다른 자리라 덜 믿는다.
const TURNED: [f32; 2] = [0.5, 1.2];
/// 배운 높이와 이만큼(m) 다르면 덜 믿고, 더 다르면 튄 것으로 본다. 멀수록 1 m 마다 `ODD_FAR`씩 봐준다.
const ODD: [f32; 2] = [0.12, 0.27];
const ODD_FAR: f32 = 0.004;
/// 카메라 높이가 이만큼(m) 다를 수는 없다.
const BROKEN: f32 = 3.0;
/// 카메라 높이를 배우는 자리(m)
const NEAR: [f32; 2] = [3.0, 15.0];
/// 차선을 이만큼 믿을 때 카메라 높이를 처음 안다.
const KNOWN: f32 = 0.3;
/// 차선이 안 보여도 이만큼은 배운다.
const DIM: f32 = 0.05;
/// 배운 시간(초): 처음, 끊긴 뒤, 가장 길게. 길수록 천천히 바꾼다.
const LEARN: [f32; 3] = [0.1, 1.0, 8.0];
/// 새 높이를 믿는 몫. 차선이 보였다 안 보였다 할 때 튀지 않는다.
const FOLLOW: f32 = 0.5;
/// 모델의 차선은 칠한 선의 안쪽 가장자리다. 가운데까지의 거리(m)
const PAINT: f32 = 0.09;

fn share(value: f32, [from, to]: [f32; 2]) -> f32 {
    smooth((value - from) / (to - from))
}

/// 배운 높이와 비슷한 정도 0 ~ 1
fn agreed(gap: f32, tall: f32, x: f32) -> f32 {
    1.0 - share((gap - tall).abs() - ODD_FAR * x.max(0.0), ODD)
}

/// 길의 점 하나에서 본 차선 바닥.
#[derive(Clone, Copy, Debug)]
struct Found {
    /// 차선 바닥까지 옮길 높이(m)
    gap: f32,
    /// 차선 사이에 있는 정도 0 ~ 1
    inside: f32,
    /// 높이를 믿는 몫 0 ~ 1
    trust: f32,
}

/// 바닥에 놓인 길과 이어 배우는 카메라 높이.
#[derive(Debug, Default)]
pub(super) struct Floor {
    line: Line,
    /// 카메라 높이. `CAMERA`와의 차이(m)
    tall: f32,
    /// 배운 시간(초). 0 이면 아직 차선을 또렷이 본 적이 없다
    age: f32,
    /// 길의 점마다 옮긴 높이(m)
    drops: ArrayVec<f32, 40>,
}

impl Floor {
    pub const fn line(&self) -> &Line {
        &self.line
    }

    /// `sure`는 두 차선의 확률이고 `seconds`는 앞 장면에서 흐른 시간이다. 이어지지 않으면 0 이다.
    /// `height`는 보정이 잰 카메라 높이(m)로, 차선을 볼 때까지 쓴다.
    pub fn follow(
        &mut self,
        path: &Line,
        lanes: [&Line; 2],
        sure: [f32; 2],
        seconds: f32,
        height: Option<f32>,
    ) {
        let known = self.age > 0.0;
        if !known {
            self.tall = height.unwrap_or(CAMERA) - CAMERA;
        }
        let mut drops = ArrayVec::<f32, 40>::new();
        if path.len() > 1 && lanes.iter().all(|lane| lane.len() > 2) {
            let found = gaps(path, lanes, sure.map(|p| share(p, SURE)), known.then_some(self.tall));
            self.learn(nearby(path, &found), seconds);
            drops.extend(path.iter().zip(&found).enumerate().map(|(i, (p, found))| {
                let trust = found.trust * agreed(found.gap, self.tall, p.x);
                let now = self.tall + (found.gap - self.tall) * trust;
                match self.drops.get(i) {
                    Some(before) if seconds > 0.0 => before + (now - before) * FOLLOW,
                    _ => now,
                }
            }));
        }
        let dropped = |(i, p): (usize, &Point3)| Point3 { z: p.z + drops.get(i).unwrap_or(&self.tall), ..*p };
        self.line = path.iter().enumerate().map(dropped).collect();
        // 큰 수끼리 셈하다 넘친 값은 이어 쓰지 않는다.
        if !is_sound(&self.line) {
            self.line.clone_from(path);
            drops.clear();
        }
        self.drops = drops;
    }

    /// 가까운 자리의 평균 높이와 믿는 몫으로 카메라 높이를 이어 배운다.
    fn learn(&mut self, near: Option<(f32, f32)>, seconds: f32) {
        let Some((gap, trust)) = near else { return };
        if self.age > 0.0 {
            let learned = seconds * trust;
            let before = if seconds > 0.0 { self.age } else { self.age.min(LEARN[1]) };
            self.age = (before + learned).min(LEARN[2]);
            self.tall += (gap - self.tall) * (learned / self.age).min(1.0);
        } else if trust > KNOWN {
            (self.tall, self.age) = (gap, LEARN[0]);
        }
    }
}

/// `tall`은 아직 모르면 없다.
fn gaps(path: &Line, lanes: [&Line; 2], sure: [f32; 2], tall: Option<f32>) -> ArrayVec<Found, 40> {
    let [mut left, mut right] = lanes.map(|lane| Walk::new(lane));
    // 되돌아 굽은 길에서는 `x`가 줄어든다.
    let mut most = f32::MIN;
    let look = |(i, p): (usize, &Point3)| {
        most = most.max(p.x);
        let (l, r) = (left.read_within(most), right.read_within(most));
        let width = r.y - l.y;
        let across = if width > 1.0 { ((p.y - l.y) / width).clamp(0.0, 1.0) } else { 0.5 };
        // 한쪽이 안 보이거나 튀면 다른 쪽 높이를 쓴다.
        let believe = |height: f32| tall.map_or(1.0, |tall| agreed(height - CAMERA - p.z, tall, p.x));
        let (by_left, by_right) = ((1.0 - across) * sure[0] * believe(l.z), across * sure[1] * believe(r.z));
        let both = by_left + by_right;
        let floor = if both > 0.01 {
            (l.z * by_left + r.z * by_right) / both
        } else {
            l.z + (r.z - l.z) * across
        };
        let (a, b) = (path[i.saturating_sub(1)], path[(i + 1).min(path.len() - 1)]);
        let slope = (b.y - a.y).abs() / (b.x - a.x).max(0.01);
        let outside = (l.y - p.y).max(p.y - r.y).max(0.0) + (most - p.x);
        let inside = (1.0 - share(outside, BESIDE)) * (1.0 - share(slope, TURNED));
        Found { gap: floor - CAMERA - p.z, inside, trust: sure[0].max(sure[1]) * inside }
    };
    path.iter().enumerate().map(look).collect()
}

/// 가까운 자리의 평균 높이와 믿는 몫.
fn nearby(path: &Line, found: &[Found]) -> Option<(f32, f32)> {
    let (mut sum, mut weight, mut count) = (0.0, 0.0, 0.0);
    for (p, found) in path.iter().zip(found) {
        if !(NEAR[0]..=NEAR[1]).contains(&p.x) {
            continue;
        }
        count += 1.0;
        if found.gap.abs() < BROKEN {
            let share = found.trust.max(DIM * found.inside);
            sum += found.gap * share;
            weight += share;
        }
    }
    (weight > 0.0).then(|| (sum / weight, weight / count))
}

/// 칠한 선의 가운데로 옮긴다. 앞의 둘은 왼쪽, 뒤의 둘은 오른쪽 차선이다.
pub(super) fn to_paint(lanes: &mut [Line; 4]) {
    for (line, by) in lanes.iter_mut().zip([-PAINT, -PAINT, PAINT, PAINT]) {
        let moved: Line = (0..line.len()).map(|i| beside(line, i, by)).collect();
        if is_sound(&moved) {
            *line = moved;
        }
    }
}

/// `i`번째 점에서 선과 직각으로 `by` 떨어진 점.
fn beside(line: &Line, i: usize, by: f32) -> Point3 {
    let (p, a, b) = (line[i], line[i.saturating_sub(1)], line[(i + 1).min(line.len() - 1)]);
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let length = dx.hypot(dy);
    // 멈춰 있으면 점들이 한자리에 모여 방향이 없다.
    let [ahead, right] = if length > 0.05 { [-dy / length, dx / length] } else { [0.0, 1.0] };
    Point3 { x: p.x + ahead * by, y: p.y + right * by, z: p.z }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CLEAR: [f32; 2] = [0.9; 2];

    /// 옆으로 `y(x)`, 아래로 `z(x)`에 놓인 선.
    fn line(y: impl Fn(f32) -> f32, z: impl Fn(f32) -> f32) -> Line {
        (0..33).map(|i| 192.0 * (i as f32 / 32.0).powi(2)).map(|x| Point3 { x, y: y(x), z: z(x) }).collect()
    }

    fn hill(x: f32) -> f32 {
        -0.0006 * x * x
    }

    /// 카메라가 `height` 위에 있고 앞이 언덕인 차로의 두 차선.
    fn lanes(height: f32) -> [Line; 2] {
        [-1.6, 1.6].map(|side| line(|_| side, |x| height + hill(x)))
    }

    fn follow(floor: &mut Floor, path: &Line, [left, right]: &[Line; 2], sure: [f32; 2]) {
        floor.follow(path, [left, right], sure, 0.05, None);
    }

    fn near(a: f32, b: f32) -> bool {
        (a - b).abs() < 0.01
    }

    /// 화면에 놓이는 바닥이 카메라 아래 `height`의 언덕인가.
    fn lies(floor: &Floor, height: f32) -> bool {
        floor.line().iter().all(|p| near(p.z + CAMERA, height + hill(p.x)))
    }

    #[test]
    fn the_path_lies_on_the_floor_of_the_lanes() {
        // 왼쪽이 8 cm 낮은 길. 갈 길은 카메라 높이를 0 으로 본다.
        for height in [0.9, 1.22, 1.5, 2.3] {
            let left = line(|_| -1.6, |x| height + 0.08 + hill(x));
            let right = line(|_| 1.6, |x| height + hill(x));
            let mut floor = Floor::default();
            follow(&mut floor, &line(|_| 0.8, |x| hill(x) + 0.05), &[left, right], CLEAR);
            assert!(lies(&floor, height + 0.02), "{height}");
        }
    }

    #[test]
    fn the_height_is_remembered_when_the_lanes_are_gone() {
        let path = line(|_| 0.0, hill);
        let mut floor = Floor::default();
        for _ in 0..20 {
            follow(&mut floor, &path, &lanes(1.5), CLEAR);
        }
        // 안 보이는 차선의 높이는 어림한 것이라 따라가지 않는다.
        for _ in 0..20 {
            follow(&mut floor, &path, &lanes(1.8), [0.1; 2]);
            assert!(floor.line().iter().all(|p| (p.z + CAMERA - 1.5 - hill(p.x)).abs() < 0.03));
        }
        floor.follow(&path, [&Line::new(), &Line::new()], CLEAR, 0.05, None);
        assert!(floor.line().iter().all(|p| (p.z + CAMERA - 1.5 - hill(p.x)).abs() < 0.03));
    }

    #[test]
    fn a_jumping_lane_does_not_carry_the_path_away() {
        let path = line(|_| 0.0, hill);
        let mut floor = Floor::default();
        for _ in 0..20 {
            follow(&mut floor, &path, &lanes(1.3), CLEAR);
        }
        let [left, _] = lanes(1.3);
        let [_, jumped] = lanes(1.8);
        for _ in 0..10 {
            follow(&mut floor, &path, &[left.clone(), jumped.clone()], CLEAR);
            assert!(floor.line().iter().take(12).all(|p| (p.z + CAMERA - 1.3 - hill(p.x)).abs() < 0.03));
        }
    }

    #[test]
    fn the_measured_height_is_used_until_a_lane_is_seen() {
        let path = line(|_| 0.0, hill);
        let [left, right] = lanes(1.9);
        let mut floor = Floor::default();
        for _ in 0..5 {
            floor.follow(&path, [&left, &right], [0.1; 2], 0.05, Some(1.6));
            assert!(lies(&floor, 1.6));
        }
        floor.follow(&path, [&left, &right], CLEAR, 0.0, Some(1.6));
        assert!(lies(&floor, 1.9), "처음 또렷이 보이면 바로 맞춘다");
    }

    #[test]
    fn a_path_leaving_the_lanes_keeps_its_own_slope() {
        let [left, right] = [-1.6, 1.6].map(|side| line(move |_| side, |x| 1.3 + 0.1 * x));
        let mut floor = Floor::default();
        follow(&mut floor, &line(|x| 0.05 * x * x, |_| 0.0), &[left, right], CLEAR);
        let steps = floor.line().windows(2).filter(|pair| pair[0].y > 1.6 + BESIDE[1]);
        assert!(steps.clone().count() > 10);
        assert!(steps.map(|pair| pair[1].z - pair[0].z).all(|rise| near(rise, 0.0)));
    }

    #[test]
    fn broken_numbers_leave_the_path_as_it_is() {
        let path = line(|_| 0.0, |_| 0.1);
        let wild = [line(|_| -1.6, |_| f32::MAX), line(|_| 1.6, |_| f32::MAX)];
        let mut floor = Floor::default();
        for _ in 0..3 {
            follow(&mut floor, &path, &wild, CLEAR);
            assert!(is_sound(floor.line()) && near(floor.tall, 0.0));
        }
        for _ in 0..10 {
            follow(&mut floor, &path, &lanes(1.4), CLEAR);
        }
        assert!(near(floor.line()[0].z + CAMERA, 1.4));
        follow(&mut floor, &Line::new(), &wild, CLEAR);
        assert!(floor.line().is_empty());
    }

    #[test]
    fn lanes_move_outward_to_the_middle_of_the_paint() {
        let bend = |side: f32| line(move |x| side + 0.004 * x * x, |_| 1.2);
        let before = [-5.0, -1.6, 1.6, 5.0].map(bend);
        let mut lanes = before.clone();
        to_paint(&mut lanes);
        for (i, (after, before)) in lanes.iter().zip(&before).enumerate() {
            for (a, b) in after.iter().zip(before) {
                assert!(near((a.x - b.x).hypot(a.y - b.y), PAINT));
                assert_eq!(a.y > b.y, i > 1);
            }
        }
        let still: Line = [Point3 { x: 0.0, y: 0.0, z: 1.2 }; 5].into_iter().collect();
        let mut stopped = core::array::from_fn(|_| still.clone());
        to_paint(&mut stopped);
        assert_eq!([stopped[1][2].y, stopped[2][2].y], [-PAINT, PAINT]);
    }
}
