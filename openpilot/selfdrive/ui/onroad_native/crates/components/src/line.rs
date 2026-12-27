//! 도로 위 선. 앞으로 x, 오른쪽 y, 아래 z 미터 점들이 가까운 곳에서 먼 곳으로 이어진다.

use arrayvec::ArrayVec;
use model::{Line, Point3, between};
use scene::{Point, Rect, RoadProjection};

use crate::lerp;

/// 선 위에서 `distance` 미터 앞의 점. 점들을 부드럽게 잇는다. 선 밖이면 가까운 끝의 좌우와 높이를 쓴다.
pub fn point_at(line: &[Point3], distance: f32) -> Point3 {
    let (Some(first), Some(last)) = (line.first(), line.last()) else {
        return Point3 { x: distance, ..Point3::default() };
    };
    let at = if distance <= first.x {
        *first
    } else {
        let after = line.windows(2).position(|w| distance <= w[1].x && w[1].x > w[0].x);
        after.map_or(*last, |i| between(line, i, (distance - line[i].x) / (line[i + 1].x - line[i].x)))
    };
    Point3 { x: distance, ..at }
}

/// 이 거리에서 시작하는 토막을 몇으로 나눌지. 꺾임이 화면에서 보이는 거리만 나눈다.
fn parts(x: f32) -> usize {
    match x {
        _ if (9.0..32.0).contains(&x) => 3,
        _ if (6.0..9.0).contains(&x) => 2,
        _ => 1,
    }
}

/// 화면에서 꺾임이 보이는 거리에 점을 더 넣은 선. 끝점을 하나 더할 자리는 남긴다.
pub fn smooth_line(line: &[Point3]) -> Line {
    let mut room = (Line::new().capacity() - 1).saturating_sub(line.len());
    let mut out = Line::new();
    for (i, p) in line.iter().enumerate() {
        let _ = out.try_push(*p);
        let more = match line.get(i + 1) {
            Some(next) if next.x > p.x => (parts(p.x) - 1).min(room),
            _ => 0,
        };
        room -= more;
        out.extend((1..=more).map(|k| between(line, i, k as f32 / (more + 1) as f32)));
    }
    out
}

/// `i`번째 점에서 선에 직각인 방향. 앞으로 간 만큼과 오른쪽으로 간 만큼이다.
fn across(line: &[Point3], i: usize) -> [f32; 2] {
    let (a, b) = (line[i.saturating_sub(1)], line[(i + 1).min(line.len() - 1)]);
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let length = dx.hypot(dy);
    // 멈춰 있으면 점들이 한자리에 모여 방향이 없다.
    if length > 0.05 { [-dy / length, dx / length] } else { [0.0, 1.0] }
}

/// `i`번째 점에서 선과 직각으로 `by` 미터 떨어진 점. 굽은 길에서도 폭이 고르다.
pub fn aside(line: &[Point3], i: usize, by: f32) -> Point3 {
    let (p, [ahead, right]) = (line[i], across(line, i));
    Point3 { x: p.x + ahead * by, y: p.y + right * by, z: p.z }
}

/// 선 위 `distance` 미터 앞에서 선과 직각으로 `by` 미터 떨어진 점.
pub fn beside(line: &[Point3], distance: f32, by: f32) -> Point3 {
    let p = point_at(line, distance);
    let (Some(first), Some(last)) = (line.first(), line.last()) else {
        return Point3 { y: p.y + by, ..p };
    };
    let (from, to) = ((distance - 0.5).max(first.x), (distance + 0.5).min(last.x));
    if by == 0.0 || to <= from {
        return Point3 { y: p.y + by, ..p };
    }
    let (dx, dy) = (to - from, point_at(line, to).y - point_at(line, from).y);
    let length = dx.hypot(dy);
    Point3 { x: distance - dy / length * by, y: p.y + dx / length * by, z: p.z }
}

/// 내 차에서 곧게 잰 거리가 `reach`를 넘기 전까지의 선. 되돌아 굽은 길도 끊기지 않는다.
pub fn within_reach(line: &[Point3], reach: f32) -> Line {
    let mut out = Line::new();
    for p in line.iter().skip_while(|p| p.x < 0.0) {
        let far = p.x.hypot(p.y);
        if far <= reach {
            let _ = out.try_push(*p);
            continue;
        }
        if let Some(last) = out.last().copied() {
            let near = last.x.hypot(last.y);
            let k = ((reach - near) / (far - near)).clamp(0.0, 1.0);
            if k > 0.01 {
                let end =
                    Point3 { x: lerp(last.x, p.x, k), y: lerp(last.y, p.y, k), z: lerp(last.z, p.z, k) };
                let _ = out.try_push(end);
            }
        }
        break;
    }
    out
}

/// 짧은 선을 가던 쪽으로 `by` 미터 더 잇는다. 멈춰 있으면 점들이 한자리에 모여 방향이 없으므로 곧게 잇는다.
pub fn extend(line: &mut Line, by: f32) {
    let Some(last) = line.last().copied().filter(|_| by > 0.0) else { return };
    let before = line.iter().rev().find(|p| (last.x - p.x).hypot(last.y - p.y) > 0.3);
    let heading = before.map_or(0.0, |p| {
        (last.y - p.y).atan2(last.x - p.x) * ((last.x.hypot(last.y) - 1.0) / 3.0).clamp(0.0, 1.0)
    });
    let (sin, cos) = heading.sin_cos();
    let _ = line.try_push(Point3 { x: last.x + cos * by, y: last.y + sin * by, z: last.z });
}

pub fn far_end(line: &[Point3]) -> f32 {
    line.last().map_or(0.0, |p| p.x)
}

/// 정한 거리를 넘지 않는 마지막 점의 번호.
pub fn last_index_within(line: &[Point3], max_distance: f32) -> usize {
    line.iter().take_while(|p| p.x <= max_distance).count().saturating_sub(1)
}

/// 화면에 보이는 점들. 차 뒤쪽 점은 뺀다.
pub fn project_line(
    projection: &RoadProjection,
    line: &[Point3],
    max_distance: f32,
    lift: f32,
) -> ArrayVec<Point, 64> {
    line.iter()
        .take_while(|p| p.x <= max_distance)
        .filter(|p| p.x >= 0.0)
        .filter_map(|p| projection.visible(p.x, p.y, p.z + lift))
        .take(64)
        .collect()
}

/// 점선 조각. `offset` 미터에서 첫 칠을 시작해 `dash` 칠하고 `gap` 비운다. 길이는 선을 따라 잰다.
pub fn dashes(line: &Line, offset: f32, dash: f32, gap: f32) -> impl Iterator<Item = Line> {
    let mut far = line.first().map_or(0.0, |p| p.x);
    let mut before = line.first().copied().unwrap_or_default();
    let along: ArrayVec<f32, 40> = line
        .iter()
        .map(|p| {
            let (dx, dy) = (p.x - before.x, p.y - before.y);
            far += (dx * dx + dy * dy).sqrt();
            before = *p;
            far
        })
        .collect();
    let (start, end) = (along.first().copied().unwrap_or(0.0), far);
    let mut cursor = offset;
    core::iter::from_fn(move || {
        let at = |s: f32| {
            let i = along.iter().position(|v| *v >= s).unwrap_or(line.len() - 1).max(1);
            let (a, b) = (line[i - 1], line[i]);
            let k = (s - along[i - 1]) / (along[i] - along[i - 1]).max(1e-6);
            Point3 { x: lerp(a.x, b.x, k), y: lerp(a.y, b.y, k), z: lerp(a.z, b.z, k) }
        };
        while cursor < end {
            let (from, to) = (cursor.max(start), (cursor + dash).min(end));
            cursor += dash + gap;
            if to > from {
                let inside = line.iter().zip(&along).filter(|(_, s)| (from..to).contains(s) && **s > from);
                let middle = inside.map(|(p, _)| *p).take(38);
                return Some(core::iter::once(at(from)).chain(middle).chain([at(to)]).collect());
            }
        }
        None
    })
}

/// 글자가 이미 차지한 자리들. 먼저 그린 쪽이 자리를 갖는다.
#[derive(Clone, Debug, Default)]
pub struct Taken(ArrayVec<Rect, 32>);

impl Taken {
    pub fn add(&mut self, rect: Rect) {
        // 다 차면 덜 중요한 뒤쪽 글자가 겹칠 뿐이다.
        let _ = self.0.try_push(rect);
    }

    fn is_free(&self, rect: Rect, gap: f32) -> bool {
        self.0.iter().all(|taken| !taken.grown(gap).overlaps(&rect))
    }

    /// 겹치지 않는 가장 가까운 자리를 찾아 차지한다. 세 번 옮겨도 없으면 그리지 않는다.
    ///
    /// `step`이 -1 이면 위로, 1 이면 아래로 옮기고 `top` ~ `bottom` 안에 머문다.
    pub fn claim(&mut self, rect: Rect, gap: f32, top: f32, bottom: f32, step: f32) -> Option<Rect> {
        let moved = |k: i32| {
            // 아래 한계가 위 한계보다 위에 있어도(좁은 화면) 위 한계를 따른다.
            let y = (rect.y + (rect.h + gap + 4.0) * step * k as f32).min(bottom).max(top);
            Rect { y, ..rect }
        };
        let spot = core::iter::once(rect).chain((1..=3).map(moved)).find(|spot| self.is_free(*spot, gap))?;
        self.add(spot);
        Some(spot)
    }
}

#[cfg(test)]
mod tests {
    use core::f32::consts::PI;

    use super::*;

    fn line(points: &[(f32, f32)]) -> Line {
        points.iter().map(|(x, y)| Point3 { x: *x, y: *y, z: 0.0 }).collect()
    }

    #[test]
    fn points_between_are_interpolated() {
        let line = line(&[(0.0, 0.0), (10.0, 2.0), (20.0, 2.0)]);
        // 앞이 완만해지므로 곧은 선보다 조금 부푼다.
        assert!((point_at(&line, 5.0).y - 1.125).abs() < 1e-5);
        assert_eq!(point_at(&line, 10.0).y, 2.0);
        assert_eq!(point_at(&line, 99.0).y, 2.0);
        assert_eq!(point_at(&line, -3.0).y, 0.0);
        assert_eq!(last_index_within(&line, 15.0), 1);
    }

    #[test]
    fn dashes_start_at_the_offset_and_stop_at_the_end() {
        let ends = |line: &Line| -> Vec<_> {
            dashes(line, -2.0, 4.0, 5.0).map(|d| (d[0].x, d[d.len() - 1].x)).collect()
        };
        assert_eq!(ends(&line(&[(0.0, 0.0), (20.0, 0.0)])), [(0.0, 2.0), (7.0, 11.0), (16.0, 20.0)]);
        // 비스듬한 선에서는 선을 따라 잰다. 3:4:5
        assert_eq!(ends(&line(&[(0.0, 0.0), (8.0, 6.0)])), [(0.0, 1.6), (5.6, 8.0)]);
        assert!(ends(&Line::new()).is_empty());
    }

    /// 반지름 50 m 로 오른쪽으로 도는 나들목. 모델처럼 멀수록 성긴 점
    fn ramp() -> Line {
        let on = |x: f32| Point3 { x, y: 50.0 - (2500.0 - x * x).sqrt(), z: 1.2 };
        (0..15).map(|i| on(192.0 * (i as f32 / 32.0).powi(2))).collect()
    }

    #[test]
    fn a_bent_line_has_no_corners_and_an_even_width() {
        let line = smooth_line(&ramp());
        let heading = |w: &[Point3]| (w[1].y - w[0].y).atan2(w[1].x - w[0].x);
        let near: Vec<_> = line.iter().filter(|p| p.x > 6.0 && p.x < 32.0).copied().collect();
        let turns = near.windows(3).map(|w| heading(&w[1..]) - heading(w));
        assert!(turns.fold(0.0, f32::max) < 0.05, "한 번에 3도 넘게 꺾이지 않는다");
        for i in 1..line.len() - 1 {
            let (a, b) = (aside(&line, i, -0.1), aside(&line, i, 0.1));
            let (dx, dy) = (b.x - a.x, b.y - a.y);
            assert!((dx.hypot(dy) - 0.2).abs() < 1e-4);
            // 원의 중심을 향한다.
            let toward = [-line[i].x, 50.0 - line[i].y];
            assert!((dx * toward[0] + dy * toward[1]) / (0.2 * 50.0) > 0.998, "{i}");
        }
    }

    /// 반지름 6 m 로 왼쪽으로 돌아 나오는 길. 1 m 마다 한 점
    fn u_turn() -> Line {
        let on = |s: f32| {
            let turned = ((s - 4.0) / 6.0).clamp(0.0, PI);
            let after = (s - 4.0 - 6.0 * PI).max(0.0);
            Point3 { x: s.min(4.0) + 6.0 * turned.sin() - after, y: 6.0 * turned.cos() - 6.0, z: 0.0 }
        };
        (0..34).map(|i| on(i as f32)).collect()
    }

    #[test]
    fn a_road_that_turns_back_is_not_cut() {
        let road = u_turn();
        assert_eq!(within_reach(&road, 40.0).len(), road.len());
        // 끝까지 폭이 고르고, 오른쪽 변은 늘 바깥이다.
        for i in 1..road.len() {
            let (a, b) = (aside(&road, i, -0.9), aside(&road, i, 0.9));
            assert!(((b.x - a.x).hypot(b.y - a.y) - 1.8).abs() < 1e-3);
            let far = |p: Point3| (p.x - 4.0).hypot(p.y + 6.0);
            assert!(!(8..20).contains(&i) || far(b) > far(a), "{i}");
        }
    }

    #[test]
    fn the_reach_ends_the_line_at_that_distance() {
        let near = within_reach(&ramp(), 25.0);
        let last = near.last().unwrap();
        assert!((last.x.hypot(last.y) - 25.0).abs() < 0.05);
        let straight = line(&[(-3.0, 0.0), (0.0, 0.0), (9.0, 0.0)]);
        assert_eq!(within_reach(&straight, 5.0), line(&[(0.0, 0.0), (5.0, 0.0)]));
        assert!(within_reach(&line(&[(30.0, 0.0)]), 5.0).is_empty());
    }

    #[test]
    fn a_short_line_goes_on_the_way_it_went() {
        let mut stopped = line(&[(0.0, 0.0), (0.01, 0.02), (0.02, -0.01)]);
        extend(&mut stopped, 8.0);
        assert!((stopped[3].x - 8.02).abs() < 1e-4 && (stopped[3].y + 0.01).abs() < 1e-4);
        let mut turning = line(&[(0.0, 0.0), (3.0, 0.0), (5.0, 2.0)]);
        extend(&mut turning, 2.0);
        let step = turning[3].x - 5.0;
        assert!((step - 2.0_f32.sqrt()).abs() < 1e-3 && (turning[3].y - 2.0 - step).abs() < 1e-3);
        extend(&mut turning, 0.0);
        assert_eq!(turning.len(), 4);
    }

    #[test]
    fn beside_is_square_to_the_line() {
        let road = ramp();
        for x in [5.0, 12.0, 25.0] {
            let (p, q) = (point_at(&road, x), beside(&road, x, 0.9));
            assert!(((q.x - p.x).hypot(q.y - p.y) - 0.9).abs() < 1e-4);
            assert!((q.x.hypot(q.y - 50.0) - 49.1).abs() < 0.05, "{x}");
        }
        assert_eq!(beside(&road, 12.0, 0.0), point_at(&road, 12.0));
    }

    #[test]
    fn a_smoothed_line_leaves_room_for_an_end() {
        let full: Line = (0..40).map(|i| Point3 { x: i as f32, ..Point3::default() }).collect();
        assert_eq!(smooth_line(&full).len(), 40);
        assert!(smooth_line(&full[..30]).len() < 40);
        assert!(smooth_line(&[]).is_empty());
    }

    #[test]
    fn a_taken_spot_moves_the_next_one_up() {
        let mut taken = Taken::default();
        let rect = Rect::new(0.0, 100.0, 50.0, 20.0);
        assert_eq!(taken.claim(rect, 4.0, 0.0, 200.0, -1.0), Some(rect));
        assert_eq!(taken.claim(rect, 4.0, 0.0, 200.0, -1.0).unwrap().y, 72.0);
        assert_eq!(taken.claim(rect, 4.0, 90.0, 110.0, -1.0), None);
    }
}
