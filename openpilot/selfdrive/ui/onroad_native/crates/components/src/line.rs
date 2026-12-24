//! 도로 위 선. 앞으로 x, 오른쪽 y, 아래 z 미터 점들이 가까운 곳에서 먼 곳으로 이어진다.

use arrayvec::ArrayVec;
use model::{Line, Point3};
use scene::{Point, Rect, RoadProjection};

use crate::lerp;

/// 선 위에서 `distance` 미터 앞의 점. 선 밖이면 가까운 끝의 좌우와 높이를 쓴다.
pub fn point_at(line: &[Point3], distance: f32) -> Point3 {
    let (Some(first), Some(last)) = (line.first(), line.last()) else {
        return Point3 { x: distance, ..Point3::default() };
    };
    let (a, b) = if distance <= first.x {
        (first, first)
    } else {
        let after = line.windows(2).find(|w| distance <= w[1].x && w[1].x > w[0].x);
        after.map_or((last, last), |w| (&w[0], &w[1]))
    };
    let k = if b.x > a.x { (distance - a.x) / (b.x - a.x) } else { 0.0 };
    Point3 { x: distance, y: lerp(a.y, b.y, k), z: lerp(a.z, b.z, k) }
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

/// 점선 조각. `offset` 미터에서 첫 칠을 시작해 `dash` 칠하고 `gap` 비운다.
pub fn dashes(
    line: &Line,
    max_distance: f32,
    offset: f32,
    dash: f32,
    gap: f32,
) -> impl Iterator<Item = Line> {
    let start = line.first().map_or(0.0, |p| p.x.max(0.0));
    let end = max_distance.min(far_end(line));
    let mut cursor = offset;
    core::iter::from_fn(move || {
        while cursor < end {
            let (from, to) = (cursor.max(start), (cursor + dash).min(end));
            cursor += dash + gap;
            if to > from {
                let middle = line.iter().filter(|p| p.x > from && p.x < to).copied().take(38);
                return Some(
                    core::iter::once(point_at(line, from))
                        .chain(middle)
                        .chain(core::iter::once(point_at(line, to)))
                        .collect(),
                );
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
    use super::*;

    fn line(points: &[(f32, f32)]) -> Line {
        points.iter().map(|(x, y)| Point3 { x: *x, y: *y, z: 0.0 }).collect()
    }

    #[test]
    fn points_between_are_interpolated() {
        let line = line(&[(0.0, 0.0), (10.0, 2.0), (20.0, 2.0)]);
        assert_eq!(point_at(&line, 5.0).y, 1.0);
        assert_eq!(point_at(&line, 99.0).y, 2.0);
        assert_eq!(point_at(&line, -3.0).y, 0.0);
        assert_eq!(last_index_within(&line, 15.0), 1);
    }

    #[test]
    fn dashes_start_at_the_offset_and_stop_at_the_end() {
        let line = line(&[(0.0, 0.0), (50.0, 0.0)]);
        let ends: Vec<_> = dashes(&line, 20.0, -2.0, 4.0, 5.0).map(|d| (d[0].x, d[d.len() - 1].x)).collect();
        assert_eq!(ends, [(0.0, 2.0), (7.0, 11.0), (16.0, 20.0)]);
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
