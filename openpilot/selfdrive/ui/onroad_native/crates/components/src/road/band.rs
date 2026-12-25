//! 도로를 따라 놓인 띠의 줄과, 멀어질수록 바뀌는 진하기.

use arrayvec::ArrayVec;
use model::Point3;
use scene::{Point, RoadProjection};

use crate::{aside, lerp};

/// 도로 점 40개에 진하기가 꺾이는 줄을 더한 것.
pub(crate) const MAX_ROWS: usize = 48;
pub(crate) type Rows = ArrayVec<[Point; 2], MAX_ROWS>;

/// 선에서 옆으로 `sides` 미터만큼 벌어진 띠. 한쪽이라도 화면에서 너무 멀면 그 줄을 버린다.
pub(crate) fn band(projection: &RoadProjection, line: &[Point3], sides: [f32; 2], lift: f32) -> Rows {
    line.iter()
        .filter_map(|p| {
            let side = |y| projection.visible(p.x, p.y + y, p.z + lift);
            Some([side(sides[0])?, side(sides[1])?])
        })
        .take(MAX_ROWS)
        .collect()
}

/// 선을 따라 폭이 고른 띠. `sides`는 선에서 직각으로 잰 자리(m)다.
pub(crate) fn stripe(projection: &RoadProjection, line: &[Point3], sides: [f32; 2]) -> Rows {
    let seen = |i, by| {
        let p = aside(line, i, by);
        projection.visible(p.x, p.y, p.z)
    };
    (0..line.len())
        .filter_map(|i| Some([seen(i, sides[0])?, seen(i, sides[1])?]))
        .take(MAX_ROWS)
        .collect()
}

/// 두 변이 따로 잘린 띠. 한쪽만 버려진 줄은 그 변에서 가장 가까운 점을 써서 남은 쪽이 끊기지 않게 한다.
pub(crate) fn joined(pairs: impl IntoIterator<Item = [Option<Point>; 2]>) -> Rows {
    let pairs: ArrayVec<_, MAX_ROWS> = pairs.into_iter().take(MAX_ROWS).collect();
    let nearest = |row: usize, side: usize| {
        let after = pairs[row..].iter().find_map(|pair| pair[side]);
        after.or_else(|| pairs[..row].iter().rev().find_map(|pair| pair[side]))
    };
    (0..pairs.len())
        .filter(|row| pairs[*row] != [None, None])
        .filter_map(|row| Some([nearest(row, 0)?, nearest(row, 1)?]))
        .collect()
}

/// 화면 높이를 따라 바뀌는 진하기.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Fade<const N: usize> {
    /// 가장 가까운 곳과 먼 곳의 화면 높이
    pub near: f32,
    pub far: f32,
    /// 가까운 곳 0, 먼 곳 1 인 자리와 그 진하기
    pub stops: [(f32, f32); N],
}

impl<const N: usize> Fade<N> {
    pub fn at(&self, y: f32) -> f32 {
        let height = self.far - self.near;
        if height.abs() < 1e-3 {
            return 0.0;
        }
        let u = (y - self.near) / height;
        match self.stops.iter().position(|(at, _)| u < *at) {
            None => self.stops[N - 1].1,
            Some(0) => self.stops[0].1,
            Some(i) => {
                let ((from, a), (to, b)) = (self.stops[i - 1], self.stops[i]);
                lerp(a, b, (u - from) / (to - from))
            }
        }
    }

    /// 색은 줄 사이에서 고르게 이어지므로 진하기가 꺾이는 높이마다 줄을 더 넣는다.
    pub fn split(&self, rows: &[[Point; 2]]) -> Rows {
        let bends = self.stops.map(|(at, _)| lerp(self.near, self.far, at));
        let mut out: Rows = rows.first().copied().into_iter().collect();
        for pair in rows.windows(2) {
            let [from, to] = [pair[0], pair[1]].map(|[a, b]| (a.y + b.y) / 2.0);
            let mut inside: ArrayVec<f32, N> = bends
                .iter()
                .filter(|y| (from.min(to)..=from.max(to)).contains(y))
                .map(|y| (y - from) / (to - from))
                .filter(|k| (0.01..0.99).contains(k))
                .collect();
            inside.sort_unstable_by(f32::total_cmp);
            for k in inside {
                let _ = out.try_push([pair[0][0].mix(pair[1][0], k), pair[0][1].mix(pair[1][1], k)]);
            }
            let _ = out.try_push(pair[1]);
        }
        out
    }
}

/// 띠가 놓인 화면 높이. 가까운(아래) 곳과 먼(위) 곳
pub(crate) fn heights(rows: &[[Point; 2]]) -> [f32; 2] {
    rows.iter()
        .flatten()
        .fold([f32::NEG_INFINITY, f32::INFINITY], |[bottom, top], p| [bottom.max(p.y), top.min(p.y)])
}

#[cfg(test)]
mod tests {
    use super::*;

    const FADE: Fade<3> = Fade { near: 100.0, far: 0.0, stops: [(0.0, 1.0), (0.5, 0.8), (1.0, 0.0)] };

    fn row(y: f32) -> [Point; 2] {
        [Point::new(0.0, y), Point::new(10.0, y)]
    }

    #[test]
    fn fades_between_the_stops_and_holds_outside() {
        for (y, expected) in [(140.0, 1.0), (75.0, 0.9), (50.0, 0.8), (25.0, 0.4), (-20.0, 0.0)] {
            assert!((FADE.at(y) - expected).abs() < 1e-6, "{y}");
        }
    }

    #[test]
    fn rows_are_added_where_the_fade_bends() {
        let split = |rows: &[[Point; 2]]| {
            FADE.split(rows).iter().map(|row| row[0].y.round() as i32).collect::<Vec<_>>()
        };
        assert_eq!(split(&[row(90.0), row(10.0)]), [90, 50, 10]);
        // 오르막에서 거꾸로 내려와도 순서를 지킨다.
        assert_eq!(split(&[row(10.0), row(110.0)]), [10, 50, 100, 110]);
        assert_eq!(split(&[row(20.0), row(20.0)]), [20, 20]);
    }

    #[test]
    fn a_side_that_leaves_the_screen_keeps_the_other_one_whole() {
        let p = |x| Some(Point::new(x, 0.0));
        let rows = joined([[None, None], [p(1.0), None], [p(2.0), p(12.0)], [None, p(13.0)]]);
        let xs: Vec<_> = rows.iter().map(|[a, b]| (a.x, b.x)).collect();
        assert_eq!(xs, [(1.0, 12.0), (2.0, 12.0), (2.0, 13.0)]);
        assert!(joined([[p(1.0), None], [p(2.0), None]]).is_empty());
    }
}
