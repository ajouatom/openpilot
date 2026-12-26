//! 띠의 줄마다 꼭짓점이 놓일 자리. 색은 모른다.

use crate::lay::Place;
use crate::{Point, Ribbon, Vertex};

const FEATHER: f32 = 0.5;
/// 뾰족한 모서리에서 변이 멀리 튀어나가지 않게 막는 한계
const MITER_LIMIT: f32 = 2.0;

/// 비스듬한 끝에서 변을 `by`만큼씩, 끝줄을 `end`만큼 옮긴 두 선이 만나는 자리들.
fn corners(normal: Point, by: [f32; 2], end: Point) -> [Point; 2] {
    let (Some(across), Some(along)) = (normal.unit(), end.unit()) else {
        return by.map(|side| normal * side + end);
    };
    let (slant, end) = (across.dot(along), end.length());
    let spread = (1.0 - slant * slant).max(0.03);
    by.map(|side| across * ((side - slant * end) / spread) + along * ((end - slant * side) / spread))
}

/// 띠가 나아가는 방향에서 왼쪽 변이 실제로 어느 쪽에 있는지.
fn turning(rows: &[[Point; 2]]) -> f32 {
    let of = |row: &[Point; 2]| (row[0].mix(row[1], 0.5), row[0] - row[1]);
    let mut before = of(&rows[0]);
    let mut sum = 0.0;
    for row in &rows[1..] {
        let here = of(row);
        sum += (here.0 - before.0).turned().dot(before.1 + here.1);
        before = here;
    }
    if sum < 0.0 { -1.0 } else { 1.0 }
}

/// 이어진 두 변의 가운데 방향. 모서리에서도 두 변에서 같은 거리에 있게 길이를 늘린다.
pub(crate) fn joint_normal(before: Option<Point>, after: Option<Point>) -> Option<Point> {
    let (a, b) = match (before, after) {
        (Some(a), Some(b)) => (a.turned(), b.turned()),
        (Some(a), None) | (None, Some(a)) => return Some(a.turned()),
        (None, None) => return None,
    };
    let Some(middle) = (a + b).unit() else { return Some(b) };
    Some(middle * (1.0 / middle.dot(a).max(1.0 / MITER_LIMIT)))
}

/// 화면 자리로 옮긴 한 줄.
pub(crate) struct Line {
    row: usize,
    at: [Point; 2],
    /// 변마다 바깥쪽 방향. 부드럽게 하지 않는 변은 0
    normal: [Point; 2],
}

/// 칠할 한 줄. 부드러운 변은 `inner`에서 `outer`까지 옅어진다.
pub(crate) struct Strip {
    pub row: usize,
    pub inner: [Point; 2],
    pub outer: [Point; 2],
    pub coverage: f32,
}

/// 줄을 차례로 지나며 변의 자리를 정한다.
pub(crate) struct Mesher<'a> {
    ribbon: Ribbon<'a>,
    to: Place,
    /// 왼쪽 변의 바깥쪽 부호
    turn: f32,
    /// 앞뒤로 짧은 조각의 옅기
    coverage: f32,
    here: [Point; 2],
    /// 앞 줄에서 이 줄로 오는 변의 방향. 겹친 점이면 `None`
    arriving: [Option<Point>; 2],
}

impl<'a> Mesher<'a> {
    pub fn new(ribbon: Ribbon<'a>, to: Place) -> Self {
        let turn = if ribbon.sides == [false; 2] { 1.0 } else { turning(ribbon.rows) };
        let mut out =
            Self { ribbon, to, turn, coverage: 1.0, here: [Point::default(); 2], arriving: [None; 2] };
        out.coverage = out.length_coverage();
        out.here = out.at(0);
        if ribbon.closed {
            out.arriving = out.directions(out.at(ribbon.rows.len() - 1), out.here);
        }
        out
    }

    pub fn stride(&self) -> usize {
        self.ribbon.columns.len() + self.ribbon.sides.iter().filter(|on| **on).count()
    }

    fn at(&self, row: usize) -> [Point; 2] {
        let [left, right] = self.ribbon.rows[row];
        [self.to.point(left), self.to.point(right)]
    }

    fn directions(&self, from: [Point; 2], to: [Point; 2]) -> [Option<Point>; 2] {
        let of = |side: usize| if self.ribbon.sides[side] { (to[side] - from[side]).unit() } else { None };
        [of(0), of(1)]
    }

    /// 다음 줄. 0 부터 차례로 부른다.
    pub fn advance(&mut self, row: usize) -> Line {
        let (at, before) = (self.here, self.arriving);
        let last = self.ribbon.rows.len() - 1;
        self.arriving = [None; 2];
        if row < last || self.ribbon.closed {
            self.here = self.at(if row < last { row + 1 } else { 0 });
            self.arriving = self.directions(at, self.here);
        }
        let normal = [self.outward(row, 0, before[0]), self.outward(row, 1, before[1])];
        Line { row, at, normal }
    }

    /// 변 하나의 바깥쪽 방향. `before`는 앞 줄에서 오는 방향이고, 다음 줄로 가는 방향은 이미 정해 두었다.
    fn outward(&self, row: usize, side: usize, before: Option<Point>) -> Point {
        if !self.ribbon.sides[side] {
            return Point::default();
        }
        let before = before.or_else(|| self.neighbor(row, side, -1));
        let after = self.arriving[side].or_else(|| self.neighbor(row, side, 1));
        let sign = if side == 0 { self.turn } else { -self.turn };
        joint_normal(before, after).unwrap_or_default() * sign
    }

    /// 겹친 점을 건너뛰고 찾은, 방향이 있는 이웃 쪽 변의 방향.
    fn neighbor(&self, row: usize, side: usize, step: isize) -> Option<Point> {
        let count = self.ribbon.rows.len();
        let reach = match (self.ribbon.closed, step < 0) {
            (true, _) => count - 1,
            (false, true) => row,
            (false, false) => count - 1 - row,
        };
        if reach == 0 {
            return None;
        }
        let here = self.at(row)[side];
        (1..=reach as isize).find_map(|k| {
            let index = (row as isize + step * k).rem_euclid(count as isize) as usize;
            let there = self.at(index)[side];
            (if step < 0 { here - there } else { there - here }).unit()
        })
    }

    /// 앞뒤로 1px 보다 짧은 조각은 바깥으로 번진 만큼 옅게 해서 넓이를 지킨다.
    fn length_coverage(&self) -> f32 {
        if self.ribbon.ends != [true; 2] {
            return 1.0;
        }
        let ([left, right], [far_left, far_right]) = (self.at(0), self.at(self.ribbon.rows.len() - 1));
        let Some(along) = (left - right).unit() else { return 1.0 };
        let length = (far_left.mix(far_right, 0.5) - left.mix(right, 0.5)).dot(along.turned()).abs();
        if length >= 1.0 { 1.0 } else { 2.0 * length / (length + 1.0) }
    }

    /// 끝 줄을 바깥으로 반 px 내민 자리와 안쪽으로 들인 자리. 부드럽게 하지 않는 줄이면 `None`
    pub fn end_shift(&self, line: &Line) -> Option<[Point; 2]> {
        let last = self.ribbon.rows.len() - 1;
        let next = match line.row {
            0 if self.ribbon.ends[0] => 1,
            row if row == last && self.ribbon.ends[1] => last - 1,
            _ => return None,
        };
        let [left, right] = line.at;
        let [next_left, next_right] = self.at(next);
        let inward = (left - right).unit()?.turned();
        let reach = (next_left.mix(next_right, 0.5) - left.mix(right, 0.5)).dot(inward);
        let inward = inward * reach.signum();
        Some([inward * -FEATHER, inward * (reach.abs() / 2.0).min(FEATHER)])
    }

    /// 줄을 `shift`만큼 옮긴 자리와 옅기.
    pub fn strip(&self, line: &Line, shift: Point) -> Strip {
        let ([left, right], normal) = (line.at, line.normal);
        let (inset, coverage) = self.profile(left - right, normal, self.coverage);
        let of = |normal: Point| match shift == Point::default() {
            true => [normal * -inset, normal * FEATHER],
            false => corners(normal, [-inset, FEATHER], shift),
        };
        let ([a, outer_a], [b, outer_b]) = (of(normal[0]), of(normal[1]));
        Strip {
            row: line.row,
            inner: [left + a, right + b],
            outer: [left + outer_a, right + outer_b],
            coverage,
        }
    }

    /// 끝 줄 바깥의 투명한 줄.
    pub fn push_clear(&self, vertices: &mut Vec<Vertex>, line: &Line, shift: Point) {
        let Strip { inner, outer, .. } = self.strip(line, shift);
        let sides = self.ribbon.sides;
        vertices.extend(sides[0].then(|| Vertex::clear(outer[0])));
        vertices.extend(self.ribbon.columns.iter().map(|&u| Vertex::clear(inner[0].mix(inner[1], u))));
        vertices.extend(sides[1].then(|| Vertex::clear(outer[1])));
    }

    /// 1px 보다 얇은 곳은 안쪽을 가운데로 모으고 그만큼 옅게 해서 넓이를 지킨다.
    fn profile(&self, across: Point, normal: [Point; 2], coverage: f32) -> (f32, f32) {
        // 대부분은 1px 보다 넉넉히 넓다. 그때는 길이를 재지 않고 넘어간다.
        let wide = |n: Point| n.dot(across).powi(2) > 1.01 * n.dot(n);
        if [0, 1].iter().all(|side| !self.ribbon.sides[*side] || wide(normal[*side])) {
            return (FEATHER, coverage);
        }
        let width = [0, 1]
            .iter()
            .filter(|side| self.ribbon.sides[**side])
            .filter_map(|side| normal[*side].unit())
            .map(|n| n.dot(across).abs())
            .fold(f32::INFINITY, f32::min);
        if width >= 1.0 {
            return (FEATHER, coverage);
        }
        (width / 2.0, coverage * 2.0 * width / (width + 1.0))
    }
}
