use crate::{Point, Rgba, Scene, Transform, Vertex};

/// 색을 정할 자리.
#[derive(Clone, Copy, Debug)]
pub struct At {
    pub row: usize,
    /// 왼쪽 변 0, 오른쪽 변 1
    pub u: f32,
    pub point: Point,
}

/// 좌우 두 변을 줄마다 이어 만든 띠. 가장자리는 1px 폭으로 부드럽게 사라진다.
///
/// 도로 위 선뿐 아니라 둥근 테두리나 원뿔처럼 한 방향으로 훑을 수 있는 도형은 모두 이것으로 그린다.
#[derive(Clone, Copy, Debug)]
pub struct Ribbon<'a> {
    pub rows: &'a [[Point; 2]],
    /// 폭 안에서 색이 바뀌는 자리. 0 으로 시작해 1 로 끝난다
    pub columns: &'a [f32],
    /// 마지막 줄이 첫 줄로 이어짐
    pub closed: bool,
    /// 왼쪽·오른쪽 변을 부드럽게 할지
    pub sides: [bool; 2],
    /// 첫 줄·마지막 줄을 부드럽게 할지
    pub ends: [bool; 2],
}

impl<'a> Ribbon<'a> {
    pub fn new(rows: &'a [[Point; 2]]) -> Self {
        Self { rows, columns: &[0.0, 1.0], closed: false, sides: [true; 2], ends: [true; 2] }
    }

    pub fn columns(self, columns: &'a [f32]) -> Self {
        Self { columns, ..self }
    }

    pub fn closed(self) -> Self {
        Self { closed: true, ends: [false; 2], ..self }
    }

    pub fn sides(self, left: bool, right: bool) -> Self {
        Self { sides: [left, right], ..self }
    }

    pub fn ends(self, first: bool, last: bool) -> Self {
        Self { ends: [first, last], ..self }
    }
}

const FEATHER: f32 = 0.5;
/// 뾰족한 모서리에서 변이 멀리 튀어나가지 않게 막는 한계
pub(crate) const MITER_LIMIT: f32 = 2.0;

/// 비스듬한 끝에서 변을 `side`만큼, 끝줄을 `end`만큼 옮긴 두 선이 만나는 자리.
fn corner(normal: Point, side: f32, end: Point) -> Point {
    let (Some(across), Some(along)) = (normal.unit(), end.unit()) else { return normal * side + end };
    let (slant, end) = (across.dot(along), end.length());
    let spread = (1.0 - slant * slant).max(0.03);
    across * ((side - slant * end) / spread) + along * ((end - slant * side) / spread)
}

struct Mesher<'a, F> {
    ribbon: Ribbon<'a>,
    to: Transform,
    alpha: f32,
    color: F,
    /// 왼쪽 변의 바깥쪽 부호
    turn: f32,
}

impl Scene {
    /// 띠를 삼각형으로 나눠 담는다. 담은 것이 있으면 참이다.
    pub(crate) fn mesh_ribbon(
        &mut self,
        ribbon: Ribbon<'_>,
        to: Transform,
        alpha: f32,
        color: impl Fn(At) -> Rgba,
    ) -> bool {
        if ribbon.rows.len() < 2 || alpha <= 0.0 {
            return false;
        }
        let mesher = Mesher { turn: turning(ribbon.rows), ribbon, to, alpha, color };
        let first = self.vertices.len() as u32;
        let rows = mesher.emit(self);
        let stride = mesher.stride() as u32;
        for row in 0..rows - 1 {
            for column in 0..stride - 1 {
                let a = first + row * stride + column;
                let b = a + stride;
                self.indices.extend_from_slice(&[a, a + 1, b, a + 1, b + 1, b]);
            }
        }
        true
    }
}

/// 띠가 나아가는 방향에서 왼쪽 변이 실제로 어느 쪽에 있는지.
fn turning(rows: &[[Point; 2]]) -> f32 {
    let sum: f32 = rows
        .windows(2)
        .map(|w| {
            let along = w[1][0].mix(w[1][1], 0.5) - w[0][0].mix(w[0][1], 0.5);
            let across = (w[0][0] - w[0][1]) + (w[1][0] - w[1][1]);
            along.turned().dot(across)
        })
        .sum();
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

impl<F: Fn(At) -> Rgba> Mesher<'_, F> {
    fn stride(&self) -> usize {
        self.ribbon.columns.len() + self.ribbon.sides.iter().filter(|on| **on).count()
    }

    fn at(&self, row: usize) -> [Point; 2] {
        self.ribbon.rows[row].map(|p| self.to.point(p))
    }

    /// 한 변의 바깥쪽 방향.
    fn outward(&self, row: usize, side: usize) -> Point {
        let count = self.ribbon.rows.len();
        let here = self.at(row)[side];
        let neighbor = |step: isize| {
            // 겹친 점은 건너뛰고 방향이 있는 이웃을 찾는다.
            (1..count as isize).find_map(|k| {
                let index = row as isize + step * k;
                let index = match self.ribbon.closed {
                    true => index.rem_euclid(count as isize),
                    false if (0..count as isize).contains(&index) => index,
                    false => return None,
                };
                let there = self.at(index as usize)[side];
                (if step < 0 { here - there } else { there - here }).unit()
            })
        };
        let sign = if side == 0 { self.turn } else { -self.turn };
        joint_normal(neighbor(-1), neighbor(1)).unwrap_or_default() * sign
    }

    fn emit(&self, scene: &mut Scene) -> u32 {
        let count = self.ribbon.rows.len();
        let mut emitted = 0;
        let coverage = self.length_coverage();
        for row in 0..count {
            let end = self.end_shift(row);
            if let (Some([outer, _]), 0) = (end, row) {
                self.push_row(scene, row, outer, 0.0);
                emitted += 1;
            }
            self.push_row(scene, row, end.map_or(Point::default(), |[_, inner]| inner), coverage);
            emitted += 1;
            if let (Some([outer, _]), true) = (end, row + 1 == count) {
                self.push_row(scene, row, outer, 0.0);
                emitted += 1;
            }
        }
        if self.ribbon.closed {
            self.push_row(scene, 0, Point::default(), 1.0);
            emitted += 1;
        }
        emitted
    }

    /// 앞뒤로 1px 보다 짧은 조각은 바깥으로 번진 만큼 옅게 해서 넓이를 지킨다.
    fn length_coverage(&self) -> f32 {
        let last = self.ribbon.rows.len() - 1;
        let ([left, right], [far_left, far_right]) = (self.at(0), self.at(last));
        let Some(along) = (left - right).unit().filter(|_| self.ribbon.ends == [true; 2]) else { return 1.0 };
        let length = (far_left.mix(far_right, 0.5) - left.mix(right, 0.5)).dot(along.turned()).abs();
        if length >= 1.0 { 1.0 } else { 2.0 * length / (length + 1.0) }
    }

    /// 끝 줄을 바깥으로 반 px 내민 자리와 안쪽으로 들인 자리. 부드럽게 하지 않는 줄이면 `None`
    fn end_shift(&self, row: usize) -> Option<[Point; 2]> {
        let last = self.ribbon.rows.len() - 1;
        let next = match row {
            0 if self.ribbon.ends[0] => 1,
            _ if row == last && self.ribbon.ends[1] => last - 1,
            _ => return None,
        };
        let [left, right] = self.at(row);
        let [next_left, next_right] = self.at(next);
        let inward = (left - right).unit()?.turned();
        let reach = (next_left.mix(next_right, 0.5) - left.mix(right, 0.5)).dot(inward);
        let inward = inward * reach.signum();
        Some([inward * -FEATHER, inward * (reach.abs() / 2.0).min(FEATHER)])
    }

    fn push_row(&self, scene: &mut Scene, row: usize, shift: Point, coverage: f32) {
        let source = self.ribbon.rows[row];
        let [left, right] = self.at(row);
        let sides = self.ribbon.sides;
        let normal = [0, 1].map(|side| if sides[side] { self.outward(row, side) } else { Point::default() });
        let (inset, coverage) = self.profile(left - right, normal, coverage);
        let inner = [left + corner(normal[0], -inset[0], shift), right + corner(normal[1], -inset[1], shift)];
        let color =
            |u: f32| (self.color)(At { row, u, point: source[0].mix(source[1], u) }).faded(self.alpha);
        if sides[0] {
            scene.vertices.push(Vertex::new(left + corner(normal[0], FEATHER, shift), color(0.0), 0.0));
        }
        for &u in self.ribbon.columns {
            scene.vertices.push(Vertex::new(inner[0].mix(inner[1], u), color(u), coverage));
        }
        if sides[1] {
            scene.vertices.push(Vertex::new(right + corner(normal[1], FEATHER, shift), color(1.0), 0.0));
        }
    }

    /// 1px 보다 얇은 곳은 안쪽을 가운데로 모으고 그만큼 옅게 해서 넓이를 지킨다.
    fn profile(&self, across: Point, normal: [Point; 2], coverage: f32) -> ([f32; 2], f32) {
        let width = [0, 1]
            .iter()
            .filter(|side| self.ribbon.sides[**side])
            .filter_map(|side| normal[*side].unit())
            .map(|n| n.dot(across).abs())
            .fold(f32::INFINITY, f32::min);
        if width >= 1.0 {
            return ([FEATHER; 2], coverage);
        }
        ([width / 2.0; 2], coverage * 2.0 * width / (width + 1.0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn area(scene: &Scene) -> f32 {
        scene
            .indices
            .chunks(3)
            .map(|t| {
                let [a, b, c] = [t[0], t[1], t[2]].map(|i| scene.vertices[i as usize]);
                let twice = ((b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y)).abs();
                let mean = [a, b, c].iter().map(|v| v.color[3] as f32 / 65535.0).sum::<f32>() / 3.0;
                twice / 2.0 * mean
            })
            .sum()
    }

    fn column(width: f32) -> Scene {
        let rows: Vec<_> = (0..=10)
            .map(|i| [Point::new(10.0, i as f32 * 10.0), Point::new(10.0 + width, i as f32 * 10.0)])
            .collect();
        let mut scene = Scene::default();
        scene.mesh_ribbon(Ribbon::new(&rows), Transform::default(), 1.0, |_| Rgba::hex(0xffffff));
        scene
    }

    #[test]
    fn soft_edges_keep_the_covered_area() {
        for width in [0.2, 0.7, 1.0, 3.0, 40.0] {
            let covered = area(&column(width));
            assert!((covered - width * 100.0).abs() < width * 100.0 * 0.02 + 0.5, "{width}: {covered}");
        }
    }

    #[test]
    fn feather_reaches_half_a_pixel_out() {
        let scene = column(20.0);
        let left = scene.vertices.iter().map(|v| v.x).fold(f32::MAX, f32::min);
        let right = scene.vertices.iter().map(|v| v.x).fold(f32::MIN, f32::max);
        assert!((left - 9.5).abs() < 1e-4 && (right - 30.5).abs() < 1e-4);
    }

    #[test]
    fn side_order_does_not_matter() {
        let flip = |rows: &[[Point; 2]]| rows.iter().map(|[l, r]| [*r, *l]).collect::<Vec<_>>();
        let rows =
            [[Point::new(0.0, 0.0), Point::new(8.0, 0.0)], [Point::new(0.0, 9.0), Point::new(8.0, 9.0)]];
        let flipped = flip(&rows);
        for rows in [&rows[..], &flipped[..]] {
            let mut scene = Scene::default();
            scene.mesh_ribbon(Ribbon::new(rows), Transform::default(), 1.0, |_| Rgba::hex(0xffffff));
            assert!((area(&scene) - 72.0).abs() < 1.0);
        }
    }
}
