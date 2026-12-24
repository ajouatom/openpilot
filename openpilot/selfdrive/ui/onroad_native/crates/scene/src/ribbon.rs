use crate::mesher::{Mesher, Strip};
use crate::{Point, Rgba, Scene, Transform, Vertex};

/// 색을 정할 자리.
#[derive(Clone, Copy, Debug)]
pub struct At {
    pub row: usize,
    /// [`Ribbon::columns`]에서 몇 번째 자리인지
    pub column: usize,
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

impl Scene {
    /// 띠를 삼각형으로 나눠 담는다.
    pub(crate) fn mesh_ribbon(
        &mut self,
        ribbon: Ribbon<'_>,
        to: Transform,
        alpha: f32,
        color: impl Fn(At) -> Rgba,
    ) {
        self.mesh(ribbon, to, alpha, |vertices, strip| {
            let ([a, b], [left, right]) = (ribbon.rows[strip.row], strip.inner);
            vertices.extend(ribbon.columns.iter().enumerate().map(|(column, &u)| {
                let color = color(At { row: strip.row, column, u, point: a.mix(b, u) });
                Vertex::new(left.mix(right, u), color.faded(alpha), strip.coverage)
            }));
        });
    }

    /// 폭 안에서 색이 바뀌지 않는 띠. 색을 줄마다 한 번만 묻는다.
    pub(crate) fn mesh_even_ribbon(
        &mut self,
        ribbon: Ribbon<'_>,
        to: Transform,
        alpha: f32,
        color: impl Fn(usize) -> Rgba,
    ) {
        self.mesh(ribbon, to, alpha, |vertices, strip| {
            let [left, right] = strip.inner;
            let first = Vertex::new(left, color(strip.row).faded(alpha), strip.coverage);
            vertices.extend(ribbon.columns.iter().map(|&u| {
                let Point { x, y } = left.mix(right, u);
                Vertex { x, y, ..first }
            }));
        });
    }

    fn mesh(
        &mut self,
        ribbon: Ribbon<'_>,
        to: Transform,
        alpha: f32,
        paint: impl Fn(&mut Vec<Vertex>, &Strip),
    ) {
        if ribbon.rows.len() < 2 || alpha <= 0.0 {
            return;
        }
        let first = self.vertices.len();
        let last = ribbon.rows.len() - 1;
        let mut mesher = Mesher::new(ribbon, to);
        for row in 0..=last {
            let line = mesher.advance(row);
            let end = mesher.end_shift(&line);
            if let (Some([outer, _]), 0) = (end, row) {
                mesher.push_clear(&mut self.vertices, &line, outer);
            }
            let strip = mesher.strip(&line, end.map_or(Point::default(), |[_, inner]| inner));
            let [left, right] = strip.outer;
            if ribbon.sides[0] {
                self.vertices.push(Vertex::clear(left));
            }
            paint(&mut self.vertices, &strip);
            if ribbon.sides[1] {
                self.vertices.push(Vertex::clear(right));
            }
            if let (Some([outer, _]), true) = (end, row == last) {
                mesher.push_clear(&mut self.vertices, &line, outer);
            }
        }
        let stride = mesher.stride();
        if ribbon.closed {
            self.vertices.extend_from_within(first..first + stride);
        }
        self.join_rows(first, stride);
    }

    /// `first`부터 `stride`개씩 놓인 줄들을 삼각형으로 잇는다.
    fn join_rows(&mut self, first: usize, stride: usize) {
        let rows = (self.vertices.len() - first) / stride;
        let (from, quads) = (self.indices.len(), stride - 1);
        self.indices.resize(from + (rows - 1) * quads * 6, 0);
        for (row, line) in self.indices[from..].chunks_exact_mut(quads * 6).enumerate() {
            let start = (first + row * stride) as u32;
            for (a, quad) in (start..).zip(line.as_chunks_mut().0) {
                let b = a + stride as u32;
                *quad = [a, a + 1, b, a + 1, b + 1, b];
            }
        }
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

    #[test]
    fn a_ribbon_of_one_color_is_the_same_either_way() {
        // 겹친 점과 1px 보다 얇은 곳도 섞어 둔다.
        let rows = [(0.0, 8.0), (0.0, 8.0), (3.0, 3.4), (9.0, 30.0)]
            .map(|(y, right)| [Point::new(1.0, y), Point::new(right, y + right * 0.1)]);
        let gray = Rgba::hex(0x808080).alpha(0.4);
        for ribbon in [Ribbon::new(&rows), Ribbon::new(&rows).closed(), Ribbon::new(&rows).sides(false, true)]
        {
            let ribbon = ribbon.columns(&[0.0, 0.3, 1.0]);
            let [mut one, mut two] = [Scene::default(), Scene::default()];
            one.mesh_ribbon(ribbon, Transform::default(), 0.7, |_| gray);
            two.mesh_even_ribbon(ribbon, Transform::default(), 0.7, |_| gray);
            assert_eq!((&one.vertices, &one.indices), (&two.vertices, &two.indices));
            assert!(one.vertices.iter().all(|v| v.x.is_finite() && v.y.is_finite()));
        }
    }
}
