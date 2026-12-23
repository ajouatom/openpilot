use scene::{Rect, Scene, Vertex};

use super::{Bounds, Canvas, blend};
use crate::math::{cover, rounded_distance};
use crate::thin::ThinMap;

/// 자리마다 띠를 얼마나 남길지.
pub(super) struct Keep<'a> {
    map: &'a ThinMap,
    thin: f32,
    /// 지도 한 칸이 화면 1px 에 얼마인지
    scale: [f32; 2],
    hole: Option<(Rect, f32, f32)>,
}

impl<'a> Keep<'a> {
    pub fn new(scene: &Scene, map: &'a ThinMap, thin: f32, hollow: bool) -> Self {
        let hole = scene.thin.hole.filter(|_| hollow);
        Self {
            map,
            thin,
            scale: [map.width as f32 / scene.width, map.height as f32 / scene.height],
            hole: hole.map(|hole| (hole.rect, hole.radius, scene.thin.hole_strength)),
        }
    }

    fn everything(&self) -> bool {
        self.thin <= 0.0 && self.hole.is_none()
    }

    fn at(&self, x: f32, y: f32) -> f32 {
        let mut keep = 1.0;
        if self.thin > 0.0 {
            keep -= self.thin * self.gone(x, y);
        }
        if let Some((rect, radius, strength)) = self.hole {
            let center = rect.center();
            let d = rounded_distance([x - center.x, y - center.y], [rect.w / 2.0, rect.h / 2.0], radius);
            keep *= 1.0 - strength * cover(d);
        }
        keep
    }

    /// 이웃 네 칸을 섞어 읽는다.
    fn gone(&self, x: f32, y: f32) -> f32 {
        let map = self.map;
        let split = |v: f32, size: usize| {
            let v = (v - 0.5).clamp(0.0, (size - 1) as f32);
            (v as usize, (v as usize + 1).min(size - 1), v.fract())
        };
        let (x0, x1, kx) = split(x * self.scale[0], map.width);
        let (y0, y1, ky) = split(y * self.scale[1], map.height);
        let cell = |x: usize, y: usize| map.cells[y * map.width + x] as f32;
        let top = cell(x0, y0) * (1.0 - kx) + cell(x1, y0) * kx;
        let bottom = cell(x0, y1) * (1.0 - kx) + cell(x1, y1) * kx;
        (top * (1.0 - ky) + bottom * ky) / 255.0
    }
}

pub(super) fn draw(
    vertices: &[Vertex],
    indices: &[u32],
    keep: &Keep<'_>,
    bounds: Bounds,
    canvas: &mut Canvas,
) {
    let plain = keep.everything();
    for triangle in indices.as_chunks::<3>().0 {
        let [a, b, c] = triangle.map(|i| &vertices[i as usize]);
        let Some(paint) = Paint::new(a, b, c) else { continue };
        let (top, bottom) = (a.y.min(b.y).min(c.y), a.y.max(b.y).max(c.y));
        for y in first_center(top).max(bounds.top)..first_center(bottom).min(bounds.bottom) {
            let (left, right) = span([a, b, c], y as f32 + 0.5);
            let xs = first_center(left).max(bounds.left)..first_center(right).min(bounds.right);
            if xs.is_empty() {
                continue;
            }
            let row = &mut canvas.row(y as usize)[xs.start as usize..xs.end as usize];
            let mut color = paint.at(xs.start as f32 + 0.5, y as f32 + 0.5);
            for (k, pixel) in row.iter_mut().enumerate() {
                let over = match plain {
                    true => color,
                    false => {
                        let keep = keep.at((xs.start as usize + k) as f32 + 0.5, y as f32 + 0.5);
                        color.map(|v| v * keep)
                    }
                };
                blend(pixel, over.map(|v| v.clamp(0.0, 1.0)));
                for (color, step) in color.iter_mut().zip(paint.across) {
                    *color += step;
                }
            }
        }
    }
}

/// `edge` 이후 첫 px 가운데. 맞닿은 삼각형이 px 하나를 두 번 칠하지 않게 한쪽 끝만 넣는다.
fn first_center(edge: f32) -> i32 {
    (edge - 0.5).ceil() as i32
}

/// 가로줄 하나가 삼각형을 지나는 범위.
fn span(corners: [&Vertex; 3], y: f32) -> (f32, f32) {
    let (mut left, mut right) = (f32::MAX, f32::MIN);
    for (from, to) in [(0, 1), (1, 2), (2, 0)] {
        // 맞닿은 두 삼각형이 같은 값을 얻도록 늘 위에서 아래로 셈한다.
        let (p, q) = (corners[from], corners[to]);
        let (p, q) = if (p.y, p.x) <= (q.y, q.x) { (p, q) } else { (q, p) };
        if p.y <= y && y < q.y {
            let x = p.x + (q.x - p.x) * ((y - p.y) / (q.y - p.y));
            left = left.min(x);
            right = right.max(x);
        }
    }
    (left, right)
}

/// 삼각형 안에서 고르게 바뀌는 색.
struct Paint {
    origin: [f32; 2],
    color: [f32; 4],
    across: [f32; 4],
    down: [f32; 4],
}

impl Paint {
    fn new(a: &Vertex, b: &Vertex, c: &Vertex) -> Option<Self> {
        let (ux, uy, vx, vy) = (b.x - a.x, b.y - a.y, c.x - a.x, c.y - a.y);
        let area = ux * vy - vx * uy;
        if area.abs() < 1e-6 || !area.is_finite() {
            return None;
        }
        let [ca, cb, cc] = [a, b, c].map(|v| v.color.map(|v| v as f32 / 65535.0));
        let mut across = [0.0; 4];
        let mut down = [0.0; 4];
        for i in 0..4 {
            let (u, v) = (cb[i] - ca[i], cc[i] - ca[i]);
            across[i] = (u * vy - v * uy) / area;
            down[i] = (v * ux - u * vx) / area;
        }
        Some(Self { origin: [a.x, a.y], color: ca, across, down })
    }

    fn at(&self, x: f32, y: f32) -> [f32; 4] {
        let (dx, dy) = (x - self.origin[0], y - self.origin[1]);
        [0, 1, 2, 3].map(|i| self.color[i] + self.across[i] * dx + self.down[i] * dy)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use scene::{Point, Rgba};

    #[test]
    fn shared_edges_are_painted_once() {
        let half = Rgba::hex(0xffffff).alpha(0.5);
        let at = |x: f32, y: f32| Vertex::new(Point::new(x, y), half, 1.0);
        let vertices = [at(1.3, 0.7), at(17.9, 2.1), at(3.4, 14.8), at(18.2, 16.6), at(9.0, 8.1)];
        let indices = [0, 1, 4, 1, 3, 4, 3, 2, 4, 2, 0, 4];
        let scene = Scene { width: 20.0, height: 20.0, ..Scene::default() };
        let map = ThinMap::default();
        let mut canvas = Canvas::default();
        canvas.reset(20, 20, [0.0, 0.0, 0.0, 1.0]);
        let whole = Bounds { left: 0, top: 0, right: 20, bottom: 20 };
        draw(&vertices, &indices, &Keep::new(&scene, &map, 0.0, false), whole, &mut canvas);
        assert!(canvas.pixels.iter().all(|p| p[0] == 0 || p[0].abs_diff(128) <= 1));
        assert!(canvas.pixels.iter().filter(|p| p[0] > 0).count() > 180);
    }
}
