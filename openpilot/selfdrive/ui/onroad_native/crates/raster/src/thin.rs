use scene::{Rect, Scene, ThinMask};

use crate::math::{rounded_distance, soft};

/// 화면 몇 px 을 지도 한 칸으로 볼지. 가장자리가 넓게 흐려서 이만큼 성겨도 차이가 보이지 않는다.
const CELL: f32 = 4.0;
/// 흐림이 좁은 작은 화면에서는 한 칸씩 센다
const FINE_SIGMA: f32 = 8.0;

/// 도로 그림을 덜어낼 정도를 담은 작은 지도. 자리가 바뀔 때만 다시 만든다.
#[derive(Default)]
pub(crate) struct ThinMap {
    pub width: usize,
    pub height: usize,
    pub cells: Vec<u8>,
    /// 다시 만들 때마다 늘어난다
    pub version: u64,
    built_for: Option<(ThinMask, f32, f32)>,
}

impl ThinMap {
    pub fn update(&mut self, scene: &Scene) {
        let mask = ThinMask {
            areas: scene.thin.areas.iter().map(rounded).collect(),
            hole: None,
            ..scene.thin.clone()
        };
        let wanted = (mask, scene.width, scene.height);
        if self.built_for.as_ref() == Some(&wanted) {
            return;
        }
        let mask = &wanted.0;
        let cell = if mask.sigma > FINE_SIGMA { CELL } else { 1.0 };
        self.width = (scene.width / cell).ceil() as usize;
        self.height = (scene.height / cell).ceil() as usize;
        self.cells.clear();
        self.cells.resize(self.width * self.height, 0);
        for area in &mask.areas {
            self.add(
                area,
                mask.sigma,
                mask.radius,
                [scene.width / self.width as f32, scene.height / self.height as f32],
            );
        }
        self.version += 1;
        self.built_for = Some(wanted);
    }

    /// 겹친 자리는 두 번 덜어낸 것과 같다.
    fn add(&mut self, area: &Rect, sigma: f32, radius: f32, cell: [f32; 2]) {
        let reach = area.grown(sigma * 3.0);
        let span = |from: f32, to: f32, cell: f32, count: usize| {
            let at = |v: f32| (v / cell).clamp(0.0, count as f32) as usize;
            at(from)..at(to + cell)
        };
        let center = area.center();
        let half = [area.w / 2.0, area.h / 2.0];
        for y in span(reach.y, reach.bottom(), cell[1], self.height) {
            for x in span(reach.x, reach.right(), cell[0], self.width) {
                let p = [(x as f32 + 0.5) * cell[0] - center.x, (y as f32 + 0.5) * cell[1] - center.y];
                let gone = soft(rounded_distance(p, half, radius), sigma);
                let kept = (1.0 - self.cells[y * self.width + x] as f32 / 255.0) * (1.0 - gone);
                self.cells[y * self.width + x] = ((1.0 - kept) * 255.0 + 0.5) as u8;
            }
        }
    }
}

fn rounded(r: &Rect) -> Rect {
    Rect::new(r.x.round(), r.y.round(), r.w.round(), r.h.round())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scene(area: Rect) -> Scene {
        let mut scene = Scene { width: 400.0, height: 200.0, ..Scene::default() };
        scene.thin.areas.push(area);
        scene.thin.sigma = 10.0;
        scene.thin.radius = 8.0;
        scene
    }

    #[test]
    fn middle_is_gone_and_far_is_kept() {
        let mut map = ThinMap::default();
        map.update(&scene(Rect::new(100.0, 40.0, 120.0, 120.0)));
        let at = |x: usize, y: usize| map.cells[y / 4 * map.width + x / 4];
        assert!(at(160, 100) > 250 && at(390, 190) == 0);
        assert!(at(100, 100).abs_diff(128) < 30);
    }

    #[test]
    fn small_moves_do_not_rebuild() {
        let mut map = ThinMap::default();
        map.update(&scene(Rect::new(100.0, 40.0, 120.0, 120.0)));
        map.update(&scene(Rect::new(100.2, 40.0, 120.0, 120.0)));
        assert_eq!(map.version, 1);
        map.update(&scene(Rect::new(103.0, 40.0, 120.0, 120.0)));
        assert_eq!(map.version, 2);
    }
}
