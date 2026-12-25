use crate::{Point, Transform};

/// 길 위에 눕힌 판. 세로로 눌리고 위로 갈수록 폭이 좁다.
///
/// 판에서는 가로 가운데와 위 끝이 0 이다. 판이 화면에서 옮겨 다녀도 판 안의 자리는 그대로라 글자를 한 번만 굽는다.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lay {
    /// 화면에서 판의 가로 가운데와 위 끝
    pub middle: f32,
    pub top: f32,
    /// 눕히기 전과 뒤의 높이
    pub depth: f32,
    pub height: f32,
    /// 위 끝과 아래 끝의 폭 배율
    pub far: f32,
    pub near: f32,
}

impl Lay {
    /// 폭 배율이 아래로 1px 갈 때마다 바뀌는 양.
    fn taper(&self) -> f32 {
        (self.near - self.far) / self.depth
    }

    /// 판 위의 점이 놓이는 화면 자리.
    pub fn point(&self, p: Point) -> Point {
        let wide = self.far + self.taper() * p.y;
        Point::new(self.middle + p.x * wide, self.top + p.y * self.height / self.depth)
    }

    /// 외곽선과 그림자처럼 기울이지 않는 것에 쓰는 평균 배율.
    pub fn scale(&self) -> f32 {
        ((self.far + self.near) / 2.0 * self.height / self.depth).sqrt()
    }

    /// 판 위의 `at`에 놓는 글자나 그림이 기우는 모양.
    pub fn slant(&self, at: Point) -> Slant {
        let taper = self.taper();
        Slant { wide: self.far + taper * at.y, taper, lean: taper * at.x, flat: self.height / self.depth }
    }

    /// 판을 통째로 옮기고 키운다.
    pub(crate) fn inside(self, to: Transform) -> Self {
        let Point { x: middle, y: top } = to.point(Point::new(self.middle, self.top));
        let [height, far, near] = [self.height, self.far, self.near].map(|v| v * to.scale);
        Self { middle, top, height, far, near, ..self }
    }
}

/// 눕힌 판 위의 한 자리에서 글자나 그림이 기우는 모양. 그 자리를 원점으로 본다.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Slant {
    /// 원점 높이에서의 폭 배율과, 아래로 1px 갈 때마다 바뀌는 양
    pub wide: f32,
    pub taper: f32,
    /// 아래로 1px 갈 때마다 옆으로 밀리는 양
    pub lean: f32,
    /// 높이 배율
    pub flat: f32,
}

impl Slant {
    pub fn point(&self, p: Point) -> Point {
        Point::new(p.x * (self.wide + self.taper * p.y) + self.lean * p.y, p.y * self.flat)
    }

    /// 같은 모양인지 견줄 수 있는 값.
    pub fn bits(&self) -> [u32; 4] {
        [self.wide, self.taper, self.lean, self.flat].map(f32::to_bits)
    }
}

/// 띠의 점을 화면에 놓는 방법.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Place {
    pub to: Transform,
    pub lay: Option<Lay>,
}

impl Place {
    pub fn point(&self, p: Point) -> Point {
        let p = self.to.point(p);
        self.lay.map_or(p, |lay| lay.point(p))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LAY: Lay = Lay { middle: 1080.0, top: 996.0, depth: 112.0, height: 80.0, far: 0.72, near: 0.84 };

    fn close(a: Point, b: Point) {
        assert!((a - b).length() < 1e-3, "{a:?} {b:?}");
    }

    #[test]
    fn the_board_narrows_toward_the_top() {
        close(LAY.point(Point::new(-100.0, 0.0)), Point::new(1008.0, 996.0));
        close(LAY.point(Point::new(100.0, 112.0)), Point::new(1164.0, 1076.0));
        close(LAY.point(Point::new(0.0, 56.0)), Point::new(1080.0, 1036.0));
    }

    #[test]
    fn a_slant_around_a_spot_is_the_same_as_the_whole_board() {
        let (at, p) = (Point::new(-230.0, 88.0), Point::new(31.0, -52.0));
        close(LAY.point(at) + LAY.slant(at).point(p), LAY.point(at + p));
        // 판이 옮겨 다녀도 기우는 모양은 같다.
        assert_eq!(Lay { middle: 1000.0, top: 900.0, ..LAY }.slant(at).bits(), LAY.slant(at).bits());
    }

    #[test]
    fn a_board_moves_with_what_holds_it() {
        let (to, p) = (Transform { scale: 1.5, dx: 40.0, dy: -7.0 }, Point::new(70.0, 30.0));
        close(LAY.inside(to).point(p), to.point(LAY.point(p)));
    }
}
