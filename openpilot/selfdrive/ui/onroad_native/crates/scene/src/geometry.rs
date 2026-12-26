use core::ops::{Add, Mul, Sub};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Point {
    pub x: f32,
    pub y: f32,
}

impl Point {
    pub const fn new(x: f32, y: f32) -> Self {
        Self { x, y }
    }

    pub fn mix(self, to: Self, k: f32) -> Self {
        self + (to - self) * k
    }

    #[inline]
    pub fn length(self) -> f32 {
        // `hypot`은 부르는 값이 크다. f32 는 f64 로 셈하면 넘치지 않고 같은 값이 나온다.
        let (x, y) = (f64::from(self.x), f64::from(self.y));
        (x * x + y * y).sqrt() as f32
    }

    pub fn dot(self, other: Self) -> f32 {
        self.x * other.x + self.y * other.y
    }

    /// 왼쪽으로 직각만큼 돌린 방향
    pub fn turned(self) -> Self {
        Self::new(-self.y, self.x)
    }

    /// 길이 1. 길이가 없으면 `None`
    #[inline]
    pub fn unit(self) -> Option<Self> {
        let length = self.length();
        (length > 1e-6).then(|| self * (1.0 / length))
    }
}

impl Add for Point {
    type Output = Self;
    fn add(self, other: Self) -> Self {
        Self::new(self.x + other.x, self.y + other.y)
    }
}

impl Sub for Point {
    type Output = Self;
    fn sub(self, other: Self) -> Self {
        Self::new(self.x - other.x, self.y - other.y)
    }
}

impl Mul<f32> for Point {
    type Output = Self;
    fn mul(self, k: f32) -> Self {
        Self::new(self.x * k, self.y * k)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Rect {
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
}

impl Rect {
    pub const fn new(x: f32, y: f32, w: f32, h: f32) -> Self {
        Self { x, y, w, h }
    }

    pub fn right(&self) -> f32 {
        self.x + self.w
    }

    pub fn bottom(&self) -> f32 {
        self.y + self.h
    }

    pub fn center(&self) -> Point {
        Point::new(self.x + self.w / 2.0, self.y + self.h / 2.0)
    }

    pub fn grown(&self, by: f32) -> Self {
        Self::new(self.x - by, self.y - by, self.w + by * 2.0, self.h + by * 2.0)
    }

    /// 변만 닿는 것은 겹치지 않은 것으로 본다.
    pub fn overlaps(&self, other: &Self) -> bool {
        self.x < other.right() && self.right() > other.x && self.y < other.bottom() && self.bottom() > other.y
    }
}

/// 가로세로 같은 배율과 옮기기. 돌리기는 그림 하나에만 필요해 여기 없다.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Transform {
    pub scale: f32,
    pub dx: f32,
    pub dy: f32,
}

impl Default for Transform {
    fn default() -> Self {
        Self { scale: 1.0, dx: 0.0, dy: 0.0 }
    }
}

impl Transform {
    /// `center`를 그대로 두고 키운다.
    pub fn around(center: Point, scale: f32) -> Self {
        Self { scale, dx: center.x * (1.0 - scale), dy: center.y * (1.0 - scale) }
    }

    pub fn point(&self, p: Point) -> Point {
        Point::new(p.x * self.scale + self.dx, p.y * self.scale + self.dy)
    }

    pub fn rect(&self, r: Rect) -> Rect {
        Rect::new(r.x * self.scale + self.dx, r.y * self.scale + self.dy, r.w * self.scale, r.h * self.scale)
    }

    /// `inner`를 먼저, 이것을 나중에 적용한 것과 같다.
    pub fn then_inside(&self, inner: Self) -> Self {
        Self {
            scale: self.scale * inner.scale,
            dx: inner.dx * self.scale + self.dx,
            dy: inner.dy * self.scale + self.dy,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scaling_keeps_the_center() {
        let t = Transform::around(Point::new(1080.0, 540.0), 1.05);
        let p = t.point(Point::new(1080.0, 540.0));
        assert!((p.x - 1080.0).abs() < 1e-3 && (p.y - 540.0).abs() < 1e-3);
    }

    #[test]
    fn nested_transforms_apply_inside_out() {
        let outer = Transform { scale: 2.0, dx: 10.0, dy: 0.0 };
        let inner = Transform { scale: 1.0, dx: 5.0, dy: 3.0 };
        let p = Point::new(1.0, 1.0);
        assert_eq!(outer.then_inside(inner).point(p), outer.point(inner.point(p)));
    }
}
