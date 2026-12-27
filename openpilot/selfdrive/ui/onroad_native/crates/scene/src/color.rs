/// 투명도를 곱하지 않은 sRGB 색. 네 값 모두 0 ~ 1.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Rgba {
    pub r: f32,
    pub g: f32,
    pub b: f32,
    pub a: f32,
}

impl Rgba {
    pub const TRANSPARENT: Self = Self { r: 0.0, g: 0.0, b: 0.0, a: 0.0 };

    /// `0xRRGGBB`
    pub const fn hex(rgb: u32) -> Self {
        Self {
            r: ((rgb >> 16) & 0xff) as f32 / 255.0,
            g: ((rgb >> 8) & 0xff) as f32 / 255.0,
            b: (rgb & 0xff) as f32 / 255.0,
            a: 1.0,
        }
    }

    pub const fn alpha(self, a: f32) -> Self {
        Self { a, ..self }
    }

    pub fn faded(self, k: f32) -> Self {
        Self { a: self.a * k, ..self }
    }

    /// 두 색 사이. `k`가 0 이면 이 색, 1 이면 `to`
    pub fn mix(self, to: Self, k: f32) -> Self {
        let at = |a: f32, b: f32| a + (b - a) * k;
        Self { r: at(self.r, to.r), g: at(self.g, to.g), b: at(self.b, to.b), a: at(self.a, to.a) }
    }

    /// 흐린 회색을 밝은 글자 쪽으로 `k`만큼 끌어올린다. 상태색, 표지판 숫자처럼 일부러 검은 색, 이미 밝은 글자는
    /// 그대로 둔다.
    pub fn lift(self, k: f32) -> Self {
        const FAINT: core::ops::Range<f32> = 60.0..200.0;
        let high = self.r.max(self.g).max(self.b) * 255.0;
        let low = self.r.min(self.g).min(self.b) * 255.0;
        if high - low > 30.0 || !FAINT.contains(&high) {
            return self;
        }
        let scale = 1.0 + (FAINT.end - high) / high * k;
        Self { r: self.r * scale, g: self.g * scale, b: self.b * scale, a: self.a }
    }

    /// 반투명 글자는 아래 외곽선이 비쳐 얼룩지므로 어두운 바탕에 얹었을 때와 같은 불투명 색으로 바꾼다.
    pub fn solid(self) -> Self {
        const GROUND: f32 = 12.0 / 255.0;
        if self.a >= 0.99 {
            return self.alpha(1.0);
        }
        let on = |v: f32| v * self.a + GROUND * (1.0 - self.a);
        Self { r: on(self.r), g: on(self.g), b: on(self.b), a: 1.0 }
    }

    /// 이 색 위에 `top`을 얹은 색.
    pub fn under(self, top: Self) -> Self {
        let a = top.a + self.a * (1.0 - top.a);
        if a <= 0.0 {
            return Self::TRANSPARENT;
        }
        let on = |below: f32, above: f32| (above * top.a + below * self.a * (1.0 - top.a)) / a;
        Self { r: on(self.r, top.r), g: on(self.g, top.g), b: on(self.b, top.b), a }
    }

    pub fn premultiplied(self) -> [f32; 4] {
        [self.r * self.a, self.g * self.a, self.b * self.a, self.a]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const IVORY: Rgba = Rgba::hex(0xF7F5F2);
    const CARROT: Rgba = Rgba::hex(0xF0823E);

    #[test]
    fn lifts_only_faint_greys() {
        let (off, sign) = (Rgba::hex(0x6F6A62), Rgba::hex(0x121110));
        for color in [CARROT, IVORY, sign] {
            assert_eq!(color.lift(0.45), color);
        }
        assert!((off.lift(0.45).r * 255.0 - 151.05).abs() < 0.1);
        assert_eq!(off.lift(0.0), off);
    }

    #[test]
    fn stacking_matches_two_blends() {
        let below = CARROT.alpha(0.4);
        let top = IVORY.alpha(0.5);
        let one = below.under(top).premultiplied();
        let two = below.premultiplied().map(|v| v * 0.5);
        let two = [0, 1, 2, 3].map(|i| two[i] + top.premultiplied()[i]);
        for i in 0..4 {
            assert!((one[i] - two[i]).abs() < 1e-6);
        }
    }
}
