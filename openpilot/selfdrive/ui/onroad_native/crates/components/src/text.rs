//! 글자. 카메라 위에서도 읽히도록 얇은 어두운 외곽선과 옅은 그림자를 함께 그린다.
//! 뒤에 판을 깔지 않으므로 카메라 영상이 가려지지 않는다.

use model::Device;
use scene::{Painter, Point, Rgba, TextStyle, Under};

use crate::tokens::{ambient, color, font::weight, outline, shadow};
use crate::{Ui, lerp};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Align {
    #[default]
    Left,
    Center,
    Right,
}

/// 글자 한 줄의 모양새.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Look {
    pub size: f32,
    pub weight: u16,
    pub color: Rgba,
    pub align: Align,
    pub alpha: f32,
    /// 이보다 길면 끝을 `…`로 줄인다
    pub max_width: f32,
    /// 숫자 칸 사이. 음수면 좁힌다
    pub tracking: f32,
}

impl Look {
    /// 보조 글자
    pub fn text(size: f32, color: Rgba) -> Self {
        let align = Align::Left;
        Self { size, weight: weight::TEXT, color, align, alpha: 1.0, max_width: f32::INFINITY, tracking: 0.0 }
    }

    /// 한눈에 볼 값
    pub fn value(size: f32, color: Rgba) -> Self {
        Self { weight: weight::VALUE, ..Self::text(size, color) }
    }

    /// 값 앞의 작은 이름표
    pub fn label(size: f32, color: Rgba) -> Self {
        Self { weight: weight::LABEL, ..Self::text(size, color) }
    }

    pub fn centered(self) -> Self {
        Self { align: Align::Center, ..self }
    }

    pub fn right(self) -> Self {
        Self { align: Align::Right, ..self }
    }

    pub fn faded(self, alpha: f32) -> Self {
        Self { alpha, ..self }
    }

    pub fn within(self, max_width: f32) -> Self {
        Self { max_width, ..self }
    }

    pub fn tracking(self, tracking: f32) -> Self {
        Self { tracking, ..self }
    }

    fn left_of(&self, x: f32, width: f32) -> f32 {
        match self.align {
            Align::Left => x,
            Align::Center => x - width / 2.0,
            Align::Right => x - width,
        }
    }
}

impl Ui<'_> {
    pub fn text_width(&self, text: &str, size: f32, weight: u16) -> f32 {
        self.fonts.width(text, size, weight)
    }

    /// 숫자 한 칸의 폭. 모든 숫자를 이 칸 가운데에 그리므로 값이 바뀌어도 옆이 밀리지 않는다.
    pub fn digit_width(&self, size: f32, weight: u16) -> f32 {
        const DIGITS: [&str; 10] = ["0", "1", "2", "3", "4", "5", "6", "7", "8", "9"];
        DIGITS.iter().map(|digit| self.text_width(digit, size, weight)).fold(0.0, f32::max)
    }

    fn cell(&self, letter: &str, size: f32, weight: u16) -> f32 {
        match letter.as_bytes() {
            [b'0'..=b'9'] => self.digit_width(size, weight),
            _ => self.text_width(letter, size, weight),
        }
    }

    pub fn number_width(&self, text: &str, size: f32, weight: u16) -> f32 {
        letters(text).map(|letter| self.cell(letter, size, weight)).sum()
    }

    /// 외곽선 한쪽 두께. 뒤가 하얄수록 조금 두껍다.
    pub fn outline_width(&self, size: f32) -> f32 {
        let (ratio, min, max) = match self.device {
            Device::C3 => (outline::c3::RATIO, outline::c3::MIN, outline::c3::MAX),
            Device::C4 => (outline::c4::RATIO, outline::c4::MIN, outline::c4::MAX),
        };
        (size * ratio).clamp(min, max) * lerp(1.0, ambient::OUTLINE_GROW, self.ambient.glare)
    }

    /// 외곽선 색. 뒤가 하얄수록 진하다. 보통은 `outline::ALPHA`를 준다.
    pub fn outline_color(&self, alpha: f32) -> Rgba {
        color::SCRIM.alpha(lerp(alpha, alpha.max(ambient::OUTLINE_ALPHA), self.ambient.glare))
    }

    /// 글자와 그림 아래에 까는 외곽선과 그림자. `size`는 글자 크기다.
    pub fn under(&self, size: f32) -> Under {
        let (min, max) = match self.device {
            Device::C3 => (shadow::c3::MIN, shadow::c3::MAX),
            Device::C4 => (shadow::c4::MIN, shadow::c4::MAX),
        };
        let drop = (size * shadow::RATIO).clamp(min, max);
        let outline_alpha = self.outline_color(outline::ALPHA).a;
        Under {
            color: color::SCRIM,
            outline: self.outline_width(size),
            outline_alpha,
            // 그림자는 외곽선이 드리우는 것이라 외곽선만큼 옅다.
            shadow_alpha: lerp(shadow::ALPHA, ambient::SHADOW_ALPHA, self.ambient.glare) * outline_alpha,
            shadow_shift: Point::new(drop * shadow::SHIFT_X, drop),
            shadow_sigma: drop * shadow::BLUR / 2.0,
        }
    }

    fn style(&self, look: &Look) -> TextStyle {
        // 반투명 글자는 아래 외곽선이 비쳐 얼룩지므로 같은 밝기의 불투명 색으로 바꾼다.
        TextStyle { size: look.size, color: self.ink(look.color.solid()), under: Some(self.under(look.size)) }
    }

    /// 글자 한 줄. `y`는 기준선이다. 그린 폭을 돌려준다.
    pub fn text(&self, p: &mut Painter<'_>, text: &str, x: f32, y: f32, look: Look) -> f32 {
        let shortened;
        let text = match self.shorten(text, &look) {
            Some(short) => {
                shortened = short;
                &shortened
            }
            None => text,
        };
        let run = self.fonts.shape(text, look.weight);
        let width = run.width * look.size;
        let left = look.left_of(x, width);
        p.faded(look.alpha).text(look.weight, &self.style(&look), |put| put(&run, Point::new(left, y)));
        width
    }

    /// 자리가 고정된 숫자. 숫자마다 같은 폭의 칸을 쓴다.
    pub fn number(&self, p: &mut Painter<'_>, text: &str, x: f32, y: f32, look: Look) -> f32 {
        let Look { size, weight, tracking, .. } = look;
        let width =
            letters(text).map(|letter| self.cell(letter, size, weight) + tracking).sum::<f32>() - tracking;
        let mut left = look.left_of(x, width);
        p.faded(look.alpha).text(weight, &self.style(&look), |put| {
            for letter in letters(text) {
                let cell = self.cell(letter, size, weight);
                let run = self.fonts.shape(letter, weight);
                put(&run, Point::new(left + (cell - run.width * size) / 2.0, y));
                left += cell + tracking;
            }
        });
        width
    }

    /// 외곽선 없이 도형 안에 꽉 차게 놓는 숫자(표지판). 실제 글자 모양의 가운데를 맞춘다.
    pub fn fitted_number(&self, p: &mut Painter<'_>, text: &str, center: Point, fit: FittedNumber) {
        let run = self.fonts.shape(text, weight::VALUE);
        let size = (fit.max_width / run.width.max(0.01)).min(fit.max_size) * fit.scale;
        let ink = self.fonts.ink_bounds(&run);
        let at = Point::new(
            center.x - (ink.left + ink.right) / 2.0 * size,
            center.y - (ink.top + ink.bottom) / 2.0 * size,
        );
        p.text(weight::VALUE, &TextStyle { size, color: fit.color, under: None }, |put| put(&run, at));
    }

    fn shorten(&self, text: &str, look: &Look) -> Option<String> {
        let width = |text: &str| self.text_width(text, look.size, look.weight);
        if look.max_width.is_infinite() || width(text) <= look.max_width {
            return None;
        }
        let ends: Vec<usize> = text.char_indices().map(|(at, _)| at).collect();
        let short = |count: usize| format!("{}…", text[..ends[count]].trim_end());
        let fitting = (1..ends.len()).rev().map(short).find(|text| width(text) <= look.max_width);
        Some(fitting.unwrap_or_else(|| "…".into()))
    }

    /// 말줄임 대신 먼저 글자를 줄이고, 그래도 길면 두 줄로 나눈다. 크기와 줄들을 준다.
    pub fn fit_lines<'t>(
        &self,
        text: &'t str,
        max_width: f32,
        size: f32,
        min_size: f32,
    ) -> (f32, FittedLines<'t>) {
        let unit = self.text_width(text, 1.0, weight::VALUE);
        let mut fitted = size;
        while fitted >= min_size {
            if unit * fitted <= max_width {
                return (fitted, FittedLines { first: text, second: None });
            }
            fitted -= 2.0;
        }
        let wider = |(a, b): (&str, &str)| {
            self.text_width(a, 1.0, weight::VALUE).max(self.text_width(b, 1.0, weight::VALUE))
        };
        let halves = text.match_indices(' ').map(|(at, _)| (&text[..at], &text[at + 1..]));
        let best = halves.min_by(|a, b| wider(*a).total_cmp(&wider(*b)));
        let (first, second) = best.map_or((text, None), |(a, b)| (a, Some(b)));
        (min_size, FittedLines { first, second })
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FittedNumber {
    pub max_width: f32,
    pub max_size: f32,
    pub scale: f32,
    pub color: Rgba,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FittedLines<'t> {
    pub first: &'t str,
    pub second: Option<&'t str>,
}

impl<'t> FittedLines<'t> {
    pub fn iter(&self) -> impl Iterator<Item = &'t str> {
        core::iter::once(self.first).chain(self.second)
    }
}

fn letters(text: &str) -> impl Iterator<Item = &str> {
    text.char_indices().map(|(at, c)| &text[at..at + c.len_utf8()])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::testing::{fonts, ui};
    use model::UiSnapshot;
    use scene::{Item, Scene};

    #[test]
    fn numbers_keep_their_width_and_place() {
        let (now, fonts) = (UiSnapshot::default(), fonts());
        let ui = ui(&now, Device::C3, 0.0, &fonts);
        let width = |text| ui.number_width(text, 100.0, weight::VALUE);
        assert_eq!(width("111"), width("888"));
        let mut scene = Scene::default();
        let drawn = ui.number(
            &mut Painter::new(&mut scene),
            "11",
            50.0,
            0.0,
            Look::value(100.0, color::text::PRIMARY),
        );
        assert_eq!(drawn, width("11"));
    }

    #[test]
    fn long_text_is_shortened_to_fit() {
        let (now, fonts) = (UiSnapshot::default(), fonts());
        let ui = ui(&now, Device::C3, 0.0, &fonts);
        let mut scene = Scene::default();
        let look = Look::text(40.0, color::text::PRIMARY).within(200.0);
        let width =
            ui.text(&mut Painter::new(&mut scene), "아주 길어서 다 들어가지 않는 길 이름", 0.0, 0.0, look);
        assert!(width <= 200.0 && width > 150.0);
        assert!(matches!(&scene.items[..], [Item::Text(_)]));
    }

    #[test]
    fn two_lines_split_evenly() {
        let (now, fonts) = (UiSnapshot::default(), fonts());
        let ui = ui(&now, Device::C4, 0.0, &fonts);
        let (size, lines) = ui.fit_lines("전방 주시가 필요합니다 핸들을 잡으세요", 240.0, 42.0, 34.0);
        assert_eq!((size, lines.second.is_some()), (34.0, true));
        let (size, lines) = ui.fit_lines("짧은 말", 240.0, 42.0, 34.0);
        assert_eq!((size, lines.second), (42.0, None));
    }
}
