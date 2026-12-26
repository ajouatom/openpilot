//! 기존 UI 의 글자를 Pretendard 로 옮긴다. 같은 글자 높이로 같은 줄에 놓는다.

use model::Device;
use scene::{Painter, Point, Rect, Rgba, TextStyle};

use super::Language;
use crate::Ui;

/// 기존 UI 의 글꼴 하나를 Pretendard 로 바꾸는 값. 모두 줄 높이가 1 일 때다.
struct Face {
    /// 로마자의 높이가 같아지는 글자 크기
    size: f32,
    baseline: f32,
}

/// Pretendard 의 로마자 높이
const CAP: f32 = 1448.0 / 2048.0;
/// Inter 는 줄 높이가 글자 크기의 3408 / 2816 이다.
const INTER: Face = Face { size: (2048.0 / 2816.0) / (3408.0 / 2816.0) / CAP, baseline: 2728.0 / 3408.0 };
/// KaiGen Gothic 은 줄 높이가 글자 크기와 같다. 굵기가 하나뿐이다.
const KAIGEN: Face = Face { size: 1.0, baseline: 0.88 };
const KAIGEN_WEIGHT: u16 = 700;

/// `system/ui/lib/application.py` `FONT_SCALE`
pub(super) fn line_height(device: Device, size: f32) -> f32 {
    size * if device == Device::C3 { 1.242 } else { 1.16 }
}

pub(super) struct Line<'a> {
    pub text: &'a str,
    /// 기존 UI 에 적힌 글자 크기
    pub size: f32,
    /// 로마자 글꼴의 굵기
    pub weight: u16,
    pub color: Rgba,
}

impl Line<'_> {
    /// `area`의 왼쪽 위에서 시작한다. 넘치면 글자를 줄인다.
    pub fn draw_left(&self, ui: &Ui<'_>, language: Language, area: Rect, p: &mut Painter<'_>) {
        self.draw(ui, language, area, 0.0, p);
    }

    /// `area` 위쪽에 가로로 가운데 맞춘다. 넘치면 글자를 줄인다.
    pub fn draw_centered(&self, ui: &Ui<'_>, language: Language, area: Rect, p: &mut Painter<'_>) {
        self.draw(ui, language, area, 0.5, p);
    }

    fn draw(&self, ui: &Ui<'_>, language: Language, area: Rect, align: f32, p: &mut Painter<'_>) {
        let hangul =
            |c| matches!(c, '\u{1100}'..='\u{11ff}' | '\u{3130}'..='\u{318f}' | '\u{ac00}'..='\u{d7a3}');
        let wide = language.uses_wide_font() || self.text.contains(hangul);
        let (face, weight) = if wide { (KAIGEN, KAIGEN_WEIGHT) } else { (INTER, self.weight) };
        let line = line_height(ui.device, self.size);
        let run = ui.fonts.shape(self.text, weight);
        let wanted = line * face.size;
        let size = wanted.min(area.w / run.width.max(0.01));
        // 줄인 글자도 줄의 가운데에 남는다.
        let baseline = area.y + line * face.baseline - (wanted - size) * CAP / 2.0;
        let at = Point::new(area.x + (area.w - run.width * size) * align, baseline);
        p.text(weight, &TextStyle { size, color: self.color, under: None }, |put| put(&run, at));
    }
}
