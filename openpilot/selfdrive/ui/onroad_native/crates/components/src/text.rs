//! 글자. 카메라 위에서도 읽히도록 얇은 어두운 외곽선과 둘레로 번지는 음영을 함께 그린다.
//! 알림 카드와 작은 위험 값을 빼면 뒤에 판을 깔지 않으므로 카메라 영상이 가려지지 않는다.

use arrayvec::{ArrayString, ArrayVec};
use model::Device;
use scene::{InkBounds, Painter, Point, Rect, Rgba, TextStyle, Under};

use crate::tokens::{ambient, badge, color, font::weight, outline, shadow};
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
    /// 세 자리의 첫 1 은 칸이 아니라 제 폭만 쓴다. 100 에서 1 이 떨어져 보이지 않는다
    pub snug: bool,
    /// 외곽선과 그림자를 뺀다. 이미 어두운 판 위에 있는 글자다
    pub plain: bool,
}

impl Look {
    /// 보조 글자
    pub fn text(size: f32, color: Rgba) -> Self {
        let align = Align::Left;
        Self {
            size,
            weight: weight::TEXT,
            color,
            align,
            alpha: 1.0,
            max_width: f32::INFINITY,
            tracking: 0.0,
            snug: false,
            plain: false,
        }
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

    pub fn snug(self) -> Self {
        Self { snug: true, ..self }
    }

    pub fn plain(self) -> Self {
        Self { plain: true, ..self }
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
        let mut known = self.digits.borrow_mut();
        let unit = known.iter().find(|(of, _)| *of == weight).map(|(_, unit)| *unit).unwrap_or_else(|| {
            let unit = DIGITS.iter().map(|digit| self.text_width(digit, 1.0, weight)).fold(0.0, f32::max);
            let _ = known.try_push((weight, unit));
            unit
        });
        unit * size
    }

    /// 글자 하나가 차지하는 칸의 폭. `width`는 그 글자의 폭이다.
    fn cell(&self, letter: &str, size: f32, weight: u16, width: impl FnOnce() -> f32) -> f32 {
        match letter.as_bytes() {
            [b'0'..=b'9'] => self.digit_width(size, weight),
            _ => width(),
        }
    }

    /// 이어 쓴 글의 폭. 숫자만 한 칸씩 잡아 값이 바뀌어도 폭이 같다.
    pub fn steady_width(&self, text: &str, size: f32, weight: u16) -> f32 {
        let digits = letters(text).filter(|letter| letter.as_bytes()[0].is_ascii_digit());
        let spare = digits.map(|digit| self.digit_width(size, weight) - self.text_width(digit, size, weight));
        self.text_width(text, size, weight) + spare.sum::<f32>()
    }

    pub fn number_width(&self, text: &str, size: f32, weight: u16) -> f32 {
        let width = |letter| self.cell(letter, size, weight, || self.text_width(letter, size, weight));
        letters(text).map(width).sum()
    }

    /// [`Look::snug`]로 적은 숫자의 폭.
    pub fn snug_width(&self, text: &str, size: f32, weight: u16) -> f32 {
        let spare = match is_snug(text) {
            true => self.digit_width(size, weight) - self.text_width("1", size, weight),
            false => 0.0,
        };
        self.number_width(text, size, weight) - spare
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
        let most = match self.device {
            Device::C3 => shadow::c3::MAX,
            Device::C4 => shadow::c4::MAX,
        };
        let outline_alpha = self.outline_color(outline::ALPHA).a;
        Under {
            color: color::SCRIM,
            outline: self.outline_width(size),
            outline_alpha,
            // 번지는 음영은 외곽선이 드리우는 것이라 외곽선만큼 옅다.
            shadow_alpha: lerp(shadow::ALPHA, ambient::SHADOW_ALPHA, self.ambient.glare) * outline_alpha,
            // 한쪽으로 떨어뜨리면 글자 모양이 두 겹으로 보인다.
            shadow_shift: Point::default(),
            shadow_sigma: (size * shadow::RATIO).min(most),
        }
    }

    fn style(&self, look: &Look) -> TextStyle {
        // 반투명 글자는 아래 외곽선이 비쳐 얼룩지므로 같은 밝기의 불투명 색으로 바꾼다.
        let under = (!look.plain).then(|| self.under(look.size));
        TextStyle { size: look.size, color: self.ink(look.color.solid()), under }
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
        let snug = look.snug && is_snug(text);
        let cells: ArrayVec<_, MAX_CELLS> = letters(text)
            .take(MAX_CELLS)
            .enumerate()
            .map(|(at, letter)| {
                let run = self.fonts.shape(letter, weight);
                let own = run.width * size;
                let cell = if snug && at == 0 { own } else { self.cell(letter, size, weight, || own) };
                (run, cell)
            })
            .collect();
        let width = cells.iter().map(|(_, cell)| cell + tracking).sum::<f32>() - tracking;
        let mut left = look.left_of(x, width);
        p.faded(look.alpha).text(weight, &self.style(&look), |put| {
            for (run, cell) in &cells {
                put(run, Point::new(left + (cell - run.width * size) / 2.0, y));
                left += cell + tracking;
            }
        });
        width
    }

    /// 작은 글자로 위험을 알릴 때. 빨간 글자는 카메라 위에서 흐려지므로 빨간 판에 밝은 글자로 적는다.
    /// 글자를 조금 줄여 판까지 원래 글자 자리에 들어가고, `x`는 판의 끝이다. `look`의 색은 쓰지 않는다. 판의 폭을 돌려준다.
    pub fn badge(&self, p: &mut Painter<'_>, text: &str, x: f32, y: f32, look: Look) -> f32 {
        let size = (look.size * badge::SCALE).round();
        let pad = size * badge::PAD_X;
        let max_width = look.max_width - pad * 2.0;
        let width = self.text_width(text, size, look.weight).min(max_width) + pad * 2.0;
        let left = look.left_of(x, width);
        let plate = Rect::new(left, y - size * badge::RISE, width, size * (badge::RISE + badge::DROP));
        let mut p = p.faded(look.alpha);
        p.fill_rounded(plate, size * badge::RADIUS, badge::BODY.alpha(badge::ALPHA));
        let (color, align) = (badge::INK, Align::Left);
        let look = Look { size, color, align, alpha: 1.0, max_width, ..look };
        self.text(&mut p, text, left + pad, y, look.plain());
        width
    }

    /// 외곽선 없이 도형 안에 꽉 차게 놓는 숫자(표지판). 실제 글자 모양의 가운데를 맞춘다.
    pub fn fitted_number(&self, p: &mut Painter<'_>, text: &str, center: Point, fit: FittedNumber) {
        let run = self.fonts.shape(text, weight::VALUE);
        let size = (fit.max_width / run.width.max(0.01)).min(fit.max_size);
        let ink = fit.ink;
        let at = Point::new(
            center.x - (ink.left + ink.right) / 2.0 * size,
            center.y - (ink.top + ink.bottom) / 2.0 * size,
        );
        p.text(weight::VALUE, &TextStyle { size, color: fit.color, under: None }, |put| put(&run, at));
    }

    /// [`Self::fitted_number`]가 쓰는, 숫자가 실제로 칠해지는 범위. 글자 모양을 다시 읽으므로 기억해 두고 쓴다.
    pub fn number_ink(&self, text: &str) -> InkBounds {
        self.fonts.ink_bounds(&self.fonts.shape(text, weight::VALUE))
    }

    pub(crate) fn shorten(&self, text: &str, look: &Look) -> Option<Shortened> {
        let width = |text: &str| self.text_width(text, look.size, look.weight);
        // 폭에 꼭 맞춘 글자가 소수점 끝자리 때문에 잘리지 않게 한다.
        if look.max_width.is_infinite() || width(text) <= look.max_width + 0.1 {
            return None;
        }
        let room = look.max_width - width("…");
        let ends: ArrayVec<usize, LONGEST> =
            text.char_indices().map(|(at, _)| at).skip(1).take(LONGEST).collect();
        let fitting = ends.partition_point(|end| width(text[..*end].trim_end()) <= room);
        let end = fitting.checked_sub(1).map_or(0, |last| ends[last]);
        let mut out = Shortened::new();
        out.push_str(text[..end].trim_end());
        out.push('…');
        Some(out)
    }

    /// 말줄임 대신 글자를 `min_size`까지 줄이고, 그래도 길면 두 줄로 나눈다. 두 줄로도 길면 들어갈 때까지 줄인다.
    /// 줄바꿈이 적힌 글은 거기서 나눈다. 크기와 줄들을 준다. `look`의 크기와 폭에 맞춘다.
    pub fn fit_lines<'t>(&self, text: &'t str, look: &Look, min_size: f32) -> (f32, FittedLines<'t>) {
        let text = text.trim_end();
        let unit = |text: &str| self.text_width(text, 1.0, look.weight).max(1e-3);
        let fitted = look.max_width / unit(text);
        let written = text.find('\n');
        if fitted >= min_size && written.is_none() {
            // 몇 글자가 바뀔 때마다 크기가 떨리지 않게 두 칸씩 줄인다.
            let size = look.size - ((look.size - fitted).max(0.0) / 2.0).ceil() * 2.0;
            return (size.max(min_size), FittedLines { first: text, second: None });
        }
        let split = |cuts: &mut dyn Iterator<Item = (usize, usize)>| {
            cuts.map(|(end, start)| (&text[..end], &text[start..]))
                .map(|(a, b)| (unit(a).max(unit(b)), a, b))
                .min_by(|a, b| a.0.total_cmp(&b.0))
        };
        let words = match written {
            Some(at) => split(&mut [(at, at + 1)].into_iter()),
            // 쌍점으로 시작하는 줄은 만들지 않는다.
            None => {
                let spaces = text.match_indices(' ').filter(|(at, _)| !text[at + 1..].starts_with(':'));
                split(&mut spaces.map(|(at, _)| (at, at + 1)))
            }
        };
        // 낱말을 쪼개느니 글자를 더 줄인다. 글자 사이에서 나눠도 되는 말만 그렇게 한다.
        let readable = |(wide, ..): &(f32, &str, &str)| look.max_width / wide >= min_size * WORD_SHRINK;
        let best = words.filter(readable).or_else(|| split(&mut breaks(text).map(|at| (at, at)))).or(words);
        let Some((wide, first, second)) = best else {
            return (fitted, FittedLines { first: text, second: None });
        };
        (
            min_size.min(look.max_width / wide),
            FittedLines { first: first.trim_end(), second: Some(second.trim_start()) },
        )
    }
}

/// 숫자 한 줄의 글자 수. 화면에 나오는 값은 이보다 훨씬 짧다.
const MAX_CELLS: usize = 24;

/// 낱말을 지키려고 가장 작은 크기에서 더 줄여도 되는 정도
const WORD_SHRINK: f32 = 0.75;

/// 줄일 때 살펴보는 글자 수. 어느 화면에도 이보다 긴 줄은 들어가지 않는다.
const LONGEST: usize = 160;
/// 줄인 글. 글자마다 4 바이트까지 쓰고 `…`가 붙는다
type Shortened = ArrayString<{ LONGEST * 4 + 4 }>;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FittedNumber {
    pub max_width: f32,
    pub max_size: f32,
    pub color: Rgba,
    pub ink: InkBounds,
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

/// 띄어쓰기 없이도 줄을 바꿀 수 있는 곳. 한글·한자·가나·태국 글자 옆뿐이고, 영어 낱말은 쪼개지 않는다. 앞 글자에 붙는 부호와 닫는 문장부호 앞, 뒤 글자에 붙는 모음 뒤는 뺀다.
fn breaks(text: &str) -> impl Iterator<Item = usize> {
    let loose = |c: char| matches!(c, '\u{0e00}'..='\u{0e7f}' | '\u{1100}'..='\u{11ff}' | '\u{2e80}'..);
    let sticks_back = |c: char| matches!(c, '\u{0e30}'..='\u{0e3a}' | '\u{0e45}'..='\u{0e4e}' | '。' | '、' | '，' | '！' | '？' | '.' | ',' | '!' | '?' | ')' | 'ー' | 'っ' | 'ゃ' | 'ゅ' | 'ょ');
    let sticks_forward = |c: char| matches!(c, '\u{0e40}'..='\u{0e44}' | '(');
    let pairs = text.char_indices().zip(text.char_indices().skip(1));
    pairs.filter_map(move |((_, before), (at, after))| {
        ((loose(before) || loose(after)) && !sticks_forward(before) && !sticks_back(after)).then_some(at)
    })
}

/// 1 로 시작하는 세 자리 숫자인지.
fn is_snug(text: &str) -> bool {
    text.len() == 3 && text.starts_with('1')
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
    fn only_the_leading_one_of_three_digits_is_snug() {
        let (now, fonts) = (UiSnapshot::default(), fonts());
        let ui = ui(&now, Device::C3, 0.0, &fonts);
        let snug = |text| ui.snug_width(text, 100.0, weight::VALUE);
        assert_eq!(snug("11"), snug("88"));
        assert_eq!(snug("111"), snug("188"));
        assert!(snug("188") < snug("288"));
        let mut scene = Scene::default();
        let look = Look::value(100.0, color::text::PRIMARY).snug();
        let drawn = ui.number(&mut Painter::new(&mut scene), "108", 50.0, 0.0, look);
        assert!((drawn - snug("108")).abs() < 0.01, "{drawn}");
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
    fn fitted_lines_always_fit_and_lose_nothing() {
        let (now, fonts) = (UiSnapshot::default(), fonts());
        let ui = ui(&now, Device::C4, 0.0, &fonts);
        let look = Look::value(50.0, color::text::PRIMARY).within(230.0);
        for text in [
            "すぐに手動介入してください",
            "Reprenez immédiatement le contrôle",
            "가나다라마바사아자차카타파하 가",
            "liveParameters, liveCalibration, longitudinalPlan, driverMonitoringState",
        ] {
            let (size, lines) = ui.fit_lines(text, &look, 36.0);
            let joined: String = lines.iter().collect();
            assert_eq!(joined.replace(' ', ""), text.replace(' ', ""));
            for line in lines.iter() {
                assert_eq!(ui.shorten(line, &Look { size, ..look }), None, "{line}");
            }
        }
        let (_, lines) = ui.fit_lines("SOFORT DIE KONTROLLE ÜBERNEHMEN", &look, 24.0);
        assert_eq!(lines.first, "SOFORT DIE KONTROLLE");
        let (_, lines) = ui.fit_lines("교정 중:\n45%", &look, 36.0);
        assert_eq!((lines.first, lines.second), ("교정 중:", Some("45%")));
        let (_, lines) = ui.fit_lines("보정이 틀어졌습니다 : 기기를 다시 붙이세요", &look, 36.0);
        assert_eq!(lines.second, Some("기기를 다시 붙이세요"));
        assert_eq!(breaks("ก็เป").collect::<Vec<_>>(), ["ก็".len()]);
        assert_eq!(breaks("liveTracks").next(), None);
    }

    #[test]
    fn two_lines_split_evenly() {
        let (now, fonts) = (UiSnapshot::default(), fonts());
        let ui = ui(&now, Device::C4, 0.0, &fonts);
        let look = Look::value(42.0, color::text::PRIMARY).within(240.0);
        let (size, lines) = ui.fit_lines("전방 주시가 필요합니다 핸들을 잡으세요", &look, 34.0);
        assert!(size <= 34.0 && lines.second.is_some());
        let (size, lines) = ui.fit_lines("짧은 말", &look, 34.0);
        assert_eq!((size, lines.second), (42.0, None));
    }
}
