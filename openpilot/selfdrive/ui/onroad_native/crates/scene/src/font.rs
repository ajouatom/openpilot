use core::cell::RefCell;
use core::fmt;
use core::hash::{BuildHasherDefault, Hasher};
use std::collections::HashMap;
use std::path::PathBuf;
use std::rc::Rc;
use std::sync::mpsc::{self, Receiver, Sender};
use std::thread;

use skrifa::MetadataProvider;
use skrifa::instance::{LocationRef, Size};
use swash::scale::ScaleContext;
use swash::shape::ShapeContext;
use swash::text::Script;
use swash::{CacheKey, FontRef};

#[derive(Debug)]
pub enum FontError {
    /// 글꼴 파일이 아니거나 깨졌다
    Unreadable,
}

impl fmt::Display for FontError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("글꼴을 읽을 수 없습니다")
    }
}

impl std::error::Error for FontError {}

/// 모양이 정해진 글자. 자리는 글자 크기를 1 로 본 값이다.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GlyphRef {
    pub font: u8,
    pub id: u16,
    pub x: f32,
    pub y: f32,
}

/// 한 줄의 글자. 크기가 달라도 다시 셈하지 않고 곱해서 쓴다.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Run {
    pub weight: u16,
    pub width: f32,
    pub glyphs: Vec<GlyphRef>,
}

/// 실제로 칠해지는 범위. 기준선 왼쪽 끝이 원점이고 위가 음수다.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct InkBounds {
    pub left: f32,
    pub top: f32,
    pub right: f32,
    pub bottom: f32,
}

struct Face {
    data: Vec<u8>,
    offset: u32,
    key: CacheKey,
}

impl Face {
    fn parse(data: Vec<u8>) -> Result<Self, FontError> {
        let font = FontRef::from_index(&data, 0).ok_or(FontError::Unreadable)?;
        let (offset, key) = (font.offset, font.key);
        Ok(Self { data, offset, key })
    }

    fn font(&self) -> FontRef<'_> {
        FontRef { data: &self.data, offset: self.offset, key: self.key }
    }

    /// 굵기 때문에 늘어난 글자 폭(글자 크기 1 기준).
    ///
    /// swash 는 HVAR 표만 보는데 Pretendard 에는 그 표가 없어 모든 굵기가 같은 폭으로 나온다.
    fn widening(&self, weight: u16) -> impl Fn(u16) -> f32 {
        let font = skrifa::FontRef::from_index(&self.data, 0).ok();
        let pair = font.map(|font| {
            let location = font.axes().location([("wght", weight as f32)]);
            (font, location)
        });
        move |id| {
            let Some((font, location)) = &pair else { return 0.0 };
            let advance = |at: LocationRef<'_>| {
                font.glyph_metrics(Size::new(1.0), at)
                    .advance_width(skrifa::GlyphId::new(id.into()))
                    .unwrap_or(0.0)
            };
            advance(location.into()) - advance(LocationRef::default())
        }
    }
}

/// 이보다 많은 문장을 기억하면 비운다. 화면 문구는 보통 수백 개다.
const MAX_RUNS: usize = 2048;

type Runs = HashMap<Box<str>, Rc<Run>, BuildHasherDefault<TextHasher>>;

struct Shaped {
    shaper: ShapeContext,
    scaler: ScaleContext,
    /// 굵기마다의 문장. 굵기는 몇 가지뿐이라 차례로 찾는다
    runs: Vec<(u16, Runs)>,
    count: usize,
    /// 다른 스레드가 순서대로 읽어 보내는 대신 쓸 글꼴. 없는 글자가 나올 때 꺼낸다
    waiting: Receiver<Face>,
}

impl Shaped {
    fn find(&self, text: &str, weight: u16) -> Option<Rc<Run>> {
        self.runs.iter().find(|runs| runs.0 == weight)?.1.get(text).cloned()
    }

    fn keep(&mut self, text: &str, weight: u16, run: Rc<Run>) {
        self.count += 1;
        let at = self.runs.iter().position(|runs| runs.0 == weight).unwrap_or_else(|| {
            self.runs.push((weight, Runs::default()));
            self.runs.len() - 1
        });
        self.runs[at].1.insert(text.into(), run);
    }
}

/// 한 프레임에 수백 번 찾으므로 표준 해시보다 가벼운 것을 쓴다. 담는 수가 정해져 있어 겹쳐도 조금 느릴 뿐이다.
#[derive(Default)]
struct TextHasher(u64);

impl TextHasher {
    fn add(&mut self, value: u64) {
        self.0 = (self.0.rotate_left(5) ^ value).wrapping_mul(0x517c_c1b7_2722_0a95);
    }
}

impl Hasher for TextHasher {
    fn write(&mut self, bytes: &[u8]) {
        let (words, rest) = bytes.as_chunks();
        words.iter().for_each(|word| self.add(u64::from_le_bytes(*word)));
        rest.iter().for_each(|byte| self.add(u64::from(*byte)));
    }

    fn write_u8(&mut self, value: u8) {
        self.add(u64::from(value));
    }

    /// 곱셈은 위쪽 비트에만 고루 섞이므로 아래쪽으로 옮긴다.
    fn finish(&self) -> u64 {
        self.0 ^ (self.0 >> 32)
    }
}

/// 글꼴과 글자 폭. 한 스레드에서만 쓴다.
pub struct Fonts {
    faces: RefCell<Vec<Rc<Face>>>,
    shaped: RefCell<Shaped>,
    /// 대신 쓸 글꼴 없이 열었다. 없는 글자는 빈 네모를 늘어놓는 대신 뺀다
    alone: bool,
}

impl Fonts {
    /// `fallbacks`는 앞 글꼴에 없는 글자를 찾을 파일이다. 읽지 못하는 파일은 건너뛴다. 하나도 주지 않으면(브라우저)
    /// 없는 글자는 그리지 않는다.
    pub fn new(primary: Vec<u8>, fallbacks: Vec<PathBuf>) -> Result<Self, FontError> {
        let primary = Face::parse(primary)?;
        Ok(Self {
            alone: fallbacks.is_empty(),
            faces: RefCell::new(vec![Rc::new(primary)]),
            shaped: RefCell::new(Shaped {
                shaper: ShapeContext::new(),
                scaler: ScaleContext::new(),
                runs: Vec::new(),
                count: 0,
                waiting: read_ahead(fallbacks),
            }),
        })
    }

    /// 글자 모양을 정한다. 같은 문장은 기억해 둔 것을 준다.
    pub fn shape(&self, text: &str, weight: u16) -> Rc<Run> {
        let known = self.shaped.borrow().find(text, weight);
        if let Some(run) = known {
            return run;
        }
        let run = Rc::new(self.shape_new(text, weight));
        let mut shaped = self.shaped.borrow_mut();
        if shaped.count >= MAX_RUNS {
            shaped.runs.clear();
            shaped.count = 0;
        }
        shaped.keep(text, weight, run.clone());
        run
    }

    pub fn width(&self, text: &str, size: f32, weight: u16) -> f32 {
        self.shape(text, weight).width * size
    }

    fn shape_new(&self, text: &str, weight: u16) -> Run {
        let mut run = Run { weight, ..Run::default() };
        let mut rest = text;
        while let Some(first) = rest.chars().next() {
            let face = self.face_for(first);
            let end =
                rest.char_indices().find(|(_, c)| self.face_for(*c) != face).map_or(rest.len(), |(at, _)| at);
            let (part, next) = rest.split_at(end.max(first.len_utf8()));
            self.shape_part(&mut run, part, face);
            rest = next;
        }
        run
    }

    fn shape_part(&self, run: &mut Run, text: &str, face: u8) {
        let faces = self.faces.borrow();
        let widening = faces[face as usize].widening(run.weight);
        let font = faces[face as usize].font();
        let has_table = font.table(swash::tag_from_bytes(b"HVAR")).is_some();
        let unit = 1.0 / font.metrics(&[]).units_per_em as f32;
        let mut shaped = self.shaped.borrow_mut();
        let mut shaper = shaped
            .shaper
            .builder(font)
            .script(script_of(text))
            .size(1.0 / unit)
            .variations(&[("wght", run.weight as f32)])
            .build();
        shaper.add_str(text);
        shaper.shape_with(|cluster| {
            for glyph in cluster.glyphs.iter().filter(|glyph| glyph.id != 0 || !self.alone) {
                run.glyphs.push(GlyphRef {
                    font: face,
                    id: glyph.id,
                    x: run.width + glyph.x * unit,
                    y: -glyph.y * unit,
                });
                run.width += glyph.advance * unit + if has_table { 0.0 } else { widening(glyph.id) };
            }
        });
    }

    /// 이 글자가 있는 첫 글꼴. 어디에도 없으면 첫 글꼴의 빈 네모를 쓴다.
    fn face_for(&self, c: char) -> u8 {
        loop {
            let found = self.faces.borrow().iter().position(|face| face.font().charmap().map(c) != 0);
            if let Some(face) = found {
                return face as u8;
            }
            // 아직 읽는 중이면 기다린다. 그래야 그려지는 글자가 읽는 빠르기에 따라 달라지지 않는다.
            let Ok(face) = self.shaped.borrow().waiting.recv() else { return 0 };
            self.faces.borrow_mut().push(Rc::new(face));
        }
    }

    /// 칠해지는 범위(글자 크기 1 기준).
    pub fn ink_bounds(&self, run: &Run) -> InkBounds {
        const PROBE: f32 = 256.0;
        let faces = self.faces.borrow();
        let mut shaped = self.shaped.borrow_mut();
        let mut out: Option<InkBounds> = None;
        for glyph in &run.glyphs {
            let mut scaler = shaped
                .scaler
                .builder(faces[glyph.font as usize].font())
                .size(PROBE)
                .variations(&[("wght", run.weight as f32)])
                .build();
            let Some(outline) = scaler.scale_outline(glyph.id) else { continue };
            let bounds = outline.bounds();
            let ink = InkBounds {
                left: glyph.x + bounds.min.x / PROBE,
                top: glyph.y - bounds.max.y / PROBE,
                right: glyph.x + bounds.max.x / PROBE,
                bottom: glyph.y - bounds.min.y / PROBE,
            };
            out = Some(out.map_or(ink, |all| InkBounds {
                left: all.left.min(ink.left),
                top: all.top.min(ink.top),
                right: all.right.max(ink.right),
                bottom: all.bottom.max(ink.bottom),
            }));
        }
        out.unwrap_or_default()
    }

    /// 글자를 굽는 쪽이 글꼴 원본을 본다.
    pub fn with_face<R>(&self, face: u8, read: impl FnOnce(FontRef<'_>) -> R) -> R {
        let face = self.faces.borrow()[face as usize].clone();
        read(face.font())
    }
}

/// 큰 파일이라 주행 중에 처음 읽으면 화면이 멈칫한다. 글꼴을 여는 때부터 따로 읽어 둔다.
fn read_ahead(paths: Vec<PathBuf>) -> Receiver<Face> {
    let (sender, receiver) = mpsc::channel();
    let (later, now) = (paths.clone(), sender.clone());
    if thread::Builder::new().name("fonts".into()).spawn(move || read_all(later, sender)).is_err() {
        read_all(paths, now);
    }
    receiver
}

fn read_all(paths: Vec<PathBuf>, sender: Sender<Face>) {
    for path in paths {
        let Some(face) = std::fs::read(path).ok().and_then(|data| Face::parse(data).ok()) else { continue };
        if sender.send(face).is_err() {
            return; // 쓸 쪽이 사라졌다
        }
    }
}

/// 한글은 Latin 으로 둔다. Hangul 로 넘기면 함께 적힌 영문과 숫자의 자간 표가 빠진다.
fn script_of(text: &str) -> Script {
    text.chars()
        .find_map(|c| match c {
            '\u{0e00}'..='\u{0e7f}' => Some(Script::Thai),
            '\u{3040}'..='\u{30ff}' => Some(Script::Katakana),
            '\u{4e00}'..='\u{9fff}' => Some(Script::Han),
            '\u{0400}'..='\u{04ff}' => Some(Script::Cyrillic),
            _ => None,
        })
        .unwrap_or(Script::Latin)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn with_fallbacks(fallbacks: Vec<PathBuf>) -> Fonts {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/fonts/PretendardVariable.ttf");
        Fonts::new(std::fs::read(path).unwrap(), fallbacks).unwrap()
    }

    fn fonts() -> Fonts {
        with_fallbacks(Vec::new())
    }

    #[test]
    fn missing_letters_come_from_the_first_font_that_has_them() {
        let shared = PathBuf::from(concat!(env!("CARGO_MANIFEST_DIR"), "/../../../../assets/fonts"));
        let names = ["nothing.ttf", "KaiGenGothicKR-Bold.ttf", "unifont.otf"];
        // 연 직후에 묻는다. 다 읽기를 기다리고, 읽지 못한 파일은 세지 않는다.
        let fonts = with_fallbacks(names.map(|name| shared.join(name)).into());
        let face = |text: &str| fonts.shape(text, 700).glyphs[0].font;
        assert_eq!([face("漢"), face("가"), face("\u{10ffff}")], [1, 0, 0]);
    }

    #[test]
    fn letters_no_font_has_are_left_out_only_without_fallbacks() {
        let alone = fonts();
        assert_eq!(alone.shape("a漢b", 700).glyphs.len(), 2);
        assert_eq!(
            alone.width("a漢字b", 10.0, 700),
            alone.width("a", 10.0, 700) + alone.width("b", 10.0, 700)
        );
        // 파일을 읽지 못해도 대신 쓸 글꼴을 주었으면 빈 네모를 그린다.
        let missing = with_fallbacks(vec!["nothing.ttf".into()]);
        assert_eq!(missing.shape("a漢b", 700).glyphs.len(), 3);
    }

    #[test]
    fn heavier_text_is_wider() {
        let fonts = fonts();
        assert!(fonts.width("lanemode", 100.0, 900) > fonts.width("lanemode", 100.0, 700));
        assert!((fonts.width("lanemode", 2048.0, 900) - 9825.0).abs() < 60.0);
    }

    #[test]
    fn width_grows_with_size() {
        let fonts = fonts();
        let (small, large) = (fonts.width("52 km", 10.0, 800), fonts.width("52 km", 100.0, 800));
        assert!((large / small - 10.0).abs() < 1e-3);
    }

    #[test]
    fn digits_sit_on_the_baseline() {
        let fonts = fonts();
        let ink = fonts.ink_bounds(&fonts.shape("1", 900));
        assert!(ink.bottom.abs() < 0.02 && (-0.8..-0.6).contains(&ink.top));
    }

    #[test]
    fn garbage_is_refused() {
        assert!(Fonts::new(vec![0; 64], Vec::new()).is_err());
    }
}
