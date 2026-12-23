use core::cell::RefCell;
use core::fmt;
use std::collections::HashMap;
use std::path::PathBuf;
use std::rc::Rc;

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

struct Shaped {
    shaper: ShapeContext,
    scaler: ScaleContext,
    runs: HashMap<u16, HashMap<Box<str>, Rc<Run>>>,
    count: usize,
    /// 아직 읽지 않은 대신 쓸 글꼴. 없는 글자가 처음 나올 때 읽는다
    waiting: Vec<PathBuf>,
}

/// 글꼴과 글자 폭. 한 스레드에서만 쓴다.
pub struct Fonts {
    faces: RefCell<Vec<Rc<Face>>>,
    shaped: RefCell<Shaped>,
}

impl Fonts {
    /// `fallbacks`는 앞 글꼴에 없는 글자를 찾을 파일이다. 읽지 못하는 파일은 건너뛴다.
    pub fn new(primary: Vec<u8>, fallbacks: Vec<PathBuf>) -> Result<Self, FontError> {
        let waiting = fallbacks.into_iter().rev().collect();
        Ok(Self {
            faces: RefCell::new(vec![Rc::new(Face::parse(primary)?)]),
            shaped: RefCell::new(Shaped {
                shaper: ShapeContext::new(),
                scaler: ScaleContext::new(),
                runs: HashMap::new(),
                count: 0,
                waiting,
            }),
        })
    }

    /// 글자 모양을 정한다. 같은 문장은 기억해 둔 것을 준다.
    pub fn shape(&self, text: &str, weight: u16) -> Rc<Run> {
        let known = self.shaped.borrow().runs.get(&weight).and_then(|runs| runs.get(text)).cloned();
        if let Some(run) = known {
            return run;
        }
        let run = Rc::new(self.shape_new(text, weight));
        let mut shaped = self.shaped.borrow_mut();
        if shaped.count >= MAX_RUNS {
            shaped.runs.clear();
            shaped.count = 0;
        }
        shaped.count += 1;
        shaped.runs.entry(weight).or_default().insert(text.into(), run.clone());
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
            for glyph in cluster.glyphs {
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
            let Some(path) = self.shaped.borrow_mut().waiting.pop() else { return 0 };
            if let Some(face) = std::fs::read(path).ok().and_then(|data| Face::parse(data).ok()) {
                self.faces.borrow_mut().push(Rc::new(face));
            }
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

fn script_of(text: &str) -> Script {
    text.chars()
        .find_map(|c| match c {
            '\u{1100}'..='\u{11ff}' | '\u{3130}'..='\u{318f}' | '\u{ac00}'..='\u{d7a3}' => {
                Some(Script::Hangul)
            }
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

    fn fonts() -> Fonts {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/fonts/PretendardVariable.ttf");
        Fonts::new(std::fs::read(path).unwrap(), Vec::new()).unwrap()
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
