//! 화면에 그려진 것을 도로 읽는다. 컴포넌트의 판단 함수가 아니라 실제로 나온 그림을 보므로 판단을 다시 짜지 않는다.

use std::collections::HashMap;

use components::tokens::font::weight;
use components::{Frame, Layer, Layers, Screen, tokens};
use model::{Device, UiSnapshot};
use replay::Result;
use scene::{Fonts, Item, Rgba, Scene, TextItem};

/// 방향지시등이 가장 밝은 순간(초). 깜박임의 꺼진 때를 안 켜진 것으로 읽지 않는다.
const LIT: f64 = tokens::motion::BLINKER_DUTY as f64 / tokens::motion::BLINKER_HZ as f64 / 2.0;

/// 옆 글자에 따라 모양이 바뀌는 글자. `(글, 몇 번째, 뜻)`
const SHAPED: [(&str, usize, char); 6] = [
    ("<- F", 0, '←'),
    ("K -> N", 2, '→'),
    ("0:0", 1, ':'),
    ("300m", 3, 'm'),
    ("비  ›", 3, '›'),
    ("‹  좌", 0, '‹'),
];

pub fn same_ink(a: Rgba, b: Rgba) -> bool {
    (a.r, a.g, a.b) == (b.r, b.g, b.b)
}

/// 그려진 한 줄.
#[derive(Clone, Debug)]
pub struct Line {
    pub text: String,
    pub color: Rgba,
    /// 빨간 판에 적었는지
    pub is_marked: bool,
}

/// 글리프 번호를 글자로 되돌린다.
pub struct Sight {
    fonts: Fonts,
    letters: HashMap<(u8, u16), char>,
    scene: Scene,
}

impl Sight {
    pub fn new(font: Vec<u8>) -> Result<Self> {
        let fonts = Fonts::new(font, Vec::new())?;
        let mut letters = HashMap::new();
        for weight in [weight::LABEL, weight::TEXT, weight::VALUE] {
            for c in (' '..='~').chain("·°‹›→←–…".chars()).chain('가'..='힣') {
                for glyph in &fonts.shape(c.encode_utf8(&mut [0; 4]), weight).glyphs {
                    letters.entry((glyph.font, glyph.id)).or_insert(c);
                }
            }
            for (sample, at, c) in SHAPED {
                let glyph = &fonts.shape(sample, weight).glyphs[at];
                letters.entry((glyph.font, glyph.id)).or_insert(c);
            }
        }
        Ok(Self { fonts, letters, scene: Scene::default() })
    }

    /// 컴포넌트 하나만, 움직임이 끝난 모습으로 그린다. 새 화면의 첫 프레임은 늘 끝난 모습이다.
    pub fn settled(&mut self, now: &UiSnapshot, layer: Layer) -> &Scene {
        self.draw(&mut Screen::new(Device::C3, "ko"), now, LIT, layer)
    }

    /// 앞 프레임을 기억하는 화면으로 그린다.
    pub fn draw(&mut self, screen: &mut Screen, now: &UiSnapshot, time: f64, layer: Layer) -> &Scene {
        let frame = Frame { snapshot: now, time, video: None, layers: Layers::only([layer]) };
        screen.compose(frame, &self.fonts, &mut self.scene);
        &self.scene
    }

    pub fn is_drawn(&mut self, now: &UiSnapshot, layer: Layer) -> bool {
        self.settled(now, layer).items.iter().any(|item| !matches!(item, Item::Clip(_)))
    }

    pub fn lines(&mut self, now: &UiSnapshot, layer: Layer) -> Vec<Line> {
        self.settled(now, layer);
        self.read_lines()
    }

    /// 방금 그린 화면의 글자.
    pub fn read_lines(&self) -> Vec<Line> {
        let mut lines = Vec::new();
        // 판은 글자 바로 앞에 깐다.
        let mut is_marked = false;
        for item in &self.scene.items {
            if let Item::Text(text) = item {
                lines.push(Line { text: self.spell(text), color: text.color, is_marked });
            }
            is_marked = matches!(item, Item::Shape(plate) if same_ink(plate.color, tokens::badge::BODY));
        }
        lines
    }

    fn spell(&self, text: &TextItem) -> String {
        let glyphs = &self.scene.glyphs[text.glyphs.start as usize..text.glyphs.end as usize];
        glyphs.iter().map(|glyph| self.letters.get(&(glyph.font, glyph.id)).unwrap_or(&'?')).collect()
    }
}
