//! 화면 목록을 바로 칠할 수 있는 순서로 바꾼다. 처음 보는 글자와 그림은 여기서 굽는다.

use core::hash::{Hash, Hasher};
use core::ops::Range;
use std::collections::hash_map::DefaultHasher;

use bytemuck::{Pod, Zeroable};
use scene::{
    Fonts, IconItem, ImageItem, Item, PathOp, Point, Rect, Rgba, Scene, ShapeStyle, TextItem, Under,
};

use crate::atlas::{Atlas, Full, Slot};
use crate::image::Assets;
use crate::math::boldness;
use crate::sprite::{Baker, Sprite};
use crate::thin::ThinMap;

/// 네모 하나를 어떻게 칠할지. 숫자는 셰이더와 같다.
pub(crate) mod kind {
    pub const FILL: f32 = 0.0;
    pub const STROKE: f32 = 1.0;
    pub const SOFT: f32 = 2.0;
    pub const GLOW: f32 = 3.0;
    pub const COVER: f32 = 4.0;
    pub const UNDER: f32 = 5.0;
    pub const PICTURE: f32 = 6.0;
    pub const TINT: f32 = 7.0;
}

/// 화면에 놓을 네모 하나.
#[derive(Clone, Copy, Debug, Default, PartialEq, Pod, Zeroable)]
#[repr(C)]
pub(crate) struct Instance {
    /// 칠할 범위 x, y, w, h
    pub rect: [f32; 4],
    /// 모은 그림에서의 자리 x, y, w, h. 도형이면 모서리 반지름, 선 폭 또는 흐림, 가장자리 여유
    pub source: [f32; 4],
    /// 투명도를 곱하지 않은 색
    pub color: [f32; 4],
    /// 외곽선 두께, 외곽선 진하기, 그림자 진하기, 그림자 흐림
    pub under: [f32; 4],
    /// 종류, 돌린 각도 또는 거리 한계, 그림자 옮김 x, y
    pub extra: [f32; 4],
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Step {
    Mesh { indices: Range<u32>, thin: f32, hollow: bool },
    Instances(Range<u32>),
    Clip(Option<Rect>),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum SpriteKey {
    Glyph { face: u8, id: u16, size: u32, weight: u16, spread: u8 },
    Icon { shape: u64, spread: u8 },
    Shadow { image: scene::ImageId, width: u16, height: u16, sigma: u16 },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) struct PictureKey {
    image: scene::ImageId,
    width: u16,
    height: u16,
}

/// 구운 그림들과 이번 화면의 그리기 순서.
pub struct Stage {
    assets: Assets,
    baker: Baker,
    pub(crate) sprites: Atlas<SpriteKey, [u8; 2]>,
    pub(crate) pictures: Atlas<PictureKey, [u8; 4]>,
    pub(crate) thin: ThinMap,
    pub(crate) instances: Vec<Instance>,
    pub(crate) steps: Vec<Step>,
    missing: usize,
}

/// 큰 화면은 232px 숫자까지 담아야 하고 작은 화면은 100px 이 가장 크다. 한 화면의 글자가 모두 들어가야 한다.
fn atlas_size(scene_width: f32) -> (u32, u32) {
    if scene_width > 1000.0 { (2048, 2048) } else { (1024, 512) }
}

impl Stage {
    /// `width`는 그릴 화면의 폭이다. 모을 자리의 크기를 정하는 데만 쓴다.
    pub fn new(assets: Assets, width: f32) -> Self {
        let (w, h) = atlas_size(width);
        Self {
            assets,
            baker: Baker::new(),
            sprites: Atlas::new(w, h),
            pictures: Atlas::new(512, 512),
            thin: ThinMap::default(),
            instances: Vec::new(),
            steps: Vec::new(),
            missing: 0,
        }
    }

    /// 이번 화면에 쓸 글자와 그림을 굽고 그리는 순서를 정한다.
    pub fn prepare(&mut self, scene: &Scene, fonts: &Fonts) {
        self.thin.update(scene);
        self.arrange(scene, fonts);
        if self.missing > 0 {
            // 오래 쌓인 것으로 자리가 찼다. 찬 판만 비우고 지금 화면에 있는 것만 다시 굽는다.
            self.sprites.clear_if_refused();
            self.pictures.clear_if_refused();
            self.arrange(scene, fonts);
        }
    }

    /// 자리가 모자라 이번 화면에서 빠진 것의 수.
    pub fn missing(&self) -> usize {
        self.missing
    }

    /// 자리가 없는 것은 세어 두고 건너뛴다. 하나 때문에 나머지까지 빠지면 안 된다.
    fn arrange(&mut self, scene: &Scene, fonts: &Fonts) {
        self.instances.clear();
        self.steps.clear();
        self.missing = 0;
        for item in &scene.items {
            let first = self.instances.len() as u32;
            let placed = match item {
                Item::Mesh(mesh) => {
                    self.steps.push(Step::Mesh {
                        indices: mesh.indices.clone(),
                        thin: mesh.thin,
                        hollow: mesh.hollow,
                    });
                    continue;
                }
                Item::Clip(rect) => {
                    // 뒤집힌 네모를 두 그리기가 다르게 읽지 않게 빈 범위로 만든다.
                    let rect = rect.map(|r| Rect::new(r.x, r.y, r.w.max(0.0), r.h.max(0.0)));
                    self.steps.push(Step::Clip(rect));
                    continue;
                }
                Item::Shape(shape) => {
                    self.shape(shape);
                    Ok(())
                }
                Item::Glow(glow) => {
                    self.glow(glow);
                    Ok(())
                }
                Item::Text(text) => self.text(text, scene, fonts),
                Item::Icon(icon) => self.icon(icon, scene),
                Item::Image(image) => self.image(image),
            };
            self.missing += usize::from(placed.is_err());
            self.add_step(first);
        }
    }

    fn add_step(&mut self, first: u32) {
        let end = self.instances.len() as u32;
        match self.steps.last_mut() {
            Some(Step::Instances(range)) if range.end == first => range.end = end,
            _ if end > first => self.steps.push(Step::Instances(first..end)),
            _ => {}
        }
    }

    fn shape(&mut self, shape: &scene::ShapeItem) {
        let (kind, amount, reach) = match shape.style {
            ShapeStyle::Fill => (kind::FILL, 0.0, 1.0),
            ShapeStyle::Stroke { width } => (kind::STROKE, width, width / 2.0 + 1.0),
            ShapeStyle::Soft { sigma } => (kind::SOFT, sigma, sigma * 3.0),
        };
        self.instances.push(Instance {
            rect: array(shape.rect.grown(reach)),
            source: [shape.radius, amount, reach, 0.0],
            color: color(shape.color),
            extra: [kind, 0.0, 0.0, 0.0],
            ..Instance::default()
        });
    }

    fn glow(&mut self, glow: &scene::Glow) {
        let (rx, ry) = (glow.radius_x, glow.radius_y);
        self.instances.push(Instance {
            rect: [glow.center.x - rx, glow.center.y - ry, rx * 2.0, ry * 2.0],
            color: color(glow.color),
            extra: [kind::GLOW, 0.0, 0.0, 0.0],
            ..Instance::default()
        });
    }

    fn text(&mut self, text: &TextItem, scene: &Scene, fonts: &Fonts) -> Result<(), Full> {
        let spread = spread_for(text.under);
        let glyphs = &scene.glyphs[text.glyphs.start as usize..text.glyphs.end as usize];
        // 옆 글자의 외곽선이 앞 글자를 덮지 않게 외곽선을 모두 깐 뒤 글자를 올린다.
        let cover = Layer::Cover { boldness: boldness(text.color) };
        for layer in text.under.map(Layer::Under).into_iter().chain([cover]) {
            for glyph in glyphs {
                let key = SpriteKey::Glyph {
                    face: glyph.font,
                    id: glyph.id,
                    size: (text.size * 64.0).round() as u32,
                    weight: text.weight,
                    spread,
                };
                let slot = match self.sprites.get(&key) {
                    Some(slot) => slot,
                    None => {
                        let size = (text.size * 64.0).round() / 64.0;
                        let sprite =
                            self.baker.glyph(fonts, glyph.font, glyph.id, size, text.weight, spread.into());
                        insert(&mut self.sprites, key, sprite)?
                    }
                };
                self.sprite(slot, Point::new(glyph.x, glyph.y), text.color, layer);
            }
        }
        Ok(())
    }

    fn icon(&mut self, icon: &IconItem, scene: &Scene) -> Result<(), Full> {
        let spread = spread_for(icon.under);
        let parts = &scene.icon_parts[icon.parts.start as usize..icon.parts.end as usize];
        let key = SpriteKey::Icon { shape: hash_icon(parts, &scene.icon_ops), spread };
        let slot = match self.sprites.get(&key) {
            Some(slot) => slot,
            None => insert(&mut self.sprites, key, self.baker.icon(parts, &scene.icon_ops, spread.into()))?,
        };
        if let Some(under) = icon.under {
            self.sprite(slot, icon.origin, icon.color, Layer::Under(under));
        }
        self.sprite(slot, icon.origin, icon.color, Layer::Cover { boldness: 0.0 });
        Ok(())
    }

    /// 구운 그림은 px 격자에 맞춰 놓는다. 그래야 또렷하고 두 갈래의 결과가 같다.
    fn sprite(&mut self, slot: Slot, origin: Point, tint: Rgba, layer: Layer) {
        if slot.width == 0 {
            return;
        }
        let rect = [
            origin.x.round() + slot.left as f32,
            origin.y.round() + slot.top as f32,
            slot.width as f32,
            slot.height as f32,
        ];
        let base = Instance { rect, source: source(slot), ..Instance::default() };
        self.instances.push(match layer {
            Layer::Cover { boldness } => {
                Instance { color: color(tint), extra: [kind::COVER, slot.spread, boldness, 0.0], ..base }
            }
            Layer::Under(u) => Instance {
                color: color(u.color),
                under: [u.outline, u.outline_alpha, u.shadow_alpha, u.shadow_sigma],
                extra: [kind::UNDER, slot.spread, u.shadow_shift.x.round(), u.shadow_shift.y.round()],
                ..base
            },
        });
    }

    fn image(&mut self, item: &ImageItem) -> Result<(), Full> {
        let (width, height) = (item.width.round().max(1.0) as u16, item.height.round().max(1.0) as u16);
        if let Some(sigma) = item.blur {
            let key = SpriteKey::Shadow { image: item.image, width, height, sigma: (sigma * 16.0) as u16 };
            let slot = match self.sprites.get(&key) {
                Some(slot) => slot,
                None => {
                    let small = self.assets.get(item.image).resized(width.into(), height.into());
                    insert(&mut self.sprites, key, small.shadow(sigma))?
                }
            };
            let tint = item.tint.unwrap_or_default().faded(item.alpha);
            self.sprite(slot, item.center, tint, Layer::Cover { boldness: 0.0 });
            return Ok(());
        }
        // 돌린 그림은 다시 읽으며 흐려지므로 두 배로 구워 둔다.
        let detail = if item.rotation == 0.0 { 1 } else { 2 };
        let key = PictureKey { image: item.image, width: width * detail, height: height * detail };
        let slot = match self.pictures.get(&key) {
            Some(slot) => slot,
            None => {
                let small = self.assets.get(item.image).resized(key.width.into(), key.height.into());
                let slot = Slot { width: key.width.into(), height: key.height.into(), ..Slot::default() };
                self.pictures.insert(key, slot, small.pixels)?
            }
        };
        let (w, h) = (width as f32, height as f32);
        let corner = Point::new(item.center.x - w / 2.0, item.center.y - h / 2.0);
        // 돌리지 않는 그림은 격자에 맞춰 흐려지지 않게 한다.
        let corner =
            if item.rotation == 0.0 { Point::new(corner.x.round(), corner.y.round()) } else { corner };
        self.instances.push(Instance {
            rect: [corner.x, corner.y, w, h],
            source: source(slot),
            color: color(item.tint.unwrap_or(Rgba::hex(0xffffff)).faded(item.alpha)),
            extra: [if item.tint.is_some() { kind::TINT } else { kind::PICTURE }, item.rotation, 0.0, 0.0],
            ..Instance::default()
        });
        Ok(())
    }
}

#[derive(Clone, Copy)]
enum Layer {
    Under(Under),
    Cover { boldness: f32 },
}

fn insert(atlas: &mut Atlas<SpriteKey, [u8; 2]>, key: SpriteKey, sprite: Sprite) -> Result<Slot, Full> {
    let slot = Slot {
        width: sprite.width as u32,
        height: sprite.height as u32,
        left: sprite.left,
        top: sprite.top,
        spread: sprite.spread,
        ..Slot::default()
    };
    atlas.insert(key, slot, sprite.texels)
}

/// 외곽선과 그림자가 닿는 가장 먼 px. 조금 바뀔 때마다 다시 굽지 않게 넉넉히 올린다.
fn spread_for(under: Option<Under>) -> u8 {
    let Some(u) = under else { return 0 };
    let shadow = u.shadow_shift.x.abs().max(u.shadow_shift.y.abs()) + u.shadow_sigma * 2.5;
    let reach = u.outline + shadow.max(1.0);
    ((reach / 4.0).ceil() * 4.0).min(60.0) as u8
}

fn hash_icon(parts: &[scene::IconPart], ops: &[PathOp]) -> u64 {
    // 1/16 px 보다 작은 차이는 같은 그림으로 본다.
    let near = |v: f32| (v * 16.0).round() as i32;
    let mut hash = DefaultHasher::new();
    let point = |hash: &mut DefaultHasher, p: Point| (near(p.x), near(p.y)).hash(hash);
    for part in parts {
        part.stroke.map(|(width, cap)| (near(width), cap == scene::Cap::Round)).hash(&mut hash);
        for op in &ops[part.ops.start as usize..part.ops.end as usize] {
            core::mem::discriminant(op).hash(&mut hash);
            match *op {
                PathOp::Move(p) | PathOp::Line(p) => point(&mut hash, p),
                PathOp::Quad(a, b) => [a, b].into_iter().for_each(|p| point(&mut hash, p)),
                PathOp::Cubic(a, b, c) => [a, b, c].into_iter().for_each(|p| point(&mut hash, p)),
                PathOp::Close => {}
            }
        }
    }
    hash.finish()
}

fn array(r: Rect) -> [f32; 4] {
    [r.x, r.y, r.w, r.h]
}

fn color(c: Rgba) -> [f32; 4] {
    [c.r, c.g, c.b, c.a]
}

fn source(slot: Slot) -> [f32; 4] {
    [slot.x as f32, slot.y as f32, slot.width as f32, slot.height as f32]
}

#[cfg(test)]
mod tests {
    use scene::{ImageId, Painter, TextStyle};

    use super::*;

    /// 글자 크기를 바꿔 가며 자리를 채운다.
    #[test]
    fn a_full_sheet_leaves_the_other_one_alone() {
        let folder = std::path::Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets"));
        let font = std::fs::read(folder.join("fonts/PretendardVariable.ttf")).unwrap();
        let fonts = Fonts::new(font, Vec::new()).unwrap();
        let mut stage = Stage::new(Assets::load(&folder.join("images")).unwrap(), 536.0);
        let run = fonts.shape("0123456789", 900);
        let (mut scene, mut peak, mut cleared) = (Scene::default(), 0, false);
        for size in 60..90 {
            scene.begin(536.0, 240.0, Rgba::default());
            let mut p = Painter::new(&mut scene);
            p.image(ImageId::Wheel, Point::new(60.0, 60.0), 64.0, 64.0).draw();
            let style = TextStyle { size: size as f32, color: Rgba::default(), under: None };
            p.text(900, &style, |put| put(&run, Point::new(0.0, 100.0)));
            stage.prepare(&scene, &fonts);
            assert_eq!(stage.missing(), 0);
            // 그림은 처음 한 번만 굽는다.
            assert_eq!(stage.pictures.take_uploads().len(), usize::from(size == 60));
            let baked = stage.sprites.len();
            (peak, cleared) = (peak.max(baked), cleared || baked < peak);
        }
        assert!(cleared, "자리가 모자란 적이 없다: {peak}");

        // 한 화면에도 다 담지 못하면 빠진 수를 한 번만 알린다.
        scene.begin(536.0, 240.0, Rgba::default());
        let style = TextStyle { size: 400.0, color: Rgba::default(), under: None };
        Painter::new(&mut scene).text(900, &style, |put| put(&run, Point::default()));
        stage.prepare(&scene, &fonts);
        assert_eq!(stage.missing(), 1);
    }
}
