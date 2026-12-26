//! 화면 목록을 바로 칠할 수 있는 순서로 바꾼다. 처음 보는 글자와 그림은 여기서 굽는다.

use core::hash::{Hash, Hasher};
use std::collections::hash_map::DefaultHasher;

use scene::{
    Fonts, IconItem, ImageItem, Item, Lay, PathOp, Point, Rect, Rgba, Scene, ShapeStyle, Slant, TextItem,
    Under,
};

use crate::atlas::{Atlas, Full, Slot};
use crate::batch::{Batch, Instance, Paint, Step, kind};
use crate::image::Assets;
use crate::math::{boldness, glow_reach, soft_reach};
use crate::sprite::{Baker, INSIDE, Letter, Sprite};
use crate::thin::ThinMap;

/// 8비트 화면에서 한 단계의 절반. 이보다 옅은 것은 칠해도 화면이 바뀌지 않는다.
const UNSEEN: f32 = 0.5 / 255.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum SpriteKey {
    Glyph { face: u8, id: u16, size: u32, weight: u16, slant: Option<[u32; 4]>, spread: u8 },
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
    batch: Batch,
    pub(crate) instances: Vec<Instance>,
    pub(crate) steps: Vec<Step>,
    missing: usize,
}

/// 큰 화면은 232px 숫자까지 담아야 하고 작은 화면은 100px 이 가장 크다. 한 화면의 글자가 모두 들어가야 한다.
fn atlas_size(scene_width: f32) -> (u32, u32) {
    if scene_width > 1000.0 { (2048, 2048) } else { (1024, 512) }
}

/// 돌린 핸들까지 두 배로 구워 담는 크기.
const PICTURES: u32 = 512;
/// 휴대폰까지 거의 모든 GPU 가 받는 한계.
const LARGEST: u32 = 4096;

/// 키운 화면에 맞춘 판의 한 변.
fn enlarged(side: u32, k: f32) -> u32 {
    ((side as f32 * k).ceil() as u32).next_multiple_of(256).clamp(256, LARGEST)
}

impl Stage {
    /// `width`는 그릴 화면의 폭이다. 모을 자리의 크기를 정하는 데만 쓴다.
    pub fn new(assets: Assets, width: f32) -> Self {
        Self::enlarged(assets, width, 1.0)
    }

    /// [`Scene::enlarge`]로 `k`배 키운 화면에 쓸 것. `width`는 키우기 전의 폭이다.
    /// 배율이 바뀌면 새로 만들어 같은 `Renderer`에 넘긴다.
    pub fn enlarged(assets: Assets, width: f32, k: f32) -> Self {
        let (w, h) = atlas_size(width);
        let [w, h, pictures] = [w, h, PICTURES].map(|side| enlarged(side, k));
        Self {
            assets,
            baker: Baker::new(),
            sprites: Atlas::new(w, h),
            pictures: Atlas::new(pictures, pictures),
            thin: ThinMap::default(),
            batch: Batch::default(),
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

    /// 이번 화면을 그리는 호출의 수.
    pub fn calls(&self) -> usize {
        self.steps.iter().filter(|step| !matches!(step, Step::Clip(_))).count()
    }

    /// 자리가 없는 것은 세어 두고 건너뛴다. 하나 때문에 나머지까지 빠지면 안 된다.
    fn arrange(&mut self, scene: &Scene, fonts: &Fonts) {
        self.batch.clear();
        self.instances.clear();
        self.steps.clear();
        self.missing = 0;
        for item in &scene.items {
            if matches!(item, Item::Mesh(_) | Item::Clip(_)) {
                self.batch.finish(&mut self.instances, &mut self.steps);
            }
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
        }
        self.batch.finish(&mut self.instances, &mut self.steps);
    }

    fn shape(&mut self, shape: &scene::ShapeItem) {
        let (kind, amount, reach) = match shape.style {
            ShapeStyle::Fill => (kind::FILL, 0.0, 1.0),
            ShapeStyle::Stroke { width } => (kind::STROKE, width, width / 2.0 + 1.0),
            ShapeStyle::Soft { sigma } => (kind::SOFT, sigma, sigma * 3.0),
        };
        let area = shape.rect.grown(reach);
        self.batch.begin(Paint::Shape);
        self.batch.push(
            area,
            Instance {
                rect: array(area),
                color: color(shape.color),
                source: [shape.radius, amount, reach, 0.0],
                extra: [kind, 0.0, 0.0, 0.0],
                ..Instance::default()
            },
        );
    }

    fn glow(&mut self, glow: &scene::Glow) {
        let reach = glow_reach(UNSEEN / glow.color.a);
        let (rx, ry) = (glow.radius_x * reach, glow.radius_y * reach);
        let area = Rect::new(glow.center.x - rx, glow.center.y - ry, rx * 2.0, ry * 2.0);
        self.batch.begin(Paint::Glow);
        self.batch.push(
            area,
            Instance {
                rect: array(area),
                color: color(glow.color),
                source: [glow.radius_x, glow.radius_y, 0.0, 0.0],
                ..Instance::default()
            },
        );
    }

    fn text(&mut self, text: &TextItem, scene: &Scene, fonts: &Fonts) -> Result<(), Full> {
        let under = text.under.map(within_reach);
        let spread = spread_for(under);
        let glyphs = &scene.glyphs[text.glyphs.start as usize..text.glyphs.end as usize];
        // 옆 글자의 외곽선이 앞 글자를 덮지 않게 외곽선을 모두 깐 뒤 글자를 올린다.
        let cover = Layer::Cover { boldness: boldness(text.color) };
        for layer in under.map(|under| Layer::under(under, spread)).into_iter().chain([cover]) {
            self.batch.begin(layer.paint());
            for glyph in glyphs {
                let (origin, slant) = laid(text.lay, Point::new(glyph.x, glyph.y));
                let key = SpriteKey::Glyph {
                    face: glyph.font,
                    id: glyph.id,
                    size: (text.size * 64.0).round() as u32,
                    weight: text.weight,
                    slant: slant.map(|slant| slant.bits()),
                    spread,
                };
                let slot = match self.sprites.get(&key) {
                    Some(slot) => slot,
                    None => {
                        let size = (text.size * 64.0).round() / 64.0;
                        let letter = Letter { face: glyph.font, id: glyph.id, size, weight: text.weight };
                        let sprite = self.baker.glyph(fonts, letter, slant, spread.into());
                        insert(&mut self.sprites, key, sprite)?
                    }
                };
                self.sprite(slot, origin, text.color, layer);
            }
        }
        Ok(())
    }

    fn icon(&mut self, icon: &IconItem, scene: &Scene) -> Result<(), Full> {
        let under = icon.under.map(within_reach);
        let spread = spread_for(under);
        let parts = &scene.icon_parts[icon.parts.start as usize..icon.parts.end as usize];
        let (origin, slant) = laid(icon.lay, icon.origin);
        let key = SpriteKey::Icon { shape: hash_icon(parts, &scene.icon_ops, slant), spread };
        let slot = match self.sprites.get(&key) {
            Some(slot) => slot,
            None => {
                let sprite = self.baker.icon(parts, &scene.icon_ops, slant, spread.into());
                insert(&mut self.sprites, key, sprite)?
            }
        };
        let cover = Layer::Cover { boldness: 0.0 };
        for layer in under.map(|under| Layer::under(under, spread)).into_iter().chain([cover]) {
            self.batch.begin(layer.paint());
            self.sprite(slot, origin, icon.color, layer);
        }
        Ok(())
    }

    /// 구운 그림은 px 격자에 맞춰 놓는다. 그래야 또렷하고 두 갈래의 결과가 같다.
    fn sprite(&mut self, slot: Slot, origin: Point, tint: Rgba, layer: Layer) {
        if slot.width == 0 {
            return;
        }
        let pad = slot.spread;
        // 판에는 외곽선과 그림자가 닿을 만큼 여유를 두고 굽는다. 칠하지 않는 여유는 네모에서 뺀다.
        let [left, top, right, bottom] = match layer {
            Layer::Cover { .. } => [pad; 4],
            Layer::Under { reach, .. } => reach.map(|reach| (pad - reach).max(0.0)),
        };
        let area = Rect::new(
            origin.x.round() + slot.left as f32 + left,
            origin.y.round() + slot.top as f32 + top,
            slot.width as f32 - left - right,
            slot.height as f32 - top - bottom,
        );
        let (x, y) = (slot.x as f32, slot.y as f32);
        let (at_x, at_y) = (x + left, y + top);
        let instance = match layer {
            Layer::Cover { boldness } => Instance {
                rect: array(area),
                color: color(tint),
                source: [at_x, at_y, 0.0, 0.0],
                extra: [boldness, 0.0, 0.0, 0.0],
                ..Instance::default()
            },
            Layer::Under { style: u, .. } => {
                let (dx, dy) = (u.shadow_shift.x, u.shadow_shift.y);
                // 그림자는 옮긴 쪽의 반대편에서만 그림 밖을 읽는다.
                let end =
                    |from: f32, size: u32, shift: f32| from + if shift < 0.0 { size as f32 } else { 0.0 };
                Instance {
                    rect: array(area),
                    color: color(u.color),
                    source: [at_x, at_y, end(x, slot.width, dx), end(y, slot.height, dy)],
                    under: [u.outline, u.outline_alpha, u.shadow_alpha, u.shadow_sigma],
                    extra: [slot.spread, dx, dy, 0.0],
                }
            }
        };
        self.batch.push(area, instance);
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
            self.batch.begin(Paint::Cover);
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
        let rect = Rect::new(corner.x, corner.y, w, h);
        // 돌린 그림은 어느 쪽으로든 대각선 안에 있다.
        let reach = w.hypot(h) / 2.0;
        let turned = Rect::new(item.center.x - reach, item.center.y - reach, reach * 2.0, reach * 2.0);
        let area = if item.rotation == 0.0 { rect } else { turned };
        self.batch.begin(Paint::Picture);
        self.batch.push(
            area,
            Instance {
                rect: array(rect),
                color: color(item.tint.unwrap_or(Rgba::hex(0xffffff)).faded(item.alpha)),
                source: [slot.x as f32, slot.y as f32, slot.width as f32, slot.height as f32],
                extra: [
                    if item.tint.is_some() { kind::TINT } else { kind::PICTURE },
                    item.rotation,
                    0.0,
                    0.0,
                ],
                ..Instance::default()
            },
        );
        Ok(())
    }
}

#[derive(Clone, Copy)]
enum Layer {
    /// 그림자를 옮기는 거리는 정수 px 이고, `reach`는 그림의 왼쪽, 위, 오른쪽, 아래로 보이는 데까지의 px 이다
    Under {
        style: Under,
        reach: [f32; 4],
    },
    Cover {
        boldness: f32,
    },
}

impl Layer {
    fn under(style: Under, spread: u8) -> Self {
        // 거리는 8비트로 담겨 이만큼 틀릴 수 있다.
        let slack = (f32::from(spread) + INSIDE) / 510.0;
        let outline = style.outline + slack;
        let faint = UNSEEN / (style.shadow_alpha * style.color.a);
        let shadow = outline - 0.5 + style.shadow_sigma * soft_reach(faint);
        let (dx, dy) = (style.shadow_shift.x.round(), style.shadow_shift.y.round());
        let style = Under { shadow_shift: Point::new(dx, dy), ..style };
        Self::Under { style, reach: [-dx, -dy, dx, dy].map(|shift| outline.max(shadow + shift).ceil()) }
    }

    fn paint(&self) -> Paint {
        match self {
            Self::Under { .. } => Paint::Under,
            Self::Cover { .. } => Paint::Cover,
        }
    }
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

/// 4 의 배수이고 [`Baker`]가 두를 수 있는 여유를 넘지 않는다.
const MOST_SPREAD: f32 = 60.0;
const _: () = assert!(MOST_SPREAD <= crate::distance::FARTHEST);

/// 그림자의 표준편차 몇 배까지 담는지
const SHADOW_REACH: f32 = 2.5;

/// 크게 키운 화면에서는 그림자가 담을 수 있는 거리를 넘는다. 잘려서 네모가 보이지 않게 덜 번지게 한다.
fn within_reach(u: Under) -> Under {
    let room = MOST_SPREAD - u.outline - u.shadow_shift.x.abs().max(u.shadow_shift.y.abs());
    Under { shadow_sigma: u.shadow_sigma.min(room.max(0.0) / SHADOW_REACH), ..u }
}

/// 외곽선과 그림자가 닿는 가장 먼 px. 조금 바뀔 때마다 다시 굽지 않게 넉넉히 올린다.
fn spread_for(under: Option<Under>) -> u8 {
    let Some(u) = under else { return 0 };
    let shadow = u.shadow_shift.x.abs().max(u.shadow_shift.y.abs()) + u.shadow_sigma * SHADOW_REACH;
    let reach = u.outline + shadow.max(1.0);
    debug_assert!(reach <= MOST_SPREAD + 1e-3, "그림자가 {reach}px 까지 닿아 잘린다");
    ((reach / 4.0).ceil() * 4.0).min(MOST_SPREAD) as u8
}

/// 화면에서의 원점과, 눕힌 판 위라면 거기서 기우는 모양.
fn laid(lay: Option<Lay>, at: Point) -> (Point, Option<Slant>) {
    lay.map_or((at, None), |lay| (lay.point(at), Some(lay.slant(at))))
}

fn hash_icon(parts: &[scene::IconPart], ops: &[PathOp], slant: Option<Slant>) -> u64 {
    // 1/16 px 보다 작은 차이는 같은 그림으로 본다.
    let near = |v: f32| (v * 16.0).round() as i32;
    let mut hash = DefaultHasher::new();
    slant.map(|slant| slant.bits()).hash(&mut hash);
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
