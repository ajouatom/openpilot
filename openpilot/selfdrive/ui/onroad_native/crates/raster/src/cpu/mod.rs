//! GPU 가 없을 때 메모리에 그린다. 셈은 `gles`의 셰이더와 같다.

mod camera;
mod quad;
mod triangle;

use scene::{Fonts, Rect, Scene};

use crate::batch::Step;
use crate::{Nv12, Stage};
use camera::CameraPass;
use triangle::Keep;

/// 화면 한 장. 색은 R, G, B, A 이고 맨 윗줄부터 담긴다.
#[derive(Clone, Debug, Default)]
pub struct Canvas {
    pub width: usize,
    pub height: usize,
    pub pixels: Vec<[u8; 4]>,
}

impl Canvas {
    fn reset(&mut self, width: usize, height: usize, color: [f32; 4]) {
        self.width = width;
        self.height = height;
        self.pixels.clear();
        self.pixels.resize(width * height, color.map(|v| (v * 255.0 + 0.5) as u8));
    }

    fn row(&mut self, y: usize) -> &mut [[u8; 4]] {
        &mut self.pixels[y * self.width..][..self.width]
    }
}

/// 투명도를 곱한 색을 얹는다. GPU 처럼 섞기 전에 0 ~ 1 로 자른다.
fn blend(under: &mut [u8; 4], over: [f32; 4]) {
    let over = over.map(|v| v.clamp(0.0, 1.0));
    let left = 1.0 - over[3];
    for (under, over) in under.iter_mut().zip(over) {
        *under = (over * 255.0 + *under as f32 * left + 0.5) as u8;
    }
}

/// 구운 그림을 모은 판.
struct Sheet<T> {
    width: usize,
    texels: Vec<T>,
}

impl<T: Copy + Default> Sheet<T> {
    fn new(width: u32, height: u32) -> Self {
        Self { width: width as usize, texels: vec![T::default(); (width * height) as usize] }
    }

    fn get(&self, x: usize, y: usize) -> T {
        self.texels[y * self.width + x]
    }

    fn write(&mut self, slot: &crate::atlas::Slot, texels: &[T]) {
        for (row, source) in texels.chunks_exact(slot.width as usize).enumerate() {
            let start = (slot.y as usize + row) * self.width + slot.x as usize;
            self.texels[start..][..source.len()].copy_from_slice(source);
        }
    }
}

/// px 로 본 그릴 범위. 끝은 들어가지 않는다.
#[derive(Clone, Copy, Debug)]
struct Bounds {
    left: i32,
    top: i32,
    right: i32,
    bottom: i32,
}

impl Bounds {
    fn of(rect: Rect, whole: Bounds) -> Self {
        Self {
            left: (rect.x.round() as i32).max(whole.left),
            top: (rect.y.round() as i32).max(whole.top),
            right: (rect.right().round() as i32).min(whole.right),
            bottom: (rect.bottom().round() as i32).min(whole.bottom),
        }
    }
}

pub struct Renderer {
    sprites: Sheet<[u8; 2]>,
    pictures: Sheet<[u8; 4]>,
    camera: CameraPass,
}

impl Renderer {
    pub fn new(stage: &Stage) -> Self {
        Self {
            sprites: Sheet::new(stage.sprites.width, stage.sprites.height),
            pictures: Sheet::new(stage.pictures.width, stage.pictures.height),
            camera: CameraPass::default(),
        }
    }

    pub fn draw(
        &mut self,
        scene: &Scene,
        fonts: &Fonts,
        stage: &mut Stage,
        video: Option<Nv12<'_>>,
        canvas: &mut Canvas,
    ) {
        stage.prepare(scene, fonts);
        for upload in stage.sprites.take_uploads() {
            self.sprites.write(&upload.slot, &upload.texels);
        }
        for upload in stage.pictures.take_uploads() {
            self.pictures.write(&upload.slot, &upload.texels);
        }
        let (width, height) = (scene.width as usize, scene.height as usize);
        canvas.reset(width, height, scene.background.premultiplied());
        let whole = Bounds { left: 0, top: 0, right: width as i32, bottom: height as i32 };
        if let (Some(view), Some(frame)) = (&scene.camera, video) {
            self.camera.draw(view, frame, whole, canvas);
        }
        let mut bounds = whole;
        for step in &stage.steps {
            match step {
                Step::Clip(rect) => bounds = rect.map_or(whole, |rect| Bounds::of(rect, whole)),
                Step::Mesh { indices, thin, hollow } => {
                    let keep = Keep::new(scene, &stage.thin, *thin, *hollow);
                    let indices = &scene.indices[indices.start as usize..indices.end as usize];
                    triangle::draw(&scene.vertices, indices, &keep, bounds, canvas);
                }
                Step::Quads { paint, range } => {
                    for instance in &stage.instances[range.start as usize..range.end as usize] {
                        quad::draw(*paint, instance, &self.sprites, &self.pictures, bounds, canvas);
                    }
                }
            }
        }
    }
}
