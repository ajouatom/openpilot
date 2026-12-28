use std::rc::Rc;

use ingest::CameraFrame;
use platform::egl::Offscreen;
use raster::cpu::{self, Canvas};
use raster::gles::{self, Readback, Renderer};
use raster::{Assets, Nv12, Stage};
use scene::{Fonts, Scene};

use super::Video;
use crate::Failure;
use crate::app::{Options, Raster};

pub struct Memory {
    stage: Stage,
    pen: Pen,
}

enum Pen {
    Cpu { renderer: cpu::Renderer, canvas: Canvas },
    Gpu(Box<Gpu>),
}

/// 칸의 순서대로 버려진다. 컨텍스트가 맨 마지막이어야 한다.
struct Gpu {
    readback: Readback,
    renderer: Renderer,
    _context: Offscreen,
}

impl Memory {
    pub fn open(options: &Options, assets: &Assets) -> Result<Self, Failure> {
        let (width, height) = components::size(options.device);
        let stage = Stage::new(assets.clone(), width);
        let pen = match options.raster {
            Raster::Cpu => Pen::Cpu { renderer: cpu::Renderer::new(&stage), canvas: Canvas::default() },
            Raster::Auto | Raster::Gles => Pen::Gpu(
                Gpu::open(&stage, width as usize, height as usize)
                    .map_err(|error| Failure::Gpu.because(error))?,
            ),
        };
        Ok(Self { stage, pen })
    }

    pub fn paint(&mut self, scene: &Scene, fonts: &Fonts, video: Video<'_>) -> Result<(), Failure> {
        let picture = match &video {
            // SAFETY: 방금 받은 장면을 이 화면 안에서 다 읽는다.
            Video::New(_, frame) => Some(nv12(frame, unsafe { frame.pixels() })),
            Video::Same | Video::None => None,
        };
        match &mut self.pen {
            Pen::Cpu { renderer, canvas } => renderer.draw(scene, fonts, &mut self.stage, picture, canvas),
            Pen::Gpu(gpu) => {
                let video = match (picture, &video) {
                    (Some(picture), _) => gles::Video::Memory(picture),
                    (None, Video::Same) => gles::Video::Repeat,
                    (None, _) => gles::Video::None,
                };
                let target = gpu.readback.target();
                gpu.renderer
                    .draw(scene, fonts, &mut self.stage, video, target)
                    .map_err(|error| Failure::Gpu.because(error))?;
            }
        }
        Ok(())
    }

    pub fn finish(&self) {
        if let Pen::Gpu(gpu) = &self.pen {
            gpu.readback.finish();
        }
    }
}

impl Gpu {
    fn open(stage: &Stage, width: usize, height: usize) -> Result<Box<Self>, Box<dyn std::error::Error>> {
        let context = Offscreen::new()?;
        let gl = Rc::clone(context.gl());
        Ok(Box::new(Self {
            readback: Readback::new(Rc::clone(&gl), width, height)?,
            renderer: Renderer::new(gl, stage)?,
            _context: context,
        }))
    }
}

fn nv12<'a>(camera: &CameraFrame<'_>, pixels: &'a [u8]) -> Nv12<'a> {
    let (y, uv) = pixels.split_at(camera.uv_offset.min(pixels.len()));
    Nv12 { width: camera.width, height: camera.height, stride: camera.stride, y, uv }
}
