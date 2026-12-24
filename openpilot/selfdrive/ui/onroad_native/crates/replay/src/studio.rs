//! 값을 그림으로 바꾸는 한 벌. 기기와 같은 화면 코드와 그리기 코드를 쓰고 결과만 메모리로 받는다.

use std::path::Path;
use std::rc::Rc;

use components::{Action, Eye, Frame, Layers, Press, Screen};
use model::{Device, UiSnapshot};
use platform::egl::Offscreen;
use raster::cpu::{self, Canvas};
use raster::gles::{self, Readback, Video};
use raster::{Assets, Nv12, Stage};
use scene::{Fonts, Point, Scene};

use crate::{CameraFrame, Result};

/// 글꼴과 그림. 여러 화면이 함께 쓴다.
pub struct Library {
    folder: std::path::PathBuf,
    pub fonts: Fonts,
}

impl Library {
    /// `folder`는 `onroad_native/assets`다.
    pub fn open(folder: &Path) -> Result<Self> {
        let primary = std::fs::read(folder.join("fonts/PretendardVariable.ttf"))?;
        let shared = folder.join("../../../assets/fonts");
        let fallbacks = ["KaiGenGothicKR-Bold.ttf", "unifont.otf"].map(|name| shared.join(name));
        Ok(Self { folder: folder.into(), fonts: Fonts::new(primary, fallbacks.into())? })
    }

    pub fn fonts(&self) -> &Fonts {
        &self.fonts
    }

    pub fn stage(&self, device: Device) -> Result<Stage> {
        let assets = Assets::load(&self.folder.join("images"))?;
        Ok(Stage::new(assets, components::size(device).0))
    }
}

/// GPU 로 그리는 쪽. 읽는 면과 그리기가 컨텍스트보다 먼저 버려지도록 순서를 지킨다.
struct Gpu {
    readback: Readback,
    renderer: gles::Renderer,
    stage: Stage,
    _context: Rc<Offscreen>,
}

struct Cpu {
    renderer: cpu::Renderer,
    stage: Stage,
}

/// 화면 하나를 그리는 자리.
pub struct Studio<'a> {
    library: &'a Library,
    screen: Screen,
    scene: Scene,
    gpu: Option<Gpu>,
    cpu: Cpu,
}

impl<'a> Studio<'a> {
    /// `context`가 없으면 CPU 로만 그린다.
    pub fn new(
        library: &'a Library,
        context: Option<&Rc<Offscreen>>,
        device: Device,
        locale: &str,
    ) -> Result<Self> {
        let (width, height) = components::size(device);
        let gpu = context.map(|context| -> Result<Gpu> {
            let stage = library.stage(device)?;
            let gl = context.gl();
            Ok(Gpu {
                readback: Readback::new(gl.clone(), width as usize, height as usize)?,
                renderer: gles::Renderer::new(gl.clone(), &stage)?,
                stage,
                _context: context.clone(),
            })
        });
        let stage = library.stage(device)?;
        Ok(Self {
            library,
            screen: Screen::new(device, locale),
            scene: Scene::default(),
            gpu: gpu.transpose()?,
            cpu: Cpu { renderer: cpu::Renderer::new(&stage), stage },
        })
    }

    /// 글자 판에 자리가 모자라 마지막 그림에서 빠진 것의 수.
    pub fn missing(&self) -> usize {
        self.gpu.as_ref().map_or(0, |gpu| gpu.stage.missing()).max(self.cpu.stage.missing())
    }

    pub fn has_gpu(&self) -> bool {
        self.gpu.is_some()
    }

    pub fn scene(&self) -> &Scene {
        &self.scene
    }

    /// 화면을 정한다. 아직 칠하지 않는다.
    pub fn compose(&mut self, snapshot: &UiSnapshot, time: f64, video: Option<Eye>, layers: Layers) {
        let frame = Frame { snapshot, time, video, layers };
        self.screen.compose(frame, &self.library.fonts, &mut self.scene);
    }

    /// 한 곳을 눌렀다 뗀다.
    pub fn tap(&mut self, snapshot: &UiSnapshot, at: Point) -> Option<Action> {
        let pressed = self.screen.touch(snapshot, Press::Down, at);
        self.screen.touch(snapshot, Press::Up, at).or(pressed)
    }

    /// 정한 화면을 GPU 로 칠한다. GPU 가 없으면 거짓이다.
    pub fn paint_gpu(&mut self, camera: Option<&CameraFrame>, canvas: &mut Canvas) -> Result<bool> {
        let Some(gpu) = &mut self.gpu else { return Ok(false) };
        let video = camera.map_or(Video::None, |frame| Video::Memory(nv12(frame)));
        gpu.renderer.draw(&self.scene, &self.library.fonts, &mut gpu.stage, video, gpu.readback.target())?;
        gpu.readback.read(canvas);
        Ok(true)
    }

    pub fn paint_cpu(&mut self, camera: Option<&CameraFrame>, canvas: &mut Canvas) {
        let Cpu { renderer, stage } = &mut self.cpu;
        renderer.draw(&self.scene, &self.library.fonts, stage, camera.map(nv12), canvas);
    }
}

fn nv12(frame: &CameraFrame) -> Nv12<'_> {
    Nv12 { width: frame.width, height: frame.height, stride: frame.width, y: &frame.y, uv: &frame.uv }
}

/// 두 그림이 얼마나 다른지.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Difference {
    pub mean: f64,
    /// 8 넘게 다른 px 의 비율
    pub far: f64,
    pub worst: u8,
}

impl Difference {
    pub fn between(a: &Canvas, b: &Canvas) -> Self {
        let mut out = Self { worst: 0, ..Self::default() };
        let mut total = 0u64;
        let mut far = 0usize;
        for (a, b) in a.pixels.iter().zip(&b.pixels) {
            let gap = (0..4).map(|c| a[c].abs_diff(b[c])).max().unwrap_or(0);
            total += u64::from(gap);
            far += usize::from(gap > 8);
            out.worst = out.worst.max(gap);
        }
        let count = a.pixels.len().max(1) as f64;
        (out.mean, out.far) = (total as f64 / count, far as f64 / count);
        out
    }

    /// GPU 와 CPU 결과를 같은 그림으로 볼 한계. 반올림과 삼각형 가장자리 셈의 차이만 남는다.
    pub fn is_small(&self) -> bool {
        self.mean < 1.5 && self.far < 0.001
    }
}

pub fn save_png(path: &Path, canvas: &Canvas) -> Result<()> {
    let file = std::io::BufWriter::new(std::fs::File::create(path)?);
    let mut encoder = png::Encoder::new(file, canvas.width as u32, canvas.height as u32);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_compression(png::Compression::Fast);
    encoder.write_header()?.write_image_data(canvas.pixels.as_flattened())?;
    Ok(())
}
