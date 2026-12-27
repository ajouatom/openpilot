//! OpenGL ES 3.0 으로 그린다. 브라우저에서는 WebGL2 이다.
//!
//! 화면 보정, 녹화, 읽어내기, dmabuf 영상은 기기와 PC 에만 있다.

mod camera;
#[cfg(not(target_arch = "wasm32"))]
mod copy;
#[cfg(not(target_arch = "wasm32"))]
mod correct;
mod meshes;
mod program;
mod quads;
#[cfg(not(target_arch = "wasm32"))]
mod readback;
mod texture;

use core::fmt;
use std::rc::Rc;

use glow::HasContext;
use scene::{Fonts, Rect, Scene};

use crate::batch::Step;
use crate::{Nv12, Stage};
use camera::CameraPass;
#[cfg(not(target_arch = "wasm32"))]
pub use copy::{Nv12Layout, Picture, ScreenCopy};
#[cfg(not(target_arch = "wasm32"))]
use correct::CorrectPass;
#[cfg(not(target_arch = "wasm32"))]
pub use correct::Correction;
use meshes::MeshPass;
use quads::QuadPass;
#[cfg(not(target_arch = "wasm32"))]
pub use readback::Readback;
use texture::Texture;

#[derive(Debug)]
pub struct GlesError(String);

impl fmt::Display for GlesError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for GlesError {}

/// 화면에 깔 카메라 영상.
#[derive(Clone, Copy, Debug)]
pub enum Video<'a> {
    /// 영상이 없다. 바탕색만 깐다
    None,
    /// 다른 평면에 떠 있다. 바탕을 비워 둔다
    Behind,
    /// 메모리에 있는 영상
    Memory(Nv12<'a>),
    /// 새 영상이 없어 지난번에 올린 메모리 영상을 다시 쓴다
    Repeat,
    /// 보통의 RGBA 텍스처. 첫 줄이 영상 맨 위다. 브라우저는 `<video>`를 뒤집지 않고 그대로 올린다
    Texture(glow::Texture),
    /// dmabuf 를 그대로 묶은 `GL_TEXTURE_EXTERNAL_OES` 텍스처
    #[cfg(not(target_arch = "wasm32"))]
    External(glow::Texture),
}

/// 화면 좌표를 그릴 면에 놓는 방향.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Turn {
    /// 읽어낼 메모리. 첫 줄이 화면 맨 위다
    Offscreen,
    Upright,
    /// 세로 패널에 시계 방향으로 90도 돌려 놓는다
    Clockwise,
    /// 세로 패널에 반시계 방향으로 90도 돌려 놓는다
    Counterclockwise,
}

/// 그릴 면.
#[derive(Clone, Copy, Debug)]
pub struct Target {
    /// `None`이면 지금 묶인 화면
    pub framebuffer: Option<glow::Framebuffer>,
    pub width: i32,
    pub height: i32,
    pub turn: Turn,
}

impl Turn {
    /// 0 ~ 1 로 본 화면 자리를 -1 ~ 1 의 그릴 면 자리로. x 와 y 의 계수와 상수다.
    fn axes(self) -> [[f32; 3]; 2] {
        match self {
            Self::Offscreen => [[2.0, 0.0, -1.0], [0.0, 2.0, -1.0]],
            Self::Upright => [[2.0, 0.0, -1.0], [0.0, -2.0, 1.0]],
            Self::Clockwise => [[0.0, -2.0, 1.0], [-2.0, 0.0, 1.0]],
            Self::Counterclockwise => [[0.0, 2.0, -1.0], [2.0, 0.0, -1.0]],
        }
    }
}

impl Target {
    /// 셰이더에 줄 3x3 행렬(열 우선).
    fn matrix(&self, scene: &Scene) -> [f32; 9] {
        let [x, y] = self.turn.axes();
        let (w, h) = (scene.width, scene.height);
        [x[0] / w, y[0] / w, 0.0, x[1] / h, y[1] / h, 0.0, x[2], y[2], 1.0]
    }

    /// 화면 네모를 그릴 면의 px 로. x, y, 폭, 높이이고 y 는 아래에서 잰다.
    fn scissor(&self, scene: &Scene, rect: Rect) -> [i32; 4] {
        let [x, y] = self.turn.axes();
        let place = |axis: [f32; 3], size: i32, px: f32, py: f32| {
            let clip = axis[0] * px / scene.width + axis[1] * py / scene.height + axis[2];
            ((clip + 1.0) / 2.0 * size as f32).round() as i32
        };
        let corner = |px: f32, py: f32| (place(x, self.width, px, py), place(y, self.height, px, py));
        let (ax, ay) = corner(rect.x, rect.y);
        let (bx, by) = corner(rect.right(), rect.bottom());
        [ax.min(bx), ay.min(by), (ax - bx).abs(), (ay - by).abs()]
    }
}

/// 텍스처를 묶어 두는 칸. 카메라는 먼저 그리고 끝나므로 앞의 칸을 잠깐 빌린다.
const SPRITES: u32 = 0;
const PICTURES: u32 = 1;
const THIN: u32 = 2;

pub struct Renderer {
    gl: Rc<glow::Context>,
    camera: CameraPass,
    meshes: MeshPass,
    quads: QuadPass,
    sprites: Texture,
    pictures: Texture,
    /// 꼭짓점 없이 번호만으로 그릴 때
    empty: glow::VertexArray,
    /// 셰이더들에 지금 들어 있는 행렬
    matrix: Option<[f32; 9]>,
    #[cfg(not(target_arch = "wasm32"))]
    correction: Option<Correction>,
    #[cfg(not(target_arch = "wasm32"))]
    correct: Option<CorrectPass>,
}

impl Renderer {
    /// 컨텍스트를 만든 스레드에서만 부른다. 버릴 때도 같은 컨텍스트가 묶여 있어야 한다.
    pub fn new(gl: Rc<glow::Context>, stage: &Stage) -> Result<Self, GlesError> {
        let (sprites, pictures) = (&stage.sprites, &stage.pictures);
        let made = Self {
            camera: CameraPass::new(&gl)?,
            meshes: MeshPass::new(&gl, THIN)?,
            quads: QuadPass::new(&gl, SPRITES, PICTURES)?,
            sprites: Texture::new(&gl, glow::RG8, sprites.width, sprites.height, glow::NEAREST)?,
            pictures: Texture::new(&gl, glow::RGBA8, pictures.width, pictures.height, glow::LINEAR)?,
            // SAFETY: 이 컨텍스트가 묶인 스레드이다.
            empty: unsafe { gl.create_vertex_array() }.map_err(GlesError)?,
            matrix: None,
            #[cfg(not(target_arch = "wasm32"))]
            correction: None,
            #[cfg(not(target_arch = "wasm32"))]
            correct: None,
            gl,
        };
        // 브라우저는 오류를 묻는 값이 커서 그릴 때는 묻지 않는다.
        #[cfg(target_arch = "wasm32")]
        check(&made.gl)?;
        Ok(made)
    }

    /// 다 그린 화면에 걸 패널 색 보정.
    #[cfg(not(target_arch = "wasm32"))]
    pub fn set_correction(&mut self, correction: Option<Correction>) {
        (self.correction, self.correct) = (correction, None);
    }

    pub fn draw(
        &mut self,
        scene: &Scene,
        fonts: &Fonts,
        stage: &mut Stage,
        video: Video<'_>,
        target: Target,
    ) -> Result<(), GlesError> {
        self.load(scene, fonts, stage)?;
        self.paint(scene, stage, video, target)
    }

    /// 영상 말고 그릴 것을 모두 GPU 에 올려 둔다.
    pub fn load(&mut self, scene: &Scene, fonts: &Fonts, stage: &mut Stage) -> Result<(), GlesError> {
        stage.prepare(scene, fonts);
        let gl = self.gl.clone();
        self.upload(&gl, scene, stage)
    }

    /// 마지막으로 올려 둔 것을 영상 위에 그린다. `scene`과 `stage`는 그때의 것 그대로여야 한다.
    pub fn paint(
        &mut self,
        scene: &Scene,
        stage: &Stage,
        video: Video<'_>,
        target: Target,
    ) -> Result<(), GlesError> {
        let gl = self.gl.clone();
        #[cfg(not(target_arch = "wasm32"))]
        let screen = target;
        #[cfg(not(target_arch = "wasm32"))]
        let target = self.before_correction(&gl, screen)?;
        let matrix = target.matrix(scene);
        if self.matrix != Some(matrix) {
            self.meshes.set_matrix(&gl, &matrix);
            self.quads.set_matrix(&gl, &matrix);
            self.matrix = Some(matrix);
        }
        // SAFETY: 이 컨텍스트가 묶인 스레드이고, 쓰는 이름은 모두 이 값이 만들어 들고 있는 것이다.
        unsafe {
            gl.bind_framebuffer(glow::FRAMEBUFFER, target.framebuffer);
            gl.viewport(0, 0, target.width, target.height);
            gl.disable(glow::SCISSOR_TEST);
            gl.disable(glow::DEPTH_TEST);
            gl.disable(glow::CULL_FACE);
            gl.disable(glow::DITHER);
            gl.disable(glow::BLEND);
            // 카메라가 화면을 모두 덮어도 지운다. 타일로 그리는 GPU 가 지난 화면을 다시 읽어 오지 않는다.
            let back = match video {
                Video::Behind => [0.0; 4],
                _ => scene.background.premultiplied(),
            };
            gl.clear_color(back[0], back[1], back[2], back[3]);
            gl.clear(glow::COLOR_BUFFER_BIT);
            gl.bind_vertex_array(Some(self.empty));
        }
        if let Some(view) = &scene.camera {
            self.camera.draw(&gl, view, video, &matrix)?;
        }
        self.draw_steps(&gl, scene, stage, &target);
        #[cfg(not(target_arch = "wasm32"))]
        if let Some(correct) = &self.correct {
            // SAFETY: 위와 같다.
            unsafe { gl.bind_vertex_array(Some(self.empty)) };
            correct.draw(&screen);
        }
        // SAFETY: 다음에 그릴 쪽이 우리 배열을 건드리지 않게 푼다.
        unsafe { gl.bind_vertex_array(None) };
        #[cfg(not(target_arch = "wasm32"))]
        check(&gl)?;
        Ok(())
    }

    /// 보정하기 전의 화면을 그릴 면. 보정이 없으면 `screen` 그대로다.
    #[cfg(not(target_arch = "wasm32"))]
    fn before_correction(&mut self, gl: &Rc<glow::Context>, screen: Target) -> Result<Target, GlesError> {
        if let Some(value) =
            self.correction.filter(|_| self.correct.as_ref().is_none_or(|c| !c.fits(&screen)))
        {
            self.correct = Some(CorrectPass::new(gl.clone(), value, &screen)?);
        }
        Ok(self.correct.as_ref().map_or(screen, |correct| correct.target(screen)))
    }

    fn upload(&mut self, gl: &glow::Context, scene: &Scene, stage: &mut Stage) -> Result<(), GlesError> {
        // 화면 크기가 바뀌어 새로 만든 `Stage`이면 판의 크기도 다르다.
        self.sprites.resize(gl, stage.sprites.width, stage.sprites.height)?;
        self.pictures.resize(gl, stage.pictures.width, stage.pictures.height)?;
        for upload in stage.sprites.take_uploads() {
            let s = upload.slot;
            self.sprites.write(gl, [s.x, s.y, s.width, s.height], bytemuck::cast_slice(&upload.texels));
        }
        for upload in stage.pictures.take_uploads() {
            let s = upload.slot;
            self.pictures.write(gl, [s.x, s.y, s.width, s.height], bytemuck::cast_slice(&upload.texels));
        }
        self.quads.upload(gl, &stage.instances);
        self.meshes.upload(gl, scene, &stage.thin)
    }

    fn draw_steps(&self, gl: &glow::Context, scene: &Scene, stage: &Stage, target: &Target) {
        self.sprites.bind(gl, SPRITES);
        self.pictures.bind(gl, PICTURES);
        self.meshes.bind_map(gl, THIN);
        // SAFETY: 이 컨텍스트가 묶인 스레드이다.
        unsafe {
            gl.enable(glow::BLEND);
            gl.blend_func(glow::ONE, glow::ONE_MINUS_SRC_ALPHA);
        }
        for step in &stage.steps {
            match step {
                Step::Mesh { indices, thin, hollow } => self.meshes.draw(gl, scene, indices, *thin, *hollow),
                Step::Quads { paint, range } => self.quads.draw(gl, *paint, range),
                Step::Clip(None) => {
                    // SAFETY: 상태만 바꾼다.
                    unsafe { gl.disable(glow::SCISSOR_TEST) };
                }
                Step::Clip(Some(rect)) => {
                    let [x, y, w, h] = target.scissor(scene, *rect);
                    // SAFETY: 상태만 바꾼다. 폭과 높이는 음수가 아니다.
                    unsafe {
                        gl.enable(glow::SCISSOR_TEST);
                        gl.scissor(x, y, w, h);
                    }
                }
            }
        }
        // SAFETY: 상태만 바꾼다.
        unsafe { gl.disable(glow::SCISSOR_TEST) };
    }
}

impl Drop for Renderer {
    fn drop(&mut self) {
        let gl = self.gl.clone();
        self.camera.delete(&gl);
        self.meshes.delete(&gl);
        self.quads.delete(&gl);
        self.sprites.delete(&gl);
        self.pictures.delete(&gl);
        // SAFETY: 이 값이 만든 이름이고 다시 쓰지 않는다.
        unsafe { gl.delete_vertex_array(self.empty) };
    }
}

/// 쌓인 GL 오류를 버린다. 녹화처럼 없어도 되는 일이 남긴 오류가 화면의 오류로 보이지 않게 한다.
#[cfg(not(target_arch = "wasm32"))]
pub fn forget_errors(gl: &glow::Context) {
    let _ = check(gl);
}

/// 쌓인 GL 오류를 모두 꺼내고, 있었으면 첫 번째를 알린다.
fn check(gl: &glow::Context) -> Result<(), GlesError> {
    // SAFETY: 이 컨텍스트가 묶인 스레드이다.
    let next = || unsafe { gl.get_error() };
    let first = next();
    if first == glow::NO_ERROR {
        return Ok(());
    }
    // 컨텍스트를 잃으면 오류가 끝없이 나올 수 있어 횟수를 막는다.
    for _ in 0..16 {
        if next() == glow::NO_ERROR {
            break;
        }
    }
    Err(GlesError(format!("GL 오류 0x{first:04x}")))
}
