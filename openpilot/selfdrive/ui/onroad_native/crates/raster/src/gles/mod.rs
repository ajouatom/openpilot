//! OpenGL ES 3.0 으로 그린다.

mod camera;
mod correct;
mod program;
mod readback;
mod texture;

use core::fmt;
use std::rc::Rc;

use glow::HasContext;
use scene::{Fonts, Rect, Scene, Vertex};

use crate::stage::{Instance, Step};
use crate::{Nv12, Stage};
use camera::CameraPass;
use correct::CorrectPass;
pub use correct::Correction;
use program::Program;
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
    /// dmabuf 를 그대로 묶은 `GL_TEXTURE_EXTERNAL_OES` 텍스처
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

/// 프레임마다 새로 채우는 버퍼들과 그 모양.
struct Buffers {
    mesh: glow::VertexArray,
    vertices: glow::Buffer,
    indices: glow::Buffer,
    quads: glow::VertexArray,
    instances: glow::Buffer,
    /// 꼭짓점 없이 네모 하나를 그릴 때
    empty: glow::VertexArray,
}

pub struct Renderer {
    gl: Rc<glow::Context>,
    mesh: Program,
    quad: Program,
    camera: CameraPass,
    buffers: Buffers,
    sprites: Texture,
    pictures: Texture,
    thin: Option<Texture>,
    thin_version: u64,
    correction: Option<Correction>,
    correct: Option<CorrectPass>,
}

const VERTEX_SIZE: i32 = size_of::<Vertex>() as i32;
const INSTANCE_SIZE: i32 = size_of::<Instance>() as i32;

impl Renderer {
    /// 컨텍스트를 만든 스레드에서만 부른다. 버릴 때도 같은 컨텍스트가 묶여 있어야 한다.
    pub fn new(gl: Rc<glow::Context>, stage: &Stage) -> Result<Self, GlesError> {
        let mesh = Program::new(&gl, include_str!("shaders/mesh.vert"), include_str!("shaders/mesh.frag"))?;
        mesh.sampler(&gl, "u_thin", 0);
        let quad = Program::new(&gl, include_str!("shaders/quad.vert"), include_str!("shaders/quad.frag"))?;
        quad.sampler(&gl, "u_sprites", 0);
        quad.sampler(&gl, "u_pictures", 1);
        Ok(Self {
            mesh,
            quad,
            camera: CameraPass::new(&gl)?,
            buffers: Buffers::new(&gl)?,
            sprites: Texture::new(&gl, glow::RG8, stage.sprites.width, stage.sprites.height, glow::NEAREST)?,
            pictures: Texture::new(
                &gl,
                glow::RGBA8,
                stage.pictures.width,
                stage.pictures.height,
                glow::LINEAR,
            )?,
            thin: None,
            thin_version: 0,
            correction: None,
            correct: None,
            gl,
        })
    }

    /// 다 그린 화면에 걸 패널 색 보정.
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
        stage.prepare(scene, fonts);
        self.upload(scene, stage)?;
        let gl = self.gl.clone();
        let screen = target;
        if let Some(value) =
            self.correction.filter(|_| self.correct.as_ref().is_none_or(|c| !c.fits(&screen)))
        {
            self.correct = Some(CorrectPass::new(gl.clone(), value, &screen)?);
        }
        let target = self.correct.as_ref().map_or(screen, |correct| correct.target(screen));
        let matrix = target.matrix(scene);
        // SAFETY: 이 컨텍스트가 묶인 스레드이고, 쓰는 이름은 모두 이 값이 만들어 들고 있는 것이다.
        unsafe {
            gl.bind_framebuffer(glow::FRAMEBUFFER, target.framebuffer);
            gl.viewport(0, 0, target.width, target.height);
            gl.disable(glow::SCISSOR_TEST);
            gl.disable(glow::DEPTH_TEST);
            gl.disable(glow::CULL_FACE);
            gl.disable(glow::DITHER);
            gl.disable(glow::BLEND);
            let back = match video {
                Video::Behind => [0.0; 4],
                _ => scene.background.premultiplied(),
            };
            gl.clear_color(back[0], back[1], back[2], back[3]);
            gl.clear(glow::COLOR_BUFFER_BIT);
        }
        if let Some(view) = &scene.camera {
            // SAFETY: 위와 같다.
            unsafe { gl.bind_vertex_array(Some(self.buffers.empty)) };
            self.camera.draw(&gl, view, video, &matrix)?;
        }
        self.draw_steps(scene, stage, &target, &matrix);
        if let Some(correct) = &self.correct {
            // SAFETY: 위와 같다.
            unsafe { gl.bind_vertex_array(Some(self.buffers.empty)) };
            correct.draw(&screen);
        }
        check(&gl)
    }

    fn upload(&mut self, scene: &Scene, stage: &mut Stage) -> Result<(), GlesError> {
        let gl = &self.gl;
        for upload in stage.sprites.take_uploads() {
            let s = upload.slot;
            self.sprites.write(gl, [s.x, s.y, s.width, s.height], bytemuck::cast_slice(&upload.texels));
        }
        for upload in stage.pictures.take_uploads() {
            let s = upload.slot;
            self.pictures.write(gl, [s.x, s.y, s.width, s.height], bytemuck::cast_slice(&upload.texels));
        }
        let map = &stage.thin;
        if self.thin_version != map.version {
            let size = [map.width as u32, map.height as u32];
            let texture = match self.thin.take() {
                Some(texture) if texture.size() == size => texture,
                old => {
                    if let Some(old) = old {
                        old.delete(gl);
                    }
                    Texture::new(gl, glow::R8, size[0], size[1], glow::LINEAR)?
                }
            };
            texture.write(gl, [0, 0, size[0], size[1]], &map.cells);
            self.thin = Some(texture);
            self.thin_version = map.version;
        }
        // SAFETY: Vertex 는 repr(C) 이고 빈 칸이 없어(4 + 4 + 8 바이트) 바이트로 읽어도 된다.
        let vertices = unsafe {
            core::slice::from_raw_parts(
                scene.vertices.as_ptr().cast::<u8>(),
                size_of_val(&scene.vertices[..]),
            )
        };
        // SAFETY: 이 컨텍스트가 묶인 스레드이고 버퍼는 이 값이 들고 있다. 정점 배열을 풀어 두어야
        // 색인 버퍼를 묶을 때 앞에 쓰던 배열이 바뀌지 않는다.
        unsafe {
            gl.bind_vertex_array(None);
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.buffers.vertices));
            gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, vertices, glow::STREAM_DRAW);
            gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(self.buffers.indices));
            gl.buffer_data_u8_slice(
                glow::ELEMENT_ARRAY_BUFFER,
                bytemuck::cast_slice(&scene.indices),
                glow::STREAM_DRAW,
            );
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.buffers.instances));
            gl.buffer_data_u8_slice(
                glow::ARRAY_BUFFER,
                bytemuck::cast_slice(&stage.instances),
                glow::STREAM_DRAW,
            );
        }
        Ok(())
    }

    fn draw_steps(&self, scene: &Scene, stage: &Stage, target: &Target, matrix: &[f32; 9]) {
        let gl = &self.gl;
        self.mesh.use_on(gl);
        self.mesh.matrix(gl, "u_to_clip", matrix);
        self.mesh.vec2(gl, "u_size", [scene.width, scene.height]);
        self.quad.use_on(gl);
        self.quad.matrix(gl, "u_to_clip", matrix);
        // SAFETY: 이 컨텍스트가 묶인 스레드이다.
        unsafe {
            gl.enable(glow::BLEND);
            gl.blend_func(glow::ONE, glow::ONE_MINUS_SRC_ALPHA);
        }
        for step in &stage.steps {
            match step {
                Step::Mesh { indices, thin, hollow } => {
                    self.bind_mesh(scene, *thin, *hollow);
                    let count = (indices.end - indices.start) as i32;
                    // SAFETY: 색인은 방금 올린 꼭짓점만 가리킨다.
                    unsafe {
                        gl.draw_elements(
                            glow::TRIANGLES,
                            count,
                            glow::UNSIGNED_INT,
                            indices.start as i32 * 4,
                        );
                    }
                }
                Step::Instances(range) => {
                    self.bind_instances(range.start as i32 * INSTANCE_SIZE);
                    // SAFETY: 방금 올린 네모들만 그린다.
                    unsafe {
                        gl.draw_arrays_instanced(
                            glow::TRIANGLE_STRIP,
                            0,
                            4,
                            (range.end - range.start) as i32,
                        );
                    }
                }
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
        // SAFETY: 다음에 그릴 쪽이 우리 배열을 건드리지 않게 푼다.
        unsafe {
            gl.disable(glow::SCISSOR_TEST);
            gl.bind_vertex_array(None);
        }
    }

    fn bind_mesh(&self, scene: &Scene, thin: f32, hollow: bool) {
        let gl = &self.gl;
        self.mesh.use_on(gl);
        self.mesh.float(gl, "u_strength", thin);
        let hole = scene.thin.hole.filter(|_| hollow);
        if let Some(hole) = hole {
            let (center, r) = (hole.rect.center(), hole.rect);
            self.mesh.vec4(gl, "u_hole", [center.x, center.y, r.w / 2.0, r.h / 2.0]);
        }
        let edge = hole.map_or([0.0; 2], |hole| [hole.radius, scene.thin.hole_strength]);
        self.mesh.vec2(gl, "u_hole_edge", edge);
        if let Some(texture) = &self.thin {
            texture.bind(gl, 0);
        }
        // SAFETY: 이 값이 만든 배열이다.
        unsafe { gl.bind_vertex_array(Some(self.buffers.mesh)) };
    }

    /// GLES 3.0 에는 첫 네모를 고르는 호출이 없어 읽는 자리를 옮긴다.
    fn bind_instances(&self, start: i32) {
        let gl = &self.gl;
        self.quad.use_on(gl);
        self.sprites.bind(gl, 0);
        self.pictures.bind(gl, 1);
        // SAFETY: 이 값이 만든 배열과 버퍼이고, 속성 자리는 Instance 의 칸과 같다.
        unsafe {
            gl.bind_vertex_array(Some(self.buffers.quads));
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.buffers.instances));
            for slot in 0..5 {
                gl.vertex_attrib_pointer_f32(
                    slot,
                    4,
                    glow::FLOAT,
                    false,
                    INSTANCE_SIZE,
                    start + slot as i32 * 16,
                );
            }
        }
    }
}

impl Drop for Renderer {
    fn drop(&mut self) {
        let gl = self.gl.clone();
        self.mesh.delete(&gl);
        self.quad.delete(&gl);
        self.camera.delete(&gl);
        self.sprites.delete(&gl);
        self.pictures.delete(&gl);
        if let Some(thin) = &self.thin {
            thin.delete(&gl);
        }
        let b = &self.buffers;
        // SAFETY: 이 값이 만든 이름이고 다시 쓰지 않는다.
        unsafe {
            for array in [b.mesh, b.quads, b.empty] {
                gl.delete_vertex_array(array);
            }
            for buffer in [b.vertices, b.indices, b.instances] {
                gl.delete_buffer(buffer);
            }
        }
    }
}

impl Buffers {
    fn new(gl: &glow::Context) -> Result<Self, GlesError> {
        // SAFETY: 이 컨텍스트가 묶인 스레드이다. 속성 자리는 Vertex 의 칸과 같다.
        unsafe {
            let array = || gl.create_vertex_array().map_err(GlesError);
            let buffer = || gl.create_buffer().map_err(GlesError);
            let out = Self {
                mesh: array()?,
                vertices: buffer()?,
                indices: buffer()?,
                quads: array()?,
                instances: buffer()?,
                empty: array()?,
            };
            gl.bind_vertex_array(Some(out.mesh));
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(out.vertices));
            gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(out.indices));
            gl.enable_vertex_attrib_array(0);
            gl.vertex_attrib_pointer_f32(0, 2, glow::FLOAT, false, VERTEX_SIZE, 0);
            gl.enable_vertex_attrib_array(1);
            gl.vertex_attrib_pointer_f32(1, 4, glow::UNSIGNED_SHORT, true, VERTEX_SIZE, 8);
            gl.bind_vertex_array(Some(out.quads));
            for slot in 0..5 {
                gl.enable_vertex_attrib_array(slot);
                gl.vertex_attrib_divisor(slot, 1);
            }
            gl.bind_vertex_array(None);
            Ok(out)
        }
    }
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
