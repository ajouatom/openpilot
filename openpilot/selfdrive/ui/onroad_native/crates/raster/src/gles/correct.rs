use std::rc::Rc;

use glow::HasContext;

use super::program::Program;
use super::texture::Texture;
use super::{GlesError, Target};

/// 패널마다 다른 색을 맞추는 값. 화면 색 `c`(0 ~ 1)를 `pow(matrix * pow(c, 2.2), exponent)`로 바꾼다.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Correction {
    /// 3x3, 열 우선
    pub matrix: [f32; 9],
    pub exponent: f32,
}

/// 다 그린 화면에 색 보정을 한 번 건다. 요소마다 걸면 반투명한 곳의 색이 달라진다.
pub(super) struct CorrectPass {
    gl: Rc<glow::Context>,
    program: Program,
    frame: Texture,
    framebuffer: glow::Framebuffer,
}

impl CorrectPass {
    pub fn new(gl: Rc<glow::Context>, value: Correction, target: &Target) -> Result<Self, GlesError> {
        let vertex = include_str!("shaders/correct.vert");
        let program = Program::new(&gl, vertex, include_str!("shaders/correct.frag"))?;
        program.sampler(&gl, "u_frame", 0);
        program.matrix(&gl, "u_matrix", &value.matrix);
        program.float(&gl, "u_exponent", value.exponent);
        let size = [target.width as u32, target.height as u32];
        let frame = Texture::new(&gl, glow::RGBA8, size[0], size[1], glow::NEAREST)?;
        // SAFETY: 이 컨텍스트가 묶인 스레드이고 텍스처는 방금 만들었다.
        let framebuffer = unsafe {
            let framebuffer = gl.create_framebuffer().map_err(GlesError)?;
            gl.bind_framebuffer(glow::FRAMEBUFFER, Some(framebuffer));
            frame.attach(&gl);
            framebuffer
        };
        let out = Self { gl, program, frame, framebuffer };
        // SAFETY: 위와 같다.
        if unsafe { out.gl.check_framebuffer_status(glow::FRAMEBUFFER) } != glow::FRAMEBUFFER_COMPLETE {
            return Err(GlesError("색을 보정할 면을 만들지 못했습니다".into()));
        }
        Ok(out)
    }

    pub fn fits(&self, target: &Target) -> bool {
        self.frame.size() == [target.width as u32, target.height as u32]
    }

    /// 보정하기 전의 화면을 그릴 곳
    pub fn target(&self, target: Target) -> Target {
        Target { framebuffer: Some(self.framebuffer), ..target }
    }

    /// 정점 배열은 부르는 쪽이 비워 둔 것을 묶어 둔다.
    pub fn draw(&self, target: &Target) {
        let gl = &self.gl;
        self.program.use_on(gl);
        self.frame.bind(gl, 0);
        // SAFETY: 이 컨텍스트가 묶인 스레드이다. 꼭짓점 없이 번호만으로 면 전체를 덮는다.
        unsafe {
            gl.bind_framebuffer(glow::FRAMEBUFFER, target.framebuffer);
            gl.disable(glow::BLEND);
            gl.draw_arrays(glow::TRIANGLE_STRIP, 0, 4);
        }
    }
}

impl Drop for CorrectPass {
    fn drop(&mut self) {
        self.program.delete(&self.gl);
        self.frame.delete(&self.gl);
        // SAFETY: 이 값이 만든 이름이고 다시 쓰지 않는다.
        unsafe { self.gl.delete_framebuffer(self.framebuffer) };
    }
}
