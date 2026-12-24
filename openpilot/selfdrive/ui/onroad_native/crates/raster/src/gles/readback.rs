use std::rc::Rc;

use glow::HasContext;

use super::{GlesError, Target, Turn};
use crate::cpu::Canvas;

/// 그린 결과를 메모리로 읽어내는 면.
pub struct Readback {
    gl: Rc<glow::Context>,
    framebuffer: glow::Framebuffer,
    color: glow::Renderbuffer,
    width: i32,
    height: i32,
}

impl Readback {
    pub fn new(gl: Rc<glow::Context>, width: usize, height: usize) -> Result<Self, GlesError> {
        let (width, height) = (width as i32, height as i32);
        // SAFETY: 이 컨텍스트가 묶인 스레드이다.
        unsafe {
            let color = gl.create_renderbuffer().map_err(GlesError)?;
            let framebuffer = gl.create_framebuffer().map_err(GlesError)?;
            gl.bind_renderbuffer(glow::RENDERBUFFER, Some(color));
            gl.renderbuffer_storage(glow::RENDERBUFFER, glow::RGBA8, width, height);
            gl.bind_framebuffer(glow::FRAMEBUFFER, Some(framebuffer));
            gl.framebuffer_renderbuffer(
                glow::FRAMEBUFFER,
                glow::COLOR_ATTACHMENT0,
                glow::RENDERBUFFER,
                Some(color),
            );
            let out = Self { gl: gl.clone(), framebuffer, color, width, height };
            if gl.check_framebuffer_status(glow::FRAMEBUFFER) != glow::FRAMEBUFFER_COMPLETE {
                return Err(GlesError("읽어낼 면을 만들지 못했습니다".into()));
            }
            Ok(out)
        }
    }

    pub fn target(&self) -> Target {
        Target {
            framebuffer: Some(self.framebuffer),
            width: self.width,
            height: self.height,
            turn: Turn::Offscreen,
        }
    }

    /// 맡긴 그리기가 끝날 때까지 기다린다.
    pub fn finish(&self) {
        // SAFETY: 이 컨텍스트가 묶인 스레드이다.
        unsafe { self.gl.finish() };
    }

    pub fn read(&self, canvas: &mut Canvas) {
        (canvas.width, canvas.height) = (self.width as usize, self.height as usize);
        canvas.pixels.resize(canvas.width * canvas.height, [0; 4]);
        // SAFETY: 받을 자리는 폭 x 높이 x 4 바이트이고 RGBA 는 줄 사이에 빈 칸이 없다.
        unsafe {
            self.gl.bind_framebuffer(glow::FRAMEBUFFER, Some(self.framebuffer));
            self.gl.pixel_store_i32(glow::PACK_ALIGNMENT, 1);
            self.gl.read_pixels(
                0,
                0,
                self.width,
                self.height,
                glow::RGBA,
                glow::UNSIGNED_BYTE,
                glow::PixelPackData::Slice(Some(canvas.pixels.as_flattened_mut())),
            );
        }
    }
}

impl Drop for Readback {
    fn drop(&mut self) {
        // SAFETY: 이 값이 만든 이름이고 다시 쓰지 않는다.
        unsafe {
            self.gl.delete_framebuffer(self.framebuffer);
            self.gl.delete_renderbuffer(self.color);
        }
    }
}
