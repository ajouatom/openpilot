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

impl Correction {
    /// 보정한 색 `c`를 되돌리는 값. `pow(matrix * pow(c, exponent), 1 / 2.2)`로 바꾼다. 되돌릴 수 없으면 `None`
    pub(super) fn inverse(&self) -> Option<Self> {
        let m = &self.matrix;
        let minor = |a: usize, b: usize, c: usize, d: usize| m[a] * m[d] - m[b] * m[c];
        let cofactors = [
            minor(4, 5, 7, 8),
            minor(2, 1, 8, 7),
            minor(1, 2, 4, 5),
            minor(5, 3, 8, 6),
            minor(0, 2, 6, 8),
            minor(2, 0, 5, 3),
            minor(3, 4, 6, 7),
            minor(1, 0, 7, 6),
            minor(0, 1, 3, 4),
        ];
        let scale = m[0] * cofactors[0] + m[1] * cofactors[3] + m[2] * cofactors[6];
        let sound = scale.abs() > 1e-6 && self.exponent > 1e-6;
        sound.then(|| Self { matrix: cofactors.map(|v| v / scale), exponent: 1.0 / self.exponent })
    }

    /// 셰이더와 같은 식
    pub(super) fn apply(&self, color: [f32; 3]) -> [f32; 3] {
        let [r, g, b] = color.map(|c| c.powf(2.2));
        let m = &self.matrix;
        [0, 1, 2].map(|i| (m[i] * r + m[i + 3] * g + m[i + 6] * b).clamp(0.0, 1.0).powf(self.exponent))
    }
}

const FETCH_EXTENSION: &str = "GL_EXT_shader_framebuffer_fetch";
const FETCH: &str = "#version 300 es\n#extension GL_EXT_shader_framebuffer_fetch : require\n#define FETCH\n";
const COPY: &str = "#version 300 es\n";

/// 다 그린 화면에 색 보정을 한 번 건다. 요소마다 걸면 반투명한 곳의 색이 달라진다.
pub(super) struct CorrectPass {
    gl: Rc<glow::Context>,
    program: Program,
    /// 보정하기 전의 화면을 따로 그려 둘 곳. 칠한 색을 그 자리에서 읽을 수 있으면 없다
    frame: Option<Frame>,
}

struct Frame {
    texture: Texture,
    framebuffer: glow::Framebuffer,
}

impl CorrectPass {
    pub fn new(gl: Rc<glow::Context>, value: Correction, target: &Target) -> Result<Self, GlesError> {
        if gl.supported_extensions().contains(FETCH_EXTENSION) {
            let pass = Self::fetching(gl.clone(), value)?;
            if pass.is_right_on(value, target)? {
                return Ok(pass);
            }
            eprintln!("carrot_onroad: 칠한 색을 바로 읽지 못해 화면을 옮겨 가며 색을 보정합니다");
        }
        Self::copying(gl, value, target)
    }

    /// 드라이버가 된다고 해 놓고 틀린 색을 읽으면 오류 없이 화면 전체가 틀린다. 그릴 면에 두 색을 칠해 미리 본다.
    fn is_right_on(&self, value: Correction, target: &Target) -> Result<bool, GlesError> {
        const SAMPLES: [[f32; 3]; 2] = [[0.8, 0.4, 0.2], [0.2, 0.6, 1.0]];
        let gl = &self.gl;
        let (width, half) = (target.width, target.height / 2);
        let mut seen = [[0; 4]; 2];
        // SAFETY: 이 컨텍스트가 묶인 스레드이고, 받을 자리는 RGBA 한 px 의 4 바이트이다.
        unsafe {
            let empty = gl.create_vertex_array().map_err(GlesError)?;
            gl.bind_vertex_array(Some(empty));
            gl.bind_framebuffer(glow::FRAMEBUFFER, target.framebuffer);
            gl.viewport(0, 0, width, target.height);
            gl.enable(glow::SCISSOR_TEST);
            for ([r, g, b], y) in SAMPLES.into_iter().zip([0, half]) {
                gl.scissor(0, y, width, target.height - half);
                gl.clear_color(r, g, b, 1.0);
                gl.clear(glow::COLOR_BUFFER_BIT);
            }
            gl.disable(glow::SCISSOR_TEST);
            self.draw(target);
            gl.bind_vertex_array(None);
            gl.delete_vertex_array(empty);
            for (pixel, y) in seen.iter_mut().zip([half / 2, half + half / 2]) {
                let into = glow::PixelPackData::Slice(Some(pixel));
                gl.read_pixels(width / 2, y, 1, 1, glow::RGBA, glow::UNSIGNED_BYTE, into);
            }
        }
        let near = |(sample, seen): ([f32; 3], [u8; 4])| {
            let right = value.apply(sample).map(|c| c * 255.0);
            right.iter().zip(seen).all(|(right, seen)| (right - f32::from(seen)).abs() <= 4.0)
        };
        Ok(SAMPLES.into_iter().zip(seen).all(near))
    }

    /// 타일로 그리는 GPU 는 칠한 색을 타일 메모리에서 바로 읽는다. 화면 한 장을 메모리에 쓰고 다시 읽는 일이 없다.
    fn fetching(gl: Rc<glow::Context>, value: Correction) -> Result<Self, GlesError> {
        Ok(Self { program: program(&gl, FETCH, value)?, frame: None, gl })
    }

    fn copying(gl: Rc<glow::Context>, value: Correction, target: &Target) -> Result<Self, GlesError> {
        let program = program(&gl, COPY, value)?;
        program.sampler(&gl, "u_frame", 0);
        let frame = Some(Frame::new(&gl, target)?);
        Ok(Self { gl, program, frame })
    }

    pub fn fits(&self, target: &Target) -> bool {
        let size = [target.width as u32, target.height as u32];
        self.frame.as_ref().is_none_or(|frame| frame.texture.size() == size)
    }

    /// 보정하기 전의 화면을 그릴 곳
    pub fn target(&self, target: Target) -> Target {
        self.frame.as_ref().map_or(target, |frame| Target { framebuffer: Some(frame.framebuffer), ..target })
    }

    /// 정점 배열은 부르는 쪽이 비워 둔 것을 묶어 둔다.
    pub fn draw(&self, target: &Target) {
        let gl = &self.gl;
        self.program.use_on(gl);
        if let Some(frame) = &self.frame {
            frame.texture.bind(gl, 0);
            // SAFETY: 이 컨텍스트가 묶인 스레드이다.
            unsafe { gl.bind_framebuffer(glow::FRAMEBUFFER, target.framebuffer) };
        }
        // SAFETY: 위와 같다. 꼭짓점 없이 번호만으로 면 전체를 덮는다.
        unsafe {
            gl.disable(glow::BLEND);
            gl.draw_arrays(glow::TRIANGLE_STRIP, 0, 4);
        }
    }
}

impl Frame {
    fn new(gl: &glow::Context, target: &Target) -> Result<Self, GlesError> {
        let size = [target.width as u32, target.height as u32];
        let texture = Texture::new(gl, glow::RGBA8, size[0], size[1], glow::NEAREST)?;
        // SAFETY: 이 컨텍스트가 묶인 스레드이고 텍스처는 방금 만들었다.
        let (framebuffer, status) = unsafe {
            let framebuffer = gl.create_framebuffer().map_err(GlesError)?;
            gl.bind_framebuffer(glow::FRAMEBUFFER, Some(framebuffer));
            texture.attach(gl);
            (framebuffer, gl.check_framebuffer_status(glow::FRAMEBUFFER))
        };
        match status {
            glow::FRAMEBUFFER_COMPLETE => Ok(Self { texture, framebuffer }),
            _ => Err(GlesError("색을 보정할 면을 만들지 못했습니다".into())),
        }
    }
}

impl Drop for CorrectPass {
    fn drop(&mut self) {
        self.program.delete(&self.gl);
        if let Some(frame) = &self.frame {
            frame.texture.delete(&self.gl);
            // SAFETY: 이 값이 만든 이름이고 다시 쓰지 않는다.
            unsafe { self.gl.delete_framebuffer(frame.framebuffer) };
        }
    }
}

fn program(gl: &glow::Context, head: &str, value: Correction) -> Result<Program, GlesError> {
    let fragment = [head, include_str!("shaders/correct.frag")];
    let program = Program::new(gl, &[include_str!("shaders/correct.vert")], &fragment)?;
    program.use_on(gl);
    program.matrix(gl, "u_matrix", &value.matrix);
    program.float(gl, "u_exponent", value.exponent);
    Ok(program)
}

#[cfg(test)]
mod tests {
    use platform::egl::Offscreen;

    use super::*;
    use crate::cpu::Canvas;
    use crate::gles::Readback;

    #[test]
    fn a_correction_can_be_undone() {
        let value = Correction { matrix: [0.9, 0.1, 0.02, 0.03, 0.8, 0.1, 0.01, -0.1, 1.0], exponent: 0.45 };
        let undo = value.inverse().unwrap();
        for color in [[0.2, 0.5, 0.7], [0.6, 0.6, 0.6], [0.7, 0.3, 0.4]] {
            let c = value.apply(color).map(|v| v.powf(undo.exponent));
            let m = &undo.matrix;
            let back = [0, 1, 2].map(|i| (m[i] * c[0] + m[i + 3] * c[1] + m[i + 6] * c[2]).powf(1.0 / 2.2));
            assert!(color.iter().zip(back).all(|(a, b)| (a - b).abs() < 1e-3), "{color:?} {back:?}");
        }
        assert_eq!(Correction { matrix: [0.0; 9], exponent: 1.0 }.inverse(), None);
    }

    /// 기기에 따라 둘 가운데 하나를 쓴다. 어느 쪽이든 같은 색이 나와야 한다.
    #[test]
    fn reading_in_place_gives_the_same_colors_as_copying() {
        let Ok(offscreen) = Offscreen::new() else {
            eprintln!("건너뜀: 화면 없는 EGL 이 없습니다");
            return;
        };
        let gl = offscreen.gl();
        let value = Correction { matrix: [0.9, 0.1, 0.0, 0.0, 0.8, 0.1, 0.0, -0.1, 1.0], exponent: 0.45 };
        let Ok(fetching) = CorrectPass::fetching(gl.clone(), value) else {
            eprintln!("건너뜀: 칠한 색을 바로 읽지 못합니다");
            return;
        };
        let readback = Readback::new(gl.clone(), 16, 16).unwrap();
        assert!(fetching.is_right_on(value, &readback.target()).unwrap());
        let other = Correction { exponent: 0.6, ..value };
        assert!(!fetching.is_right_on(other, &readback.target()).unwrap());
        let copying = CorrectPass::copying(gl.clone(), value, &readback.target()).unwrap();
        // SAFETY: 이 컨텍스트가 묶인 스레드이다.
        let empty = unsafe { gl.create_vertex_array() }.unwrap();
        let paint = |pass: &CorrectPass| {
            let target = readback.target();
            // SAFETY: 위와 같다. 가로줄마다 다른 색으로 지운다.
            unsafe {
                gl.bind_vertex_array(Some(empty));
                gl.bind_framebuffer(glow::FRAMEBUFFER, pass.target(target).framebuffer);
                gl.viewport(0, 0, target.width, target.height);
                gl.enable(glow::SCISSOR_TEST);
                for y in 0..target.height {
                    let k = y as f32 / 15.0;
                    gl.scissor(0, y, target.width, 1);
                    gl.clear_color(k, 1.0 - k, k * k, k);
                    gl.clear(glow::COLOR_BUFFER_BIT);
                }
                gl.disable(glow::SCISSOR_TEST);
            }
            pass.draw(&target);
            let mut canvas = Canvas::default();
            readback.read(&mut canvas);
            canvas.pixels
        };
        let (expected, pixels) = (paint(&copying), paint(&fetching));
        let gap = |(a, b): (&[u8; 4], &[u8; 4])| (0..4).map(|c| a[c].abs_diff(b[c])).max();
        assert!(expected.iter().zip(&pixels).map(gap).max() <= Some(Some(1)));
        assert!(expected[0] != expected[255]);
    }
}
