//! 화면에 나간 그림을 작은 NV12 로 옮겨 적는다. 녹화가 쓴다. GPU 를 기다리지 않으므로 화면이 늦어지지 않는다.

use std::rc::Rc;

use glow::HasContext;

use super::camera::{EXTERNAL, MEMORY, TEXTURE_EXTERNAL};
use super::program::Program;
use super::texture::Texture;
use super::{Correction, GlesError, Turn, check};

/// NV12 한 장이 메모리에 놓이는 모양.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Nv12Layout {
    pub width: u32,
    pub height: u32,
    /// 한 줄의 바이트 수. 4의 배수
    pub stride: u32,
    /// 색 평면이 시작하는 바이트. `stride`의 배수
    pub uv_offset: u32,
}

impl Nv12Layout {
    fn rows(&self) -> u32 {
        self.uv_offset / self.stride + self.height / 2
    }

    pub fn bytes(&self) -> usize {
        self.stride as usize * self.rows() as usize
    }

    fn is_sound(&self) -> bool {
        let Self { width, height, stride, uv_offset } = *self;
        let even = width > 0 && height > 0 && width.is_multiple_of(2) && height.is_multiple_of(2);
        even && stride >= width
            && stride.is_multiple_of(4)
            && uv_offset.is_multiple_of(stride)
            && uv_offset / stride >= height
    }
}

/// 옮겨 적을 그림.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Picture {
    /// 화면에 나간 버퍼를 그대로 묶은 `GL_TEXTURE_EXTERNAL_OES`
    External(glow::Texture),
    /// 보통 텍스처. 시험에 쓴다
    Plain(glow::Texture),
}

/// 옮기는 중인 한 장.
struct Pending {
    fence: glow::Fence,
    at_ns: u64,
}

/// 한 번에 한 장만 옮긴다. 앞 장을 아직 가져가지 않았으면 새 장을 건너뛴다.
pub struct ScreenCopy {
    gl: Rc<glow::Context>,
    program: Program,
    layout: Nv12Layout,
    texture: Texture,
    framebuffer: glow::Framebuffer,
    buffer: glow::Buffer,
    empty: glow::VertexArray,
    pending: Option<Pending>,
}

impl ScreenCopy {
    /// 그림에 패널 색 보정이 걸려 있으면 `correction`에 그 값을 준다. 녹화에는 되돌린 색을 적는다.
    /// `turn`은 그림을 그릴 때의 방향이다.
    pub fn new(
        gl: Rc<glow::Context>,
        layout: Nv12Layout,
        turn: Turn,
        correction: Option<Correction>,
        external: bool,
    ) -> Result<Self, GlesError> {
        if !layout.is_sound() {
            return Err(GlesError(format!("녹화할 크기가 맞지 않습니다: {layout:?}")));
        }
        let undo = correction.and_then(|value| value.inverse());
        let program = Program::new(
            &gl,
            &[include_str!("shaders/correct.vert")],
            &[
                if external { EXTERNAL } else { MEMORY },
                if undo.is_some() { "#define CORRECTED\n" } else { "" },
                include_str!("shaders/copy.frag"),
            ],
        )?;
        program.sampler(&gl, "u_screen", 0);
        program.vec2(&gl, "u_size", [layout.width as f32, layout.height as f32]);
        program.float(&gl, "u_chroma_row", (layout.uv_offset / layout.stride) as f32);
        program.matrix(&gl, "u_place", &place(turn));
        if let Some(undo) = undo {
            program.matrix(&gl, "u_matrix", &undo.matrix);
            program.float(&gl, "u_exponent", undo.exponent);
        }
        let texture = Texture::new(&gl, glow::RGBA8, layout.stride / 4, layout.rows(), glow::NEAREST)?;
        // SAFETY: 이 컨텍스트가 묶인 스레드이고 이름은 이 값이 들고 있다가 지운다.
        let (copy, status) = unsafe {
            let framebuffer = gl.create_framebuffer().map_err(GlesError)?;
            gl.bind_framebuffer(glow::FRAMEBUFFER, Some(framebuffer));
            texture.attach(&gl);
            let status = gl.check_framebuffer_status(glow::FRAMEBUFFER);
            let buffer = gl.create_buffer().map_err(GlesError)?;
            gl.bind_buffer(glow::PIXEL_PACK_BUFFER, Some(buffer));
            gl.buffer_data_size(glow::PIXEL_PACK_BUFFER, layout.bytes() as i32, glow::STREAM_READ);
            gl.bind_buffer(glow::PIXEL_PACK_BUFFER, None);
            let empty = gl.create_vertex_array().map_err(GlesError)?;
            let copy = Self {
                gl: gl.clone(),
                program,
                layout,
                texture,
                framebuffer,
                buffer,
                empty,
                pending: None,
            };
            (copy, status)
        };
        if status != glow::FRAMEBUFFER_COMPLETE {
            return Err(GlesError("녹화할 면을 만들지 못했습니다".into()));
        }
        check(&gl)?;
        Ok(copy)
    }

    /// 옮기는 중인 장이 없다.
    pub fn is_free(&self) -> bool {
        self.pending.is_none()
    }

    /// 옮기기를 맡기고 바로 돌아온다. `at_ns`는 이 그림이 화면에 나간 때다.
    pub fn start(&mut self, picture: Picture, at_ns: u64) -> Result<(), GlesError> {
        if self.pending.is_some() {
            return Ok(());
        }
        let gl = &self.gl;
        let (width, rows) = (self.layout.stride as i32 / 4, self.layout.rows() as i32);
        let (kind, texture) = match picture {
            Picture::External(texture) => (TEXTURE_EXTERNAL, texture),
            Picture::Plain(texture) => (glow::TEXTURE_2D, texture),
        };
        self.program.use_on(gl);
        // SAFETY: 이 컨텍스트가 묶인 스레드이다. 읽은 것은 크기를 맞춰 둔 버퍼로 가고 우리 메모리는 건드리지 않는다.
        let fence = unsafe {
            gl.active_texture(glow::TEXTURE0);
            gl.bind_texture(kind, Some(texture));
            gl.bind_framebuffer(glow::FRAMEBUFFER, Some(self.framebuffer));
            gl.viewport(0, 0, width, rows);
            gl.disable(glow::SCISSOR_TEST);
            gl.disable(glow::BLEND);
            // 타일로 그리는 GPU 가 지난 그림을 다시 읽어 오지 않게 한다.
            gl.invalidate_framebuffer(glow::FRAMEBUFFER, &[glow::COLOR_ATTACHMENT0]);
            gl.bind_vertex_array(Some(self.empty));
            gl.draw_arrays(glow::TRIANGLE_STRIP, 0, 4);
            gl.bind_vertex_array(None);
            gl.bind_buffer(glow::PIXEL_PACK_BUFFER, Some(self.buffer));
            let into = glow::PixelPackData::BufferOffset(0);
            gl.pixel_store_i32(glow::PACK_ALIGNMENT, 4);
            gl.read_pixels(0, 0, width, rows, glow::RGBA, glow::UNSIGNED_BYTE, into);
            gl.bind_buffer(glow::PIXEL_PACK_BUFFER, None);
            let fence = gl.fence_sync(glow::SYNC_GPU_COMMANDS_COMPLETE, 0).map_err(GlesError)?;
            gl.flush();
            fence
        };
        self.pending = Some(Pending { fence, at_ns });
        check(&self.gl)
    }

    /// 다 옮긴 한 장이 있으면 바이트와 화면에 나간 때를 `give`에 준다. GPU 가 아직이면 거짓이다.
    pub fn take(&mut self, give: impl FnOnce(&[u8], u64)) -> Result<bool, GlesError> {
        let Some(Pending { fence, at_ns }) = self.pending else { return Ok(false) };
        let gl = &self.gl;
        // SAFETY: 이 컨텍스트가 묶인 스레드이고, 기다리지 않고 묻기만 한다.
        match unsafe { gl.client_wait_sync(fence, 0, 0) } {
            glow::ALREADY_SIGNALED | glow::CONDITION_SATISFIED => {}
            glow::TIMEOUT_EXPIRED => return Ok(false),
            _ => return Err(GlesError("녹화할 그림을 기다리지 못했습니다".into())),
        }
        self.pending = None;
        let bytes = self.layout.bytes();
        // SAFETY: 펜스가 끝나 GPU 는 이 버퍼를 다 썼다. 붙인 메모리는 `bytes`만큼이고 떼기 전까지만 빌려준다.
        unsafe {
            gl.delete_sync(fence);
            gl.bind_buffer(glow::PIXEL_PACK_BUFFER, Some(self.buffer));
            let mapped =
                gl.map_buffer_range(glow::PIXEL_PACK_BUFFER, 0, bytes as i32, glow::MAP_READ_BIT);
            if !mapped.is_null() {
                give(core::slice::from_raw_parts(mapped, bytes), at_ns);
                gl.unmap_buffer(glow::PIXEL_PACK_BUFFER);
            }
            gl.bind_buffer(glow::PIXEL_PACK_BUFFER, None);
            if mapped.is_null() {
                return Err(GlesError("녹화할 그림을 읽지 못했습니다".into()));
            }
        }
        check(gl).map(|()| true)
    }
}

impl Drop for ScreenCopy {
    fn drop(&mut self) {
        let gl = &self.gl;
        self.program.delete(gl);
        self.texture.delete(gl);
        // SAFETY: 이 값이 만든 이름이고 다시 쓰지 않는다.
        unsafe {
            gl.delete_framebuffer(self.framebuffer);
            gl.delete_buffer(self.buffer);
            gl.delete_vertex_array(self.empty);
            if let Some(pending) = &self.pending {
                gl.delete_sync(pending.fence);
            }
        }
    }
}

/// 바로 선 영상의 자리(0 ~ 1)를 그림 메모리의 자리로 옮기는 3x3 행렬(열 우선). 창에 그린 그림은 메모리의 첫 줄이
/// 맨 위라 위아래가 GL 과 반대다.
fn place(turn: Turn) -> [f32; 9] {
    let [x, y] = turn.axes();
    let down = [-y[0] / 2.0, -y[1] / 2.0, (1.0 - y[2]) / 2.0];
    [x[0] / 2.0, down[0], 0.0, x[1] / 2.0, down[1], 0.0, (x[2] + 1.0) / 2.0, down[2], 1.0]
}

#[cfg(test)]
mod tests {
    use platform::egl::Offscreen;

    use super::*;

    const WIDTH: usize = 32;
    const HEIGHT: usize = 16;

    /// 왼쪽 위는 흰색, 오른쪽 위는 빨강, 왼쪽 아래는 파랑, 오른쪽 아래는 회색인 화면
    fn color(x: usize, y: usize) -> [u8; 4] {
        match (x < WIDTH / 2, y < HEIGHT / 2) {
            (true, true) => [255, 255, 255, 255],
            (false, true) => [255, 0, 0, 255],
            (true, false) => [0, 0, 255, 255],
            (false, false) => [128, 128, 128, 255],
        }
    }

    /// 그 색의 BT.709 밝기와 색
    fn expected([r, g, b, _]: [u8; 4]) -> [f32; 3] {
        let [r, g, b] = [r, g, b].map(|v| f32::from(v) / 255.0);
        let y = 0.2126 * r + 0.7152 * g + 0.0722 * b;
        [16.0 + 219.0 * y, 128.0 + 224.0 * (b - y) / 1.8556, 128.0 + 224.0 * (r - y) / 1.5748]
    }

    /// 패널에 돌려 그린 그림의 메모리. 첫 줄이 패널 맨 위다.
    fn panel(turn: Turn, paint: impl Fn([u8; 4]) -> [u8; 4]) -> ([u32; 2], Vec<u8>) {
        let mut pixels = vec![[0; 4]; WIDTH * HEIGHT];
        for y in 0..HEIGHT {
            for x in 0..WIDTH {
                let (column, row) = match turn {
                    // 화면 왼쪽 위가 패널 오른쪽 위로 간다.
                    Turn::Clockwise => (HEIGHT - 1 - y, x),
                    Turn::Counterclockwise => (y, WIDTH - 1 - x),
                    Turn::Upright | Turn::Offscreen => (x, y),
                };
                let stride = if turn == Turn::Upright { WIDTH } else { HEIGHT };
                pixels[row * stride + column] = paint(color(x, y));
            }
        }
        let size = if turn == Turn::Upright { [WIDTH, HEIGHT] } else { [HEIGHT, WIDTH] };
        (size.map(|v| v as u32), pixels.into_flattened())
    }

    fn copied(
        gl: &Rc<glow::Context>,
        turn: Turn,
        correction: Option<Correction>,
        paint: impl Fn([u8; 4]) -> [u8; 4],
    ) -> (Nv12Layout, Vec<u8>) {
        let ([width, height], pixels) = panel(turn, paint);
        // SAFETY: 이 컨텍스트가 묶인 스레드이고, 그림의 길이는 폭 x 높이 x 4 이다.
        let texture = unsafe {
            let texture = gl.create_texture().unwrap();
            gl.bind_texture(glow::TEXTURE_2D, Some(texture));
            gl.tex_storage_2d(glow::TEXTURE_2D, 1, glow::RGBA8, width as i32, height as i32);
            let data = glow::PixelUnpackData::Slice(Some(&pixels));
            let (w, h, bytes) = (width as i32, height as i32, glow::UNSIGNED_BYTE);
            gl.tex_sub_image_2d(glow::TEXTURE_2D, 0, 0, 0, w, h, glow::RGBA, bytes, data);
            gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_MIN_FILTER, glow::LINEAR as i32);
            texture
        };
        // 줄 끝과 두 평면 사이에 빈칸이 있는 모양이다. 압축 칩이 그렇게 받는다.
        let layout = Nv12Layout { width: 16, height: 8, stride: 24, uv_offset: 24 * 12 };
        let mut copy = ScreenCopy::new(gl.clone(), layout, turn, correction, false).unwrap();
        assert!(!copy.take(|_, _| panic!("아직 맡기지 않았다")).unwrap());
        copy.start(Picture::Plain(texture), 7).unwrap();
        // 앞 장을 가져가기 전에 맡긴 것은 건너뛴다.
        copy.start(Picture::Plain(texture), 8).unwrap();
        // SAFETY: 이 컨텍스트가 묶인 스레드이다.
        unsafe { gl.finish() };
        let mut out = Vec::new();
        let taken = copy.take(|bytes, at_ns| {
            assert_eq!(at_ns, 7);
            out = bytes.to_vec();
        });
        assert!(taken.unwrap());
        assert!(!copy.take(|_, _| panic!("이미 가져갔다")).unwrap());
        (layout, out)
    }

    fn assert_picture(layout: Nv12Layout, bytes: &[u8], turn: Turn) {
        assert_eq!(bytes.len(), layout.bytes());
        for y in 0..layout.height as usize {
            for x in 0..layout.width as usize {
                // 두 색이 만나는 곳은 섞인다.
                if (6..10).contains(&x) || (2..6).contains(&y) {
                    continue;
                }
                let [luma, u, v] = expected(color(x * 2, y * 2));
                let chroma = layout.uv_offset as usize + y / 2 * layout.stride as usize + x / 2 * 2;
                let found = [bytes[y * layout.stride as usize + x], bytes[chroma], bytes[chroma + 1]];
                let near = found.iter().zip([luma, u, v]).all(|(a, b)| (f32::from(*a) - b).abs() <= 2.0);
                assert!(near, "{turn:?} {x},{y}: {found:?}, 바란 것 {luma} {u} {v}");
            }
        }
    }

    #[test]
    fn a_turned_screen_becomes_an_upright_video() {
        let Ok(offscreen) = Offscreen::new() else {
            eprintln!("건너뜀: 화면 없는 EGL 이 없습니다");
            return;
        };
        for turn in [Turn::Upright, Turn::Clockwise, Turn::Counterclockwise] {
            let (layout, bytes) = copied(offscreen.gl(), turn, None, |color| color);
            assert_picture(layout, &bytes, turn);
        }
    }

    #[test]
    fn the_panel_correction_is_undone() {
        let Ok(offscreen) = Offscreen::new() else {
            eprintln!("건너뜀: 화면 없는 EGL 이 없습니다");
            return;
        };
        // 보정한 값이 0 ~ 1 안에 남아야 되돌릴 수 있다.
        let value = Correction { matrix: [0.9, 0.05, 0.0, 0.05, 0.85, 0.1, 0.0, 0.05, 0.9], exponent: 0.5 };
        let paint = |[r, g, b, a]: [u8; 4]| {
            let [r, g, b] = value.apply([r, g, b].map(|v| f32::from(v) / 255.0));
            [r, g, b, f32::from(a) / 255.0].map(|v| (v * 255.0).round() as u8)
        };
        let (layout, bytes) = copied(offscreen.gl(), Turn::Clockwise, Some(value), paint);
        assert_picture(layout, &bytes, Turn::Clockwise);
    }

    #[test]
    fn a_layout_that_does_not_fit_is_refused() {
        let good = Nv12Layout { width: 1440, height: 720, stride: 1536, uv_offset: 1536 * 736 };
        assert!(good.is_sound());
        assert_eq!(good.bytes(), 1536 * (736 + 360));
        for bad in [
            Nv12Layout { width: 0, ..good },
            Nv12Layout { height: 721, ..good },
            Nv12Layout { stride: 1400, uv_offset: 1400 * 736, ..good },
            Nv12Layout { uv_offset: 1536 * 700, ..good },
            Nv12Layout { uv_offset: 1536 * 736 + 4, ..good },
        ] {
            assert!(!bad.is_sound(), "{bad:?}");
        }
    }
}
