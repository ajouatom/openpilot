//! 브라우저의 WebGL2. `raster`가 `glow` 대신 쓰며 이름과 모양이 `glow`와 같다.
//!
//! JS 쪽은 `carrot/webapp/web/apps/web/src/device/onroad/webgl.ts`다. WebGL 의 것은 번호로만 오가고 0 은 없다는
//! 뜻이다. 컨텍스트를 잃으면 번호는 남지만 그리기는 모두 무시된다. 되찾은 뒤에는 `Stage`와 `Renderer`를 새로 만든다.
//! 다른 곳에서는 빈 crate 다.

#![cfg(target_arch = "wasm32")]

use core::num::NonZeroU32;

mod constants;
mod js;

pub use constants::*;

macro_rules! handles {
    ($($name:ident)*) => {$(
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
        #[repr(transparent)]
        pub struct $name(NonZeroU32);

        impl $name {
            /// JS 가 준 번호. 0 이면 없는 것이다.
            pub fn from_id(id: u32) -> Option<Self> {
                NonZeroU32::new(id).map(Self)
            }

            pub fn id(self) -> u32 {
                self.0.get()
            }
        }
    )*};
}

handles!(Shader Program Buffer VertexArray Texture Framebuffer UniformLocation);

/// 이 모듈을 띄울 때 JS 가 건네준 컨텍스트 하나.
#[derive(Debug, Default)]
pub struct Context(());

impl Context {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn is_lost(&self) -> bool {
        // SAFETY: 값만 오간다.
        unsafe { js::is_lost() != 0 }
    }
}

pub struct ActiveUniform {
    pub name: String,
}

pub enum PixelUnpackData<'a> {
    Slice(Option<&'a [u8]>),
}

fn created<T>(made: Option<T>) -> Result<T, String> {
    made.ok_or_else(|| "WebGL 이 만들어 주지 않습니다".into())
}

/// JS 가 `buffer`에 적은 글. 길면 잘린다.
fn text(write: impl FnOnce(*mut u8, usize) -> usize) -> String {
    let mut buffer = [0; 1024];
    let length = write(buffer.as_mut_ptr(), buffer.len());
    String::from_utf8_lossy(&buffer[..length.min(buffer.len())]).into_owned()
}

/// 값만 넘기는 호출.
macro_rules! passed_on {
    ($($name:ident($($arg:ident: $type:ty),*);)*) => {$(
        /// # Safety
        /// 넘기는 번호는 이 컨텍스트에서 만든 것이어야 한다.
        unsafe fn $name(&self, $($arg: $type),*) {
            // SAFETY: 부르는 쪽의 약속과 같다.
            unsafe { js::$name($($arg),*) }
        }
    )*};
}

/// `glow::HasContext`에서 `raster`가 부르는 것들. 뜻은 WebGL2 와 같다.
#[expect(clippy::missing_safety_doc, reason = "모두 이 컨텍스트에서 만든 번호만 받는다")]
#[expect(clippy::too_many_arguments, reason = "GL 의 모양 그대로다")]
pub trait HasContext {
    passed_on! {
        active_texture(unit: u32);
        attach_shader(program: Program, shader: Shader);
        bind_buffer(target: u32, buffer: Option<Buffer>);
        bind_framebuffer(target: u32, framebuffer: Option<Framebuffer>);
        bind_texture(target: u32, texture: Option<Texture>);
        bind_vertex_array(array: Option<VertexArray>);
        blend_func(source: u32, destination: u32);
        clear(mask: u32);
        clear_color(r: f32, g: f32, b: f32, a: f32);
        compile_shader(shader: Shader);
        delete_buffer(buffer: Buffer);
        delete_program(program: Program);
        delete_shader(shader: Shader);
        delete_texture(texture: Texture);
        delete_vertex_array(array: VertexArray);
        detach_shader(program: Program, shader: Shader);
        disable(what: u32);
        draw_arrays(mode: u32, first: i32, count: i32);
        draw_arrays_instanced(mode: u32, first: i32, count: i32, instances: i32);
        draw_elements(mode: u32, count: i32, kind: u32, offset: i32);
        enable(what: u32);
        enable_vertex_attrib_array(slot: u32);
        link_program(program: Program);
        pixel_store_i32(name: u32, value: i32);
        scissor(x: i32, y: i32, width: i32, height: i32);
        tex_parameter_i32(target: u32, name: u32, value: i32);
        tex_storage_2d(target: u32, levels: i32, format: u32, width: i32, height: i32);
        use_program(program: Option<Program>);
        vertex_attrib_divisor(slot: u32, divisor: u32);
        viewport(x: i32, y: i32, width: i32, height: i32);
    }

    unsafe fn create_buffer(&self) -> Result<Buffer, String> {
        // SAFETY: 값만 오간다. 아래의 만들기와 묻기도 같다.
        created(unsafe { js::create_buffer() })
    }

    unsafe fn create_program(&self) -> Result<Program, String> {
        // SAFETY: 위와 같다.
        created(unsafe { js::create_program() })
    }

    unsafe fn create_shader(&self, kind: u32) -> Result<Shader, String> {
        // SAFETY: 위와 같다.
        created(unsafe { js::create_shader(kind) })
    }

    unsafe fn create_texture(&self) -> Result<Texture, String> {
        // SAFETY: 위와 같다.
        created(unsafe { js::create_texture() })
    }

    unsafe fn create_vertex_array(&self) -> Result<VertexArray, String> {
        // SAFETY: 위와 같다.
        created(unsafe { js::create_vertex_array() })
    }

    unsafe fn get_error(&self) -> u32 {
        // SAFETY: 위와 같다.
        unsafe { js::get_error() }
    }

    unsafe fn get_shader_compile_status(&self, shader: Shader) -> bool {
        // SAFETY: 위와 같다.
        unsafe { js::shader_status(shader) != 0 }
    }

    unsafe fn get_program_link_status(&self, program: Program) -> bool {
        // SAFETY: 위와 같다.
        unsafe { js::program_parameter(program, LINK_STATUS) != 0 }
    }

    unsafe fn get_program_parameter_i32(&self, program: Program, name: u32) -> i32 {
        // SAFETY: 위와 같다.
        unsafe { js::program_parameter(program, name) }
    }

    unsafe fn get_shader_info_log(&self, shader: Shader) -> String {
        // SAFETY: JS 는 준 자리의 길이까지만 적는다. 아래의 글도 같다.
        text(|at, room| unsafe { js::shader_log(shader, at, room) })
    }

    unsafe fn get_program_info_log(&self, program: Program) -> String {
        // SAFETY: 위와 같다.
        text(|at, room| unsafe { js::program_log(program, at, room) })
    }

    unsafe fn get_active_uniform(&self, program: Program, index: u32) -> Option<ActiveUniform> {
        // SAFETY: 위와 같다.
        let name = text(|at, room| unsafe { js::uniform_name(program, index, at, room) });
        (!name.is_empty()).then_some(ActiveUniform { name })
    }

    unsafe fn get_uniform_location(&self, program: Program, name: &str) -> Option<UniformLocation> {
        // SAFETY: JS 는 부르는 동안 이 길이만 읽는다. 아래에서 메모리를 넘기는 호출도 같다.
        unsafe { js::uniform_location(program, name.as_ptr(), name.len()) }
    }

    unsafe fn shader_source(&self, shader: Shader, source: &str) {
        // SAFETY: 위와 같다.
        unsafe { js::shader_source(shader, source.as_ptr(), source.len()) };
    }

    unsafe fn buffer_data_u8_slice(&self, target: u32, data: &[u8], usage: u32) {
        // SAFETY: 위와 같다.
        unsafe { js::buffer_data(target, data.as_ptr(), data.len(), usage) };
    }

    unsafe fn tex_sub_image_2d(
        &self,
        target: u32,
        level: i32,
        x: i32,
        y: i32,
        width: i32,
        height: i32,
        layout: u32,
        kind: u32,
        pixels: PixelUnpackData<'_>,
    ) {
        let PixelUnpackData::Slice(Some(data)) = pixels else { return };
        let (at, length) = (data.as_ptr(), data.len());
        // SAFETY: 위와 같다.
        unsafe { js::tex_sub_image(target, level, x, y, width, height, layout, kind, at, length) };
    }

    unsafe fn vertex_attrib_pointer_f32(
        &self,
        slot: u32,
        size: i32,
        kind: u32,
        normalized: bool,
        stride: i32,
        offset: i32,
    ) {
        // SAFETY: 값만 오간다. 아래도 같다.
        unsafe { js::vertex_attrib_pointer(slot, size, kind, normalized.into(), stride, offset) };
    }

    unsafe fn uniform_1_i32(&self, place: Option<&UniformLocation>, value: i32) {
        // SAFETY: 위와 같다.
        unsafe { js::uniform_1i(place.copied(), value) };
    }

    unsafe fn uniform_1_f32(&self, place: Option<&UniformLocation>, value: f32) {
        // SAFETY: 위와 같다.
        unsafe { js::uniform_1f(place.copied(), value) };
    }

    unsafe fn uniform_2_f32_slice(&self, place: Option<&UniformLocation>, value: &[f32; 2]) {
        // SAFETY: 위와 같다.
        unsafe { js::uniform_2f(place.copied(), value[0], value[1]) };
    }

    unsafe fn uniform_4_f32_slice(&self, place: Option<&UniformLocation>, value: &[f32; 4]) {
        // SAFETY: 위와 같다.
        unsafe { js::uniform_4f(place.copied(), value[0], value[1], value[2], value[3]) };
    }

    unsafe fn uniform_matrix_3_f32_slice(
        &self,
        place: Option<&UniformLocation>,
        transpose: bool,
        value: &[f32; 9],
    ) {
        // SAFETY: JS 는 부르는 동안 아홉 칸만 읽는다.
        unsafe { js::uniform_matrix_3f(place.copied(), transpose.into(), value.as_ptr()) };
    }
}

impl HasContext for Context {}
