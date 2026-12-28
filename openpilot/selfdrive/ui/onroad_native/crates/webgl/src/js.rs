//! `webgl.ts`의 `imports`와 이름, 순서가 같다. 바꿀 때는 함께 바꾼다.

use crate::{Buffer, Framebuffer, Program, Shader, Texture, UniformLocation, VertexArray};

#[link(wasm_import_module = "gl")]
unsafe extern "C" {
    pub fn is_lost() -> u32;
    pub fn get_error() -> u32;

    pub fn active_texture(unit: u32);
    pub fn attach_shader(program: Program, shader: Shader);
    pub fn bind_buffer(target: u32, buffer: Option<Buffer>);
    pub fn bind_framebuffer(target: u32, framebuffer: Option<Framebuffer>);
    pub fn bind_texture(target: u32, texture: Option<Texture>);
    pub fn bind_vertex_array(array: Option<VertexArray>);
    pub fn blend_func(source: u32, destination: u32);
    pub fn buffer_data(target: u32, data: *const u8, length: usize, usage: u32);
    pub fn clear(mask: u32);
    pub fn clear_color(r: f32, g: f32, b: f32, a: f32);
    pub fn compile_shader(shader: Shader);
    pub fn create_buffer() -> Option<Buffer>;
    pub fn create_program() -> Option<Program>;
    pub fn create_shader(kind: u32) -> Option<Shader>;
    pub fn create_texture() -> Option<Texture>;
    pub fn create_vertex_array() -> Option<VertexArray>;
    pub fn delete_buffer(buffer: Buffer);
    pub fn delete_program(program: Program);
    pub fn delete_shader(shader: Shader);
    pub fn delete_texture(texture: Texture);
    pub fn delete_vertex_array(array: VertexArray);
    pub fn detach_shader(program: Program, shader: Shader);
    pub fn disable(what: u32);
    pub fn draw_arrays(mode: u32, first: i32, count: i32);
    pub fn draw_arrays_instanced(mode: u32, first: i32, count: i32, instances: i32);
    pub fn draw_elements(mode: u32, count: i32, kind: u32, offset: i32);
    pub fn enable(what: u32);
    pub fn enable_vertex_attrib_array(slot: u32);
    pub fn link_program(program: Program);
    pub fn pixel_store_i32(name: u32, value: i32);
    pub fn program_log(program: Program, at: *mut u8, room: usize) -> usize;
    pub fn program_parameter(program: Program, name: u32) -> i32;
    pub fn scissor(x: i32, y: i32, width: i32, height: i32);
    pub fn shader_log(shader: Shader, at: *mut u8, room: usize) -> usize;
    pub fn shader_source(shader: Shader, source: *const u8, length: usize);
    pub fn shader_status(shader: Shader) -> u32;
    pub fn tex_parameter_i32(target: u32, name: u32, value: i32);
    pub fn tex_storage_2d(target: u32, levels: i32, format: u32, width: i32, height: i32);
    pub fn tex_sub_image(
        target: u32,
        level: i32,
        x: i32,
        y: i32,
        width: i32,
        height: i32,
        layout: u32,
        kind: u32,
        data: *const u8,
        length: usize,
    );
    pub fn uniform_1f(place: Option<UniformLocation>, x: f32);
    pub fn uniform_1i(place: Option<UniformLocation>, x: i32);
    pub fn uniform_2f(place: Option<UniformLocation>, x: f32, y: f32);
    pub fn uniform_4f(place: Option<UniformLocation>, x: f32, y: f32, z: f32, w: f32);
    pub fn uniform_location(program: Program, name: *const u8, length: usize) -> Option<UniformLocation>;
    pub fn uniform_matrix_3f(place: Option<UniformLocation>, transpose: u32, value: *const f32);
    pub fn uniform_name(program: Program, index: u32, at: *mut u8, room: usize) -> usize;
    pub fn use_program(program: Option<Program>);
    pub fn vertex_attrib_divisor(slot: u32, divisor: u32);
    pub fn vertex_attrib_pointer(slot: u32, size: i32, kind: u32, normalized: u32, stride: i32, offset: i32);
    pub fn viewport(x: i32, y: i32, width: i32, height: i32);
}
