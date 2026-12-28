use core::ops::Range;

use glow::HasContext;

use super::GlesError;
use super::program::Program;
use crate::batch::{Instance, Paint};

/// 네모를 칠하는 단계. 방법마다 작은 셰이더를 따로 둔다. 하나로 합치면 px 마다 쓰지 않는 값까지 읽고 갈래를 탄다.
pub(super) struct QuadPass {
    shape: Program,
    glow: Program,
    cover: Program,
    under: Program,
    picture: Program,
    array: glow::VertexArray,
    instances: glow::Buffer,
}

const SIZE: i32 = size_of::<Instance>() as i32;
const HEAD: &str = include_str!("shaders/quad.glsl");
const EDGE: &str = include_str!("shaders/edge.glsl");

impl QuadPass {
    /// `sprites`와 `pictures`는 텍스처를 묶어 둘 칸이다.
    pub fn new(gl: &glow::Context, sprites: u32, pictures: u32) -> Result<Self, GlesError> {
        let shape = Program::new(
            gl,
            &[HEAD, include_str!("shaders/shape.vert")],
            &[EDGE, include_str!("shaders/shape.frag")],
        )?;
        let glow = Program::new(
            gl,
            &[HEAD, include_str!("shaders/glow.vert")],
            &[include_str!("shaders/glow.frag")],
        )?;
        let cover = Program::new(
            gl,
            &[HEAD, include_str!("shaders/cover.vert")],
            &[include_str!("shaders/cover.frag")],
        )?;
        cover.sampler(gl, "u_sprites", sprites);
        let under = Program::new(
            gl,
            &[HEAD, include_str!("shaders/under.vert")],
            &[EDGE, include_str!("shaders/under.frag")],
        )?;
        under.sampler(gl, "u_sprites", sprites);
        let picture = Program::new(
            gl,
            &[HEAD, include_str!("shaders/picture.vert")],
            &[include_str!("shaders/picture.frag")],
        )?;
        picture.sampler(gl, "u_pictures", pictures);
        // SAFETY: 이 컨텍스트가 묶인 스레드이다.
        let (array, instances) = unsafe {
            let array = gl.create_vertex_array().map_err(GlesError)?;
            gl.bind_vertex_array(Some(array));
            for slot in 0..5 {
                gl.enable_vertex_attrib_array(slot);
                gl.vertex_attrib_divisor(slot, 1);
            }
            gl.bind_vertex_array(None);
            (array, gl.create_buffer().map_err(GlesError)?)
        };
        Ok(Self { shape, glow, cover, under, picture, array, instances })
    }

    fn programs(&self) -> [&Program; 5] {
        [&self.shape, &self.glow, &self.cover, &self.under, &self.picture]
    }

    pub fn set_matrix(&self, gl: &glow::Context, matrix: &[f32; 9]) {
        for program in self.programs() {
            program.use_on(gl);
            program.matrix(gl, "u_to_clip", matrix);
        }
    }

    pub fn upload(&self, gl: &glow::Context, instances: &[Instance]) {
        // SAFETY: 이 컨텍스트가 묶인 스레드이고 버퍼는 이 값이 들고 있다.
        unsafe {
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.instances));
            gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, bytemuck::cast_slice(instances), glow::STREAM_DRAW);
        }
    }

    /// 올려 둔 네모 가운데 `range`를 칠한다.
    pub fn draw(&self, gl: &glow::Context, paint: Paint, range: &Range<u32>) {
        // 빛만 꼭짓점이 여덟 개인 팔각형이다.
        let (program, corners) = match paint {
            Paint::Shape => (&self.shape, 4),
            Paint::Glow => (&self.glow, 8),
            Paint::Cover => (&self.cover, 4),
            Paint::Under => (&self.under, 4),
            Paint::Picture => (&self.picture, 4),
        };
        program.use_on(gl);
        // SAFETY: 이 값이 만든 배열과 버퍼이고, 속성 자리는 Instance 의 칸과 같다. 올린 네모들만 그린다.
        unsafe {
            gl.bind_vertex_array(Some(self.array));
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.instances));
            // GLES 3.0 에는 첫 네모를 고르는 호출이 없어 읽는 자리를 옮긴다.
            for slot in 0..5 {
                let start = range.start as i32 * SIZE + slot as i32 * 16;
                gl.vertex_attrib_pointer_f32(slot, 4, glow::FLOAT, false, SIZE, start);
            }
            gl.draw_arrays_instanced(glow::TRIANGLE_STRIP, 0, corners, range.len() as i32);
        }
    }

    pub fn delete(&self, gl: &glow::Context) {
        for program in self.programs() {
            program.delete(gl);
        }
        // SAFETY: 이 값이 만든 이름이고 다시 쓰지 않는다.
        unsafe {
            gl.delete_vertex_array(self.array);
            gl.delete_buffer(self.instances);
        }
    }
}
