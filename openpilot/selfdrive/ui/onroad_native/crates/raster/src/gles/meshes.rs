use core::ops::Range;

use glow::HasContext;
use scene::{Scene, Vertex};

use super::GlesError;
use super::program::Program;
use super::texture::Texture;
use crate::thin::ThinMap;

/// 삼각형을 칠하는 단계. 덜어낼 것이 없는 넓은 음영은 색만 옮기는 셰이더로 칠한다.
pub(super) struct MeshPass {
    plain: Program,
    thinned: Program,
    array: glow::VertexArray,
    vertices: glow::Buffer,
    indices: glow::Buffer,
    map: Option<Texture>,
    map_version: u64,
}

const VERTEX_SIZE: i32 = size_of::<Vertex>() as i32;

impl MeshPass {
    /// `map`은 덜어낼 정도를 담은 텍스처를 묶어 둘 칸이다.
    pub fn new(gl: &glow::Context, map: u32) -> Result<Self, GlesError> {
        let plain =
            Program::new(gl, &[include_str!("shaders/mesh.vert")], &[include_str!("shaders/mesh.frag")])?;
        let thinned = Program::new(
            gl,
            &[include_str!("shaders/thinned.vert")],
            &[include_str!("shaders/edge.glsl"), include_str!("shaders/thinned.frag")],
        )?;
        thinned.sampler(gl, "u_thin", map);
        // SAFETY: 이 컨텍스트가 묶인 스레드이다. 속성 자리는 Vertex 의 칸과 같다.
        unsafe {
            let array = gl.create_vertex_array().map_err(GlesError)?;
            let vertices = gl.create_buffer().map_err(GlesError)?;
            let indices = gl.create_buffer().map_err(GlesError)?;
            gl.bind_vertex_array(Some(array));
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(vertices));
            gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(indices));
            gl.enable_vertex_attrib_array(0);
            gl.vertex_attrib_pointer_f32(0, 2, glow::FLOAT, false, VERTEX_SIZE, 0);
            gl.enable_vertex_attrib_array(1);
            gl.vertex_attrib_pointer_f32(1, 4, glow::UNSIGNED_SHORT, true, VERTEX_SIZE, 8);
            gl.bind_vertex_array(None);
            Ok(Self { plain, thinned, array, vertices, indices, map: None, map_version: 0 })
        }
    }

    pub fn set_matrix(&self, gl: &glow::Context, matrix: &[f32; 9]) {
        for program in [&self.plain, &self.thinned] {
            program.use_on(gl);
            program.matrix(gl, "u_to_clip", matrix);
        }
    }

    pub fn upload(&mut self, gl: &glow::Context, scene: &Scene, map: &ThinMap) -> Result<(), GlesError> {
        // SAFETY: Vertex 는 repr(C) 이고 빈 칸이 없어(4 + 4 + 8 바이트) 바이트로 읽어도 된다.
        let vertices = unsafe {
            core::slice::from_raw_parts(
                scene.vertices.as_ptr().cast::<u8>(),
                size_of_val(&scene.vertices[..]),
            )
        };
        let indices = bytemuck::cast_slice(&scene.indices);
        // SAFETY: 이 컨텍스트가 묶인 스레드이고 버퍼는 이 값이 들고 있다. 색인 버퍼는 정점 배열에 딸려 있다.
        unsafe {
            gl.bind_vertex_array(Some(self.array));
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.vertices));
            gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, vertices, glow::STREAM_DRAW);
            gl.buffer_data_u8_slice(glow::ELEMENT_ARRAY_BUFFER, indices, glow::STREAM_DRAW);
        }
        self.thinned.use_on(gl);
        self.thinned.vec2(gl, "u_size", [scene.width, scene.height]);
        if self.map_version == map.version {
            return Ok(());
        }
        let size = [map.width as u32, map.height as u32];
        let texture = match self.map.take() {
            Some(texture) if texture.size() == size => texture,
            old => {
                if let Some(old) = old {
                    old.delete(gl);
                }
                Texture::new(gl, glow::R8, size[0], size[1], glow::LINEAR)?
            }
        };
        texture.write(gl, [0, 0, size[0], size[1]], &map.cells);
        self.map = Some(texture);
        self.map_version = map.version;
        Ok(())
    }

    pub fn bind_map(&self, gl: &glow::Context, unit: u32) {
        if let Some(map) = &self.map {
            map.bind(gl, unit);
        }
    }

    /// 올려 둔 삼각형 가운데 `range`를 칠한다. 글자 자리에서 `thin`만큼 덜어내고, `hollow`면 앞차 자리도 비운다.
    pub fn draw(&self, gl: &glow::Context, scene: &Scene, range: &Range<u32>, thin: f32, hollow: bool) {
        let hole = scene.thin.hole.filter(|_| hollow);
        if thin > 0.0 || hole.is_some() {
            self.thinned.use_on(gl);
            self.thinned.float(gl, "u_strength", thin);
            let edge = hole.map_or([0.0; 4], |hole| {
                let center = hole.rect.center();
                self.thinned.vec2(gl, "u_hole", [center.x, center.y]);
                [hole.rect.w / 2.0, hole.rect.h / 2.0, hole.radius, scene.thin.hole_strength]
            });
            self.thinned.vec4(gl, "u_edge", edge);
        } else {
            self.plain.use_on(gl);
        }
        // SAFETY: 이 값이 만든 배열이고, 색인은 방금 올린 꼭짓점만 가리킨다.
        unsafe {
            gl.bind_vertex_array(Some(self.array));
            gl.draw_elements(glow::TRIANGLES, range.len() as i32, glow::UNSIGNED_INT, range.start as i32 * 4);
        }
    }

    pub fn delete(&self, gl: &glow::Context) {
        for program in [&self.plain, &self.thinned] {
            program.delete(gl);
        }
        if let Some(map) = &self.map {
            map.delete(gl);
        }
        // SAFETY: 이 값이 만든 이름이고 다시 쓰지 않는다.
        unsafe {
            gl.delete_vertex_array(self.array);
            gl.delete_buffer(self.vertices);
            gl.delete_buffer(self.indices);
        }
    }
}
