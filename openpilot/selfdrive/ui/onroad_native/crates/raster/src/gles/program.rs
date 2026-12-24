use std::collections::HashMap;

use glow::HasContext;

use super::GlesError;

/// 셰이더 한 벌과 값을 넣을 자리.
pub(super) struct Program {
    id: glow::Program,
    places: HashMap<String, glow::UniformLocation>,
}

impl Program {
    /// 셰이더는 여러 조각을 이어 하나로 읽는다. 첫 조각이 `#version`으로 시작한다.
    pub fn new(gl: &glow::Context, vertex: &[&str], fragment: &[&str]) -> Result<Self, GlesError> {
        // SAFETY: 이 컨텍스트가 묶인 스레드이고 만든 이름은 실패하면 바로 지운다.
        unsafe {
            let id = gl.create_program().map_err(GlesError)?;
            let mut shaders = Vec::new();
            let mut failed = None;
            for (kind, source) in [(glow::VERTEX_SHADER, vertex), (glow::FRAGMENT_SHADER, fragment)] {
                match compile(gl, kind, &source.concat()) {
                    Ok(shader) => {
                        gl.attach_shader(id, shader);
                        shaders.push(shader);
                    }
                    Err(error) => failed = Some(error),
                }
            }
            if failed.is_none() {
                gl.link_program(id);
                if !gl.get_program_link_status(id) {
                    failed = Some(GlesError(format!("셰이더 연결: {}", gl.get_program_info_log(id))));
                }
            }
            for shader in shaders {
                gl.detach_shader(id, shader);
                gl.delete_shader(shader);
            }
            if let Some(error) = failed {
                gl.delete_program(id);
                return Err(error);
            }
            let places = (0..gl.get_program_parameter_i32(id, glow::ACTIVE_UNIFORMS) as u32)
                .filter_map(|index| gl.get_active_uniform(id, index))
                .filter_map(|uniform| {
                    Some((uniform.name.clone(), gl.get_uniform_location(id, &uniform.name)?))
                })
                .collect();
            Ok(Self { id, places })
        }
    }

    fn place(&self, name: &str) -> Option<&glow::UniformLocation> {
        let place = self.places.get(name);
        debug_assert!(place.is_some(), "셰이더에 {name} 이 없다");
        place
    }

    pub fn use_on(&self, gl: &glow::Context) {
        // SAFETY: 이 컨텍스트에서 만든 프로그램이다. 아래 함수들도 같다.
        unsafe { gl.use_program(Some(self.id)) };
    }

    /// 텍스처를 읽을 칸을 정한다. 한 번만 하면 된다.
    pub fn sampler(&self, gl: &glow::Context, name: &str, unit: u32) {
        self.use_on(gl);
        // SAFETY: 위와 같다.
        unsafe { gl.uniform_1_i32(self.place(name), unit as i32) };
    }

    pub fn float(&self, gl: &glow::Context, name: &str, value: f32) {
        // SAFETY: 위와 같다.
        unsafe { gl.uniform_1_f32(self.place(name), value) };
    }

    pub fn vec2(&self, gl: &glow::Context, name: &str, value: [f32; 2]) {
        // SAFETY: 위와 같다.
        unsafe { gl.uniform_2_f32_slice(self.place(name), &value) };
    }

    pub fn vec4(&self, gl: &glow::Context, name: &str, value: [f32; 4]) {
        // SAFETY: 위와 같다.
        unsafe { gl.uniform_4_f32_slice(self.place(name), &value) };
    }

    pub fn matrix(&self, gl: &glow::Context, name: &str, value: &[f32; 9]) {
        // SAFETY: 위와 같다.
        unsafe { gl.uniform_matrix_3_f32_slice(self.place(name), false, value) };
    }

    pub fn delete(&self, gl: &glow::Context) {
        // SAFETY: 위와 같고 다시 쓰지 않는다.
        unsafe { gl.delete_program(self.id) };
    }
}

fn compile(gl: &glow::Context, kind: u32, source: &str) -> Result<glow::Shader, GlesError> {
    // SAFETY: 이 컨텍스트가 묶인 스레드이다.
    unsafe {
        let shader = gl.create_shader(kind).map_err(GlesError)?;
        gl.shader_source(shader, source);
        gl.compile_shader(shader);
        if gl.get_shader_compile_status(shader) {
            return Ok(shader);
        }
        let log = gl.get_shader_info_log(shader);
        gl.delete_shader(shader);
        Err(GlesError(format!("셰이더 번역: {log}")))
    }
}
