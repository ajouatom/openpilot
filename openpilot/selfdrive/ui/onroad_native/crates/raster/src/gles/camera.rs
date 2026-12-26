use glow::HasContext;
use scene::CameraView;

use super::program::Program;
use super::texture::Texture;
use super::{GlesError, Video};
use crate::Nv12;

#[cfg(not(target_arch = "wasm32"))]
pub(super) const TEXTURE_EXTERNAL: u32 = 0x8D65;
#[cfg(not(target_arch = "wasm32"))]
const EXTERNAL_EXTENSION: &str = "GL_OES_EGL_image_external_essl3";
#[cfg(not(target_arch = "wasm32"))]
pub(super) const EXTERNAL: &str =
    "#version 300 es\n#extension GL_OES_EGL_image_external_essl3 : require\n#define EXTERNAL\n";
pub(super) const MEMORY: &str = "#version 300 es\n";
const TEXTURE: &str = "#version 300 es\n#define PICTURE\n";

const TONE: &str = "#define TONE\n";

/// 카메라 영상을 까는 단계. dmabuf, 메모리 영상, 보통의 텍스처를 다른 셰이더로 읽고 색 보정은 같다.
pub(super) struct CameraPass {
    /// 메모리 영상은 PC 에서만 쓴다. 처음 쓸 때 번역해 기기의 시작을 늦추지 않는다
    memory: Option<Programs>,
    /// 브라우저의 영상. 거기서만 미리 번역한다
    texture: Option<Programs>,
    #[cfg(not(target_arch = "wasm32"))]
    external: Option<Programs>,
    planes: Option<Planes>,
}

/// 영상을 읽는 법 하나에 셰이더 둘.
struct Programs {
    /// 감마만
    plain: Program,
    /// 채도와 대비까지
    toned: Program,
}

/// 올려 둔 밝기와 색.
struct Planes {
    textures: [Texture; 2],
    /// 줄 끝의 빈칸을 뺀 폭의 비율
    used: f32,
}

impl CameraPass {
    pub fn new(gl: &glow::Context) -> Result<Self, GlesError> {
        // 화면을 넘겨받기 전에 실패를 알고 첫 영상에서 멈칫하지 않게 미리 번역한다.
        #[cfg(not(target_arch = "wasm32"))]
        let external = gl.supported_extensions().contains(EXTERNAL_EXTENSION);
        Ok(Self {
            memory: None,
            texture: cfg!(target_arch = "wasm32").then(|| Programs::texture(gl)).transpose()?,
            #[cfg(not(target_arch = "wasm32"))]
            external: external.then(|| Programs::external(gl)).transpose()?,
            planes: None,
        })
    }

    pub fn draw(
        &mut self,
        gl: &glow::Context,
        view: &CameraView,
        video: Video<'_>,
        matrix: &[f32; 9],
    ) -> Result<(), GlesError> {
        let program = match video {
            Video::None | Video::Behind => return Ok(()),
            Video::Memory(_) | Video::Repeat => {
                if let Video::Memory(frame) = video {
                    self.upload(gl, frame)?;
                }
                let Some(Planes { textures: [luma, chroma], used }) = &self.planes else { return Ok(()) };
                let programs = match self.memory.take() {
                    Some(programs) => programs,
                    None => Programs::memory(gl)?,
                };
                let program = self.memory.insert(programs).pick(view);
                luma.bind(gl, 0);
                chroma.bind(gl, 1);
                program.use_on(gl);
                let stride = luma.size()[0] as f32;
                program.vec2(gl, "u_used", [*used, *used]);
                program.vec2(gl, "u_last", [used - 0.5 / stride, used - 1.0 / stride]);
                program
            }
            Video::Texture(texture) => {
                let programs = match self.texture.take() {
                    Some(programs) => programs,
                    None => Programs::texture(gl)?,
                };
                let program = self.texture.insert(programs).pick(view);
                program.use_on(gl);
                // SAFETY: 부르는 쪽이 이 컨텍스트에서 만든 텍스처를 준다.
                unsafe {
                    gl.active_texture(glow::TEXTURE0);
                    gl.bind_texture(glow::TEXTURE_2D, Some(texture));
                }
                program
            }
            #[cfg(not(target_arch = "wasm32"))]
            Video::External(texture) => {
                let programs = match self.external.take() {
                    Some(programs) => programs,
                    None => Programs::external(gl)?,
                };
                let program = self.external.insert(programs).pick(view);
                program.use_on(gl);
                // SAFETY: 부르는 쪽이 이 컨텍스트에서 만든 외부 텍스처를 준다.
                unsafe {
                    gl.active_texture(glow::TEXTURE0);
                    gl.bind_texture(TEXTURE_EXTERNAL, Some(texture));
                }
                program
            }
        };
        program.matrix(gl, "u_to_clip", matrix);
        let (clip, rect) = (view.clip, view.rect);
        program.vec4(gl, "u_clip", [clip.x, clip.y, clip.w, clip.h]);
        program.vec4(gl, "u_video", [rect.x, rect.y, rect.w, rect.h]);
        if is_toned(view) {
            program.vec4(gl, "u_tone", [view.saturation, view.contrast, view.offset, view.brightness]);
        }
        program.float(gl, "u_gamma", view.gamma);
        // SAFETY: 꼭짓점 없이 번호만으로 네모를 그린다.
        unsafe { gl.draw_arrays(glow::TRIANGLE_STRIP, 0, 4) };
        Ok(())
    }

    fn upload(&mut self, gl: &glow::Context, frame: Nv12<'_>) -> Result<(), GlesError> {
        let (width, height) = (frame.stride as u32, frame.height as u32);
        let half = [width / 2, height / 2];
        if self.planes.as_ref().is_none_or(|planes| planes.textures[0].size() != [width, height]) {
            for old in self.planes.take().into_iter().flat_map(|planes| planes.textures) {
                old.delete(gl);
            }
            let textures = [
                Texture::new(gl, glow::R8, width, height, glow::LINEAR)?,
                Texture::new(gl, glow::RG8, half[0], half[1], glow::LINEAR)?,
            ];
            self.planes = Some(Planes { textures, used: 1.0 });
        }
        let too_short = || GlesError("영상이 크기보다 짧다".into());
        let luma = frame.y.get(..(width * height) as usize).ok_or_else(too_short)?;
        let chroma = frame.uv.get(..(half[0] * half[1] * 2) as usize).ok_or_else(too_short)?;
        if let Some(Planes { textures: [y, uv], used }) = &mut self.planes {
            y.write(gl, [0, 0, width, height], luma);
            uv.write(gl, [0, 0, half[0], half[1]], chroma);
            *used = frame.width as f32 / width as f32;
        }
        Ok(())
    }

    pub fn delete(&self, gl: &glow::Context) {
        #[cfg(not(target_arch = "wasm32"))]
        let external = &self.external;
        #[cfg(target_arch = "wasm32")]
        let external = &None;
        for programs in self.memory.iter().chain(&self.texture).chain(external) {
            programs.plain.delete(gl);
            programs.toned.delete(gl);
        }
        for texture in self.planes.iter().flat_map(|planes| &planes.textures) {
            texture.delete(gl);
        }
    }
}

impl Programs {
    fn memory(gl: &glow::Context) -> Result<Self, GlesError> {
        let out = Self::new(gl, MEMORY)?;
        for program in [&out.plain, &out.toned] {
            program.sampler(gl, "u_luma", 0);
            program.sampler(gl, "u_chroma", 1);
        }
        Ok(out)
    }

    fn texture(gl: &glow::Context) -> Result<Self, GlesError> {
        Self::whole(gl, TEXTURE)
    }

    #[cfg(not(target_arch = "wasm32"))]
    fn external(gl: &glow::Context) -> Result<Self, GlesError> {
        Self::whole(gl, EXTERNAL)
    }

    /// 색이 다 된 텍스처 하나를 읽는 셰이더.
    fn whole(gl: &glow::Context, head: &str) -> Result<Self, GlesError> {
        let out = Self::new(gl, head)?;
        for program in [&out.plain, &out.toned] {
            program.sampler(gl, "u_frame", 0);
        }
        Ok(out)
    }

    fn new(gl: &glow::Context, head: &str) -> Result<Self, GlesError> {
        let program = |tone| {
            let fragment = [head, tone, include_str!("shaders/camera.frag")];
            Program::new(gl, &[include_str!("shaders/camera.vert")], &fragment)
        };
        Ok(Self { plain: program("")?, toned: program(TONE)? })
    }

    fn pick(&self, view: &CameraView) -> &Program {
        if is_toned(view) { &self.toned } else { &self.plain }
    }
}

/// 감마 말고도 바꿀 것이 있는지.
fn is_toned(view: &CameraView) -> bool {
    [view.saturation, view.contrast, view.offset, view.brightness] != [1.0, 1.0, 0.0, 1.0]
}

#[cfg(test)]
mod tests {
    use platform::egl::Offscreen;

    use super::*;

    #[test]
    fn the_dmabuf_shader_is_ready_before_the_first_frame() {
        let Ok(offscreen) = Offscreen::new() else {
            eprintln!("건너뜀: 화면 없는 EGL 이 없습니다");
            return;
        };
        let pass = CameraPass::new(offscreen.gl()).unwrap();
        assert!(pass.external.is_some());
        pass.delete(offscreen.gl());
    }
}
