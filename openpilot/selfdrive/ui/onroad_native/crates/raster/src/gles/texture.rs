use glow::HasContext;

use super::GlesError;

/// 크기가 정해진 텍스처.
pub(super) struct Texture {
    id: glow::Texture,
    format: u32,
    width: u32,
    height: u32,
    filter: u32,
}

impl Texture {
    pub fn new(
        gl: &glow::Context,
        format: u32,
        width: u32,
        height: u32,
        filter: u32,
    ) -> Result<Self, GlesError> {
        // SAFETY: 이 컨텍스트가 묶인 스레드이다.
        unsafe {
            let id = gl.create_texture().map_err(GlesError)?;
            gl.bind_texture(glow::TEXTURE_2D, Some(id));
            gl.tex_storage_2d(glow::TEXTURE_2D, 1, format, width as i32, height as i32);
            for (name, value) in [
                (glow::TEXTURE_MIN_FILTER, filter),
                (glow::TEXTURE_MAG_FILTER, filter),
                (glow::TEXTURE_WRAP_S, glow::CLAMP_TO_EDGE),
                (glow::TEXTURE_WRAP_T, glow::CLAMP_TO_EDGE),
            ] {
                gl.tex_parameter_i32(glow::TEXTURE_2D, name, value as i32);
            }
            Ok(Self { id, format, width, height, filter })
        }
    }

    pub fn size(&self) -> [u32; 2] {
        [self.width, self.height]
    }

    /// 크기가 다르면 빈 텍스처로 바꾼다.
    pub fn resize(&mut self, gl: &glow::Context, width: u32, height: u32) -> Result<(), GlesError> {
        if self.size() != [width, height] {
            let new = Self::new(gl, self.format, width, height, self.filter)?;
            core::mem::replace(self, new).delete(gl);
        }
        Ok(())
    }

    /// `area`는 x, y, 폭, 높이이고 `texels`는 그 넓이를 빈틈없이 채운다.
    pub fn write(&self, gl: &glow::Context, area: [u32; 4], texels: &[u8]) {
        let (layout, bytes) = match self.format {
            glow::R8 => (glow::RED, 1),
            glow::RG8 => (glow::RG, 2),
            _ => (glow::RGBA, 4),
        };
        let [x, y, w, h] = area.map(|v| v as i32);
        assert_eq!(texels.len(), (w * h * bytes) as usize);
        // SAFETY: 위에서 길이를 확인했고 한 줄 사이에 빈 칸이 없게 1바이트로 맞춘다.
        unsafe {
            gl.bind_texture(glow::TEXTURE_2D, Some(self.id));
            gl.pixel_store_i32(glow::UNPACK_ALIGNMENT, 1);
            let data = glow::PixelUnpackData::Slice(Some(texels));
            gl.tex_sub_image_2d(glow::TEXTURE_2D, 0, x, y, w, h, layout, glow::UNSIGNED_BYTE, data);
        }
    }

    pub fn bind(&self, gl: &glow::Context, unit: u32) {
        // SAFETY: 이 컨텍스트에서 만든 텍스처이다.
        unsafe {
            gl.active_texture(glow::TEXTURE0 + unit);
            gl.bind_texture(glow::TEXTURE_2D, Some(self.id));
            gl.active_texture(glow::TEXTURE0);
        }
    }

    /// 지금 묶인 프레임버퍼가 이 텍스처에 그리게 한다.
    #[cfg(not(target_arch = "wasm32"))]
    pub fn attach(&self, gl: &glow::Context) {
        let id = Some(self.id);
        // SAFETY: 위와 같다.
        unsafe {
            gl.framebuffer_texture_2d(glow::FRAMEBUFFER, glow::COLOR_ATTACHMENT0, glow::TEXTURE_2D, id, 0);
        }
    }

    pub fn delete(&self, gl: &glow::Context) {
        // SAFETY: 위와 같고 다시 쓰지 않는다.
        unsafe { gl.delete_texture(self.id) };
    }
}
