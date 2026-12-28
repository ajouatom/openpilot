use core::ffi::c_void;
use std::os::fd::{AsRawFd, OwnedFd};
use std::rc::Rc;

use glow::HasContext;
use khronos_egl as egl;

use super::{Api, extension};
use crate::Error;
use crate::camera::{BufferCache, BufferKey, CameraBuffer};
use crate::drm::{ABGR8888, NV12};

const TEXTURE_EXTERNAL: u32 = 0x8D65;
const LINUX_DMA_BUF: egl::Enum = 0x3270;
const LINUX_DRM_FOURCC: egl::Int = 0x3271;
const PLANE0_FD: egl::Int = 0x3272;
const PLANE0_OFFSET: egl::Int = 0x3273;
const PLANE0_PITCH: egl::Int = 0x3274;
const PLANE1_FD: egl::Int = 0x3275;
const PLANE1_OFFSET: egl::Int = 0x3276;
const PLANE1_PITCH: egl::Int = 0x3277;

type CreateImage =
    extern "system" fn(egl::EGLDisplay, *mut c_void, egl::Enum, *mut c_void, *const egl::Int) -> *mut c_void;
type DestroyImage = extern "system" fn(egl::EGLDisplay, *mut c_void) -> egl::Boolean;
type TargetTexture = extern "system" fn(u32, *mut c_void);

/// dmabuf 를 복사 없이 읽는 텍스처. 버퍼마다 EGLImage 를 한 번 만들어 두고 바꿔 끼운다.
pub(crate) struct ImportedTexture {
    gl: Rc<glow::Context>,
    display: egl::Display,
    create: CreateImage,
    destroy: DestroyImage,
    target: TargetTexture,
    texture: glow::Texture,
    images: BufferCache<Image>,
}

struct Image {
    raw: *mut c_void,
    display: egl::Display,
    destroy: DestroyImage,
    /// 드라이버가 fd 를 복제하지 않을 수 있어 이미지와 함께 붙들어 둔다(`system/ui/lib/egl.py`와 같다)
    _fd: OwnedFd,
}

impl Drop for Image {
    fn drop(&mut self) {
        (self.destroy)(self.display.as_ptr(), self.raw);
    }
}

impl ImportedTexture {
    /// 컨텍스트가 묶인 스레드에서 부르고, 버릴 때도 묶여 있어야 한다.
    pub fn new(egl: &Api, display: egl::Display, gl: Rc<glow::Context>) -> Result<Self, Error> {
        // SAFETY: EGL_KHR_image_base 와 GL_OES_EGL_image 가 정한 모양과 같다.
        let (create, destroy, target) = unsafe {
            (
                extension(egl, "eglCreateImageKHR")?,
                extension(egl, "eglDestroyImageKHR")?,
                extension(egl, "glEGLImageTargetTexture2DOES")?,
            )
        };
        // SAFETY: 컨텍스트가 묶인 스레드이다.
        let texture = unsafe { gl.create_texture() }.map_err(Error::new)?;
        // SAFETY: 위와 같다. 외부 텍스처에는 밉맵과 반복이 없다.
        unsafe {
            gl.bind_texture(TEXTURE_EXTERNAL, Some(texture));
            for (name, value) in [
                (glow::TEXTURE_MIN_FILTER, glow::LINEAR),
                (glow::TEXTURE_MAG_FILTER, glow::LINEAR),
                (glow::TEXTURE_WRAP_S, glow::CLAMP_TO_EDGE),
                (glow::TEXTURE_WRAP_T, glow::CLAMP_TO_EDGE),
            ] {
                gl.tex_parameter_i32(TEXTURE_EXTERNAL, name, value as i32);
            }
        }
        Ok(Self { gl, display, create, destroy, target, texture, images: BufferCache::new() })
    }

    /// 이 버퍼를 비추는 텍스처. 다음에 부를 때까지 쓴다. 내용이 바뀐 것을 GPU 가 알도록 매번 다시 끼운다.
    pub fn show(&mut self, buffer: &CameraBuffer<'_>) -> Result<glow::Texture, Error> {
        self.attach(buffer.key, || {
            let fd = buffer.fd.try_clone_to_owned().map_err(Error::os("카메라 fd 복제"))?;
            let attributes = camera_attributes(buffer, fd.as_raw_fd());
            Ok((fd, attributes.into()))
        })
    }

    /// 우리가 그린 버퍼를 비추는 텍스처. `key`가 처음이면 `export`로 꺼낸다.
    pub fn show_ui(
        &mut self,
        key: BufferKey,
        size: [u32; 2],
        stride: u32,
        export: impl FnOnce() -> Result<OwnedFd, Error>,
    ) -> Result<glow::Texture, Error> {
        self.attach(key, || {
            let fd = export()?;
            let attributes = ui_attributes(size, stride, fd.as_raw_fd());
            Ok((fd, attributes.into()))
        })
    }

    fn attach(
        &mut self,
        key: BufferKey,
        describe: impl FnOnce() -> Result<(OwnedFd, Vec<egl::Int>), Error>,
    ) -> Result<glow::Texture, Error> {
        let (create, destroy, display) = (self.create, self.destroy, self.display);
        let image = self.images.get(key, || {
            let (fd, attributes) = describe()?;
            import(create, destroy, display, fd, &attributes)
        })?;
        // SAFETY: 컨텍스트가 묶인 스레드이고 이미지는 살아 있다.
        unsafe { self.gl.bind_texture(TEXTURE_EXTERNAL, Some(self.texture)) };
        (self.target)(TEXTURE_EXTERNAL, image.raw);
        Ok(self.texture)
    }
}

impl Drop for ImportedTexture {
    fn drop(&mut self) {
        // SAFETY: 이 값이 만든 텍스처이고 다시 쓰지 않는다.
        unsafe { self.gl.delete_texture(self.texture) };
    }
}

fn import(
    create: CreateImage,
    destroy: DestroyImage,
    display: egl::Display,
    fd: OwnedFd,
    attributes: &[egl::Int],
) -> Result<Image, Error> {
    let no_context = core::ptr::null_mut();
    let raw = create(display.as_ptr(), no_context, LINUX_DMA_BUF, core::ptr::null_mut(), attributes.as_ptr());
    if raw.is_null() {
        return Err(Error::new("버퍼를 텍스처로 쓰지 못했습니다"));
    }
    Ok(Image { raw, display, destroy, _fd: fd })
}

fn ui_attributes([width, height]: [u32; 2], stride: u32, fd: i32) -> [egl::Int; 13] {
    let [width, height, stride] = [width, height, stride].map(|value| value as egl::Int);
    [
        egl::WIDTH,
        width,
        egl::HEIGHT,
        height,
        LINUX_DRM_FOURCC,
        ABGR8888 as egl::Int,
        PLANE0_FD,
        fd,
        PLANE0_OFFSET,
        0,
        PLANE0_PITCH,
        stride,
        egl::NONE,
    ]
}

fn camera_attributes(buffer: &CameraBuffer<'_>, fd: i32) -> [egl::Int; 19] {
    let [width, height, stride, uv_offset] =
        [buffer.width, buffer.height, buffer.stride, buffer.uv_offset].map(|value| value as egl::Int);
    [
        egl::WIDTH,
        width,
        egl::HEIGHT,
        height,
        LINUX_DRM_FOURCC,
        NV12 as egl::Int,
        PLANE0_FD,
        fd,
        PLANE0_OFFSET,
        0,
        PLANE0_PITCH,
        stride,
        PLANE1_FD,
        fd,
        PLANE1_OFFSET,
        uv_offset,
        PLANE1_PITCH,
        stride,
        egl::NONE,
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::egl::Offscreen;
    use std::fs::File;
    use std::io::Write;
    use std::os::fd::{AsFd, FromRawFd};

    const SIZE: [u32; 2] = [64, 32];

    /// 한 가지 색으로 채운 NV12. 소프트웨어 GL 은 dmabuf 대신 메모리 파일도 읽는다.
    fn frame(luma: u8, chroma: [u8; 2]) -> File {
        let pixels = (SIZE[0] * SIZE[1]) as usize;
        let mut bytes = vec![luma; pixels];
        bytes.extend(chroma.repeat(pixels / 4));
        // SAFETY: 이름은 0 으로 끝나고, 받은 fd 는 File 하나만 갖는다.
        let mut file = unsafe { File::from_raw_fd(libc::memfd_create(c"nv12".as_ptr(), 0)) };
        file.write_all(&bytes).unwrap();
        file
    }

    fn buffer(file: &File, session: u32) -> CameraBuffer<'_> {
        let key = BufferKey { stream: 0, session, index: 0 };
        let [width, height] = SIZE;
        CameraBuffer { fd: file.as_fd(), key, width, height, stride: width, uv_offset: width * height }
    }

    const VERTEX: &str = "#version 300 es
void main() { gl_Position = vec4(vec2(gl_VertexID & 1, gl_VertexID >> 1) * 4.0 - 1.0, 0.0, 1.0); }";
    const FRAGMENT: &str = "#version 300 es
#extension GL_OES_EGL_image_external_essl3 : require
precision mediump float;
uniform samplerExternalOES camera;
out vec4 color;
void main() { color = texture(camera, vec2(0.5)); }";

    /// 텍스처 가운데의 색.
    fn sample(gl: &glow::Context, texture: glow::Texture) -> [u8; 4] {
        let mut pixel = [0; 4];
        // SAFETY: 시험 스레드에 컨텍스트가 묶여 있고, 만든 것은 컨텍스트와 함께 사라진다.
        unsafe {
            let program = gl.create_program().unwrap();
            for (kind, source) in [(glow::VERTEX_SHADER, VERTEX), (glow::FRAGMENT_SHADER, FRAGMENT)] {
                let shader = gl.create_shader(kind).unwrap();
                gl.shader_source(shader, source);
                gl.compile_shader(shader);
                assert!(gl.get_shader_compile_status(shader), "{}", gl.get_shader_info_log(shader));
                gl.attach_shader(program, shader);
            }
            gl.link_program(program);
            gl.use_program(Some(program));
            gl.bind_vertex_array(Some(gl.create_vertex_array().unwrap()));
            let target = gl.create_renderbuffer().unwrap();
            gl.bind_renderbuffer(glow::RENDERBUFFER, Some(target));
            gl.renderbuffer_storage(glow::RENDERBUFFER, glow::RGBA8, 1, 1);
            gl.bind_framebuffer(glow::FRAMEBUFFER, Some(gl.create_framebuffer().unwrap()));
            let color = glow::COLOR_ATTACHMENT0;
            gl.framebuffer_renderbuffer(glow::FRAMEBUFFER, color, glow::RENDERBUFFER, Some(target));
            gl.viewport(0, 0, 1, 1);
            gl.bind_texture(TEXTURE_EXTERNAL, Some(texture));
            gl.draw_arrays(glow::TRIANGLES, 0, 3);
            let out = glow::PixelPackData::Slice(Some(&mut pixel));
            gl.read_pixels(0, 0, 1, 1, glow::RGBA, glow::UNSIGNED_BYTE, out);
            assert_eq!(gl.get_error(), glow::NO_ERROR);
        }
        pixel
    }

    #[test]
    fn an_imported_buffer_shows_its_color_until_the_session_changes() {
        let Ok(offscreen) = Offscreen::new() else {
            eprintln!("건너뜀: 화면 없는 EGL 이 없습니다");
            return;
        };
        let gl = offscreen.gl();
        let mut camera = ImportedTexture::new(&offscreen.egl, offscreen.display, gl.clone()).unwrap();
        let (gray, red) = (frame(126, [128, 128]), frame(81, [90, 240]));
        let texture = camera.show(&buffer(&gray, 1)).unwrap();
        let [r, g, b, _] = sample(gl, texture);
        assert!([r, g, b].iter().all(|v| v.abs_diff(128) <= 3), "{r} {g} {b}");
        let texture = camera.show(&buffer(&red, 2)).unwrap();
        let [r, g, b, _] = sample(gl, texture);
        assert!(r > 200 && g < 60 && b < 60, "{r} {g} {b}");
    }

    #[test]
    fn a_drawn_buffer_is_exported_once_and_keeps_its_colors() {
        let Ok(offscreen) = Offscreen::new() else {
            eprintln!("건너뜀: 화면 없는 EGL 이 없습니다");
            return;
        };
        let mut drawn =
            ImportedTexture::new(&offscreen.egl, offscreen.display, offscreen.gl().clone()).unwrap();
        // SAFETY: 이름은 0 으로 끝나고, 받은 fd 는 File 하나만 갖는다.
        let mut file = unsafe { File::from_raw_fd(libc::memfd_create(c"ui".as_ptr(), 0)) };
        file.write_all(&[200, 100, 50, 255].repeat((SIZE[0] * SIZE[1]) as usize)).unwrap();
        let key = BufferKey { stream: 0, session: 0, index: 3 };
        for _ in 0..2 {
            let export = || Ok(OwnedFd::from(file.try_clone().unwrap()));
            let texture = drawn.show_ui(key, SIZE, SIZE[0] * 4, export).unwrap();
            assert_eq!(sample(offscreen.gl(), texture), [200, 100, 50, 255]);
        }
        drawn.show_ui(key, SIZE, SIZE[0] * 4, || panic!("이미 꺼냈다")).unwrap();
        let other = BufferKey { index: 4, ..key };
        assert!(drawn.show_ui(other, SIZE, SIZE[0] * 4, || Err(Error::new("없음"))).is_err());
    }
}
