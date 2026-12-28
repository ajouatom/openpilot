//! EGL 로 GLES 컨텍스트를 만든다.

mod image;
mod window;

use core::ffi::c_void;
use std::rc::Rc;

use khronos_egl as egl;
use libloading::Library;

use crate::Error;
pub(crate) use image::ImportedTexture;
pub(crate) use window::Window;

pub(crate) type Api = egl::DynamicInstance<egl::EGL1_4>;

const PLATFORM_SURFACELESS_MESA: egl::Enum = 0x31DD;
// EGL_IMG_context_priority
const CONTEXT_PRIORITY_LEVEL: egl::Int = 0x3100;
const CONTEXT_PRIORITY_HIGH: egl::Int = 0x3101;

pub(crate) fn failed(what: &'static str) -> impl Fn(egl::Error) -> Error {
    move |error| Error::new(format!("{what}: {error}"))
}

/// 화면 없이 메모리에만 그리는 컨텍스트. PC 에서 이미지를 뽑고 시험할 때 쓴다.
pub struct Offscreen {
    egl: Api,
    display: egl::Display,
    context: egl::Context,
    gl: Rc<glow::Context>,
}

type GetPlatformDisplay = extern "system" fn(egl::Enum, *mut c_void, *const egl::Int) -> egl::EGLDisplay;

impl Offscreen {
    pub fn new() -> Result<Self, Error> {
        let egl = load()?;
        // SAFETY: EGL_EXT_platform_base 가 정한 모양과 같다.
        let get: GetPlatformDisplay = unsafe { extension(&egl, "eglGetPlatformDisplayEXT") }?;
        let raw = get(PLATFORM_SURFACELESS_MESA, core::ptr::null_mut(), core::ptr::null());
        if raw.is_null() {
            return Err(Error::new("화면 없는 EGL 디스플레이를 열지 못했습니다"));
        }
        // SAFETY: 방금 EGL 이 준 디스플레이이다.
        let display = unsafe { egl::Display::from_ptr(raw) };
        egl.initialize(display).map_err(failed("EGL 시작"))?;
        let context = create_context(&egl, display, None, false)?;
        egl.make_current(display, None, None, Some(context)).map_err(failed("EGL 묶기"))?;
        let gl = Rc::new(load_gl(&egl));
        Ok(Self { egl, display, context, gl })
    }

    pub fn gl(&self) -> &Rc<glow::Context> {
        &self.gl
    }
}

impl Drop for Offscreen {
    fn drop(&mut self) {
        let _ = self.egl.make_current(self.display, None, None, None);
        // 디스플레이는 프로세스 전체가 함께 쓴다. 끝내면 다른 스레드의 것도 못 쓰게 되므로 우리 것만 버린다.
        let _ = self.egl.destroy_context(self.display, self.context);
    }
}

/// 시스템의 EGL. 기기에서는 raylib 이 쓰는 것과 같은 라이브러리가 열린다.
fn load() -> Result<Api, Error> {
    // SAFETY: 시스템의 libEGL 을 부른다. 다른 전역 상태를 바꾸지 않는다.
    unsafe { Api::load_required() }.map_err(|e| Error::new(format!("libEGL: {e}")))
}

/// GLES 3 컨텍스트. `config`가 없으면 화면에 붙이지 않는 것으로 만든다. `first`면 GPU 가 다른 일을 하던 중에도 먼저
/// 그린다.
pub(crate) fn create_context(
    egl: &Api,
    display: egl::Display,
    config: Option<egl::Config>,
    first: bool,
) -> Result<egl::Context, Error> {
    egl.bind_api(egl::OPENGL_ES_API).map_err(failed("GLES 고르기"))?;
    let config = match config {
        Some(config) => config,
        None => {
            let wanted =
                [egl::RENDERABLE_TYPE, egl::OPENGL_ES3_BIT, egl::SURFACE_TYPE, egl::PBUFFER_BIT, egl::NONE];
            egl.choose_first_config(display, &wanted)
                .map_err(failed("EGL 설정"))?
                .ok_or_else(|| Error::new("GLES 3 을 지원하지 않습니다"))?
        }
    };
    // C3 의 드라이버는 이 확장을 목록에 적지 않지만 들어준다. 묻지 않고 바라되, 거절하면 보통으로 만든다.
    let wanted = [egl::CONTEXT_CLIENT_VERSION, 3, CONTEXT_PRIORITY_LEVEL, CONTEXT_PRIORITY_HIGH, egl::NONE];
    if first && let Ok(context) = egl.create_context(display, config, None, &wanted) {
        return Ok(context);
    }
    egl.create_context(display, config, None, &[egl::CONTEXT_CLIENT_VERSION, 3, egl::NONE])
        .map_err(failed("EGL 컨텍스트"))
}

/// 지금 묶인 컨텍스트의 함수들을 읽는다.
pub(crate) fn load_gl(egl: &Api) -> glow::Context {
    // 기본 함수의 주소를 주지 않는 EGL 이 있어, 그때는 GLES 라이브러리에서 바로 찾는다.
    // SAFETY: EGL 이 이미 쓰는 라이브러리를 한 번 더 열 뿐이다.
    let gles = unsafe { Library::new("libGLESv2.so.2").or_else(|_| Library::new("libGLESv2.so")) }.ok();
    let direct = |name: &str| -> *const c_void {
        // SAFETY: 주소만 얻는다. 부르는 모양은 glow 가 안다.
        let found = gles.as_ref().and_then(|lib| unsafe { lib.get::<*const c_void>(name.as_bytes()) }.ok());
        found.map_or(core::ptr::null(), |symbol| *symbol)
    };
    // SAFETY: 컨텍스트가 묶여 있고, 주소는 그 컨텍스트를 만든 EGL 과 같은 드라이버가 준다.
    let gl = unsafe {
        glow::Context::from_loader_function(|name| {
            egl.get_proc_address(name).map_or_else(|| direct(name), |f| f as *const c_void)
        })
    };
    // 얻은 주소는 프로세스가 끝날 때까지 쓰일 수 있다. 드라이버는 어차피 내려가지 않는다.
    core::mem::forget(gles);
    gl
}

/// 확장 함수 하나.
///
/// # Safety
/// `T`는 그 확장이 정한 함수 포인터여야 한다.
unsafe fn extension<T: Copy>(egl: &Api, name: &str) -> Result<T, Error> {
    const { assert!(size_of::<T>() == size_of::<extern "system" fn()>()) };
    let found = egl.get_proc_address(name).ok_or_else(|| Error::new(format!("{name} 이 없습니다")))?;
    // SAFETY: 크기는 위에서 확인했고 모양은 부르는 쪽의 약속이다.
    Ok(unsafe { core::mem::transmute_copy(&found) })
}
