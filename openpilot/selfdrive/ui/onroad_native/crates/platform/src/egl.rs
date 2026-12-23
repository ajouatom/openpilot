//! EGL 로 GLES 컨텍스트를 만든다.

use core::ffi::c_void;
use core::fmt;
use std::rc::Rc;

use khronos_egl as egl;

pub(crate) type Api = egl::DynamicInstance<egl::EGL1_4>;

const PLATFORM_SURFACELESS_MESA: egl::Enum = 0x31DD;

#[derive(Debug)]
pub struct EglError(pub(crate) String);

impl fmt::Display for EglError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for EglError {}

pub(crate) fn failed(what: &'static str) -> impl Fn(egl::Error) -> EglError {
    move |error| EglError(format!("{what}: {error}"))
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
    pub fn new() -> Result<Self, EglError> {
        // SAFETY: 시스템의 libEGL 을 부른다. 다른 전역 상태를 바꾸지 않는다.
        let egl = unsafe { Api::load_required() }.map_err(|e| EglError(format!("libEGL: {e}")))?;
        let get = egl
            .get_proc_address("eglGetPlatformDisplayEXT")
            .ok_or_else(|| EglError("화면 없이 그리는 EGL 이 없습니다".into()))?;
        // SAFETY: EGL_EXT_platform_base 가 정한 모양과 같다.
        let get: GetPlatformDisplay = unsafe { core::mem::transmute(get) };
        let raw = get(PLATFORM_SURFACELESS_MESA, core::ptr::null_mut(), core::ptr::null());
        if raw.is_null() {
            return Err(EglError("화면 없는 EGL 디스플레이를 열지 못했습니다".into()));
        }
        // SAFETY: 방금 EGL 이 준 디스플레이이다.
        let display = unsafe { egl::Display::from_ptr(raw) };
        egl.initialize(display).map_err(failed("EGL 시작"))?;
        let context = create_context(&egl, display, None)?;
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
        let _ = self.egl.destroy_context(self.display, self.context);
        let _ = self.egl.terminate(self.display);
    }
}

/// GLES 3 컨텍스트. `config`가 없으면 화면에 붙이지 않는 것으로 만든다.
pub(crate) fn create_context(
    egl: &Api,
    display: egl::Display,
    config: Option<egl::Config>,
) -> Result<egl::Context, EglError> {
    egl.bind_api(egl::OPENGL_ES_API).map_err(failed("GLES 고르기"))?;
    let config = match config {
        Some(config) => config,
        None => {
            let wanted =
                [egl::RENDERABLE_TYPE, egl::OPENGL_ES3_BIT, egl::SURFACE_TYPE, egl::PBUFFER_BIT, egl::NONE];
            egl.choose_first_config(display, &wanted)
                .map_err(failed("EGL 설정"))?
                .ok_or_else(|| EglError("GLES 3 을 지원하지 않습니다".into()))?
        }
    };
    egl.create_context(display, config, None, &[egl::CONTEXT_CLIENT_VERSION, 3, egl::NONE])
        .map_err(failed("EGL 컨텍스트"))
}

/// 지금 묶인 컨텍스트의 함수들을 읽는다.
pub(crate) fn load_gl(egl: &Api) -> glow::Context {
    // SAFETY: 컨텍스트가 묶여 있고, 주소는 그 컨텍스트를 만든 EGL 이 준다.
    unsafe {
        glow::Context::from_loader_function(|name| {
            egl.get_proc_address(name).map_or(core::ptr::null(), |f| f as *const c_void)
        })
    }
}
