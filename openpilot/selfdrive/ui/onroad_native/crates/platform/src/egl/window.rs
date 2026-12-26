use std::rc::Rc;

use glow::HasContext;
use khronos_egl as egl;

use super::{Api, ImportedTexture, create_context, failed, load, load_gl};
use crate::Error;
use crate::drm::ABGR8888;
use crate::gbm;

/// GPU 가 이만큼 안에 못 그리면 그 장은 버린다. 모델과 함께 써서 늦을 수 있다. ns
const GPU_TIMEOUT: i32 = 100_000_000;

/// 패널 크기의 버퍼에 그리는 GLES 3 컨텍스트. 만든 스레드에 묶여 있다.
pub(crate) struct Window {
    egl: Api,
    display: egl::Display,
    /// raylib 이 이미 켠 디스플레이면 거짓. 우리가 끄면 raylib 도 함께 죽는다
    owns_display: bool,
    context: egl::Context,
    window: egl::Surface,
    gl: Rc<glow::Context>,
    // 아래 둘은 EGL 표면을 없앤 뒤에 이 차례로 버려진다.
    pub buffers: gbm::Surface,
    _device: Rc<gbm::Device>,
}

impl Window {
    pub fn new(device: Rc<gbm::Device>, size: [u32; 2], first: bool) -> Result<Self, Error> {
        let egl = load()?;
        // SAFETY: 살아 있는 GBM 장치이고, 이 값이 디스플레이보다 오래 들고 있는다.
        let display = unsafe { egl.get_display(device.as_ptr()) };
        let display = display.ok_or_else(|| Error::new("EGL 디스플레이를 얻지 못했습니다"))?;
        // 켜지지 않은 디스플레이는 물어보면 실패한다.
        let owns_display = egl.query_string(Some(display), egl::VERSION).is_err();
        egl.initialize(display).map_err(failed("EGL 시작"))?;
        let built = Self::build(&egl, display, &device, size, first);
        match built {
            Ok((context, window, buffers)) => {
                let gl = Rc::new(load_gl(&egl));
                Ok(Self { egl, display, owns_display, context, window, gl, buffers, _device: device })
            }
            Err(error) => {
                if owns_display {
                    let _ = egl.terminate(display);
                }
                Err(error)
            }
        }
    }

    fn build(
        egl: &Api,
        display: egl::Display,
        device: &Rc<gbm::Device>,
        size: [u32; 2],
        first: bool,
    ) -> Result<(egl::Context, egl::Surface, gbm::Surface), Error> {
        egl.bind_api(egl::OPENGL_ES_API).map_err(failed("GLES 고르기"))?;
        let config = choose_config(egl, display)?;
        let buffers = gbm::Surface::new(device, size, ABGR8888)?;
        // SAFETY: 살아 있는 GBM 표면이고 EGL 표면보다 늦게 버려진다.
        let window = unsafe { egl.create_window_surface(display, config, buffers.as_ptr(), None) }
            .map_err(failed("EGL 표면"))?;
        let context = create_context(egl, display, Some(config), first).inspect_err(|_| {
            let _ = egl.destroy_surface(display, window);
        })?;
        if let Err(error) = egl.make_current(display, Some(window), Some(window), Some(context)) {
            let _ = egl.destroy_context(display, context);
            let _ = egl.destroy_surface(display, window);
            return Err(failed("EGL 묶기")(error));
        }
        Ok((context, window, buffers))
    }

    pub fn gl(&self) -> &Rc<glow::Context> {
        &self.gl
    }

    pub fn imported_texture(&self) -> Result<ImportedTexture, Error> {
        ImportedTexture::new(&self.egl, self.display, self.gl.clone())
    }

    /// 그리기를 마치고 GPU 가 끝낼 때까지 기다린다. 제때 끝나지 않으면 버퍼를 돌려주고 `None`.
    ///
    /// 화면 쪽에 펜스를 넘기지 않고 여기서 기다린다. 한 번에 한 장만 그리므로 늦어지지 않고, 이 커널의
    /// 페이지 넘기기에는 펜스를 붙일 자리가 없다.
    pub fn finish(&self) -> Result<Option<gbm::Buffer>, Error> {
        self.egl.swap_buffers(self.display, self.window).map_err(failed("버퍼 바꾸기"))?;
        let buffer = self.buffers.lock_front()?;
        match self.wait_gpu() {
            Ok(true) => Ok(Some(buffer)),
            Ok(false) => {
                self.buffers.release(buffer);
                Ok(None)
            }
            Err(error) => {
                self.buffers.release(buffer);
                Err(error)
            }
        }
    }

    fn wait_gpu(&self) -> Result<bool, Error> {
        // SAFETY: 컨텍스트가 이 스레드에 묶여 있고, 펜스는 한 번만 버린다.
        let result = unsafe {
            let fence = self.gl.fence_sync(glow::SYNC_GPU_COMMANDS_COMPLETE, 0).map_err(Error::new)?;
            let result = self.gl.client_wait_sync(fence, glow::SYNC_FLUSH_COMMANDS_BIT, GPU_TIMEOUT);
            self.gl.delete_sync(fence);
            result
        };
        match result {
            glow::ALREADY_SIGNALED | glow::CONDITION_SATISFIED => Ok(true),
            glow::TIMEOUT_EXPIRED => Ok(false),
            _ => Err(Error::new("GPU 를 기다리지 못했습니다")),
        }
    }
}

impl Drop for Window {
    fn drop(&mut self) {
        let _ = self.egl.make_current(self.display, None, None, None);
        let _ = self.egl.destroy_surface(self.display, self.window);
        let _ = self.egl.destroy_context(self.display, self.context);
        if self.owns_display {
            let _ = self.egl.terminate(self.display);
        }
    }
}

/// 버퍼 형식이 ABGR8888 인 설정. 고르기 함수는 색 깊이만 보므로 하나씩 확인한다.
fn choose_config(egl: &Api, display: egl::Display) -> Result<egl::Config, Error> {
    let wanted = [
        egl::SURFACE_TYPE,
        egl::WINDOW_BIT,
        egl::RENDERABLE_TYPE,
        egl::OPENGL_ES3_BIT,
        egl::RED_SIZE,
        8,
        egl::GREEN_SIZE,
        8,
        egl::BLUE_SIZE,
        8,
        egl::ALPHA_SIZE,
        8,
        egl::NONE,
    ];
    let count = egl.get_config_count(display).map_err(failed("EGL 설정"))?;
    let mut configs = Vec::with_capacity(count);
    egl.choose_config(display, &wanted, &mut configs).map_err(failed("EGL 설정"))?;
    let format = |config| egl.get_config_attrib(display, config, egl::NATIVE_VISUAL_ID);
    configs
        .into_iter()
        .find(|config| format(*config).is_ok_and(|id| id as u32 == ABGR8888))
        .ok_or_else(|| Error::new("패널 형식에 맞는 EGL 설정이 없습니다"))
}
