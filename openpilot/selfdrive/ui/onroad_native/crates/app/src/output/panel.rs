use std::os::fd::{BorrowedFd, OwnedFd, RawFd};
use std::rc::Rc;

use ingest::{CameraFrame, CameraStream};
use platform::camera::{BufferKey, CameraBuffer};
use platform::color;
use platform::panel::Mount;
use platform::screen::{Screen, Shown};
use platform::touch::{Touch, TouchPanel};
use raster::gles::{self, Correction, Renderer, Target, Turn};
use raster::{Assets, Stage};
use scene::{Fonts, Scene};

use super::Video;
use crate::Failure;
use crate::app::{Follow, Options, Present};
use crate::record::Capture;

/// GPU 가 이만큼 잇달아 제때 끝내지 못하면 멈춘 것으로 본다. 한 번에 0.1초까지 기다린다.
const MAX_LATE: u32 = 10;

/// 칸의 순서대로 버려진다. GL 로 만든 것이 먼저, 화면이 맨 마지막이어야 한다.
pub struct Panel {
    capture: Option<Capture>,
    /// 화면에 건 색 보정. 녹화에는 되돌린 색을 적는다
    correction: Option<Correction>,
    renderer: Renderer,
    stage: Stage,
    /// 화면을 쥐고 있는 동안만 연다
    touch: Option<TouchPanel>,
    /// 지난 장면. 새 장면이 없으면 다시 깐다
    camera: gles::Video<'static>,
    late: u32,
    /// 지난 화면에서 빠진 것이 있었음
    missing: bool,
    screen: Screen,
}

impl Panel {
    pub fn open(
        drm_fd: RawFd,
        options: &Options,
        assets: &Assets,
        correction: Option<color::Correction>,
    ) -> Result<Self, Failure> {
        // 카메라 평면에는 감마를 걸 수 없어 지금 디자인의 색이 나오지 않는다.
        if options.present == Present::Planes {
            eprintln!("carrot_onroad: 카메라 평면은 아직 쓰지 않습니다. 한 장에 모두 그립니다.");
        }
        // SAFETY: 파이썬이 부르는 동안 열어 둔 fd 이다. `Screen`은 복제해서 쓴다.
        let drm = unsafe { BorrowedFd::borrow_raw(drm_fd) };
        // 카메라 장면이 올 때는 주행 모델이 GPU 를 쓰는 중이라, 차례를 기다리면 모델이 끝난 뒤에야 나간다.
        let first = options.follow == Follow::Camera;
        let screen = Screen::open(drm, first).map_err(|error| Failure::Display.because(error))?;
        let stage = Stage::new(assets.clone(), components::size(options.device).0);
        let mut renderer =
            Renderer::new(Rc::clone(screen.gl()), &stage).map_err(|error| Failure::Gpu.because(error))?;
        let correction =
            correction.map(|value| Correction { matrix: value.matrix, exponent: value.exponent });
        renderer.set_correction(correction);
        Ok(Self {
            capture: None,
            correction,
            renderer,
            stage,
            touch: None,
            camera: gles::Video::None,
            late: 0,
            missing: false,
            screen,
        })
    }

    pub fn acquire(&mut self) -> Result<(), Failure> {
        self.screen.acquire().map_err(|error| Failure::Display.because(error))?;
        let size = self.screen.size().map(|v| v as f32);
        // 터치가 안 돼도 주행 화면은 보여야 한다.
        self.touch = TouchPanel::open(self.screen.mount(), size)
            .inspect_err(|error| eprintln!("carrot_onroad: {error}"))
            .ok();
        Ok(())
    }

    pub fn release(&mut self) -> Result<(), Failure> {
        self.touch = None;
        self.record(None);
        // 쉬는 동안 카메라 버퍼가 바뀔 수 있다.
        self.camera = gles::Video::None;
        self.screen.release().map_err(|error| Failure::Display.because(error))
    }

    pub fn forget_camera(&mut self) -> Result<(), Failure> {
        self.camera = gles::Video::None;
        self.screen.forget_camera().map_err(|error| Failure::Gpu.because(error))
    }

    /// 영상 말고 그릴 것을 GPU 에 올려 둔다.
    pub fn load(&mut self, scene: &Scene, fonts: &Fonts) -> Result<(), Failure> {
        self.renderer.load(scene, fonts, &mut self.stage).map_err(|error| Failure::Gpu.because(error))?;
        let missing = self.stage.missing();
        if missing > 0 && !self.missing {
            eprintln!("carrot_onroad: 글자판이 모자라 {missing}개를 그리지 못했습니다");
        }
        self.missing = missing > 0;
        Ok(())
    }

    pub fn paint(&mut self, scene: &Scene, video: Video<'_>) -> Result<(), Failure> {
        match video {
            Video::New(stream, frame) => {
                let texture = self.screen.camera_texture(&buffer(stream, &frame));
                self.camera = gles::Video::External(texture.map_err(|error| Failure::Gpu.because(error))?);
            }
            Video::Same => {}
            Video::None => self.camera = gles::Video::None,
        }
        let [width, height] = self.screen.panel_size().map(|v| v as i32);
        let target = Target { framebuffer: None, width, height, turn: self.turn() };
        self.renderer
            .paint(scene, &self.stage, self.camera, target)
            .map_err(|error| Failure::Gpu.because(error))
    }

    pub fn show(&mut self) -> Result<bool, Failure> {
        let shown = self.screen.present(None).map_err(|error| Failure::Display.because(error))?;
        self.late = if shown == Shown::Late { self.late + 1 } else { 0 };
        if self.late >= MAX_LATE {
            return Err(Failure::Gpu.because("GPU 가 그리기를 끝내지 못합니다"));
        }
        Ok(shown == Shown::Yes)
    }

    fn turn(&self) -> Turn {
        match self.screen.mount() {
            Mount::Clockwise => Turn::Clockwise,
            Mount::Counterclockwise => Turn::Counterclockwise,
        }
    }

    pub fn record(&mut self, socket: Option<OwnedFd>) {
        if let Some(capture) = self.capture.take() {
            eprintln!("carrot_onroad: 녹화를 마칩니다. {capture}");
            drop(capture);
            self.screen.forget_shown_texture();
            gles::forget_errors(self.screen.gl());
        }
        self.capture = socket.map(|socket| Capture::new(socket, self.turn(), self.correction));
    }

    pub fn capture(&mut self, visible: bool) {
        let Some(capture) = &mut self.capture else { return };
        if let Err(error) = capture.frame(&mut self.screen, visible) {
            eprintln!("carrot_onroad: 녹화를 그만둡니다: {error}");
            self.record(None);
        }
    }

    pub fn recording(&self) -> bool {
        self.capture.as_ref().is_some_and(Capture::ready)
    }

    pub fn uneven(&self) -> u64 {
        self.screen.uneven()
    }

    pub fn touches(&mut self, each: impl FnMut(Touch)) {
        let Some(touch) = &mut self.touch else { return };
        if let Err(error) = touch.read(each) {
            eprintln!("carrot_onroad: {error}");
            self.touch = None;
        }
    }
}

fn buffer<'a>(stream: CameraStream, frame: &CameraFrame<'a>) -> CameraBuffer<'a> {
    CameraBuffer {
        fd: frame.fd,
        key: BufferKey { stream: stream as u32, session: frame.session, index: frame.index },
        width: frame.width as u32,
        height: frame.height as u32,
        stride: frame.stride as u32,
        uv_offset: frame.uv_offset as u32,
    }
}
