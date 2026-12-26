use std::os::fd::{OwnedFd, RawFd};
use std::path::PathBuf;
use std::time::Duration;

use model::Device;
use platform::signal::Undisturbed;

use crate::Failure;
use crate::engine;
use crate::session::{Event, Session};
use crate::stats::Stats;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Present {
    Auto,
    /// 카메라와 화면 글자를 다른 평면에 둔다
    Planes,
    /// 한 장에 모두 그린다
    Composite,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Raster {
    Auto,
    Gles,
    Cpu,
}

/// 무엇이 올 때마다 한 장을 그릴지.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Follow {
    /// 카메라 장면. 가장 빨리 보이지만 GPU 를 먼저 쓰는 만큼 주행 모델이 늦어진다. 모델이 앞 장면에서 본 선은 차가
    /// 움직인 만큼 옮겨 그린다
    Camera,
    /// 주행 모델. 모델이 GPU 를 다 쓴 뒤에 그려 모델을 늦추지 않고, 모델이 본 바로 그 장면에 선을 그린다. 영상이 모델의
    /// 계산만큼 늦다
    Model,
}

#[derive(Clone, Debug)]
pub struct Options {
    pub device: Device,
    pub present: Present,
    pub raster: Raster,
    pub follow: Follow,
    pub assets: PathBuf,
    pub locale: String,
}

/// C API 의 handle 하나.
pub struct App {
    session: Session,
}

impl App {
    /// 글꼴과 그림만 읽는다. 화면·GPU·메시지는 [`start`](Self::start) 때 연다.
    pub fn new(options: Options) -> Result<Self, Failure> {
        Ok(Self { session: Session::open(move |desk| engine::run(desk, &options))? })
    }

    pub fn start(&mut self, drm_fd: RawFd) -> Result<(), Failure> {
        self.session.draw(drm_fd)
    }

    pub fn yield_display(&mut self, timeout: Duration) -> Result<(), Failure> {
        self.session.rest(timeout)
    }

    pub fn wait_event(&mut self, timeout: Duration) -> Option<Event> {
        // 부르는 파이썬 스레드도 메시지를 구독하지만 읽는 것은 돌아간 뒤다.
        let _quiet = Undisturbed::new();
        self.session.wait_event(timeout)
    }

    /// 화면에 나간 그림을 `socket`으로도 넘긴다. `None`이면 그만둔다.
    pub fn record(&mut self, socket: Option<OwnedFd>) {
        self.session.record(socket);
    }

    pub fn stats(&self) -> (Stats, Option<Failure>) {
        self.session.stats()
    }
}
