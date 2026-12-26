//! 만든 화면을 칠해서 내보낸다. 기기에서는 패널로, PC 에서는 메모리로 간다.

mod memory;
mod panel;

use std::os::fd::{OwnedFd, RawFd};

use ingest::{CameraFrame, CameraStream};
use platform::color;
use platform::touch::Touch;
use raster::Assets;
use scene::{Fonts, Scene};

use crate::Failure;
use crate::app::{Options, Raster};
use memory::Memory;
use panel::Panel;

/// 화면에 깔 카메라.
pub enum Video<'a> {
    None,
    /// 새로 온 장면
    New(CameraStream, CameraFrame<'a>),
    /// 새 장면이 없어 지난 장면을 다시 깐다
    Same,
}

pub enum Output {
    /// PC 에서 돌려 볼 때. 그리기만 하고 아무 데도 보이지 않는다
    Memory(Box<Memory>),
    Panel(Box<Panel>),
}

impl Output {
    /// 그릴 준비만 한다. 화면은 [`acquire`](Self::acquire)가 쥔다. `drm_fd`가 음수면 메모리에 그린다.
    pub fn open(
        drm_fd: RawFd,
        options: &Options,
        assets: &Assets,
        correction: Option<color::Correction>,
    ) -> Result<Self, Failure> {
        if drm_fd < 0 {
            return Memory::open(options, assets).map(|memory| Self::Memory(Box::new(memory)));
        }
        // CPU 로 그린 그림을 패널에 올리는 길은 없다. 기존 UI 로 돌아간다.
        if options.raster == Raster::Cpu {
            return Err(Failure::Display);
        }
        Panel::open(drm_fd, options, assets, correction).map(|panel| Self::Panel(Box::new(panel)))
    }

    /// 화면을 쥔다. 기존 UI 가 그리기를 멈춘 뒤에만 부른다.
    pub fn acquire(&mut self) -> Result<(), Failure> {
        match self {
            Self::Memory(_) => Ok(()),
            Self::Panel(panel) => panel.acquire(),
        }
    }

    /// 화면을 돌려준다. 돌아온 뒤에는 화면을 건드리지 않는다.
    pub fn release(&mut self) -> Result<(), Failure> {
        match self {
            Self::Memory(_) => Ok(()),
            Self::Panel(panel) => panel.release(),
        }
    }

    /// 끊긴 카메라의 버퍼를 놓는다. 다음 장면은 새 연결에서 온 것이어야 한다.
    pub fn forget_camera(&mut self) -> Result<(), Failure> {
        match self {
            Self::Memory(_) => Ok(()),
            Self::Panel(panel) => panel.forget_camera(),
        }
    }

    /// 영상을 기다리지 않고 할 수 있는 일을 해 둔다. 그 뒤에 같은 `scene`으로 [`paint`](Self::paint)를 부른다.
    pub fn load(&mut self, scene: &Scene, fonts: &Fonts) -> Result<(), Failure> {
        match self {
            Self::Memory(_) => Ok(()),
            Self::Panel(panel) => panel.load(scene, fonts),
        }
    }

    pub fn paint(&mut self, scene: &Scene, fonts: &Fonts, video: Video<'_>) -> Result<(), Failure> {
        match self {
            Self::Memory(memory) => memory.paint(scene, fonts, video),
            Self::Panel(panel) => panel.paint(scene, video),
        }
    }

    /// 칠한 것을 화면에 건다. 건 것이 있으면 참이다.
    pub fn show(&mut self) -> Result<bool, Failure> {
        match self {
            Self::Memory(memory) => {
                memory.finish();
                Ok(true)
            }
            Self::Panel(panel) => panel.show(),
        }
    }

    /// 화면에 나간 그림을 이 소켓으로도 넘긴다. `None`이면 그만둔다. PC 에서는 녹화하지 않는다.
    pub fn record(&mut self, socket: Option<OwnedFd>) {
        if let Self::Panel(panel) = self {
            panel.record(socket);
        }
    }

    /// 녹화 중이면 방금 나간 그림을 옮긴다. 기다리지 않고, 잘못되면 녹화만 그만둔다.
    pub fn capture(&mut self, visible: bool) {
        if let Self::Panel(panel) = self {
            panel.capture(visible);
        }
    }

    pub fn recording(&self) -> bool {
        match self {
            Self::Memory(_) => false,
            Self::Panel(panel) => panel.recording(),
        }
    }

    /// 화면에 고르게 머물지 못한 그림의 수.
    pub fn uneven(&self) -> u64 {
        match self {
            Self::Memory(_) => 0,
            Self::Panel(panel) => panel.uneven(),
        }
    }

    /// 그사이 들어온 터치.
    pub fn touches(&mut self, each: impl FnMut(Touch)) {
        if let Self::Panel(panel) = self {
            panel.touches(each);
        }
    }
}
