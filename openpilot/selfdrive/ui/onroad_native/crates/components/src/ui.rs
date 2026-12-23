use model::{Device, UiSnapshot};
use scene::{Fonts, Rgba};

use crate::state::{DriveState, is_full_alert};
use crate::tokens::layout;
use crate::{Ambient, Words};

/// 컴포넌트가 보는 한 화면 치의 값. 컴포넌트는 이것과 자기 기억 말고 바깥 상태를 갖지 않는다.
pub struct Ui<'a> {
    pub now: &'a UiSnapshot,
    pub device: Device,
    /// 초. 모든 움직임은 이 값만 본다
    pub time: f64,
    pub drive: DriveState,
    /// 전체 화면 경고 중이라 흐름을 멈춤
    pub calm: bool,
    pub ambient: Ambient,
    pub words: &'static Words,
    pub fonts: &'a Fonts,
}

impl<'a> Ui<'a> {
    pub(crate) fn new(
        now: &'a UiSnapshot,
        device: Device,
        time: f64,
        ambient: Ambient,
        words: &'static Words,
        fonts: &'a Fonts,
    ) -> Self {
        Self {
            now,
            device,
            time,
            drive: DriveState::of(now),
            calm: is_full_alert(now),
            ambient,
            words,
            fonts,
        }
    }

    pub fn is_c3(&self) -> bool {
        self.device == Device::C3
    }

    /// 운전 정보가 놓이는 폭. C4 는 오른쪽 열을 뺀다.
    pub fn width(&self) -> f32 {
        match self.device {
            Device::C3 => layout::c3::WIDTH,
            Device::C4 => layout::c4::CONTENT_WIDTH,
        }
    }

    pub fn height(&self) -> f32 {
        match self.device {
            Device::C3 => layout::c3::HEIGHT,
            Device::C4 => layout::c4::HEIGHT,
        }
    }

    /// 밤에 눌러 둔 색. 전체 화면 경고 중에는 누르지 않는다.
    pub fn ink(&self, color: Rgba) -> Rgba {
        if self.calm { color } else { self.ambient.ink(color) }
    }
}

#[cfg(test)]
pub(crate) mod testing {
    use std::path::Path;

    use super::*;

    pub fn fonts() -> Fonts {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/fonts/PretendardVariable.ttf");
        Fonts::new(std::fs::read(path).unwrap(), Vec::new()).unwrap()
    }

    /// 밝기와 움직임이 없는 한국어 화면.
    pub fn ui<'a>(now: &'a UiSnapshot, device: Device, time: f64, fonts: &'a Fonts) -> Ui<'a> {
        Ui::new(now, device, time, Ambient::default(), Words::for_language("ko"), fonts)
    }
}
