//! 컴포넌트를 정해진 순서로 쌓아 한 화면을 만든다.

mod c3;
mod c4;
mod road;

use model::{Device, UiSnapshot};
use scene::{Fonts, Scene};

use crate::ambient::AmbientFollower;
use crate::layout::SpeedMemory;
use crate::tokens::{color, layout};
use crate::{Layers, Ui, Words};

/// 화면 크기(px).
pub const fn size(device: Device) -> (f32, f32) {
    match device {
        Device::C3 => (layout::c3::WIDTH, layout::c3::HEIGHT),
        Device::C4 => (layout::c4::WIDTH, layout::c4::HEIGHT),
    }
}

/// 한 화면을 만드는 데 드는 것.
#[derive(Clone, Copy)]
pub struct Frame<'a> {
    pub snapshot: &'a UiSnapshot,
    /// 초. 늘 앞으로 간다. 되감으면 움직임을 새로 시작한다
    pub time: f64,
    /// 카메라 영상이 준비되었는지
    pub has_video: bool,
    pub layers: Layers,
}

enum Parts {
    C3(Box<c3::Parts>),
    C4(Box<c4::Parts>),
}

/// 화면 하나와 그 기억. 같은 값과 시각을 차례로 주면 늘 같은 그림이 나온다.
pub struct Screen {
    device: Device,
    words: &'static Words,
    ambient: AmbientFollower,
    speed: SpeedMemory,
    parts: Parts,
}

impl Screen {
    pub fn new(device: Device, language: &str) -> Self {
        let parts = match device {
            Device::C3 => Parts::C3(Box::default()),
            Device::C4 => Parts::C4(Box::default()),
        };
        Self {
            device,
            words: Words::for_language(language),
            ambient: AmbientFollower::default(),
            speed: SpeedMemory::default(),
            parts,
        }
    }

    pub fn device(&self) -> Device {
        self.device
    }

    /// 지금 화면을 `scene`에 새로 담는다.
    pub fn compose(&mut self, frame: Frame<'_>, fonts: &Fonts, scene: &mut Scene) {
        let (width, height) = size(self.device);
        scene.begin(width, height, color::CANVAS);
        let ambient = self.ambient.follow(frame.snapshot.light, frame.time);
        let ui = Ui::new(frame.snapshot, self.device, frame.time, ambient, self.words, fonts);
        match &mut self.parts {
            Parts::C3(parts) => parts.draw(&ui, &frame, &mut self.speed, scene),
            Parts::C4(parts) => parts.draw(&ui, &frame, &mut self.speed, scene),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::testing::fonts;

    #[test]
    fn an_empty_snapshot_draws_on_both_devices() {
        let fonts = fonts();
        for device in [Device::C3, Device::C4] {
            for started in [false, true] {
                let mut snapshot = UiSnapshot::default();
                snapshot.drive.started = started;
                let mut scene = Scene::default();
                let frame =
                    Frame { snapshot: &snapshot, time: 1.0, has_video: false, layers: Layers::default() };
                Screen::new(device, "ko").compose(frame, &fonts, &mut scene);
                assert_eq!((scene.width, scene.height), size(device));
            }
        }
    }
}
