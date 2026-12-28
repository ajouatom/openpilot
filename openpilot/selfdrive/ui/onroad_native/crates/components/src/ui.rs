use core::cell::RefCell;

use arrayvec::ArrayVec;
use model::{Alert, Device, UiSnapshot};
use scene::{Fonts, Rgba};

use crate::layout::Row;
use crate::number::{distance_text, miles_text};
use crate::road::Framing;
use crate::shell::{Language, sidebar};
use crate::state::{DriveState, is_full_alert};
use crate::tokens::layout;
use crate::{Ambient, Words, lerp};

/// 도로 화면이 놓이는 크기(px). 기기는 늘 [`crate::size`]이고, 웹은 보이는 크기에 맞춰 C3 배치를 넓히거나 좁힌다.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Room {
    pub width: f32,
    pub height: f32,
}

impl Room {
    pub fn of(device: Device) -> Self {
        let (width, height) = crate::size(device);
        Self { width, height }
    }
}

/// 상태 줄이 끝나는 높이. 신호등과 작은 알림 카드가 그 아래에 놓인다
const ROWS_END: f32 = 214.0;
/// 낮은 화면에서 신호등과 카드가 시작하는 높이
const LOW_ROWS_END: f32 = 32.0;
/// 화면이 이보다 낮으면 상태 줄과 신호등 아래에 앞차가 놓일 자리가 없다
const LOW: f32 = 870.0;
/// 위아래로 긴 화면의 맨 아래에 비우는 높이. 웹의 손잡이가 놓인다
const TALL_FOOT: f32 = 160.0;

const MILE_PER_KM: f32 = 0.621_371;

/// 컴포넌트가 보는 한 화면 치의 값. 컴포넌트는 이것과 자기 기억 말고 바깥 상태를 갖지 않는다.
pub struct Ui<'a> {
    pub now: &'a UiSnapshot,
    pub device: Device,
    pub room: Room,
    pub framing: Framing,
    /// C3 에서 왼쪽 사이드바가 열려 있음
    beside_sidebar: bool,
    /// 위쪽을 덮은 안내의 아래 끝. 없으면 0
    pub covered: f32,
    /// 초. 모든 움직임은 이 값만 본다
    pub time: f64,
    pub drive: DriveState,
    /// 전체 화면 경고 중이라 흐름을 멈춤
    pub calm: bool,
    pub ambient: Ambient,
    pub words: &'static Words,
    pub language: Language,
    pub fonts: &'a Fonts,
    /// 이번 화면에서 잰 숫자 칸. 굵기와 글자 크기 1 의 폭이다
    pub(crate) digits: RefCell<ArrayVec<(u16, f32), 3>>,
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
            room: Room::of(device),
            framing: Framing::default(),
            beside_sidebar: false,
            covered: 0.0,
            time,
            drive: DriveState::of(now),
            calm: is_full_alert(now),
            ambient,
            words,
            language: Language::default(),
            fonts,
            digits: RefCell::default(),
        }
    }

    pub(crate) fn within(self, room: Room) -> Self {
        Self { room, ..self }
    }

    pub(crate) fn framed(self, framing: Framing) -> Self {
        Self { framing, ..self }
    }

    /// 사이드바가 열려 그만큼 좁아진 화면.
    pub(crate) fn beside_sidebar(self, open: bool) -> Self {
        Self { beside_sidebar: open, ..self }
    }

    /// 충격 안내처럼 위쪽을 덮는 것이 있는 화면.
    pub(crate) fn covered_to(self, bottom: f32) -> Self {
        Self { covered: bottom, ..self }
    }

    pub(crate) fn speaking(self, language: Language) -> Self {
        Self { language, ..self }
    }

    pub fn is_c3(&self) -> bool {
        self.device == Device::C3
    }

    /// 운전 정보가 놓이는 폭. C4 는 오른쪽 열을 뺀다.
    pub fn width(&self) -> f32 {
        match self.device {
            Device::C3 if self.beside_sidebar => self.room.width - sidebar::WIDTH,
            Device::C3 => self.room.width,
            Device::C4 => layout::c4::CONTENT_WIDTH,
        }
    }

    /// 오른쪽 열까지 넣은 폭.
    pub(crate) fn whole_width(&self) -> f32 {
        match self.device {
            Device::C3 => self.width(),
            Device::C4 => layout::c4::WIDTH,
        }
    }

    pub fn height(&self) -> f32 {
        match self.device {
            Device::C3 => self.room.height,
            Device::C4 => layout::c4::HEIGHT,
        }
    }

    /// C3 의 화면보다 좁거나 낮아 모두 놓을 수는 없는지. 기기에서는 늘 거짓이다.
    pub fn is_tight(&self) -> bool {
        self.is_c3() && (self.room.width < layout::c3::WIDTH || self.room.height < layout::c3::HEIGHT)
    }

    /// 낮아서 상태 줄을 비우고 신호등과 카드를 맨 위로 올리는지. 기기에서는 늘 거짓이다.
    pub fn is_low(&self) -> bool {
        self.is_c3() && self.room.height < LOW
    }

    /// 상태 줄이 끝나는 높이.
    pub fn rows_end(&self) -> f32 {
        if self.is_low() { LOW_ROWS_END } else { ROWS_END }
    }

    /// 아래쪽 글자가 딛는 높이. 위아래로 긴 화면에서는 바닥을 손잡이에 내준다.
    pub fn foot(&self) -> f32 {
        let tall = self.is_c3() && self.room.height > self.room.width;
        self.height() - if tall { TALL_FOOT } else { 0.0 }
    }

    /// C3 의 가로 자리를 이 화면의 폭에 맞춘 것.
    pub(crate) fn across(&self, x: f32) -> f32 {
        if self.is_c3() { x * (self.room.width / layout::c3::WIDTH) } else { x }
    }

    /// C3 의 세로 자리를 바닥에서 같은 거리로 옮긴 것.
    pub(crate) fn near_bottom(&self, y: f32) -> f32 {
        if self.is_c3() { y + (self.foot() - layout::c3::HEIGHT) } else { y }
    }

    /// 화면에 적는 단위의 속도. 설정에 따라 km/h 이거나 mph 다.
    pub fn speed(&self, kph: f32) -> f32 {
        if self.now.settings.metric { kph } else { kph * MILE_PER_KM }
    }

    /// 안내까지 남은 거리. 설정에 따라 m·km 이거나 ft·mi 다.
    pub fn distance(&self, meters: f32) -> Row {
        if self.now.settings.metric { distance_text(meters) } else { miles_text(meters) }
    }

    /// 경고의 첫 문장과 둘째 문장.
    pub fn alert_text<'t>(&self, alert: &'t Alert) -> (&'t str, &'t str) {
        alert.system.map_or((&alert.text1, &alert.text2), |system| self.language.alert(system))
    }

    /// 밤에 끌어올린 색. 전체 화면 경고 중에는 그대로 둔다.
    pub fn ink(&self, color: Rgba) -> Rgba {
        if self.calm { color } else { self.ambient.ink(color) }
    }

    /// 밖이 어두운 만큼 `day`에서 `night`로 옮긴 값.
    pub fn night(&self, day: f32, night: f32) -> f32 {
        if self.calm { day } else { lerp(day, night, self.ambient.dark) }
    }
}

#[cfg(test)]
pub(crate) mod testing {
    use std::path::Path;

    use super::*;

    pub fn fonts() -> Fonts {
        let here = Path::new(env!("CARGO_MANIFEST_DIR"));
        let shared = here.join("../../../../assets/fonts");
        let fallbacks = ["KaiGenGothicKR-Bold.ttf", "unifont.otf"].map(|name| shared.join(name));
        let primary = std::fs::read(here.join("../../assets/fonts/PretendardVariable.ttf")).unwrap();
        Fonts::new(primary, fallbacks.into()).unwrap()
    }

    /// 밝기와 움직임이 없는 한국어 화면.
    pub fn ui<'a>(now: &'a UiSnapshot, device: Device, time: f64, fonts: &'a Fonts) -> Ui<'a> {
        Ui::new(now, device, time, Ambient::default(), Words::for_language("ko"), fonts)
    }
}
