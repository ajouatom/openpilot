//! 터치. 멀티터치 프로토콜 B 를 읽어 화면 좌표의 누름·끌기·뗌으로 바꾼다.

mod fingers;

use std::fs::{File, OpenOptions};
use std::io;
use std::os::fd::{AsFd, BorrowedFd};
use std::os::unix::fs::OpenOptionsExt;

use crate::panel::Mount;
use crate::{Error, system};
use fingers::{Fingers, Input, SLOTS};

/// 앞은 `application.py`가, 뒤는 raylib 이 여는 이름이다.
const DEVICES: [&str; 2] = ["/dev/input/by-path/platform-894000.i2c-event", "/dev/input/event2"];

const INPUT_SIZE: usize = 24;
const ABS_MT_SLOT: u32 = 0x2f;
const ABS_MT_POSITION_X: u32 = 0x35;
const ABS_MT_POSITION_Y: u32 = 0x36;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    Down,
    Move,
    Up,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Touch {
    pub phase: Phase,
    /// 함께 닿은 손가락을 가르는 번호. 첫 손가락이 0 이다
    pub finger: u8,
    /// 화면 px. 뗄 때는 마지막으로 닿은 자리
    pub at: [f32; 2],
}

/// 열려 있는 동안 커널에 터치가 쌓인다. 화면을 쥘 때 열고 돌려줄 때 버린다.
pub struct TouchPanel {
    device: File,
    fingers: Fingers,
    mount: Mount,
    screen: [f32; 2],
}

impl TouchPanel {
    /// `screen`은 화면(가로)의 폭과 높이다.
    pub fn open(mount: Mount, screen: [f32; 2]) -> Result<Self, Error> {
        let mut last = io::Error::from(io::ErrorKind::NotFound);
        for path in DEVICES {
            match OpenOptions::new().read(true).custom_flags(libc::O_NONBLOCK).open(path) {
                Ok(device) => {
                    let fingers = known_fingers(device.as_fd());
                    return Ok(Self { device, fingers, mount, screen });
                }
                Err(error) => last = error,
            }
        }
        Err(Error::os("터치 장치")(last))
    }

    /// 기다릴 때 쓸 fd
    pub fn fd(&self) -> BorrowedFd<'_> {
        self.device.as_fd()
    }

    /// 쌓인 터치를 일어난 차례대로 모두 넘긴다. 기다리지 않는다.
    pub fn read(&mut self, mut each: impl FnMut(Touch)) -> Result<(), Error> {
        let mut buffer = [0; INPUT_SIZE * 64];
        loop {
            let count = system::read(self.device.as_fd(), &mut buffer).map_err(Error::os("터치 읽기"))?;
            for bytes in buffer[..count].chunks_exact(INPUT_SIZE) {
                self.fingers.take(Input::parse(bytes), |phase, finger, at| {
                    let [x, y] = self.mount.to_screen(at, self.screen);
                    let at = [x.clamp(0.0, self.screen[0]), y.clamp(0.0, self.screen[1])];
                    each(Touch { phase, finger, at });
                });
            }
            if count < buffer.len() {
                return Ok(());
            }
        }
    }
}

#[repr(C)]
#[derive(Default)]
struct AbsInfo {
    value: i32,
    minimum: i32,
    maximum: i32,
    fuzz: i32,
    flat: i32,
    resolution: i32,
}

#[repr(C)]
struct SlotValues {
    code: u32,
    values: [i32; SLOTS],
}

/// `EVIOCGABS`
const fn get_abs(code: u32) -> u32 {
    2 << 30 | (size_of::<AbsInfo>() as u32) << 16 | 0x45 << 8 | (0x40 + code)
}

/// `EVIOCGMTSLOTS`
const GET_SLOTS: u32 = 2 << 30 | (size_of::<SlotValues>() as u32) << 16 | 0x45 << 8 | 0x0a;

/// 커널은 바뀐 값만 보낸다. 지금 값을 물어 두지 않으면 같은 자리를 다시 누를 때 좌표가 비어 있다.
/// 물을 수 없는 장치면 0 에서 시작한다.
fn known_fingers(device: BorrowedFd<'_>) -> Fingers {
    let ask = |code| {
        let mut slots = SlotValues { code, values: [0; SLOTS] };
        // SAFETY: 요청 번호에 적힌 크기가 이 구조체의 크기다.
        unsafe { system::ioctl(device, GET_SLOTS, &mut slots) }.map_or([0; SLOTS], |_| slots.values)
    };
    let mut slot = AbsInfo::default();
    // SAFETY: 위와 같다.
    let asked = unsafe { system::ioctl(device, get_abs(ABS_MT_SLOT), &mut slot) };
    let slot = asked.map_or(0, |_| slot.value);
    Fingers::new(slot, ask(ABS_MT_POSITION_X), ask(ABS_MT_POSITION_Y))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 값은 `linux/input.h`를 C 로 찍은 것이다.
    #[test]
    fn requests_match_the_kernel_header() {
        assert_eq!(size_of::<libc::input_event>(), INPUT_SIZE);
        assert_eq!(get_abs(ABS_MT_SLOT), 0x8018_456f);
        assert_eq!(GET_SLOTS, 0x802c_450a);
    }

    #[test]
    fn a_pc_without_the_panel_gets_an_error() {
        if DEVICES.iter().all(|path| !std::path::Path::new(path).exists()) {
            let error = TouchPanel::open(Mount::Clockwise, [2160.0, 1080.0]).err().unwrap();
            assert!(error.to_string().starts_with("터치 장치"));
        }
    }
}
