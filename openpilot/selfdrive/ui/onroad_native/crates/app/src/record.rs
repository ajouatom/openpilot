//! 화면에 나간 그림을 녹화 프로세스로 옮긴다. 화면을 내보낸 뒤에만 일하고 GPU 도 저쪽도 기다리지 않는다. 늦으면 그
//! 장만 빠진다.

use core::fmt;
use std::error::Error;
use std::os::fd::OwnedFd;
use std::path::Path;
use std::rc::Rc;
use std::time::{Duration, Instant};

use model::Device;
use platform::clock;
use platform::screen::Screen;
use raster::gles::{Correction, Nv12Layout, Picture, ScreenCopy, Turn};
use recorder::{Link, Plan};

/// 기기마다의 영상 크기와 초당 비트. C3 는 패널의 2/3, C4 는 패널의 두 배다.
pub fn plan(device: Device, folder: &Path) -> Plan {
    let (width, height, bitrate) = match device {
        Device::C3 => (1440, 720, 5_000_000),
        Device::C4 => (1072, 480, 3_000_000),
    };
    Plan { width, height, fps: 20, bitrate, folder: folder.to_owned() }
}

/// 진행 중인 녹화.
pub struct Capture {
    link: Link,
    turn: Turn,
    correction: Option<Correction>,
    /// 저쪽이 크기를 알려 주면 만든다
    copy: Option<ScreenCopy>,
    sent: u64,
    /// 화면에는 나갔지만 넘기지 못한 장
    skipped: u64,
    spent: Duration,
    longest: Duration,
}

impl Capture {
    pub fn new(socket: OwnedFd, turn: Turn, correction: Option<Correction>) -> Self {
        Self {
            link: Link::new(socket),
            turn,
            correction,
            copy: None,
            sent: 0,
            skipped: 0,
            spent: Duration::ZERO,
            longest: Duration::ZERO,
        }
    }

    pub fn ready(&self) -> bool {
        self.link.ready()
    }

    /// 앞 장을 넘기고, `visible`이면 방금 나간 장을 옮기기 시작한다.
    pub fn frame(&mut self, screen: &mut Screen, visible: bool) -> Result<(), Box<dyn Error>> {
        let Some(layout) = self.link.poll()? else { return Ok(()) };
        let started = Instant::now();
        let copy = match &mut self.copy {
            Some(copy) => copy,
            None => {
                let recorder::Layout { width, height, stride, uv_offset, len } = layout;
                let layout = Nv12Layout { width, height, stride, uv_offset };
                if layout.bytes() > len as usize {
                    return Err("녹화 버퍼가 작습니다".into());
                }
                let gl = Rc::clone(screen.gl());
                self.copy.insert(ScreenCopy::new(gl, layout, self.turn, self.correction, true)?)
            }
        };
        let (link, mut sent) = (&mut self.link, Ok(()));
        let taken = copy.take(|picture, at_ns| sent = link.send(picture, at_ns))?;
        sent?;
        self.sent += u64::from(taken);
        if visible {
            if copy.is_free() && self.link.has_room() {
                copy.start(Picture::External(screen.shown_texture()?), clock::monotonic_ns())?;
            } else {
                self.skipped += 1;
            }
        }
        let spent = started.elapsed();
        self.spent += spent;
        self.longest = self.longest.max(spent);
        Ok(())
    }
}

impl fmt::Display for Capture {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Self { sent, skipped, spent, longest, .. } = self;
        let average = spent.as_secs_f64() * 1e3 / (*sent).max(1) as f64;
        let longest = longest.as_secs_f64() * 1e3;
        write!(f, "넘긴 장 {sent}, 빠진 장 {skipped}, 한 장에 {average:.2}ms, 가장 길게 {longest:.2}ms")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_video_has_the_shape_of_the_screen() {
        for device in [Device::C3, Device::C4] {
            let plan = plan(device, Path::new("/tmp"));
            let (width, height) = components::size(device);
            let apart = plan.width as f32 / plan.height as f32 / (width / height) - 1.0;
            assert!(apart.abs() < 0.01, "{device:?}: {apart}");
            // 압축 칩은 짝수 크기만 받는다.
            assert!(plan.width.is_multiple_of(16) && plan.height.is_multiple_of(16));
        }
    }
}
