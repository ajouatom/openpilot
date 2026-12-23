//! 페이지를 넘기고 화면에 나갈 때까지 기다린다.

use std::time::{Duration, Instant};

use super::event::{self, Kind};
use super::{Card, Output, raw};
use crate::{Error, system};

/// 이만큼 지나도 안 나가면 화면이 멈춘 것으로 본다. 60 Hz 로 여섯 장이다
pub const FLIP_TIMEOUT: Duration = Duration::from_millis(100);

/// 넘김이 끝났는지 알아내는 방법과 지금 기다리는 번호.
///
/// 이 커널은 vblank 를 켜 둔 때에만 넘김 이벤트를 보낸다(`sde_crtc_vblank_cb`). 그래서 넘길 때마다 vblank 이벤트도
/// 함께 청한다. 그래도 넘김 이벤트가 안 오는 기기에서는 raylib 처럼 vblank 로 센다.
#[derive(Debug, Default)]
pub struct Flips {
    token: u64,
    by_vblank: bool,
}

/// 지금까지 온 이벤트.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Seen {
    flip: bool,
    vblank: bool,
}

impl Flips {
    /// 다음 넘김에 붙일 번호.
    pub fn next(&mut self) -> u64 {
        self.token += 1;
        self.token
    }

    /// 방금 `next`의 번호로 청한 넘김이 끝날 때까지 기다린다.
    pub fn wait(&mut self, card: &Card, output: &Output) -> Result<(), Error> {
        // 실패해도 넘김 이벤트만으로 끝날 수 있어 그대로 기다린다.
        let _ = self.ask_vblank(card, output);
        let deadline = Instant::now() + FLIP_TIMEOUT;
        let mut seen = Seen::default();
        let mut buffer = [0; 512];
        while !self.done(seen) {
            if !system::wait_readable(card.fd(), deadline).map_err(Error::os("화면 이벤트 기다리기"))?
            {
                return self.late(seen);
            }
            let count = system::read(card.fd(), &mut buffer).map_err(Error::os("화면 이벤트 읽기"))?;
            self.note(&buffer[..count], &mut seen);
        }
        Ok(())
    }

    fn ask_vblank(&self, card: &Card, output: &Output) -> std::io::Result<()> {
        let crtc = output.crtc_index << raw::VBLANK_CRTC_SHIFT;
        let mut wanted = raw::WaitVblank {
            kind: raw::VBLANK_RELATIVE | raw::VBLANK_EVENT | crtc,
            // 넘김은 다른 스레드에서 걸려 다음 vblank 를 놓칠 수 있다. vblank 만 믿을 때는 하나 더 센다.
            sequence: 1 + u32::from(self.by_vblank),
            signal: self.token,
            ..Default::default()
        };
        // SAFETY: 이벤트로 청하면 바로 돌아오고, 값만 주고받는다.
        unsafe { card.call(raw::WAIT_VBLANK, &mut wanted) }
    }

    /// 앞서 놓친 넘김의 이벤트가 늦게 올 수 있어 번호를 맞춰 본다.
    fn note(&self, bytes: &[u8], seen: &mut Seen) {
        for (kind, token) in event::parse(bytes) {
            if token == self.token {
                match kind {
                    Kind::Flip => seen.flip = true,
                    Kind::Vblank => seen.vblank = true,
                }
            }
        }
    }

    fn done(&self, seen: Seen) -> bool {
        seen.flip || (self.by_vblank && seen.vblank)
    }

    /// 시간이 다 됐다. vblank 는 왔으면 화면은 살아 있으니 앞으로 그것으로 센다.
    fn late(&mut self, seen: Seen) -> Result<(), Error> {
        if !seen.vblank {
            return Err(Error::new("화면이 넘어가지 않습니다"));
        }
        self.by_vblank = true;
        Ok(())
    }
}

/// raylib 이 하듯 기본 plane 의 버퍼만 바꾼다. 위치·크기·겹침은 건드리지 않는다.
pub fn page_flip(card: &Card, output: &Output, fb: u32, token: u64) -> Result<(), Error> {
    let mut wanted = raw::PageFlip {
        crtc: output.crtc,
        fb,
        flags: raw::FLIP_EVENT,
        user_data: token,
        ..Default::default()
    };
    // SAFETY: 값만 넘긴다.
    unsafe { card.call(raw::PAGE_FLIP, &mut wanted) }.map_err(Error::os("페이지 넘기기"))
}

#[cfg(test)]
mod tests {
    use super::super::event::tests::event;
    use super::*;

    fn noted(flips: &Flips, bytes: &[u8]) -> Seen {
        let mut seen = Seen::default();
        flips.note(bytes, &mut seen);
        seen
    }

    #[test]
    fn a_flip_ends_with_its_own_event() {
        let mut flips = Flips::default();
        let (old, new) = (flips.next(), flips.next());
        assert!(!flips.done(noted(&flips, &event(2, old))));
        assert!(!flips.done(noted(&flips, &event(1, new))));
        assert!(flips.done(noted(&flips, &event(2, new))));
    }

    #[test]
    fn a_driver_without_flip_events_is_counted_by_vblank() {
        let mut flips = Flips::default();
        let token = flips.next();
        assert!(flips.late(Seen::default()).is_err());
        let vblank = noted(&flips, &event(1, token));
        assert!(flips.late(vblank).is_ok());
        assert!(flips.done(vblank));
        flips.next();
        assert!(!flips.done(noted(&flips, &event(1, token))));
    }
}
