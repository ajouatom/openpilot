//! 페이지를 넘기고 화면에 나갈 때까지 기다린다. raylib 과 같은 방법만 쓴다.
//!
//! 넘김이 끝나면 알려 달라는 이벤트(`DRM_MODE_PAGE_FLIP_EVENT`)를 붙이면 안 된다. 기기의 커널은 한 번 넘길 때 그 이벤트를
//! 두 곳(`sde_crtc_atomic_begin`, `sde_crtc_atomic_flush`)에서 등록한다. 그 사이에 vblank 가 오면 이미 보내고 놓아준
//! 이벤트를 다음 vblank 에 한 번 더 보내다가 커널이 죽고 기기가 꺼진다.

use super::{Card, Output, raw};
use crate::Error;

/// 넘김은 커널의 다른 스레드가 걸어서 바로 다음 vblank 를 놓칠 수 있다. 하나 더 센다.
const VBLANKS: u32 = 2;

/// 방금 넘긴 그림이 나가 있을 vblank 번호.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Due(u32);

impl Due {
    /// `flipped`번째 vblank 에 넘김을 걸었다.
    pub fn after(flipped: u32) -> Self {
        Self(flipped.wrapping_add(VBLANKS))
    }

    pub fn wait(self, card: &Card, output: &Output) -> Result<(), Error> {
        wait_vblank(card, output, self.0)
    }
}

/// 지금까지 지나간 vblank 의 수. 넘치면 0 부터 다시 센다.
pub fn vblank_count(card: &Card, output: &Output) -> Result<u32, Error> {
    vblank(card, output, raw::VBLANK_RELATIVE, 0)
}

/// 그 vblank 까지 기다린다. 지났으면 바로 돌아온다. 화면이 멈췄으면 커널이 3초 뒤에 실패로 돌려준다.
pub fn wait_vblank(card: &Card, output: &Output, sequence: u32) -> Result<(), Error> {
    vblank(card, output, raw::VBLANK_ABSOLUTE, sequence).map(|_| ())
}

/// `sequence`번째 vblank 를 기다리고, 돌아온 때의 번호를 준다.
fn vblank(card: &Card, output: &Output, kind: u32, sequence: u32) -> Result<u32, Error> {
    let crtc = output.crtc_index << raw::VBLANK_CRTC_SHIFT;
    let mut wanted = raw::WaitVblank { kind: kind | crtc, sequence, ..Default::default() };
    // SAFETY: 값만 주고받는다.
    unsafe { card.call(raw::WAIT_VBLANK, &mut wanted) }.map_err(Error::os("vblank 기다리기"))?;
    Ok(wanted.sequence)
}

/// 기본 plane 의 버퍼만 바꾼다. 위치·크기·겹침은 건드리지 않는다.
pub fn page_flip(card: &Card, output: &Output, fb: u32) -> Result<(), Error> {
    let mut wanted = raw::PageFlip { crtc: output.crtc, fb, ..Default::default() };
    // SAFETY: 값만 넘긴다.
    unsafe { card.call(raw::PAGE_FLIP, &mut wanted) }.map_err(Error::os("페이지 넘기기"))
}
