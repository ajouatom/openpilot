use super::card::{Card, CrtcState};
use super::mode::{self, Mode};
use crate::Error;

/// 그림이 나가는 길: connector 와 CRTC, 그리고 모드.
#[derive(Clone, Copy, Debug)]
pub struct Output {
    pub connector: u32,
    pub crtc: u32,
    /// CRTC 의 차례. plane 의 비트와 vblank 요청에 쓴다
    pub crtc_index: u32,
    pub mode: Mode,
}

impl Output {
    /// raylib 처럼 첫 번째로 이어진 connector 와 첫 CRTC 를 쓴다. 같은 CRTC 라야 화면을 주고받을 수 있다.
    pub fn find(card: &Card) -> Result<Self, Error> {
        let (crtcs, connectors) = card.resources()?;
        let crtc = *crtcs.first().ok_or_else(|| Error::new("CRTC 가 없습니다"))?;
        let lit = card.crtc(crtc)?.mode;
        for connector in connectors {
            let state = card.connector(connector)?;
            if state.connected
                && let Some(mode) = mode::choose(lit, &state.modes)
            {
                return Ok(Self { connector, crtc, crtc_index: 0, mode });
            }
        }
        Err(Error::new("이어진 화면이 없습니다"))
    }

    pub fn state(&self, card: &Card) -> Result<CrtcState, Error> {
        card.crtc(self.crtc)
    }

    /// 모드를 다시 잡으며 건다. 돌아왔을 때 이미 화면에 나가 있다.
    pub fn light(&self, card: &Card, fb: u32) -> Result<(), Error> {
        let state = CrtcState { fb, x: 0, y: 0, mode: Some(self.mode) };
        card.set_crtc(self.crtc, self.connector, state)
    }

    /// 모드까지 되돌린다. 걸 그림이 없었으면 끈다.
    pub fn restore(&self, card: &Card, mut saved: CrtcState) -> Result<(), Error> {
        saved.mode = saved.mode.filter(|_| saved.fb != 0);
        card.set_crtc(self.crtc, self.connector, saved)
    }
}
