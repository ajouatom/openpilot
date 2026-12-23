use std::io;
use std::os::fd::{AsFd, BorrowedFd, OwnedFd};

use super::mode::Mode;
use super::raw;
use crate::{Error, system};

/// DRM 장치. 받은 fd 를 복제해 들고 있으므로 원래 fd 는 닫지 않는다. 복제해도 같은 파일이라 권한, 버퍼 번호,
/// 이벤트를 raylib·magic 과 함께 쓴다. 이벤트를 받아 읽는 쪽은 우리뿐이다.
pub struct Card {
    fd: OwnedFd,
}

/// CRTC 하나의 지금 상태.
#[derive(Clone, Copy, Debug)]
pub struct CrtcState {
    /// 걸려 있는 프레임버퍼. 없으면 0
    pub fb: u32,
    pub x: u32,
    pub y: u32,
    /// 꺼져 있으면 `None`
    pub mode: Option<Mode>,
}

pub struct ConnectorState {
    pub connected: bool,
    pub modes: Vec<Mode>,
}

pub struct PlaneState {
    pub id: u32,
    /// 붙어 있는 CRTC. 없으면 0
    pub crtc: u32,
    /// CRTC 차례의 비트
    pub possible_crtcs: u32,
    pub formats: Vec<u32>,
}

impl Card {
    pub fn new(fd: BorrowedFd<'_>) -> Result<Self, Error> {
        let card = Self { fd: fd.try_clone_to_owned().map_err(Error::os("DRM fd 복제"))? };
        if !card.is_master() {
            return Err(Error::new("DRM 권한이 없습니다"));
        }
        Ok(card)
    }

    pub fn fd(&self) -> BorrowedFd<'_> {
        self.fd.as_fd()
    }

    /// 없는 번호를 인증해 본다. 권한이 없을 때만 EACCES 다(libdrm `drmIsMaster`).
    fn is_master(&self) -> bool {
        // SAFETY: 번호의 구조체는 u32 하나다.
        let tried = unsafe { self.call(raw::AUTH_MAGIC, &mut 0_u32) };
        !matches!(tried, Err(error) if matches!(error.raw_os_error(), Some(libc::EACCES | libc::EBADF | libc::ENOTTY)))
    }

    /// # Safety
    /// `system::ioctl`과 같다.
    pub unsafe fn call<T>(&self, request: u32, argument: &mut T) -> io::Result<()> {
        // SAFETY: 부르는 쪽의 약속이다.
        unsafe { system::ioctl(self.fd(), request, argument) }.map(drop)
    }

    /// 번호 목록 두 가지: CRTC, connector.
    pub fn resources(&self) -> Result<(Vec<u32>, Vec<u32>), Error> {
        let failed = Error::os("DRM 자원");
        let mut head = raw::Resources::default();
        // SAFETY: 개수가 0 이라 커널은 개수만 적는다.
        unsafe { self.call(raw::GET_RESOURCES, &mut head) }.map_err(&failed)?;
        let mut crtcs = vec![0_u32; head.crtc_count as usize];
        let mut connectors = vec![0_u32; head.connector_count as usize];
        let mut filled = raw::Resources {
            crtcs: address(&mut crtcs),
            connectors: address(&mut connectors),
            crtc_count: head.crtc_count,
            connector_count: head.connector_count,
            ..Default::default()
        };
        // SAFETY: 두 목록은 적은 개수만큼 길다. 나머지는 개수가 0 이다.
        unsafe { self.call(raw::GET_RESOURCES, &mut filled) }.map_err(&failed)?;
        crtcs.truncate(filled.crtc_count as usize);
        connectors.truncate(filled.connector_count as usize);
        Ok((crtcs, connectors))
    }

    pub fn connector(&self, id: u32) -> Result<ConnectorState, Error> {
        let failed = Error::os("DRM connector");
        let mut head = raw::Connector { id, ..Default::default() };
        // SAFETY: 개수가 0 이라 커널은 개수만 적는다.
        unsafe { self.call(raw::GET_CONNECTOR, &mut head) }.map_err(&failed)?;
        let mut modes = vec![Mode::default(); head.mode_count as usize];
        if !modes.is_empty() {
            let mut filled = raw::Connector {
                id,
                modes: address(&mut modes),
                mode_count: head.mode_count,
                ..Default::default()
            };
            // SAFETY: 목록은 적은 개수만큼 길다.
            unsafe { self.call(raw::GET_CONNECTOR, &mut filled) }.map_err(&failed)?;
            modes.truncate(filled.mode_count as usize);
        }
        Ok(ConnectorState { connected: head.connection == raw::CONNECTED, modes })
    }

    pub fn crtc(&self, id: u32) -> Result<CrtcState, Error> {
        let mut state = raw::Crtc { id, ..Default::default() };
        // SAFETY: 커널이 구조체 안만 채운다.
        unsafe { self.call(raw::GET_CRTC, &mut state) }.map_err(Error::os("DRM CRTC"))?;
        let mode = (state.mode_valid != 0).then_some(state.mode);
        Ok(CrtcState { fb: state.fb, x: state.x, y: state.y, mode })
    }

    /// CRTC 를 켜고 `fb`를 건다. 상태에 모드가 없으면 끈다.
    pub fn set_crtc(&self, id: u32, mut connector: u32, state: CrtcState) -> Result<(), Error> {
        let mut wanted = raw::Crtc { id, ..Default::default() };
        if let Some(mode) = state.mode {
            wanted.connectors = &raw mut connector as u64;
            wanted.connector_count = 1;
            (wanted.fb, wanted.x, wanted.y) = (state.fb, state.x, state.y);
            (wanted.mode, wanted.mode_valid) = (mode, 1);
        }
        // SAFETY: connector 번호 하나를 가리키고 부르는 동안 살아 있다.
        unsafe { self.call(raw::SET_CRTC, &mut wanted) }.map_err(Error::os("DRM 모드 설정"))
    }

    pub fn planes(&self) -> Result<Vec<PlaneState>, Error> {
        let failed = Error::os("DRM plane 목록");
        let mut head = raw::Planes::default();
        // SAFETY: 개수가 0 이라 커널은 개수만 적는다.
        unsafe { self.call(raw::GET_PLANES, &mut head) }.map_err(&failed)?;
        let mut ids = vec![0_u32; head.count as usize];
        let mut filled = raw::Planes { ids: address(&mut ids), count: head.count };
        // SAFETY: 목록은 적은 개수만큼 길다.
        unsafe { self.call(raw::GET_PLANES, &mut filled) }.map_err(&failed)?;
        ids.truncate(filled.count as usize);
        ids.into_iter().map(|id| self.plane(id)).collect()
    }

    fn plane(&self, id: u32) -> Result<PlaneState, Error> {
        let failed = Error::os("DRM plane");
        let mut head = raw::Plane { id, ..Default::default() };
        // SAFETY: 개수가 0 이라 커널은 개수만 적는다.
        unsafe { self.call(raw::GET_PLANE, &mut head) }.map_err(&failed)?;
        let mut formats = vec![0_u32; head.format_count as usize];
        let mut filled = raw::Plane {
            id,
            formats: address(&mut formats),
            format_count: head.format_count,
            ..Default::default()
        };
        // SAFETY: 목록은 적은 개수만큼 길다.
        unsafe { self.call(raw::GET_PLANE, &mut filled) }.map_err(&failed)?;
        formats.truncate(filled.format_count as usize);
        Ok(PlaneState { id, crtc: filled.crtc, possible_crtcs: filled.possible_crtcs, formats })
    }

    /// atomic 요청을 받게 하거나 되돌린다. 같은 파일을 쓰는 raylib 의 옛 방식 호출에는 영향이 없다.
    pub fn set_atomic(&self, on: bool) -> Result<(), Error> {
        let mut cap = raw::ClientCap { capability: raw::CLIENT_CAP_ATOMIC, value: on.into() };
        // SAFETY: 값만 넘긴다.
        unsafe { self.call(raw::SET_CLIENT_CAP, &mut cap) }.map_err(Error::os("atomic 지원"))
    }
}

/// 커널이 채울 목록의 주소. 비어 있으면 읽지 않는다.
fn address<T>(list: &mut [T]) -> u64 {
    list.as_mut_ptr() as u64
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs::File;

    #[test]
    fn something_that_is_not_drm_is_refused() {
        let other = File::open("/dev/null").unwrap();
        let error = Card::new(other.as_fd()).err().unwrap();
        assert_eq!(error.to_string(), "DRM 권한이 없습니다");
    }
}
