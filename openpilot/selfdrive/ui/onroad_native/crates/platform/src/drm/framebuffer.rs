use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
use std::rc::Rc;

use super::card::Card;
use super::raw;
use crate::Error;
use crate::camera::CameraBuffer;

/// `DRM_FORMAT_ABGR8888`. 메모리에는 R, G, B, A 차례다. raylib 의 버퍼와 형식이 같아야 페이지만 넘길 수 있다
pub const ABGR8888: u32 = u32::from_le_bytes(*b"AB24");
/// `DRM_FORMAT_NV12`
pub const NV12: u32 = u32::from_le_bytes(*b"NV12");

/// 화면에 걸 수 있게 등록한 버퍼. 화면에 걸린 채로 버리면 커널이 화면을 끄므로, 먼저 다른 것을 건다.
pub struct Framebuffer {
    card: Rc<Card>,
    pub id: u32,
}

impl Framebuffer {
    /// GBM 버퍼. `handle`은 GBM 것이라 닫지 않는다.
    pub fn of_ui(
        card: &Rc<Card>,
        handle: u32,
        [width, height]: [u32; 2],
        stride: u32,
    ) -> Result<Self, Error> {
        let handles = [handle, 0, 0, 0];
        let pitches = [stride, 0, 0, 0];
        Self::add(
            card,
            raw::AddFb2 { width, height, format: ABGR8888, handles, pitches, ..Default::default() },
        )
    }

    pub fn of_camera(card: &Rc<Card>, buffer: &CameraBuffer<'_>) -> Result<Self, Error> {
        let mut import = raw::PrimeHandle { fd: buffer.fd.as_raw_fd(), ..Default::default() };
        // SAFETY: 값만 주고받는다.
        unsafe { card.call(raw::PRIME_FD_TO_HANDLE, &mut import) }
            .map_err(Error::os("카메라 버퍼 가져오기"))?;
        let added = Self::add(
            card,
            raw::AddFb2 {
                width: buffer.width,
                height: buffer.height,
                format: NV12,
                handles: [import.handle, import.handle, 0, 0],
                pitches: [buffer.stride, buffer.stride, 0, 0],
                offsets: [0, buffer.uv_offset, 0, 0],
                ..Default::default()
            },
        );
        // 프레임버퍼가 메모리를 붙들고 있으니 번호는 바로 돌려준다. raylib 과 같은 표를 써서 남기면 쌓인다.
        let mut close = raw::GemClose { handle: import.handle, pad: 0 };
        // SAFETY: 방금 받은 번호이고 다시 쓰지 않는다.
        let _ = unsafe { card.call(raw::GEM_CLOSE, &mut close) };
        added
    }

    fn add(card: &Rc<Card>, mut wanted: raw::AddFb2) -> Result<Self, Error> {
        // SAFETY: 값만 주고받는다.
        unsafe { card.call(raw::ADD_FB2, &mut wanted) }.map_err(Error::os("프레임버퍼 등록"))?;
        Ok(Self { card: card.clone(), id: wanted.id })
    }
}

/// 우리가 그린 버퍼를 다른 곳에서도 읽을 수 있는 dmabuf 로 꺼낸다.
pub fn export(card: &Card, handle: u32) -> Result<OwnedFd, Error> {
    let mut wanted = raw::PrimeHandle { handle, flags: raw::CLOSE_ON_EXEC, fd: -1 };
    // SAFETY: 값만 주고받는다.
    unsafe { card.call(raw::PRIME_HANDLE_TO_FD, &mut wanted) }.map_err(Error::os("그린 버퍼 꺼내기"))?;
    // SAFETY: 커널이 방금 만들어 준 fd 이고 갖는 것은 이 값뿐이다.
    Ok(unsafe { OwnedFd::from_raw_fd(wanted.fd) })
}

impl Drop for Framebuffer {
    fn drop(&mut self) {
        // SAFETY: 우리가 등록한 번호이고 다시 쓰지 않는다.
        let _ = unsafe { self.card.call(raw::REMOVE_FB, &mut self.id) };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn formats_match_the_kernel_header() {
        assert_eq!(ABGR8888, 0x3432_4241);
        // system/ui/lib/egl.py 의 DRM_FORMAT_NV12
        assert_eq!(NV12, 842_094_158);
    }
}
