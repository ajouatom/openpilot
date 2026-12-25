//! 카메라 영상을 바로 압축해 내보낼 때 쓰는 것. 그림을 옮겨 적지 않고 camerad 의 버퍼를 칩이 직접 읽는다.

use std::io;
use std::os::fd::BorrowedFd;

use crate::encoder::Event;

/// 압축기에 한 번에 넣어 둘 수 있는 장의 수. 주행 영상(`v4l_encoder.h`)과 같다.
pub const SLOTS: u32 = 7;

/// 들어올 영상의 배치와 나갈 영상.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LivePlan {
    pub width: u32,
    pub height: u32,
    pub stride: u32,
    /// 색 평면이 시작하는 바이트
    pub uv_offset: u32,
    pub out_width: u32,
    pub out_height: u32,
    pub fps: u32,
    /// 초당 비트 수
    pub bitrate: u32,
    /// 이만큼마다 혼자 풀리는 장이 온다
    pub key_every: u32,
}

/// 카메라 버퍼 하나.
#[derive(Clone, Copy, Debug)]
pub struct Picture<'a> {
    pub fd: BorrowedFd<'a>,
    /// 이 프로세스에 펼쳐진 자리
    pub memory: *const [u8],
}

pub trait LiveEncoder {
    /// 일이 생기면 읽거나 쓸 수 있게 되는 fd
    fn waker(&self) -> BorrowedFd<'_>;
    /// `index`는 [`SLOTS`]보다 작다. [`Event::Freed`]가 올 때까지 칩이 그림을 읽는다
    fn submit(&mut self, index: usize, picture: Picture<'_>, at_us: u64) -> io::Result<()>;
    /// 쌓인 일 하나. 기다리지 않는다
    fn event(&mut self) -> io::Result<Option<Event<'_>>>;
    /// 다음에 넣는 장을 혼자 풀리게 한다
    fn key_frame(&mut self) -> io::Result<()>;
    fn set_bitrate(&mut self, bitrate: u32) -> io::Result<()>;
}

#[cfg(vidc)]
pub fn open_live(plan: &LivePlan) -> io::Result<Box<dyn LiveEncoder>> {
    Ok(Box::new(crate::encoder::LiveChip::open(plan)?))
}

/// PC 에는 압축 칩이 없다.
#[cfg(not(vidc))]
pub fn open_live(_: &LivePlan) -> io::Result<Box<dyn LiveEncoder>> {
    Err(io::Error::new(io::ErrorKind::Unsupported, "영상 압축 칩이 없습니다"))
}
