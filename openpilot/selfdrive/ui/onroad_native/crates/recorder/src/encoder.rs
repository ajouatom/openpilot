//! 그림을 H.264 로 바꾸는 것. 기기에서는 주행 영상과 같은 압축 칩을 쓴다.

use std::io;
use std::os::fd::BorrowedFd;

use crate::wire::Layout;

/// 압축기가 알리는 일.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event<'a> {
    /// 이 입력 버퍼를 다시 써도 된다
    Freed(usize),
    /// SPS 와 PPS. 첫 장보다 먼저 온다
    Config(&'a [u8]),
    /// 압축한 한 장과 그 시각. 넣은 차례대로 온다
    Unit(&'a [u8], u64),
    /// [`Encoder::finish`] 뒤에 남은 것이 모두 나왔다
    End,
}

pub trait Encoder {
    fn layout(&self) -> Layout;
    /// 그림을 적을 버퍼들
    fn inputs(&self) -> Vec<BorrowedFd<'_>>;
    /// 일이 생기면 읽거나 쓸 수 있게 되는 fd
    fn waker(&self) -> BorrowedFd<'_>;
    fn submit(&mut self, index: usize, at_us: u64) -> io::Result<()>;
    fn finish(&mut self) -> io::Result<()>;
    /// 쌓인 일 하나. 기다리지 않는다
    fn event(&mut self) -> io::Result<Option<Event<'_>>>;
}

#[cfg(vidc)]
pub use chip::Chip;

#[cfg(vidc)]
mod chip {
    use std::ffi::c_int;
    use std::ptr::{NonNull, null};
    use std::slice;

    use super::{BorrowedFd, Encoder, Event, Layout, io};
    use crate::run::Plan;

    /// 주행 영상(`v4l_encoder.h`)과 같은 수. 압축기가 잠깐 밀려도 이만큼은 받아 둔다.
    const INPUTS: u32 = 7;

    #[repr(C)]
    struct Raw {
        _private: [u8; 0],
    }

    #[repr(C)]
    struct RawEvent {
        kind: u32,
        index: u32,
        data: *const u8,
        size: usize,
        at_us: u64,
    }

    // native/encoder.h
    unsafe extern "C" {
        fn recorder_encoder_open(
            width: u32,
            height: u32,
            fps: u32,
            bitrate: u32,
            inputs: u32,
            layout: *mut Layout,
        ) -> *mut Raw;
        fn recorder_encoder_fd(encoder: *const Raw) -> c_int;
        fn recorder_encoder_input(encoder: *const Raw, index: u32) -> c_int;
        fn recorder_encoder_submit(encoder: *mut Raw, index: u32, at_us: u64) -> bool;
        fn recorder_encoder_next(encoder: *mut Raw, event: *mut RawEvent) -> c_int;
        fn recorder_encoder_finish(encoder: *mut Raw) -> bool;
        fn recorder_encoder_close(encoder: *mut Raw);
    }

    /// 기기의 영상 압축 칩.
    pub struct Chip {
        raw: NonNull<Raw>,
        layout: Layout,
    }

    fn failed(what: &str) -> io::Error {
        io::Error::other(format!("영상 압축 칩: {what}"))
    }

    impl Chip {
        pub fn open(plan: &Plan) -> io::Result<Self> {
            let mut layout = Layout::default();
            // SAFETY: 받을 자리는 헤더의 구조체와 모양이 같다.
            let raw = unsafe {
                recorder_encoder_open(plan.width, plan.height, plan.fps, plan.bitrate, INPUTS, &mut layout)
            };
            NonNull::new(raw).map(|raw| Self { raw, layout }).ok_or_else(|| failed("열지 못했습니다"))
        }
    }

    impl Encoder for Chip {
        fn layout(&self) -> Layout {
            self.layout
        }

        fn inputs(&self) -> Vec<BorrowedFd<'_>> {
            // SAFETY: 버퍼들의 fd 는 압축기를 닫을 때까지 열려 있다.
            let one = |i| unsafe { BorrowedFd::borrow_raw(recorder_encoder_input(self.raw.as_ptr(), i)) };
            (0..INPUTS).map(one).collect()
        }

        fn waker(&self) -> BorrowedFd<'_> {
            // SAFETY: 위와 같다.
            unsafe { BorrowedFd::borrow_raw(recorder_encoder_fd(self.raw.as_ptr())) }
        }

        fn submit(&mut self, index: usize, at_us: u64) -> io::Result<()> {
            assert!(index < INPUTS as usize);
            // SAFETY: 살아 있는 압축기이고 번호를 확인했다.
            let done = unsafe { recorder_encoder_submit(self.raw.as_ptr(), index as u32, at_us) };
            done.then_some(()).ok_or_else(|| failed("그림을 넣지 못했습니다"))
        }

        fn finish(&mut self) -> io::Result<()> {
            // SAFETY: 살아 있는 압축기이다.
            let done = unsafe { recorder_encoder_finish(self.raw.as_ptr()) };
            done.then_some(()).ok_or_else(|| failed("마치지 못했습니다"))
        }

        fn event(&mut self) -> io::Result<Option<Event<'_>>> {
            let mut event = RawEvent { kind: 0, index: 0, data: null(), size: 0, at_us: 0 };
            // SAFETY: 받을 자리는 헤더의 구조체와 모양이 같다.
            match unsafe { recorder_encoder_next(self.raw.as_ptr(), &mut event) } {
                0 => return Ok(None),
                1 => {}
                _ => return Err(failed("결과를 받지 못했습니다")),
            }
            // SAFETY: 다음에 부를 때까지 쓸 수 있고, 빌린 동안에는 부를 수 없다.
            let bytes = || unsafe { slice::from_raw_parts(event.data, event.size) };
            Ok(Some(match event.kind {
                1 => Event::Freed(event.index as usize),
                2 => Event::Config(bytes()),
                3 => Event::Unit(bytes(), event.at_us),
                _ => Event::End,
            }))
        }
    }

    impl Drop for Chip {
        fn drop(&mut self) {
            // SAFETY: 한 번만 닫고 다시 쓰지 않는다.
            unsafe { recorder_encoder_close(self.raw.as_ptr()) };
        }
    }
}
