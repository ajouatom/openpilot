//! 온로드 화면의 겉: 그리는 스레드, 화면 주고받기, C API.
//!
//! 파이썬은 `include/carrot_onroad.h`만 본다. 그리는 스레드 하나가 메시지·카메라를 받아 화면을 만들고 내보낸다.

mod abi;
mod app;
mod brightness;
mod engine;
mod feed;
mod output;
mod record;
mod session;
mod stats;

/// 더 그릴 수 없는 까닭. 번호는 C API 로 나가 기록에 남으므로 바꾸지 않는다.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(i32)]
pub enum Failure {
    /// 부르는 쪽이 잘못된 값을 넘겼다
    Argument = 1,
    /// 글꼴이나 그림을 읽지 못했다
    Assets = 2,
    Thread = 3,
    Panic = 4,
    Timeout = 5,
    /// 메시지를 구독하지 못했다
    Messages = 6,
    /// 화면(DRM)을 얻거나 내보내지 못했다
    Display = 7,
    /// GPU 로 그리지 못했다
    Gpu = 8,
    /// 녹화하지 못했다. 녹화 프로세스에서만 난다
    Recording = 9,
}

impl Failure {
    /// 까닭을 UI 기록에 남긴다.
    fn because(self, why: impl core::fmt::Display) -> Self {
        eprintln!("carrot_onroad: {why}");
        self
    }

    /// C API 의 오류 값. 늘 음수다.
    fn code(self) -> i32 {
        -(self as i32)
    }
}
