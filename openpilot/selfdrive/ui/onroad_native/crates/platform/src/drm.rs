//! 커널의 화면 장치(DRM/KMS). libdrm 없이 ioctl 을 바로 부른다. 쓰는 요청이 열여덟 개뿐이고 모양이 커널과의
//! 약속으로 고정돼 있어서, 기기마다 다를 수 있는 라이브러리를 하나 더 찾는 것보다 덜 깨진다.

mod atomic;
mod card;
mod flip;
mod framebuffer;
mod mode;
mod output;
mod property;
mod raw;

pub use atomic::{Commit, Request};
pub use card::{Card, CrtcState, PlaneState};
pub use flip::{Due, page_flip, vblank_count, wait_vblank};
pub use framebuffer::{ABGR8888, Framebuffer, NV12, export};
#[cfg(test)]
pub use mode::Mode;
pub use output::Output;
pub use property::{Prop, Properties};
