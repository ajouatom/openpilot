//! 화면·EGL·터치·시계. 운영체제와 드라이버를 부르는 일은 여기까지만 온다.

pub mod camera;
pub mod clock;
pub mod color;
mod device;
mod drm;
pub mod egl;
mod error;
mod gbm;
pub mod panel;
pub mod screen;
pub mod signal;
mod system;
pub mod touch;

pub use device::device;
pub use error::Error;
