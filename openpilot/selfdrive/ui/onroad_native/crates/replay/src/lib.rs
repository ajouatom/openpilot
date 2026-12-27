//! 주행 기록을 이미지로 그리는 PC 도구.
//!
//! 기록(`carrot.replay.v1`)과 비교 케이스(`carrot-hmi.case.v1`)를 [`model::UiSnapshot`]으로 읽고,
//! 주행 영상에서 카메라 장면을 꺼낸다.

#![forbid(unsafe_code)]

mod camera;
mod case;
mod frame;
mod guide;
mod json;
mod recording;
mod road;

pub mod studio;

pub use camera::{CameraFrame, Video};
pub use case::Case;
pub use recording::{Frame, Recording};

pub type Error = Box<dyn std::error::Error + Send + Sync>;
pub type Result<T> = std::result::Result<T, Error>;
