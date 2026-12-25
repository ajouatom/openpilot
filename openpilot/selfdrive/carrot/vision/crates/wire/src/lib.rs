//! 기기와 브라우저가 주고받는 것. 숫자는 모두 리틀 엔디언이다.
//!
//! [`packet`]은 비전 프로세스와 웹 서버 사이의 묶음이고, [`values`]는 화면이 읽는
//! [`model::UiSnapshot`]을 줄여 담는다. 서버는 값을 열어 보지 않고 그대로 넘긴다.

#![forbid(unsafe_code)]

mod bytes;
pub mod packet;
mod values;

pub use bytes::Broken;
pub use values::{SCHEMA, decode, encode};
