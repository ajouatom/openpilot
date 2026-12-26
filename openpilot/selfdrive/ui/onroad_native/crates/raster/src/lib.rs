//! [`scene::Scene`]을 그린다.
//!
//! 두 갈래가 같은 준비 단계를 쓴다. [`Stage`]가 글자와 그림을 구워 한 장에 모으고 그리기 순서를 만들면
//! [`gles`]는 GPU 로, [`cpu`]는 메모리에 같은 셈으로 칠한다.

/// 브라우저에서는 `glow` 자리에 같은 모양의 WebGL2 를 쓴다.
#[cfg(target_arch = "wasm32")]
pub extern crate webgl as glow;

mod atlas;
mod batch;
pub mod cpu;
mod distance;
pub mod gles;
mod image;
mod math;
mod sprite;
mod stage;
mod thin;

pub use image::{Assets, AssetsError};
pub use stage::Stage;

/// NV12 한 장. 색은 full-range BT.601 이다.
#[derive(Clone, Copy, Debug)]
pub struct Nv12<'a> {
    pub width: usize,
    pub height: usize,
    pub stride: usize,
    pub y: &'a [u8],
    pub uv: &'a [u8],
}
