//! 화면 녹화. 화면을 그리는 쪽은 [`Link`]로 그림만 넘기고 기다리지 않는다. 압축과 파일은 따로 뜬 프로세스의
//! [`run`]이 맡아, 녹화가 잘못되어도 화면과 주행에는 닿지 않는다.
//!
//! ```text
//! 그리는 스레드 ─ Link ─(소켓: 버퍼 번호와 시각)─ run ─ 압축 칩 ─ mp4
//!                  └──────── 같은 메모리 ────────┘
//! ```

mod encoder;
mod link;
mod live;
mod mp4;
mod run;
#[cfg(test)]
mod testing;
mod wire;

pub use encoder::{Encoder, Event};
pub use link::Link;
pub use live::{LiveEncoder, LivePlan, Picture, SLOTS, open_live};
pub use run::{Plan, record, run};
pub use wire::Layout;
