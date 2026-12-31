//! 값을 상태로 바꾸고 자리를 정해 [`scene::Scene`]에 그릴 것을 담는다.
//!
//! 컴포넌트마다 파일이 하나다. `resolve`는 무엇을 보여줄지 정하고(기존 UI 와 비교하는 값),
//! `draw`는 어떻게 보일지 정한다. 이전 화면의 기억은 그 컴포넌트의 구조체에만 있다.

#![forbid(unsafe_code)]

mod ambient;
pub mod drive;
pub mod guide;
mod layer;
pub mod layout;
mod line;
mod motion;
mod number;
pub mod road;
pub mod safety;
mod screen;
pub mod shell;
pub mod state;
pub mod status;
mod text;
pub mod tokens;
mod ui;
mod words;

pub use ambient::Ambient;
pub use layer::{Layer, Layers};
pub use line::{
    Taken, aside, beside, dashes, extend, far_end, last_index_within, point_at, project_line, smooth_line,
    within_reach,
};
pub use motion::{Change, Hold, Latch, Linger, Phase, Settle, Settled, Shown, Stay, ease_in, ease_out};
pub use number::{distance_text, lerp, round, share};
pub use road::{Eye, Framing};
pub use screen::{Action, Frame, Press, Screen, size};
pub use text::{Align, FittedLines, FittedNumber, Look};
pub use ui::{Room, Ui};
pub use words::{PlotWords, Words};
