//! 운전자 살피기(DM).

use model::MonitorState;
use scene::Painter;

use crate::Ui;
use crate::layout::Layout;

/// 상태를 적는 글자.
pub fn word(state: MonitorState) -> &'static str {
    match state {
        MonitorState::Tracking | MonitorState::Searching => "DM FACE",
        MonitorState::Warning => "DM ALERT",
        MonitorState::Wheel => "DM HANDS",
        MonitorState::Waiting => "DM CHECK",
        MonitorState::None => "",
    }
}

pub fn draw(_ui: &Ui<'_>, _layout: &Layout, _p: &mut Painter<'_>) {}
