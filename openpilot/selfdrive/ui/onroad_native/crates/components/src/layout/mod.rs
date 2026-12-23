//! 여러 컴포넌트가 함께 쓰는 자리. 한 화면에 한 번만 셈한다.

mod alert_block;
mod carrot_corner;
mod compact_top;
mod guide_block;
mod lane_dock;
mod row;
mod speed_block;
mod top_text;

use scene::Rgba;

pub use alert_block::{AlertBlock, AlertLine};
pub use carrot_corner::CarrotCorner;
pub use compact_top::{CompactBadge, CompactLine, CompactTop};
pub use guide_block::{Eta, GuideBlock, TurnBlock, atc_status};
pub use lane_dock::LaneDock;
pub use row::{Row, row};
pub use speed_block::{GapPlace, MonitorPlace, SpeedBlock, SpeedMemory};
pub use top_text::TopText;

use crate::Ui;

/// 자리가 정해진 글자. `y`는 기준선이다.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placed {
    pub text: Row,
    pub color: Rgba,
    pub x: f32,
    pub y: f32,
    pub size: f32,
    pub w: f32,
}

impl Placed {
    pub fn right(&self) -> f32 {
        self.x + self.w
    }
}

/// 한 화면의 자리들.
#[derive(Clone, Debug, PartialEq)]
pub struct Layout {
    pub speed: SpeedBlock,
    pub dock: LaneDock,
    /// C3 에만 있다
    pub guide: Option<GuideBlock>,
    /// C4 에만 있다
    pub compact_top: Option<CompactTop>,
    pub top_text: TopText,
}

impl Layout {
    pub(crate) fn new(ui: &Ui<'_>, memory: &mut SpeedMemory) -> Self {
        let dock = LaneDock::new(ui);
        let guide = ui.is_c3().then(|| GuideBlock::new(ui, &dock));
        let compact_top = (!ui.is_c3()).then(|| CompactTop::new(ui));
        Self { speed: SpeedBlock::new(ui, memory), dock, guide, compact_top, top_text: TopText::new(ui) }
    }
}
