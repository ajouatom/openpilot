//! 여러 컴포넌트가 함께 쓰는 자리. 한 화면에 한 번만 셈한다.

mod alert_block;
mod carrot_corner;
mod compact_top;
mod guide_block;
mod lane_dock;
mod plot_block;
mod row;
mod speed_block;
mod top_text;

use scene::Rgba;

pub use alert_block::{AlertBlock, AlertLine};
pub use carrot_corner::CarrotCorner;
pub use compact_top::{CompactBadge, CompactLine, CompactTop, recording_x as compact_recording_x};
pub use guide_block::{Eta, GuideBlock, TurnBlock, atc_status};
pub use lane_dock::LaneDock;
pub use plot_block::PlotBlock;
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
    /// C3 에서 앞차 박스가 올라갈 수 있는 가장 높은 자리. 신호등이 켜지면 그 아래다
    pub road_top: f32,
    /// 디버그 그래프를 켰고 놓을 자리가 있을 때만 있다
    pub plot: Option<PlotBlock>,
}

impl Layout {
    pub(crate) fn new(ui: &Ui<'_>, memory: &mut SpeedMemory) -> Self {
        let dock = LaneDock::new(ui);
        let guide = ui.is_c3().then(|| GuideBlock::new(ui, &dock));
        let compact_top = (!ui.is_c3()).then(|| CompactTop::new(ui));
        let top_text = TopText::new(ui);
        let plot = PlotBlock::new(ui, &top_text);
        let road_top = top_text.end;
        Self { speed: SpeedBlock::new(ui, memory), dock, guide, compact_top, top_text, road_top, plot }
    }
}
