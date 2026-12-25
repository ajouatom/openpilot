//! 여러 컴포넌트가 함께 쓰는 자리. 한 화면에 한 번만 셈한다.

mod carrot_corner;
mod compact_top;
mod guide_block;
mod lane_dock;
mod notice_cards;
mod plot_block;
mod row;
pub(crate) mod spare;
mod speed_block;

use scene::{Rect, Rgba};

pub use carrot_corner::CarrotCorner;
pub use compact_top::{CompactBadge, CompactLine, CompactTop, recording_x as compact_recording_x};
pub use guide_block::{Eta, GuideBlock, TurnBlock, atc_status};
pub use lane_dock::LaneDock;
pub use notice_cards::{Card, CardLine, NoticeCards, NoticeMemory, Pose};
pub use plot_block::PlotBlock;
pub use row::{Row, row};
pub use speed_block::{GapPlace, MonitorPlace, SpeedBlock, SpeedMemory};

use crate::{Layer, Layers, Ui};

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

/// 자리를 정하는 데 드는 기억.
#[derive(Debug, Default)]
pub struct Memory {
    pub speed: SpeedMemory,
    pub cards: NoticeMemory,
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
    pub cards: NoticeCards,
    /// C3 에서 앞차 박스가 올라갈 수 있는 가장 높은 자리. 신호등이 켜지면 그 아래다
    pub road_top: f32,
    /// 신호등이 켜져 있을 때의 자리
    pub light: Option<Rect>,
    /// 디버그 그래프를 켰고 놓을 자리가 있을 때만 있다
    pub plot: Option<PlotBlock>,
    /// 이 화면에 자리가 있는 것. 기기에서는 모두다
    pub shown: Layers,
    /// 분기 배지가 넓어지는 한계
    pub junction_width: f32,
}

impl Layout {
    pub(crate) fn new(ui: &Ui<'_>, memory: &mut Memory) -> Self {
        let cards = NoticeCards::new(ui, &mut memory.cards);
        let dock = LaneDock::new(ui);
        let speed = SpeedBlock::new(ui, &mut memory.speed, cards.is_small());
        let guide = ui.is_c3().then(|| GuideBlock::new(ui, &dock, &speed));
        let compact_top = (!ui.is_c3()).then(|| CompactTop::new(ui));
        let shown = spare::shown(ui, &speed, &dock, guide.as_ref());
        let plot = PlotBlock::new(ui, &cards).filter(|_| shown.has(Layer::Plot));
        let junction_width = spare::junction_width(ui);
        Self {
            speed,
            dock,
            guide,
            compact_top,
            road_top: cards.end,
            light: None,
            cards,
            plot,
            shown,
            junction_width,
        }
    }
}
