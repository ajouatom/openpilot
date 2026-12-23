//! lanemode · laneless.

use scene::Painter;

use crate::Ui;
use crate::layout::Layout;

#[derive(Debug, Default)]
pub struct LaneMode;

impl LaneMode {
    pub fn draw(&mut self, _ui: &Ui<'_>, _layout: &Layout, _p: &mut Painter<'_>) {}
}
