//! 회전 안내.

use scene::Painter;

use crate::Ui;
use crate::layout::Layout;

#[derive(Debug, Default)]
pub struct TurnGuide;

impl TurnGuide {
    pub fn draw(&mut self, _ui: &Ui<'_>, _layout: &Layout, _p: &mut Painter<'_>) {}
}
