//! 제한속도 표지판.

use scene::Painter;

use crate::Ui;
use crate::layout::Layout;

#[derive(Debug, Default)]
pub struct SpeedLimit;

impl SpeedLimit {
    pub fn draw(&mut self, _ui: &Ui<'_>, _layout: &Layout, _p: &mut Painter<'_>) {}
}
