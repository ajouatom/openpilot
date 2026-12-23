//! 당근 표시.

use scene::Painter;

use crate::Ui;

#[derive(Debug, Default)]
pub struct CarrotMark;

impl CarrotMark {
    pub fn draw(&mut self, _ui: &Ui<'_>, _p: &mut Painter<'_>) {}
}
