//! 자동 방향지시등 안내.

use scene::Painter;

use crate::Ui;

#[derive(Debug, Default)]
pub struct AutoSignal;

impl AutoSignal {
    pub fn draw(&mut self, _ui: &Ui<'_>, _p: &mut Painter<'_>) {}
}
