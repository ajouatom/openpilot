//! 주행 상태 빛.

use scene::Painter;

use crate::Ui;

#[derive(Debug, Default)]
pub struct StateGlow;

impl StateGlow {
    pub fn draw(&mut self, _ui: &Ui<'_>, _p: &mut Painter<'_>) {}
}
