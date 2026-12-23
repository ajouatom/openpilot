//! eGPU · Jetson.

use scene::Painter;

use crate::Ui;

#[derive(Debug, Default)]
pub struct ComputeBadge;

impl ComputeBadge {
    pub fn draw(&mut self, _ui: &Ui<'_>, _p: &mut Painter<'_>) {}
}
