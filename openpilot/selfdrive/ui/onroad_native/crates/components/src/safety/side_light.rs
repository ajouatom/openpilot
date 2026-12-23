//! 방향지시등 빛.

use scene::Painter;

use crate::Ui;

#[derive(Debug, Default)]
pub struct SideLight;

impl SideLight {
    pub fn draw(&mut self, _ui: &Ui<'_>, _p: &mut Painter<'_>) {}
}
