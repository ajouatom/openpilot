//! C4 오른쪽 열.

use scene::Painter;

use crate::Ui;

#[derive(Debug, Default)]
pub struct SideColumn;

impl SideColumn {
    pub fn draw(&mut self, _ui: &Ui<'_>, _p: &mut Painter<'_>) {}
}
