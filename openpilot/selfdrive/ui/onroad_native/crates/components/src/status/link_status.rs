//! GPS · NAVI · APN 연결 상태.

use scene::Painter;

use crate::Ui;

#[derive(Debug, Default)]
pub struct LinkStatus;

impl LinkStatus {
    pub fn draw(&mut self, _ui: &Ui<'_>, _p: &mut Painter<'_>) {}
}
