//! CPU · 메모리 같은 기기 상태.

use scene::Painter;

use crate::Ui;

#[derive(Debug, Default)]
pub struct DeviceStatus;

impl DeviceStatus {
    pub fn draw(&mut self, _ui: &Ui<'_>, _p: &mut Painter<'_>) {}
}
