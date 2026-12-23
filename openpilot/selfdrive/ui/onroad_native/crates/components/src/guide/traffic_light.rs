//! 신호등.

use scene::Painter;

use crate::Ui;
use crate::layout::Layout;

#[derive(Debug, Default)]
pub struct TrafficLight;

impl TrafficLight {
    pub fn draw(&mut self, _ui: &Ui<'_>, _layout: &Layout, _p: &mut Painter<'_>) {}
}
