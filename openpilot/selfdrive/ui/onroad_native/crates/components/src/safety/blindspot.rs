//! 사각지대.

use scene::Painter;

use crate::Ui;
use crate::road::RoadScene;

#[derive(Debug, Default)]
pub struct Blindspot;

impl Blindspot {
    pub fn draw(&mut self, _ui: &Ui<'_>, _scene: &RoadScene<'_>, _p: &mut Painter<'_>) {}
}
