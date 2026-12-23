//! 도로 경계.

use scene::Painter;

use super::RoadScene;
use crate::Ui;

#[derive(Debug, Default)]
pub struct RoadEdge;

impl RoadEdge {
    pub fn draw(&mut self, _ui: &Ui<'_>, _scene: &RoadScene<'_>, _p: &mut Painter<'_>) {}
}
