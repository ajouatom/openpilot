//! 앞앞차.

use scene::Painter;

use super::RoadScene;
use crate::Ui;

#[derive(Debug, Default)]
pub struct SecondLead;

impl SecondLead {
    pub fn draw(&mut self, _ui: &Ui<'_>, _scene: &mut RoadScene<'_>, _p: &mut Painter<'_>) {}
}
