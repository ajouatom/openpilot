//! 차간 유지 거리 선(TF).

use scene::Painter;

use super::RoadScene;
use crate::Ui;

#[derive(Debug, Default)]
pub struct FollowLine;

impl FollowLine {
    pub fn draw(&mut self, _ui: &Ui<'_>, _scene: &mut RoadScene<'_>, _p: &mut Painter<'_>) {}
}
