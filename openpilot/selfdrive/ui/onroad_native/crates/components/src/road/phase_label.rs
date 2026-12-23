//! 주행 상태 문구.

use scene::{Painter, Rgba};

use super::RoadScene;
use super::lead_box::LeadPlace;
use crate::Ui;

pub fn resolve(_ui: &Ui<'_>) -> Option<(&'static str, Rgba)> {
    None
}

/// C3: 도로 위에 적는다.
pub fn draw_on_road(_ui: &Ui<'_>, _scene: &RoadScene<'_>, _p: &mut Painter<'_>) {}

/// C4 에서 문구의 가운데 자리.
pub fn center_x(ui: &Ui<'_>, lead: Option<&LeadPlace>) -> f32 {
    lead.map_or(ui.width() / 2.0, |lead| lead.x)
}

/// C4: 정차 유지 문구만 띄운다.
pub fn draw_on_screen(_ui: &Ui<'_>, _lead: Option<&LeadPlace>, _p: &mut Painter<'_>) {}
