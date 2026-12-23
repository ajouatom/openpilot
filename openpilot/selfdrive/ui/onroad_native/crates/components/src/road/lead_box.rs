//! 앞차 박스.

use scene::{Painter, Rect};

use super::RoadScene;
use crate::Ui;

/// 앞차를 감싼 네 변.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LeadPlace {
    /// 가운데
    pub x: f32,
    /// 아랫변
    pub y: f32,
    pub half: f32,
    /// 윗변
    pub top: f32,
}

impl LeadPlace {
    pub fn rect(&self) -> Rect {
        Rect::new(self.x - self.half, self.top, self.half * 2.0, self.y - self.top)
    }
}

/// 앞차 거리 숫자의 가운데와 기준선.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LeadText {
    pub x: f32,
    pub y: f32,
    pub size: f32,
}

#[derive(Debug, Default)]
pub struct LeadBox;

impl LeadBox {
    /// 이번 화면의 자리를 정한다. 도로 그림이 이 안을 비우므로 가장 먼저 부른다.
    pub fn place(&mut self, _ui: &Ui<'_>, _scene: &RoadScene<'_>) -> Option<LeadPlace> {
        None
    }

    pub fn draw(&mut self, _ui: &Ui<'_>, _scene: &mut RoadScene<'_>, _p: &mut Painter<'_>) {}
}
