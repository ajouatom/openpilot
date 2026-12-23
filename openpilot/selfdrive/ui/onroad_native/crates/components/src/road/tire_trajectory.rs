//! 타이어 궤적.

use scene::{Painter, Rgba};

use super::RoadScene;
use crate::Ui;

/// 차선 안에서 얼마나 쏠렸는지.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Drift {
    /// 왼쪽으로 쏠리면 양수(m)
    pub meters: f32,
    /// 눈금에서의 자리 -1 ~ 1
    pub ratio: f32,
    /// 차선에 가까워졌을 때만 색이 있다
    pub color: Option<Rgba>,
}

#[derive(Debug, Default)]
pub struct TireTrajectory;

impl TireTrajectory {
    pub fn draw(&mut self, _ui: &Ui<'_>, _scene: &mut RoadScene<'_>, _p: &mut Painter<'_>) {}
}

/// C3: 얼마나 쏠렸는지 숫자와 눈금으로.
pub fn draw_gauge(_ui: &Ui<'_>, _scene: &mut RoadScene<'_>, _p: &mut Painter<'_>) {}
