//! 위아래 음영. 글자가 모이는 위아래를 경계 없이 살짝 누르고 앞길이 있는 가운데는 건드리지 않는다.

use core::f32::consts::PI;

use scene::{Axis, Painter, Rect, Rgba};

use crate::tokens::scrim::COMMON as T;
use crate::{Ui, lerp};

const STOPS: usize = 13;

/// 가장자리에서 안쪽으로 부드럽게 사라지는 색들. 마디를 지나도 꺾이지 않게 코사인 곡선을 따른다.
fn stops(strength: f32, from_top: bool) -> [(f32, Rgba); STOPS] {
    core::array::from_fn(|i| {
        let at = i as f32 / (STOPS - 1) as f32;
        let u = if from_top { at } else { 1.0 - at };
        // 정한 수의 마디 사이는 곧게 잇는다.
        let steps = T.steps as f32;
        let curve = |k: f32| 0.5 + 0.5 * (PI * k / steps).cos();
        let k = u * steps;
        (at, T.color.alpha(strength * lerp(curve(k.floor()), curve(k.floor() + 1.0), k.fract())))
    })
}

pub fn draw(ui: &Ui<'_>, p: &mut Painter<'_>) {
    let (width, height) = (ui.width(), ui.height());
    let night = |day| lerp(day, T.night, ui.ambient.dark);
    let top = height * T.top_reach;
    let bottom = height * T.bottom_reach;
    let glare = lerp(T.strength, T.glare, ui.ambient.glare);
    p.fade_rect(Rect::new(0.0, 0.0, width, top), Axis::Down, &stops(night(glare), true));
    p.fade_rect(Rect::new(0.0, height - bottom, width, bottom), Axis::Down, &stops(night(T.strength), false));
}
