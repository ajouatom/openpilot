//! 맨 아랫줄의 기어와 주행모드(연비·안전·일반·고속).

use model::CarrotCruiseState;
use scene::{Painter, Rgba};

use crate::layout::SpeedBlock;
use crate::{Look, Ui, tokens};

pub fn resolve(ui: &Ui<'_>) -> (&'static str, Rgba) {
    let t = tokens::drive_mode::get(ui.device);
    let car = &ui.now.car;
    match car.carrot_cruise_state {
        CarrotCruiseState::Active => ("Carrot", t.carrot),
        CarrotCruiseState::Steering => ("Carrot+", t.carrot),
        // 기다리는 동안에는 색을 넣지 않아 아직 쓰지 않는 것을 알린다.
        CarrotCruiseState::Waiting => ("Carrot", t.mode),
        CarrotCruiseState::None => (car.driving_mode.map_or("", |mode| ui.words.mode(mode)), t.mode),
    }
}

pub fn draw(ui: &Ui<'_>, block: &SpeedBlock, p: &mut Painter<'_>) {
    let gear = &block.gear;
    ui.text(p, &gear.text, gear.x, gear.y, Look::value(gear.size, gear.color));
    let mode = &block.mode;
    ui.text(p, &mode.text, mode.x, mode.y, Look::text(mode.size, mode.color));
}
