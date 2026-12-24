//! 설정속도. 운전 중이면 당근색, 개입하면 아이보리, 값이 없으면 `--`로 남는다.
//!
//! 값이 바뀌면 가운데에 크게 떴다가 제자리로 날아가 한 번 빛난다. 기존 UI 의 움직임이다.

use scene::{Painter, Point};

use crate::layout::{Placed, Row, SpeedBlock};
use crate::tokens::font::weight;
use crate::{Change, Look, Ui, lerp, tokens};

/// 가운데에 머무는 시간(초)
const REST: f32 = 0.25;
/// 제자리로 날아가는 시간(초)
const FLIGHT: f32 = 0.3;
/// 날아가는 칸 수. 글자 크기가 몇 가지로 정해져 있어 값이 바뀔 때마다 새로 굽지 않는다.
const STEPS: f32 = 6.0;
/// 닿은 뒤 빛이 식는 시간(초)
const COOL: f32 = 0.6;

#[derive(Debug, Default)]
pub struct SetSpeed {
    changed: Change<Row>,
}

impl SetSpeed {
    pub fn draw(&mut self, ui: &Ui<'_>, block: &SpeedBlock, p: &mut Painter<'_>) {
        let t = tokens::set_speed::get(ui.device);
        let s = &block.set_speed;
        self.changed.follow(ui, block.is_set.then_some(s.text));
        let age = self.changed.age(ui);
        // 경고가 떠 있으면 가운데를 쓰지 않고 바로 제자리에서 빛난다.
        let landing = if ui.now.drive.alert.is_some() { 0.0 } else { REST + FLIGHT };
        let fresh = age.map_or(0.0, |age| if age < landing { 0.0 } else { cooled((age - landing) / COOL) });
        if fresh > 0.0 {
            let center = Point::new(s.x + s.w / 2.0, s.y - s.size * 0.36);
            p.glow(center, s.w * 0.5 + s.size * 0.9, s.size * 0.9, t.on, t.glow_alpha * fresh);
        }
        ui.number(p, &s.text, s.x, s.y, Look::value(s.size, s.color.mix(t.flash, fresh)));
        if let Some(age) = age.filter(|age| *age < landing) {
            draw_flight(ui, s, flown(age), p);
        }
    }
}

fn cooled(u: f32) -> f32 {
    (1.0 - u).clamp(0.0, 1.0).powf(1.5)
}

/// 가운데(0)에서 제자리(1)까지 얼마나 왔는지.
fn flown(age: f32) -> f32 {
    let u = (((age - REST) / FLIGHT).clamp(0.0, 1.0) * STEPS).floor() / STEPS;
    u * u * (3.0 - 2.0 * u)
}

fn draw_flight(ui: &Ui<'_>, s: &Placed, k: f32, p: &mut Painter<'_>) {
    // 가운데에 떴을 때의 글자 크기와 기준선
    let (big, y) = if ui.is_c3() { (240.0, 660.0) } else { (96.0, 146.0) };
    let size = lerp(big, s.size, k).round();
    let x = (ui.width() - ui.number_width(&s.text, big, weight::VALUE)) / 2.0;
    ui.number(p, &s.text, lerp(x, s.x, k), lerp(y, s.y, k), Look::value(size, s.color));
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::SpeedMemory;
    use crate::ui::testing::{fonts, ui};
    use model::{Alert, Device, UiSnapshot};
    use scene::{Item, Scene};

    /// 그려진 숫자마다의 글자 크기.
    fn sizes(part: &mut SetSpeed, device: Device, time: f64, kph: f32, alert: bool) -> Vec<f32> {
        let (fonts, mut now) = (fonts(), UiSnapshot::default());
        (now.drive.started, now.drive.engaged) = (true, true);
        now.car.set_speed_kph = Some(kph);
        now.drive.alert = alert.then(Alert::default);
        let ui = ui(&now, device, time, &fonts);
        let block = SpeedBlock::new(&ui, &mut SpeedMemory::default());
        let mut scene = Scene::default();
        part.draw(&ui, &block, &mut Painter::new(&mut scene));
        let size = |item: &Item| if let Item::Text(text) = item { Some(text.size) } else { None };
        scene.items.iter().filter_map(size).collect()
    }

    #[test]
    fn a_new_speed_shrinks_from_the_middle_into_its_place() {
        for device in [Device::C3, Device::C4] {
            let mut part = SetSpeed::default();
            let home = tokens::set_speed::get(device).size;
            assert_eq!(sizes(&mut part, device, 0.0, 80.0, false), [home], "처음 값은 바뀐 것이 아니다");
            let mut last = f32::INFINITY;
            for frame in 1..=11 {
                let drawn = sizes(&mut part, device, f64::from(frame) * 0.05, 90.0, false);
                assert_eq!((drawn.len(), drawn[0]), (2, home), "제자리의 값은 늘 읽힌다");
                assert!(drawn[1] <= last && drawn[1] >= home);
                last = drawn[1];
            }
            assert_eq!(sizes(&mut part, device, 0.65, 90.0, false), [home]);
        }
    }

    #[test]
    fn nothing_flies_over_an_alert() {
        let mut part = SetSpeed::default();
        sizes(&mut part, Device::C3, 0.0, 80.0, true);
        assert_eq!(sizes(&mut part, Device::C3, 0.05, 90.0, true).len(), 1);
    }
}
