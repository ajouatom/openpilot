//! 설정속도. 운전 중이면 당근색, 개입하면 아이보리, 값이 없으면 `--`로 남는다.
//!
//! 값이 바뀌면 새 숫자가 제자리로 미끄러져 들어온다. 올리면 아래에서 위로, 내리면 위에서 아래로.
//! 바뀐 첫 화면부터 새 숫자가 보이고 옆의 글자를 덮지 않는다.
//! 앞의 숫자는 바로 지우고 크기는 바꾸지 않아, 글자를 새로 굽거나 그리기를 끊지 않는다.

use scene::{Painter, Point};

use crate::layout::{Row, SpeedBlock};
use crate::road::curve_wall::smooth;
use crate::tokens::motion;
use crate::{Change, Look, Ui, ease_out, tokens};

/// 바뀐 첫 화면에서 이미 온 시간(초)
const HEAD_START: f32 = 0.05;
/// 미끄러져 오는 거리. 글자 크기 대비. 바로 위 속도 이유에 닿지 않는 만큼
const TRAVEL: f32 = 0.3;

#[derive(Debug, Default)]
pub struct SetSpeed {
    changed: Change<Row>,
    last: Option<Row>,
    /// 올렸으면 1, 내렸으면 -1
    up: f32,
}

impl SetSpeed {
    fn follow(&mut self, ui: &Ui<'_>, now: Option<Row>) {
        if self.last != now {
            let kph = |row: Row| row.parse::<f32>().ok();
            let raised = self.last.and_then(kph).zip(now.and_then(kph)).map(|(from, to)| to - from);
            self.up = raised.map_or(0.0, f32::signum);
            self.last = now;
        }
        self.changed.follow(ui, now);
    }

    pub fn draw(&mut self, ui: &Ui<'_>, block: &SpeedBlock, p: &mut Painter<'_>) {
        let t = tokens::set_speed::get(ui.device);
        let s = &block.set_speed;
        self.follow(ui, block.is_set.then_some(s.text));
        let age = self.changed.age(ui).filter(|_| block.is_set);
        let lit = age.map_or(0.0, |age| 1.0 - smooth(age / motion::SETTLE));
        if lit > 0.0 {
            let center = Point::new(s.x + s.w / 2.0, s.y - s.size * 0.36);
            p.glow(center, s.w * 0.55 + s.size * 0.4, s.size * 0.8, t.on, t.glow_alpha * lit);
        }
        let left = age.map_or(0.0, |age| 1.0 - ease_out((age + HEAD_START) / motion::ROLL));
        let y = s.y + self.up * s.size * TRAVEL * left;
        let look = Look { snug: !ui.is_c3(), ..Look::value(s.size, s.color.mix(t.flash, lit)) };
        ui.number(p, &s.text, s.x, y, look);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::SpeedMemory;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, UiSnapshot};
    use scene::{Item, Scene};

    /// 그려진 숫자마다 글자 크기와 기준선. 새 숫자가 마지막이다.
    fn drawn(part: &mut SetSpeed, device: Device, time: f64, kph: Option<f32>) -> Vec<(f32, f32)> {
        let (fonts, mut now) = (fonts(), UiSnapshot::default());
        (now.drive.started, now.drive.engaged) = (true, true);
        now.car.set_speed_kph = kph;
        let ui = ui(&now, device, time, &fonts);
        let block = SpeedBlock::new(&ui, &mut SpeedMemory::default(), false);
        let mut scene = Scene::default();
        part.draw(&ui, &block, &mut Painter::new(&mut scene));
        let base = block.set_speed.y;
        let text = |item: &Item| match item {
            Item::Text(text) => Some((text.size, scene.glyphs[text.glyphs.start as usize].y - base)),
            _ => None,
        };
        scene.items.iter().filter_map(text).collect()
    }

    /// 크기가 하나뿐이라 바뀌는 동안 글자를 새로 굽지 않는다.
    #[test]
    fn a_new_speed_slides_in_quickly_without_new_sizes() {
        for (device, to, side) in [(Device::C3, 90.0, 1.0), (Device::C4, 90.0, 1.0), (Device::C3, 70.0, -1.0)]
        {
            let (mut part, t) = (SetSpeed::default(), tokens::set_speed::get(device));
            let first = drawn(&mut part, device, 0.0, Some(80.0));
            assert_eq!(first, [(t.size, 0.0)], "처음 값은 바뀐 것이 아니다");
            let frames: Vec<_> =
                (1..=11).map(|i| drawn(&mut part, device, f64::from(i) * 0.05, Some(to))).collect();
            assert!(frames.iter().all(|frame| frame.len() == 1 && frame[0].0 == t.size), "{frames:?}");
            // 첫 화면에 이미 반 넘게 와 있고 0.2초면 다 온다.
            let off = frames[0][0].1 * side;
            assert!(off > 0.0 && off < t.size * TRAVEL * 0.5, "{off}");
            assert!(frames[3..].iter().all(|frame| frame[0].1 == 0.0), "{frames:?}");
        }
    }

    #[test]
    fn turning_the_cruise_on_does_not_slide() {
        let mut part = SetSpeed::default();
        drawn(&mut part, Device::C3, 0.0, None);
        assert_eq!(drawn(&mut part, Device::C3, 0.05, Some(80.0))[0].1, 0.0);
        assert_eq!(drawn(&mut part, Device::C3, 0.10, None)[0].1, 0.0);
    }
}
