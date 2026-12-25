//! 설정속도. 운전 중이면 당근색, 개입하면 아이보리, 값이 없으면 `--`로 남는다.
//!
//! 값이 바뀌면 새 숫자가 제자리에서 굴러 들어온다. 올리면 아래에서 위로, 내리면 위에서 아래로.
//! 바뀐 첫 화면부터 새 숫자가 보이고 옆의 글자를 덮지 않는다.

use scene::{Painter, Point, Rect};

use crate::layout::{Row, SpeedBlock};
use crate::road::curve_wall::smooth;
use crate::tokens::motion;
use crate::{Change, Look, Ui, ease_out, lerp, tokens};

/// 커지는 크기를 몇 단계로 나눌지. 크기마다 글자를 새로 굽기 때문에 가짓수를 정해 둔다.
const LEVELS: f32 = 4.0;
/// 바뀐 첫 화면에서 이미 굴러 온 시간(초)
const HEAD_START: f32 = 0.05;
/// 숫자가 구르는 창. 기준선에서 위와 아래로, 글자 크기 대비
const ABOVE: f32 = 0.84;
const BELOW: f32 = 0.2;

/// 밀려나는 숫자.
#[derive(Clone, Copy, Debug)]
struct Roll {
    from: Row,
    /// 올렸으면 1, 내렸으면 -1
    up: f32,
}

#[derive(Debug, Default)]
pub struct SetSpeed {
    changed: Change<Row>,
    last: Option<Row>,
    roll: Option<Roll>,
}

impl SetSpeed {
    fn follow(&mut self, ui: &Ui<'_>, now: Option<Row>) {
        if self.last != now {
            let kph = |row: &Row| row.parse::<f32>().ok();
            let raised = |from: Row, to: Row| Some(kph(&to)? - kph(&from)?);
            let turn = self.last.zip(now).and_then(|(from, to)| Some((from, raised(from, to)?)));
            self.roll = turn.map(|(from, by)| Roll { from, up: by.signum() });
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
        // 왼쪽 아래를 붙잡고 조금만 커졌다 가라앉는다.
        let grown = lerp(1.0, t.swell, (lit * LEVELS).round() / LEVELS);
        let (w, size) = (s.w * grown, s.size * grown);
        if lit > 0.0 {
            let center = Point::new(s.x + w / 2.0, s.y - size * 0.36);
            p.glow(center, w * 0.6 + size * 0.6, size * 0.95, t.on, t.glow_alpha * lit);
        }
        let look = Look::value(size, s.color.mix(t.flash, lit));
        let moved = age.map_or(1.0, |age| ease_out((age + HEAD_START) / motion::ROLL));
        let Some(Roll { from, up }) = self.roll.filter(|_| moved < 1.0) else {
            ui.number(p, &s.text, s.x, s.y, look);
            return;
        };
        p.clip(Some(Rect::new(s.x - size, s.y - size * ABOVE, w + size * 2.0, size * (ABOVE + BELOW))));
        ui.number(p, &from, s.x, s.y - up * size * moved, look.faded(1.0 - moved));
        ui.number(p, &s.text, s.x, s.y + up * size * (1.0 - moved), look);
        p.clip(None);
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
        let block = SpeedBlock::new(&ui, &mut SpeedMemory::default());
        let mut scene = Scene::default();
        part.draw(&ui, &block, &mut Painter::new(&mut scene));
        let base = block.set_speed.y;
        let text = |item: &Item| match item {
            Item::Text(text) => Some((text.size, scene.glyphs[text.glyphs.start as usize].y - base)),
            _ => None,
        };
        scene.items.iter().filter_map(text).collect()
    }

    #[test]
    fn a_new_speed_rolls_in_quickly_and_stays_small() {
        for (device, to, side) in [(Device::C3, 90.0, 1.0), (Device::C4, 90.0, 1.0), (Device::C3, 70.0, -1.0)]
        {
            let (mut part, t) = (SetSpeed::default(), tokens::set_speed::get(device));
            assert_eq!(
                drawn(&mut part, device, 0.0, Some(80.0)),
                [(t.size, 0.0)],
                "처음 값은 바뀐 것이 아니다"
            );
            let frames: Vec<_> =
                (1..=11).map(|i| drawn(&mut part, device, f64::from(i) * 0.05, Some(to))).collect();
            // 첫 화면부터 새 숫자가 반 넘게 들어와 있고, 옛 숫자는 가던 쪽으로 밀려난다.
            let [(size, old), (_, new)] = frames[0][..] else { panic!("{:?}", frames[0]) };
            assert_eq!(size, t.size * t.swell);
            assert!(old * side < 0.0 && new * side > 0.0 && new.abs() < size * 0.5, "{old} {new}");
            // 0.2초면 다 들어오고 0.45초면 가라앉는다.
            assert!(frames[3..].iter().all(|frame| frame.len() == 1 && frame[0].1 == 0.0), "{frames:?}");
            assert_eq!(frames[9], [(t.size, 0.0)]);
        }
    }

    #[test]
    fn turning_the_cruise_on_does_not_roll() {
        let mut part = SetSpeed::default();
        drawn(&mut part, Device::C3, 0.0, None);
        assert_eq!(drawn(&mut part, Device::C3, 0.05, Some(80.0)).len(), 1);
        assert_eq!(drawn(&mut part, Device::C3, 0.10, None).len(), 1);
    }
}
