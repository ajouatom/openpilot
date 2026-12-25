//! 설정속도. 운전 중이면 당근색, 개입하면 아이보리, 값이 없으면 `--`로 남는다.
//!
//! 값이 바뀌면 제자리에서 부드럽게 커져 잠깐 머물다 가라앉는다. 그동안 밝은 글자 뒤에서 빛난다.
//! 자리를 옮기지 않아 시선이 따라갈 것이 없다.

use scene::{Painter, Point};

use crate::layout::{Row, SpeedBlock};
use crate::tokens::motion;
use crate::{Change, Look, Ui, lerp, tokens};

/// 커지는 크기를 몇 단계로 나눌지. 크기마다 글자를 새로 굽기 때문에 가짓수를 정해 둔다.
const LEVELS: f32 = 16.0;

#[derive(Debug, Default)]
pub struct SetSpeed {
    changed: Change<Row>,
    swell: Swell,
}

/// 바뀐 뒤 얼마나 커졌나.
#[derive(Clone, Copy, Debug, Default)]
struct Swell {
    age: f32,
    from: f32,
    k: f32,
}

fn smooth(u: f32) -> f32 {
    u * u * (3.0 - 2.0 * u)
}

impl Swell {
    /// `age`는 바뀐 뒤 지난 시간이다. 커져 있을 때 값이 또 바뀌면 지금 크기에서 이어서 커진다.
    fn follow(&mut self, age: Option<f32>) -> f32 {
        let Some(age) = age else {
            *self = Self::default();
            return 0.0;
        };
        if age < self.age {
            self.from = self.k;
        }
        self.age = age;
        self.k = if age < motion::SWELL {
            lerp(self.from, 1.0, smooth(age / motion::SWELL))
        } else {
            1.0 - smooth(((age - motion::SWELL - motion::LINGER) / motion::SETTLE).clamp(0.0, 1.0))
        };
        (self.k * LEVELS).round() / LEVELS
    }
}

impl SetSpeed {
    /// 지금 커진 정도 0 ~ 1. 옆의 속도 이유는 그만큼 비켜 준다.
    pub const fn swollen(&self) -> f32 {
        self.swell.k
    }

    pub fn draw(&mut self, ui: &Ui<'_>, block: &SpeedBlock, p: &mut Painter<'_>) {
        let t = tokens::set_speed::get(ui.device);
        let s = &block.set_speed;
        self.changed.follow(ui, block.is_set.then_some(s.text));
        let swell = self.swell.follow(self.changed.age(ui).filter(|_| block.is_set));
        // 왼쪽 아래를 붙잡고 위와 오른쪽으로만 커진다.
        let grown = lerp(1.0, t.swell, swell);
        let (w, size) = (s.w * grown, s.size * grown);
        if swell > 0.0 {
            let center = Point::new(s.x + w / 2.0, s.y - size * 0.36);
            p.glow(center, w * 0.6 + size * 0.8, size * 1.05, t.on, t.glow_alpha * swell);
        }
        ui.number(p, &s.text, s.x, s.y, Look::value(size, s.color.mix(t.flash, swell)));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::SpeedMemory;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, UiSnapshot};
    use scene::{Item, Scene};

    /// 그려진 숫자의 글자 크기. 숫자는 늘 하나다.
    fn size(part: &mut SetSpeed, device: Device, time: f64, kph: f32) -> f32 {
        let (fonts, mut now) = (fonts(), UiSnapshot::default());
        (now.drive.started, now.drive.engaged) = (true, true);
        now.car.set_speed_kph = Some(kph);
        let ui = ui(&now, device, time, &fonts);
        let block = SpeedBlock::new(&ui, &mut SpeedMemory::default());
        let mut scene = Scene::default();
        part.draw(&ui, &block, &mut Painter::new(&mut scene));
        let size = |item: &Item| if let Item::Text(text) = item { Some(text.size) } else { None };
        let sizes: Vec<f32> = scene.items.iter().filter_map(size).collect();
        assert_eq!(sizes.len(), 1);
        sizes[0]
    }

    #[test]
    fn a_new_speed_swells_stays_and_settles_without_a_jump() {
        for device in [Device::C3, Device::C4] {
            let (mut part, t) = (SetSpeed::default(), tokens::set_speed::get(device));
            assert_eq!(size(&mut part, device, 0.0, 80.0), t.size, "처음 값은 바뀐 것이 아니다");
            let sizes: Vec<f32> =
                (1..=31).map(|frame| size(&mut part, device, f64::from(frame) * 0.05, 90.0)).collect();
            assert_eq!(sizes.iter().copied().fold(0.0, f32::max), t.size * t.swell);
            assert_eq!((sizes[0], sizes[30]), (t.size, t.size));
            // 곁눈으로 읽을 만큼 가장 큰 채로 머문다.
            let full = sizes.iter().filter(|size| **size == t.size * t.swell).count();
            assert!(full >= 13, "{sizes:?}");
            // 20 Hz 에서도 한 번에 글자 크기의 4분의 1 넘게 뛰지 않는다.
            assert!(sizes.windows(2).all(|pair| (pair[1] - pair[0]).abs() < t.size * 0.25), "{sizes:?}");
        }
    }

    #[test]
    fn pressing_again_goes_on_from_the_size_it_has() {
        let mut part = SetSpeed::default();
        size(&mut part, Device::C3, 0.0, 80.0);
        for frame in 1..=5 {
            size(&mut part, Device::C3, f64::from(frame) * 0.05, 90.0);
        }
        let before = size(&mut part, Device::C3, 0.30, 90.0);
        assert!(before > tokens::set_speed::C3.size);
        let t = tokens::set_speed::C3;
        assert!((size(&mut part, Device::C3, 0.35, 100.0) - before).abs() < t.size * t.swell / LEVELS);
    }
}
