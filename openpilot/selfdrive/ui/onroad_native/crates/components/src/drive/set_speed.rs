//! 설정속도. 운전 중이면 당근색, 개입하면 아이보리, 값이 없으면 `--`로 남는다.

use scene::{Painter, Point};

use crate::layout::SpeedBlock;
use crate::{Change, Look, Ui, tokens};

#[derive(Debug, Default)]
pub struct SetSpeed {
    changed: Change<String>,
}

impl SetSpeed {
    pub fn draw(&mut self, ui: &Ui<'_>, block: &SpeedBlock, p: &mut Painter<'_>) {
        let t = tokens::set_speed::get(ui.device);
        let s = &block.set_speed;
        // 값이 바뀐 순간만 잠깐 빛난다.
        let fresh = self.changed.follow(ui, block.is_set.then(|| s.text.clone()));
        if fresh > 0.0 {
            let center = Point::new(s.x + s.w / 2.0, s.y - s.size * 0.36);
            p.glow(center, s.w * 0.5 + s.size * 0.9, s.size * 0.9, t.on, t.glow_alpha * fresh);
        }
        ui.number(p, &s.text, s.x, s.y, Look::value(s.size, s.color.mix(t.flash, fresh)));
    }
}
