//! 녹화 표시. 빨간 점과 REC. 점은 늘 켜져 있고 둘레의 빛만 천천히 숨 쉰다. 시각과 시동 대기가 함께 쓴다.

use core::f64::consts::TAU;

use scene::{Painter, Point};

use crate::tokens::clock::{self, Tokens};
use crate::tokens::{font::weight, outline};
use crate::{Look, Ui, lerp};

const WORD: &str = "REC";

/// 글자 크기에서 대문자의 가운데 높이
const MIDDLE: f32 = 0.36;

pub(crate) fn width(ui: &Ui<'_>) -> f32 {
    let t = clock::get(ui.device);
    t.dot * 2.0 + t.dot_gap + ui.text_width(WORD, t.rec_size, weight::VALUE)
}

/// `at`은 왼쪽 끝과 글자 밑줄이다. `still`이면 빛도 가만히 있다.
pub(crate) fn draw(ui: &Ui<'_>, at: Point, still: bool, p: &mut Painter<'_>) {
    let t = clock::get(ui.device);
    let center = Point::new(at.x + t.dot, at.y - t.rec_size * MIDDLE);
    let reach = t.dot * t.glow_scale;
    p.glow(center, reach, reach, t.recording, if still { t.glow_max } else { glow(ui.time, t) });
    p.fill_circle(center, t.dot + ui.outline_width(t.rec_size), ui.outline_color(outline::ALPHA));
    p.fill_circle(center, t.dot, t.recording);
    ui.text(p, WORD, at.x + t.dot * 2.0 + t.dot_gap, at.y, Look::value(t.rec_size, t.rec_ink));
}

/// 지금 둘레 빛의 세기. 꺼지는 때가 없다.
fn glow(time: f64, t: &Tokens) -> f32 {
    let breath = 0.5 + 0.5 * (time / f64::from(t.glow_period) * TAU).cos();
    lerp(t.glow_min, t.glow_max, breath as f32)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_light_breathes_without_going_out() {
        let t = &clock::C3;
        assert!((glow(0.0, t) - t.glow_max).abs() < 1e-4);
        assert!((glow(f64::from(t.glow_period) / 2.0, t) - t.glow_min).abs() < 1e-4);
        assert!(t.glow_min > 0.2);
    }
}
