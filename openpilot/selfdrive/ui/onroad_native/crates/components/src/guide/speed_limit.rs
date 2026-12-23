//! 제한속도. 실제 표지판 모양이고, 넘으면 판 전체가 진한 빨강으로 바뀐다. 깜박이지 않는다.

use core::fmt::Write;

use arrayvec::ArrayString;
use scene::{InkBounds, Painter, Point, Rect};

use crate::layout::Layout;
use crate::state::SpeedLimit as Limit;
use crate::tokens::{color, speed_limit};
use crate::{FittedNumber, Look, Ui, round};

/// 이보다 오래 표지판이 없었으면 넘은 기억을 잊는다(초).
const MEMORY: f64 = 0.5;

/// 제한속도 근처에서 색이 오락가락하지 않게 넘은 상태를 붙잡는다.
#[derive(Clone, Copy, Debug, Default)]
struct Over {
    last: Option<(i32, f64)>,
    on: bool,
}

impl Over {
    /// `margin`보다 넘으면 켜고, 제한속도 아래로 내려와야 끈다. 제한속도가 바뀌면 새로 정한다.
    fn follow(&mut self, limit: i32, speed: f32, margin: f32, time: f64) -> bool {
        let same = self.last.is_some_and(|(seen, at)| seen == limit && (time - at).abs() < MEMORY);
        let bound = limit as f32;
        self.on = speed > bound + margin || (same && self.on && speed >= bound);
        self.last = Some((limit, time));
        self.on
    }
}

/// 보여줄 제한속도와 표지판 가운데.
fn resolve(ui: &Ui<'_>, layout: &Layout) -> Option<(Limit, Point)> {
    match &layout.guide {
        Some(block) => block.limit.map(|limit| (limit, block.sign)),
        None => {
            let at = Point::new(ui.width() - speed_limit::c4::INSET_X, speed_limit::c4::Y);
            Limit::of(&ui.now.navigation.speed_limits).map(|limit| (limit, at))
        }
    }
}

#[derive(Debug, Default)]
pub struct SpeedLimit {
    over: Over,
    /// 마지막으로 적은 숫자와 그 칠해지는 범위
    ink: Option<(i32, InkBounds)>,
}

impl SpeedLimit {
    pub fn draw(&mut self, ui: &Ui<'_>, layout: &Layout, p: &mut Painter<'_>) {
        let Some((limit, center)) = resolve(ui, layout) else { return };
        let t = speed_limit::get(ui.device);
        let shown = round(ui.speed(limit.kph as f32));
        let over = self.over.follow(shown, ui.speed(ui.now.car.speed_kph), t.over, ui.time);
        self.draw_sign(ui, p, shown, over, center);
        if limit.camera && ui.is_c3() {
            let color = if over { t.label_over } else { t.label };
            let look = Look::value(speed_limit::c3::LABEL_SIZE, color).centered();
            ui.text(p, "CAM", center.x, center.y - t.radius * 1.24, look);
        }
    }

    fn draw_sign(&mut self, ui: &Ui<'_>, p: &mut Painter<'_>, limit: i32, over: bool, center: Point) {
        let t = speed_limit::get(ui.device);
        let (r, face) = (t.radius, ui.ink(t.face));
        let plate = Rect::new(center.x - r, center.y - r, r * 2.0, r * 2.0);
        p.soft_shadow(plate, r, r * 0.03, r * 0.16, color::SCRIM.alpha(t.shadow_alpha));
        p.fill_circle(center, r, face);
        p.fill_circle(center, r * t.ring_outer, t.ring);
        if !over {
            p.fill_circle(center, r * t.ring_inner, face);
        }
        let mut digits = ArrayString::<12>::new();
        if write!(digits, "{limit}").is_err() {
            return;
        }
        let ink = match self.ink {
            Some((of, ink)) if of == limit => ink,
            _ => ui.number_ink(&digits),
        };
        self.ink = Some((limit, ink));
        let wide = if digits.len() > 2 { t.digit_width3 } else { t.digit_width };
        let fit = FittedNumber {
            max_width: r * wide,
            max_size: r * t.digit_width,
            scale: if over { t.over_scale } else { 1.0 },
            color: if over { face } else { t.ink },
            ink,
        };
        ui.fitted_number(p, &digits, center, fit);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::SpeedMemory;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, SpeedLimits, UiSnapshot};

    const MARGIN: f32 = speed_limit::C3.over;

    #[test]
    fn the_warning_turns_off_only_below_the_limit() {
        let mut over = Over::default();
        let mut at = |kph, time| over.follow(60, kph, MARGIN, time);
        assert!(!at(62.0, 0.0));
        assert!(at(62.1, 0.05));
        assert!(at(60.0, 0.1));
        assert!(!at(59.9, 0.15));
        assert!(!at(61.0, 0.2));
    }

    #[test]
    fn a_new_limit_or_a_long_gap_starts_over() {
        let mut over = Over::default();
        assert!(over.follow(60, 71.0, MARGIN, 0.0));
        assert!(!over.follow(70, 71.0, MARGIN, 0.05));
        assert!(over.follow(70, 73.0, MARGIN, 0.1));
        assert!(!over.follow(70, 71.0, MARGIN, 0.7));
    }

    #[test]
    fn both_devices_show_the_same_limit() {
        let fonts = fonts();
        let limit = |limits: SpeedLimits, device| {
            let mut now = UiSnapshot::default();
            now.navigation.speed_limits = limits;
            let ui = ui(&now, device, 0.0, &fonts);
            let layout = Layout::new(&ui, &mut SpeedMemory::default());
            resolve(&ui, &layout).map(|(limit, _)| (limit.kph, limit.camera))
        };
        for device in [Device::C3, Device::C4] {
            let camera = SpeedLimits { camera_kph: 60.0, camera_kind: 1, road_kph: 80.0 };
            assert_eq!(limit(camera, device), Some((60, true)));
            assert_eq!(limit(SpeedLimits { camera_kph: 0.0, ..camera }, device), Some((80, false)));
            assert_eq!(limit(SpeedLimits::default(), device), None);
        }
    }
}
