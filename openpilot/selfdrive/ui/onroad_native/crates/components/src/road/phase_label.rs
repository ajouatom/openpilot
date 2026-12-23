//! 주행 상태 문구. 지금 무엇을 하는지 한 줄로 적는다.

use scene::{Painter, Rgba};

use super::RoadScene;
use super::lead_box::LeadPlace;
use super::lead_place::bound;
use crate::layout::top_text_end;
use crate::tokens::font::weight;
use crate::tokens::phase_label::{self, c3, c4};
use crate::{Look, Ui};

/// 신호 상태가 이 값 이상이면 신호를 놓친 것이다.
const SIGNAL_LOST: i32 = 1000;
/// 이보다 느리면 신호 앞에 선 것이다(m/s).
const STOPPED: f32 = 1.0;

/// 기존 UI 와 같은 문구와 같은 우선순위. 종방향 계획의 상태는 켜져 있을 때만 뜻이 있다.
pub fn resolve(ui: &Ui<'_>) -> Option<(&'static str, Rgba)> {
    let t = phase_label::get(ui.device);
    let car = &ui.now.car;
    if car.brake_hold {
        return Some(("AUTOHOLD", t.color));
    }
    if car.soft_hold {
        return Some(("SOFTHOLD", t.color));
    }
    if !ui.is_c3() {
        return None;
    }
    if car.carrot_cruise {
        return Some(("CARROT", t.color));
    }
    if !ui.now.drive.engaged {
        return None;
    }
    match ui.now.drive.x_state {
        3 | 5 => Some((signal_text(ui), t.caution)),
        4 => Some(("E2E주행중", t.color)),
        6 => Some(("신호 감속 준비", t.caution)),
        _ => None,
    }
}

fn signal_text(ui: &Ui<'_>) -> &'static str {
    if ui.now.car.v_ego_mps >= STOPPED {
        "Signal slowing"
    } else if ui.now.plan.traffic_state >= SIGNAL_LOST {
        "Signal Error"
    } else {
        "Signal Ready"
    }
}

/// C3: 앞차가 있으면 박스 안쪽 거리 위에, 없으면 도로 가운데에 적는다.
pub fn draw_on_road(ui: &Ui<'_>, scene: &RoadScene<'_>, p: &mut Painter<'_>) {
    let Some((text, color)) = resolve(ui).filter(|_| ui.is_c3() && scene.road.path.len() >= 3) else {
        return;
    };
    let (size, view) = (phase_label::C3.size, scene.view);
    let Some((lead, digits)) = scene.lead.zip(scene.lead_text) else {
        ui.text(p, text, view.center().x, c3::REST_Y, Look::value(size, color).centered());
        return;
    };
    let too_wide = ui.text_width(text, size, weight::TEXT) > lead.half * 2.0 - 40.0;
    let y = if too_wide && lead.top - 80.0 > top_text_end(ui) {
        lead.top - 24.0
    } else {
        lead.y - digits.size * 0.5 - 22.0
    };
    ui.text(p, text, bound(lead.x, 420.0, view.w - 420.0), y, Look::text(size, color).centered());
}

/// C4 에서 문구의 가운데 자리.
pub fn center_x(ui: &Ui<'_>, lead: Option<&LeadPlace>) -> f32 {
    lead.map_or(ui.width() / 2.0, |lead| lead.x)
}

/// C4: 정차 유지 문구만 띄운다.
pub fn draw_on_screen(ui: &Ui<'_>, lead: Option<&LeadPlace>, p: &mut Painter<'_>) {
    let Some((text, color)) = resolve(ui).filter(|_| !ui.is_c3()) else { return };
    ui.text(p, text, center_x(ui, lead), c4::Y, Look::value(phase_label::C4.size, color).centered());
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, UiSnapshot};

    #[test]
    fn holds_come_before_signals() {
        let fonts = fonts();
        let mut now = UiSnapshot::default();
        let text = |now: &UiSnapshot, device| resolve(&ui(now, device, 0.0, &fonts)).map(|(text, _)| text);
        assert_eq!(text(&now, Device::C3), None);
        (now.drive.engaged, now.drive.x_state) = (true, 3);
        assert_eq!(text(&now, Device::C3), Some("Signal Ready"));
        now.plan.traffic_state = 1000;
        assert_eq!(text(&now, Device::C3), Some("Signal Error"));
        now.car.v_ego_mps = 1.0;
        assert_eq!(text(&now, Device::C3), Some("Signal slowing"));
        assert_eq!(text(&now, Device::C4), None);
        now.car.carrot_cruise = true;
        assert_eq!(text(&now, Device::C3), Some("CARROT"));
        now.car.soft_hold = true;
        assert_eq!(text(&now, Device::C4), Some("SOFTHOLD"));
        now.car.brake_hold = true;
        assert_eq!(text(&now, Device::C3), Some("AUTOHOLD"));
    }

    #[test]
    fn plan_states_are_silent_while_disengaged() {
        let fonts = fonts();
        let mut now = UiSnapshot::default();
        let text = |now: &UiSnapshot| resolve(&ui(now, Device::C3, 0.0, &fonts)).map(|(text, _)| text);
        for (x_state, shown) in
            [(3, "Signal Ready"), (4, "E2E주행중"), (5, "Signal Ready"), (6, "신호 감속 준비")]
        {
            now.drive.x_state = x_state;
            now.drive.engaged = false;
            assert_eq!(text(&now), None);
            now.drive.engaged = true;
            assert_eq!(text(&now), Some(shown));
        }
        now.drive.engaged = false;
        now.car.brake_hold = true;
        assert_eq!(text(&now), Some("AUTOHOLD"));
    }
}
