//! 주행 상태 문구. 지금 무엇을 하는지 한 줄로 적는다.

use scene::{Painter, Rgba};

use super::RoadScene;
use super::lead_box::LeadPlace;
use super::lead_place::bound;
use crate::tokens::font::weight;
use crate::tokens::layout;
use crate::tokens::phase_label::{self, c3, c4};
use crate::{Look, Settle, Ui};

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

type Label = (&'static str, Rgba);

/// C3 도로 위 문구의 기억. 상태 값이 짧게 오락가락해도 문구는 깜박이지 않는다.
#[derive(Debug, Default)]
pub struct PhaseLabel {
    label: Settle<Option<Label>>,
}

impl PhaseLabel {
    pub fn draw(&mut self, ui: &Ui<'_>, scene: &RoadScene<'_>, p: &mut Painter<'_>) {
        if !ui.is_c3() {
            return;
        }
        let Some((label, seen)) = self.follow(ui, resolve(ui)) else { return };
        if scene.road.path.len() >= 3 {
            draw_on_road(ui, scene, label, &mut p.faded(seen));
        }
    }

    /// 지금 적을 문구와 보일 정도. 앞의 문구가 다 물러난 뒤 새 문구가 나온다.
    fn follow(&mut self, ui: &Ui<'_>, label: Option<Label>) -> Option<(Label, f32)> {
        let wait = |label: Option<Label>| if label.is_some() { c3::SHOW_AFTER } else { c3::HIDE_AFTER };
        let turn = self.label.follow(ui, label, wait, c3::BLEND);
        let using = if turn.k < 0.5 { turn.from } else { turn.value };
        using.map(|label| (label, turn.in_turn(using)))
    }
}

/// 앞차가 있으면 박스 안쪽 거리 위에, 없으면 도로 가운데에 적는다.
fn draw_on_road(ui: &Ui<'_>, scene: &RoadScene<'_>, (text, color): Label, p: &mut Painter<'_>) {
    let (size, view) = (phase_label::C3.size, scene.view);
    let Some((lead, digits)) = scene.lead.zip(scene.lead_text) else {
        // 영상이 화면 가운데만 차지하면 그 안으로 들인다.
        let y = (c3::REST_Y * (ui.height() / layout::c3::HEIGHT)).min(scene.picture().bottom() - size * 0.5);
        ui.text(p, text, view.center().x, y, Look::value(size, color).centered());
        return;
    };
    let too_wide = ui.text_width(text, size, weight::TEXT) > lead.half * 2.0 - 40.0;
    let y = if too_wide && lead.top - 80.0 > scene.layout.road_top {
        lead.top - 24.0
    } else {
        lead.y - digits.size * 0.5 - 22.0
    };
    // 좁은 화면에서는 숫자가 박스 안이나 위에 있을 수 있다.
    let shares_side = (digits.y < lead.y) && (digits.y > lead.top || y < lead.top);
    let y = if ui.is_tight() && shares_side { y.min(digits.y - digits.size * 0.86 - 22.0) } else { y };
    ui.text(
        p,
        text,
        bound(lead.x, ui.across(420.0), view.w - ui.across(420.0)),
        y,
        Look::text(size, color).centered(),
    );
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
        now.car.soft_hold = true;
        assert_eq!(text(&now, Device::C4), Some("SOFTHOLD"));
        now.car.brake_hold = true;
        assert_eq!(text(&now, Device::C3), Some("AUTOHOLD"));
    }

    #[test]
    fn a_label_waits_before_it_comes_and_goes() {
        let (now, fonts) = (UiSnapshot::default(), fonts());
        let mut label = PhaseLabel::default();
        let ready = Some(("Signal Ready", phase_label::C3.caution));
        let mut at = |time: f64, want| {
            let shown = label.follow(&ui(&now, Device::C3, time, &fonts), want);
            shown.map(|((text, _), seen)| (text, seen))
        };
        // 짧게 나온 것은 처음부터 다시 센다.
        for (time, want) in
            [(1.0, None), (1.1, ready), (1.3, ready), (1.4, None), (1.5, ready), (1.8, ready), (1.95, ready)]
        {
            assert_eq!(at(time, want), None, "{time}");
        }
        // 잠깐 끊겨도 남는다.
        for (time, want) in [(2.25, ready), (2.3, None), (2.8, None)] {
            assert_eq!(at(time, want), Some(("Signal Ready", 1.0)), "{time}");
        }
        assert!(at(3.15, None).is_some());
        assert_eq!(at(3.45, None), None);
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
