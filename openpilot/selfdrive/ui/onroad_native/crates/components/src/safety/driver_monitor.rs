//! 운전자를 살피는 눈(DM). 상태마다 색뿐 아니라 모양과 글자도 다르다.

use core::f32::consts::{PI, TAU};

use model::MonitorState;
use scene::{Cap, IconBuilder, Painter, Point, Rgba};

use crate::layout::Layout;
use crate::tokens::driver_monitor;
use crate::{Look, Ui};

/// 상태를 적는 글자. 기존 화면(`dm_preview.py` `preview_state`)의 문구다.
pub fn word(state: MonitorState) -> &'static str {
    match state {
        MonitorState::Tracking => "DM FACE",
        // 얼굴을 못 찾은 것이 정상과 같아 보이면 안 된다.
        MonitorState::Searching => "DM FACE?",
        MonitorState::EyesUnknown => "DM EYES?",
        MonitorState::Warning => "DM ALERT",
        MonitorState::Lockout => "DM LIMIT",
        MonitorState::Wheel => "DM HANDS",
        MonitorState::Waiting => "DM CHECK",
        MonitorState::None => "DM",
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Figure {
    Eye {
        /// 얼굴을 찾는 동안 눈동자가 좌우를 훑는다
        looking: bool,
    },
    ClosedEye,
    /// 핸들과 양쪽 손
    Wheel,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shown {
    pub figure: Figure,
    pub word: &'static str,
    pub color: Rgba,
    pub word_color: Rgba,
}

/// 살피지 않을 때도 같은 자리에 어둡게 남는다. C4 는 좁아서 경고 문구가 떠 있는 동안 자리를 내준다.
pub fn resolve(ui: &Ui<'_>) -> Option<Shown> {
    let t = driver_monitor::get(ui.device);
    let state = ui.now.monitor.state;
    if !ui.is_c3() && ui.now.drive.alert.is_some() {
        return None;
    }
    let (figure, color, word_color) = match state {
        MonitorState::None => (Figure::Eye { looking: false }, t.off, t.off),
        MonitorState::Warning | MonitorState::Lockout => (Figure::ClosedEye, t.danger, t.danger),
        MonitorState::Wheel => (Figure::Wheel, t.caution, t.caution),
        MonitorState::Tracking => (Figure::Eye { looking: false }, t.color, t.word),
        MonitorState::Searching | MonitorState::EyesUnknown | MonitorState::Waiting => {
            (Figure::Eye { looking: true }, t.color, t.word)
        }
    };
    Some(Shown { figure, word: word(state), color, word_color })
}

pub fn draw(ui: &Ui<'_>, layout: &Layout, p: &mut Painter<'_>) {
    let Some(shown) = resolve(ui) else { return };
    let t = driver_monitor::get(ui.device);
    if !ui.is_c3() {
        let at = Point::new(ui.width() - driver_monitor::c4::INSET_X, driver_monitor::c4::Y);
        draw_figure(ui, &shown, at, t.radius, p);
        return;
    }
    let Some(place) = &layout.speed.monitor else { return };
    draw_figure(ui, &shown, Point::new(place.x, place.y), place.radius, p);
    let size = driver_monitor::c3::WORD_SIZE;
    let x = place.x + place.radius + driver_monitor::c3::WORD_GAP;
    ui.text(p, shown.word, x, place.y + size * 0.364, Look::text(size, shown.word_color));
}

fn draw_figure(ui: &Ui<'_>, shown: &Shown, at: Point, r: f32, p: &mut Painter<'_>) {
    let t = driver_monitor::get(ui.device);
    let edge = ui.outline_width(r * 1.1);
    let under = t.under.alpha(t.under_alpha);
    let calm = ui.ink(t.color);
    // 구운 그림은 px 격자에 놓이므로 눈동자도 같은 자리에 맞춘다.
    let at = Point::new(at.x.round(), at.y.round());
    // 굵고 어두운 같은 그림을 먼저 깔아 외곽선을 만든다.
    match shown.figure {
        Figure::Wheel => {
            p.icon(at, under, None, |icon| {
                trace_wheel(icon, r, edge);
                trace_hands(icon, r, edge);
            });
            p.icon(at, shown.color, None, |icon| trace_wheel(icon, r, 0.0));
            p.icon(at, calm, None, |icon| trace_hands(icon, r, 0.0));
        }
        Figure::ClosedEye => {
            p.icon(at, under, None, |icon| trace_closed_eye(icon, r, edge));
            p.icon(at, shown.color, None, |icon| trace_closed_eye(icon, r, 0.0));
        }
        Figure::Eye { looking } => {
            p.icon(at, under, None, |icon| {
                icon.fill(|path| trace_lids(path, r));
                icon.stroke(edge * 2.0, Cap::Round, |path| trace_lids(path, r));
            });
            let lid = ui.ink(shown.color);
            p.icon(at, lid, None, |icon| icon.fill(|path| trace_lids(path, r)));
            let sweep = if looking { (ui.time * 1.6).sin() as f32 } else { 0.0 };
            let x = at.x + sweep * r * 0.3;
            p.fill_circle(Point::new(x, at.y), r * 0.4, t.pupil);
            p.fill_circle(Point::new(x + r * 0.13, at.y - r * 0.13), r * 0.12, lid);
        }
    }
}

/// 핸들 테두리와 살. `grow`는 외곽선으로 깔 때 사방으로 넓히는 폭이다.
fn trace_wheel(icon: &mut IconBuilder<'_>, r: f32, grow: f32) {
    icon.stroke(r * 0.22 + grow * 2.0, Cap::Round, |path| path.circle(0.0, 0.0, r * 0.7));
    icon.stroke(r * 0.18 + grow * 2.0, Cap::Round, |path| {
        path.move_to(-r * 0.66, r * 0.02);
        path.line_to(r * 0.66, r * 0.02);
        path.move_to(0.0, 0.0);
        path.line_to(0.0, r * 0.66);
    });
    icon.fill(|path| path.circle(0.0, r * 0.02, r * 0.22 + grow));
}

fn trace_hands(icon: &mut IconBuilder<'_>, r: f32, grow: f32) {
    for side in [PI, TAU] {
        icon.stroke(r * 0.36 + grow * 2.0, Cap::Round, |path| {
            path.arc(0.0, 0.0, r * 0.72, side - 0.3, 0.6);
        });
    }
}

/// 감긴 눈꺼풀과 속눈썹 세 가닥.
fn trace_closed_eye(icon: &mut IconBuilder<'_>, r: f32, grow: f32) {
    const LASHES: [[f32; 4]; 3] =
        [[-0.58, 0.22, -0.78, 0.52], [0.0, 0.32, 0.0, 0.68], [0.58, 0.22, 0.78, 0.52]];
    icon.stroke(r * 0.2 + grow * 2.0, Cap::Round, |path| {
        path.move_to(-r * 0.9, -r * 0.12);
        path.quad_to(0.0, r * 0.66, r * 0.9, -r * 0.12);
    });
    for [x, y, to_x, to_y] in LASHES {
        icon.stroke(r * 0.17 + grow * 2.0, Cap::Round, |path| {
            path.move_to(r * x, r * y);
            path.line_to(r * to_x, r * to_y);
        });
    }
}

/// 뜬 눈의 위아래 눈꺼풀.
fn trace_lids(path: &mut IconBuilder<'_>, r: f32) {
    path.move_to(-r, 0.0);
    path.quad_to(0.0, -r * 1.16, r, 0.0);
    path.quad_to(0.0, r * 1.16, -r, 0.0);
    path.close();
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tokens::color;
    use crate::ui::testing::{fonts, ui};
    use model::{Alert, Device, UiSnapshot};

    fn shown(state: MonitorState, device: Device, alert: Option<Alert>) -> Option<Shown> {
        let mut now = UiSnapshot::default();
        now.monitor.state = state;
        now.drive.alert = alert;
        let fonts = fonts();
        resolve(&ui(&now, device, 0.0, &fonts))
    }

    #[test]
    fn every_state_has_its_own_figure_word_and_color() {
        use MonitorState::{None as Nothing, Searching, Tracking, Waiting, Warning, Wheel};
        let (calm, word, off) = (color::text::PRIMARY, driver_monitor::C3.word, color::text::OFF);
        for (state, expected) in [
            (Nothing, (Figure::Eye { looking: false }, "DM", off, off)),
            (Tracking, (Figure::Eye { looking: false }, "DM FACE", calm, word)),
            (Searching, (Figure::Eye { looking: true }, "DM FACE?", calm, word)),
            (Waiting, (Figure::Eye { looking: true }, "DM CHECK", calm, word)),
            (Wheel, (Figure::Wheel, "DM HANDS", color::status::CAUTION, color::status::CAUTION)),
            (Warning, (Figure::ClosedEye, "DM ALERT", color::status::DANGER, color::status::DANGER)),
        ] {
            let (figure, word, color, word_color) = expected;
            let expected = Some(Shown { figure, word, color, word_color });
            for device in [Device::C3, Device::C4] {
                assert_eq!(shown(state, device, None), expected, "{state:?}");
            }
        }
    }

    #[test]
    fn an_alert_takes_the_place_only_on_the_small_screen() {
        let shown = |device| shown(MonitorState::Warning, device, Some(Alert::default()));
        assert!(shown(Device::C3).is_some());
        assert_eq!(shown(Device::C4), None);
    }
}
