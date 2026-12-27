//! 경고. 위에서 내려오는 카드 한 장이 단계에 따라 커지고 색이 바뀐다. 어느 단계도 앞길을 가리지 않는다.

use model::{Alert, AlertStatus, SystemAlert};
use scene::{Axis, Painter, Point, Rect, Rgba, Ribbon};

use super::figures::CardFigure;
use super::notice_card;
use crate::Ui;
use crate::layout::{NoticeCards, NoticeMemory};
use crate::tokens::alert;

/// 테두리의 빛은 속도와 차로 글자 아래에 깔아 글자색이 물들지 않게 한다.
pub fn draw_under(ui: &Ui<'_>, cards: &NoticeCards, p: &mut Painter<'_>) {
    if cards.frame > 0.01 {
        draw_frame(ui, cards.frame_color, &mut p.faded(cards.frame));
    }
}

pub fn draw(ui: &Ui<'_>, memory: &NoticeMemory, p: &mut Painter<'_>) {
    if let Some((card, pose)) = memory.alert() {
        notice_card::draw(ui, card, pose, p);
    }
}

/// 말이 달라도 뜻을 알 수 있게 붙이는 그림. 경고 이름은 `이벤트/종류`다.
pub fn figure(alert: &Alert) -> CardFigure {
    match alert.system {
        Some(SystemAlert::TakeControl) => return CardFigure::Wheel,
        Some(SystemAlert::Unresponsive) => return CardFigure::Warn,
        _ => {}
    }
    let (name, kind) = alert.kind.split_once('/').unwrap_or((&alert.kind, ""));
    let has = |word: &str| {
        name.as_bytes().windows(word.len()).any(|part| part.eq_ignore_ascii_case(word.as_bytes()))
    };
    if name.starts_with("driverDistracted") {
        CardFigure::Eye
    } else if name.ends_with("Left") {
        CardFigure::Left
    } else if name.ends_with("Right") {
        CardFigure::Right
    } else if kind == "noEntry" {
        CardFigure::No
    } else if matches!(kind, "softDisable" | "immediateDisable")
        || has("steer")
        || has("unresponsive")
        || alert.steer_required
    {
        CardFigure::Wheel
    } else if alert.status == AlertStatus::Normal {
        CardFigure::Info
    } else {
        CardFigure::Warn
    }
}

/// 가장 높은 단계. 화면을 덮는 대신 네 변을 굵은 색으로 감싼다.
fn draw_frame(ui: &Ui<'_>, color: Rgba, p: &mut Painter<'_>) {
    let t = alert::get(ui.device);
    let (width, height) = (ui.width(), ui.height());
    let fade = [(0.0, color.alpha(t.frame_near)), (0.4, color.alpha(t.frame_mid)), (1.0, color.alpha(0.0))];
    let back = [2, 1, 0].map(|i: usize| (1.0 - fade[i].0, fade[i].1));
    let (across, down) = (t.reach, t.reach * 0.7);
    p.fade_rect(Rect::new(0.0, 0.0, across, height), Axis::Across, &fade);
    p.fade_rect(Rect::new(width - across, 0.0, across, height), Axis::Across, &back);
    p.fade_rect(Rect::new(0.0, 0.0, width, down), Axis::Down, &fade);
    p.fade_rect(Rect::new(0.0, height - down, width, down), Axis::Down, &back);

    let w = t.frame;
    let corner = |x: f32, y: f32| {
        let inside = |v: f32, size: f32| if v > 0.0 { size - w } else { w };
        [Point::new(x, y), Point::new(inside(x, width), inside(y, height))]
    };
    let rows = [corner(0.0, 0.0), corner(width, 0.0), corner(width, height), corner(0.0, height)];
    p.ribbon(Ribbon::new(&rows).closed().sides(false, true), |_| color);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::{Layout, Memory};
    use crate::shell::Language;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, UiSnapshot};
    use scene::{Item, Scene};

    #[test]
    fn a_leaving_alert_keeps_its_words_for_a_moment() {
        let fonts = fonts();
        let mut now = UiSnapshot::default();
        now.drive.alert = Some(Alert {
            text1: "핸들을 잡으세요".into(),
            status: AlertStatus::UserPrompt,
            ..Alert::default()
        });
        let mut memory = Memory::default();
        let mut count = |now: &UiSnapshot, time| {
            let mut scene = Scene::default();
            let ui = ui(now, Device::C3, time, &fonts);
            let layout = Layout::new(&ui, &mut memory);
            draw_under(&ui, &layout.cards, &mut Painter::new(&mut scene));
            draw(&ui, &memory.cards, &mut Painter::new(&mut scene));
            scene.items.iter().filter(|item| matches!(item, Item::Text(text) if text.color.a > 0.0)).count()
        };
        assert_eq!(count(&now, 0.0), 1);
        now.drive.alert = None;
        assert_eq!(count(&now, 0.05), 1);
        assert_eq!(count(&now, 0.55), 1);
        assert_eq!(count(&now, 1.0), 0);
    }

    #[test]
    fn the_figure_tells_the_meaning() {
        let of = |kind: &str, status| figure(&Alert { kind: kind.into(), status, ..Alert::default() });
        let (plain, caution) = (AlertStatus::Normal, AlertStatus::UserPrompt);
        for (kind, status, expected) in [
            ("driverDistracted2/warning", caution, CardFigure::Eye),
            ("driverUnresponsive1/warning", caution, CardFigure::Wheel),
            ("preLaneChangeLeft/warning", plain, CardFigure::Left),
            ("preLaneChangeRight/warning", plain, CardFigure::Right),
            ("seatbeltNotLatched/noEntry", plain, CardFigure::No),
            ("seatbeltNotLatched/softDisable", caution, CardFigure::Wheel),
            ("steerSaturated/warning", caution, CardFigure::Wheel),
            ("fcw/permanent", AlertStatus::Critical, CardFigure::Warn),
            ("startup/permanent", plain, CardFigure::Info),
            ("", plain, CardFigure::Info),
        ] {
            assert_eq!(of(kind, status), expected, "{kind}");
        }
        let lost = Alert { system: Some(SystemAlert::TakeControl), ..Alert::default() };
        assert_eq!(figure(&lost), CardFigure::Wheel);
    }

    #[test]
    fn a_silent_openpilot_is_told_in_the_language_of_the_device() {
        let (fonts, now) = (fonts(), UiSnapshot::default());
        let alert = Alert { system: Some(SystemAlert::TakeControl), ..Alert::default() };
        let text = |code| {
            let ui = ui(&now, Device::C3, 0.0, &fonts).speaking(Language::from_code(code));
            ui.alert_text(&alert).0.to_owned()
        };
        assert_eq!(text("main_ko"), "즉시 수동 조작하세요");
        assert_eq!(text("main_ja"), "すぐに手動介入してください");
        assert_eq!(text("en"), "TAKE CONTROL IMMEDIATELY");
    }
}
