//! 경고. 작은 안내, 중간 경고, 전체 화면 경고 세 단계다. 어느 단계도 카메라를 덮지 않는다.

use model::{Alert as Shown, AlertSize};
use scene::{Axis, Painter, Point, Rect, Ribbon};

use crate::state::alert_color;
use crate::tokens::alert;
use crate::{Look, Stay, Ui};

#[derive(Debug, Default)]
pub struct Alert {
    shown: Stay<Shown>,
}

impl Alert {
    /// C3 의 작은 안내와 중간 경고.
    pub fn draw_wide(&mut self, ui: &Ui<'_>, p: &mut Painter<'_>) {
        let Some((alert, shown)) = self.shown.follow(ui, ui.now.drive.alert.clone()) else { return };
        // 경고는 첫 화면부터 또렷하다.
        let presence = if shown.on { 1.0 } else { shown.k };
        let t = alert::get(ui.device);
        let center = ui.width() / 2.0;
        let middle = alert.size == AlertSize::Mid;
        let title = Look::value(if middle { alert::c3::MID_SIZE } else { t.small_size }, alert_color(alert));
        let place = |look: Look| look.centered().within(alert::c3::MAX_WIDTH).faded(presence);
        let (first, second) = ui.alert_text(alert);
        ui.text(p, first, center, alert::c3::TITLE_Y, place(title));
        if middle && !second.is_empty() {
            ui.text(p, second, center, alert::c3::SUB_Y, place(Look::text(t.sub_size, t.sub)));
        }
    }
}

/// C4 의 작은 안내와 중간 경고. 화면이 좁아 다른 글자를 모두 치우고 가운데에 선다.
pub fn draw_compact(ui: &Ui<'_>, alert: &Shown, p: &mut Painter<'_>) {
    let t = alert::get(ui.device);
    let (width, center) = (ui.width(), ui.width() / 2.0);
    let (first, second) = ui.alert_text(alert);
    let (size, lines) = ui.fit_lines(first, width - 28.0, t.small_size, alert::c4::MIN_SIZE);
    let two = lines.second.is_some();
    let title = Look::value(size, alert_color(alert)).centered().within(width - 24.0);
    for (line, y) in lines.iter().zip(if two { [112.0, 152.0] } else { [130.0, 0.0] }) {
        ui.text(p, line, center, y, title);
    }
    if !second.is_empty() {
        let look = Look::text(t.sub_size, t.sub).centered().within(width - 28.0);
        ui.text(p, second, center, if two { 186.0 } else { 170.0 }, look);
    }
}

/// 가장 높은 단계. 화면을 덮는 대신 네 변을 굵은 색으로 감싼다.
pub fn draw_full(ui: &Ui<'_>, alert: &Shown, p: &mut Painter<'_>) {
    let t = alert::get(ui.device);
    let (width, height, center) = (ui.width(), ui.height(), ui.width() / 2.0);
    draw_frame(ui, alert, p);
    let (first, second) = ui.alert_text(alert);
    let title = |size: f32| Look::value(size, t.info).centered();
    let sub = Look::text(t.sub_size, t.sub).centered();
    if ui.is_c3() {
        ui.text(p, first, center, height / 2.0 - 16.0, title(t.full_size).within(width - 180.0));
        if !second.is_empty() {
            ui.text(p, second, center, height / 2.0 + 96.0, sub.within(width - 220.0));
        }
        return;
    }
    let (size, lines) = ui.fit_lines(first, width - 44.0, t.full_size, alert::c4::FULL_MIN_SIZE);
    let two = lines.second.is_some();
    for (line, y) in lines.iter().zip(if two { [100.0, 144.0] } else { [122.0, 0.0] }) {
        ui.text(p, line, center, y, title(size).within(width - 36.0));
    }
    if !second.is_empty() {
        ui.text(p, second, center, if two { 184.0 } else { 166.0 }, sub.within(width - 40.0));
    }
}

fn draw_frame(ui: &Ui<'_>, alert: &Shown, p: &mut Painter<'_>) {
    let t = alert::get(ui.device);
    let color = alert_color(alert);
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
    use crate::shell::Language;
    use crate::tokens::color;
    use crate::ui::testing::{fonts, ui};
    use model::{AlertStatus, Device, SystemAlert, UiSnapshot};
    use scene::{Item, Scene};

    #[test]
    fn a_leaving_alert_keeps_its_words_for_a_moment() {
        let fonts = fonts();
        let mut now = UiSnapshot::default();
        now.drive.alert = Some(Shown {
            text1: "핸들을 잡으세요".into(),
            status: AlertStatus::UserPrompt,
            ..Shown::default()
        });
        let mut alert = Alert::default();
        let mut count = |now: &UiSnapshot, time| {
            let mut scene = Scene::default();
            alert.draw_wide(&ui(now, Device::C3, time, &fonts), &mut Painter::new(&mut scene));
            scene.items.iter().filter(|item| matches!(item, Item::Text(text) if text.color.a > 0.0)).count()
        };
        assert_eq!(count(&now, 0.0), 1);
        now.drive.alert = None;
        assert_eq!(count(&now, 0.05), 1);
        assert_eq!(count(&now, 0.5), 0);
        assert_eq!(alert_color(&Shown::default()), color::text::PRIMARY);
    }

    #[test]
    fn a_silent_openpilot_is_told_in_the_language_of_the_device() {
        let (fonts, now) = (fonts(), UiSnapshot::default());
        let alert = Shown { system: Some(SystemAlert::TakeControl), ..Shown::default() };
        let text = |code| {
            let ui = ui(&now, Device::C3, 0.0, &fonts).speaking(Language::from_code(code));
            ui.alert_text(&alert).0.to_owned()
        };
        assert_eq!(text("main_ko"), "즉시 수동 조작하세요");
        assert_eq!(text("main_ja"), "すぐに手動介入してください");
        assert_eq!(text("en"), "TAKE CONTROL IMMEDIATELY");
    }
}
