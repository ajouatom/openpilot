//! 경고. 작은 안내, 중간 경고, 전체 화면 경고 세 단계다. 어느 단계도 카메라를 덮지 않는다.

use model::Alert as Shown;
use scene::{Axis, Painter, Point, Rect, Ribbon};

use crate::layout::AlertBlock;
use crate::state::alert_color;
use crate::tokens::alert;
use crate::{Stay, Ui};

#[derive(Debug, Default)]
pub struct Alert {
    shown: Stay<Shown>,
}

impl Alert {
    /// C3 의 작은 안내와 중간 경고.
    pub fn draw_wide(&mut self, ui: &Ui<'_>, p: &mut Painter<'_>) {
        let Some((alert, shown)) = self.shown.follow_ref(ui, ui.now.drive.alert.as_ref()) else { return };
        // 경고는 첫 화면부터 또렷하다.
        draw_lines(ui, alert, if shown.on { 1.0 } else { shown.k }, p);
    }

    /// 전체 화면 경고가 대신 떴다. 앞서 사라지던 글자가 뒤에 다시 비치지 않게 한다.
    pub fn forget(&mut self) {
        self.shown = Stay::default();
    }
}

/// C4 의 작은 안내와 중간 경고. 화면이 좁아 다른 글자를 모두 치우고 가운데에 선다.
pub fn draw_compact(ui: &Ui<'_>, alert: &Shown, p: &mut Painter<'_>) {
    draw_lines(ui, alert, 1.0, p);
}

/// 가장 높은 단계. 화면을 덮는 대신 네 변을 굵은 색으로 감싼다.
pub fn draw_full(ui: &Ui<'_>, alert: &Shown, p: &mut Painter<'_>) {
    draw_frame(ui, alert, p);
    draw_lines(ui, alert, 1.0, p);
}

fn draw_lines(ui: &Ui<'_>, alert: &Shown, alpha: f32, p: &mut Painter<'_>) {
    for line in AlertBlock::new(ui, alert).lines {
        ui.text(p, line.text, ui.width() / 2.0, line.y, line.look.faded(alpha));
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
    use model::{AlertSize, AlertStatus, Device, SystemAlert, UiSnapshot};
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

    /// 어떤 언어의 어떤 경고도 끝까지 적히고 화면 안에 들어간다.
    #[test]
    fn no_word_of_an_alert_is_ever_cut() {
        let (fonts, now) = (fonts(), UiSnapshot::default());
        let words = |text1: &str, text2: &str| (None, text1.to_owned(), text2.to_owned());
        let mut alerts = vec![
            words("TAKE CONTROL IMMEDIATELY", "Electronic Stability Control Disabled"),
            words(
                "Calibration Invalid: Remount Device & Recalibrate",
                "Remount Device (Pitch: -12.3°, Yaw: 10.4°)",
            ),
            words("핸들을 잡아주세요", "운전자 응답없음"),
        ];
        for system in [
            SystemAlert::StartupPending,
            SystemAlert::TakeControl,
            SystemAlert::Unresponsive,
            SystemAlert::Blindspot,
        ] {
            alerts.push((Some(system), String::new(), String::new()));
        }
        let languages = ["en", "de", "fr", "pt-BR", "es", "tr", "uk", "th", "zh-CHT", "zh-CHS", "ko", "ja"];
        for (device, open) in [(Device::C3, false), (Device::C3, true), (Device::C4, false)] {
            for (system, text1, text2) in &alerts {
                for size in [AlertSize::Small, AlertSize::Mid, AlertSize::Full] {
                    let alert = Shown {
                        system: *system,
                        text1: text1.clone(),
                        text2: text2.clone(),
                        size,
                        ..Shown::default()
                    };
                    for code in languages {
                        let ui = ui(&now, device, 0.0, &fonts)
                            .beside_sidebar(open)
                            .speaking(Language::from_code(code));
                        let block = AlertBlock::new(&ui, &alert);
                        let (first, second) = ui.alert_text(&alert);
                        let joined: String = block.lines.iter().map(|line| line.text).collect();
                        let wanted = match (device, size) {
                            (Device::C3, AlertSize::Small) => first.to_owned(),
                            _ => format!("{first}{second}"),
                        };
                        assert_eq!(joined.replace(' ', ""), wanted.replace(' ', ""), "{device:?} {code}");
                        assert!(
                            block.half_width(&ui) * 2.0 < ui.width() - 20.0,
                            "{device:?} {code} {joined}"
                        );
                        assert!(
                            block.end() < ui.height() - 8.0,
                            "{device:?} {code} {joined} {}",
                            block.end()
                        );
                        for line in &block.lines {
                            assert_eq!(ui.shorten(line.text, &line.look), None, "{device:?} {code}");
                            assert!(line.look.size > 20.0, "{device:?} {code} {}", line.text);
                        }
                    }
                }
            }
        }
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
