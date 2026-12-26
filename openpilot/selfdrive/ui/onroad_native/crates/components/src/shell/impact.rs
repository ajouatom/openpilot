//! 충격 안내. 화면에 10초 이어서 나가면 대시캠 모드로 재부팅한다. `impact_dashcam.py`
//!
//! 재부팅은 안내를 띄운 쪽(`common/impact_dashcam.py`)이 정한다. 여기서는 정말 화면에 나간 것과
//! 운전자가 만진 것만 알린다. 답이 0.5초 끊기면 그쪽이 재부팅을 그만둔다.

use core::fmt::Write;

use arrayvec::ArrayString;
use model::{Device, ImpactFeedback, ImpactNotice, ImpactReply, ImpactToken, UiSnapshot};
use scene::{Painter, Rect, Rgba};

use super::Language;
use super::type_match::{Line, line_height};
use crate::Ui;

/// `common/impact_dashcam.py` `COUNTDOWN_SECONDS`
const COUNTDOWN: f64 = 10.0;

/// 자리는 C4 화면의 px 이고 화면 폭에 맞춰 키운다.
const DESIGN_WIDTH: f32 = 536.0;
const MARGIN: f32 = 8.0;
const HEIGHT: f32 = 100.0;
const ROUNDNESS: f32 = 0.15;
const PLATE: Rgba = Rgba::hex(0xA54400).alpha(245.0 / 255.0);
const INK: Rgba = Rgba::hex(0xffffff);
const FIRST_LINE: f32 = 5.0;
const LINE_STEP: f32 = 31.0;
const LINE_HEIGHT: f32 = 30.0;
const SIZES: [f32; 3] = [27.0, 23.0, 21.0];

fn scale(device: Device) -> f32 {
    crate::size(device).0 / DESIGN_WIDTH
}

/// 안내에 적을 것.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Prompt {
    /// 남은 초
    Countdown(u32),
    Rebooting,
}

#[derive(Debug, Default)]
pub struct Impact {
    seen: Option<ImpactToken>,
    /// 처음 그린 시각. 잠시 가려져도 다시 세지 않는다
    shown_since: Option<f64>,
    cancelled: Option<ImpactToken>,
    /// 마지막으로 만든 화면에 들어 있는 안내
    drawn: Option<ImpactToken>,
}

impl Impact {
    /// 손가락이 닿거나 움직이거나 떨어질 때마다 다른 무엇보다 먼저 부른다.
    /// 답이 있으면 보내고 그 손길은 아래로 넘기지 않는다. 안내가 가려져 있어도 취소한다.
    pub fn touch(&mut self, now: &UiSnapshot) -> Option<ImpactFeedback> {
        let notice = now.shell.impact.filter(|notice| now.drive.started && !notice.rebooting)?;
        self.cancelled = Some(notice.token);
        Some(ImpactFeedback { token: notice.token, reply: ImpactReply::Cancel })
    }

    fn current(&self, now: &UiSnapshot) -> Option<ImpactNotice> {
        let seen = |notice: &ImpactNotice| !notice.blocked && self.cancelled != Some(notice.token);
        now.shell.impact.filter(|notice| now.drive.started && seen(notice))
    }

    /// 안내가 덮는 자리의 아래 끝. 안내가 없으면 0. 그 아래로 경고가 비켜 선다.
    pub fn covers(&self, now: &UiSnapshot, device: Device) -> f32 {
        self.current(now).map_or(0.0, |_| (MARGIN + HEIGHT) * scale(device))
    }

    /// 지금 보일 안내. 보이기 시작한 때를 기억한다.
    pub fn resolve(&mut self, now: &UiSnapshot, time: f64) -> Option<Prompt> {
        let token = now.shell.impact.map(|notice| notice.token);
        if token != self.seen {
            self.seen = token;
            self.shown_since = None;
        }
        let ImpactNotice { rebooting, .. } = self.current(now)?;
        let since = *self.shown_since.get_or_insert(time);
        let left = (COUNTDOWN - (time - since)).ceil().max(0.0) as u32;
        Some(if rebooting { Prompt::Rebooting } else { Prompt::Countdown(left) })
    }

    /// 다른 모든 것 위에 그린다.
    pub fn draw(&mut self, ui: &Ui<'_>, language: Language, p: &mut Painter<'_>) {
        let prompt = self.resolve(ui.now, ui.time);
        self.drawn = self.seen.filter(|_| matches!(prompt, Some(Prompt::Countdown(_))));
        let Some(prompt) = prompt else { return };
        let k = scale(ui.device);
        let screen = DESIGN_WIDTH * k;
        let plate = Rect::new(MARGIN * k, MARGIN * k, screen - MARGIN * 2.0 * k, HEIGHT * k);
        p.fill_rounded(plate, plate.h * ROUNDNESS / 2.0, PLATE);

        let words = language.impact();
        let mut countdown = ArrayString::<64>::new();
        let (line, hint) = match prompt {
            Prompt::Rebooting => (words.rebooting, words.disabled),
            Prompt::Countdown(left) => {
                // 문구가 정해져 있어 자리가 모자라지 않는다.
                let _ = write!(countdown, "{}{left}{}", words.countdown.0, words.countdown.1);
                (countdown.as_str(), words.cancel)
            }
        };
        // 기존 UI 의 보통 굵기는 C4 에서 한 단계 굵다.
        let normal = if ui.is_c3() { 400 } else { 500 };
        let rows = [(words.title, 700), (line, normal), (hint, normal)];
        for (i, ((text, weight), size)) in rows.into_iter().zip(SIZES).enumerate() {
            let size = (size * k).floor();
            let spare = LINE_HEIGHT * k - line_height(ui.device, size);
            let y = plate.y + (FIRST_LINE + LINE_STEP * i as f32) * k + spare / 2.0;
            let row = Rect::new(plate.x + MARGIN * k, y, plate.w - MARGIN * 2.0 * k, 0.0);
            Line { text, size, weight, color: INK }.draw_centered(ui, language, row, p);
        }
    }

    /// 마지막으로 만든 화면이 정말 나간 뒤에 한 번 부른다. 내보내지 못했으면 부르지 않는다.
    /// `monotonic_s`는 `CLOCK_MONOTONIC` 초다.
    pub fn presented(&mut self, monotonic_s: f64) -> Option<ImpactFeedback> {
        // 화면을 만든 뒤에 취소했으면 취소를 덮어쓰지 않는다.
        let token = self.drawn.take().filter(|token| self.cancelled != Some(*token))?;
        Some(ImpactFeedback { token, reply: ImpactReply::Visible(monotonic_s) })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::testing::{fonts, ui};
    use scene::{Item, Scene};

    fn notice(token: &str) -> UiSnapshot {
        let mut now = UiSnapshot::default();
        now.drive.started = true;
        now.shell.impact =
            Some(ImpactNotice { token: ImpactToken::from(token).unwrap(), ..ImpactNotice::default() });
        now
    }

    fn changed(mut now: UiSnapshot, change: impl FnOnce(&mut ImpactNotice)) -> UiSnapshot {
        change(now.shell.impact.as_mut().unwrap());
        now
    }

    fn feedback(token: &str, reply: ImpactReply) -> Option<ImpactFeedback> {
        Some(ImpactFeedback { token: ImpactToken::from(token).unwrap(), reply })
    }

    /// 한 화면을 만들고 그린 항목 수를 센다.
    fn compose(impact: &mut Impact, now: &UiSnapshot, device: Device, time: f64) -> usize {
        let (fonts, mut scene) = (fonts(), Scene::default());
        impact.draw(&ui(now, device, time, &fonts), Language::from_code("ko"), &mut Painter::new(&mut scene));
        scene.items.len()
    }

    #[test]
    fn the_countdown_starts_with_the_first_picture() {
        let (now, mut impact) = (notice("1"), Impact::default());
        let mut left = |time| impact.resolve(&now, time);
        assert_eq!(left(100.0), Some(Prompt::Countdown(10)));
        assert_eq!(left(100.05), Some(Prompt::Countdown(10)));
        assert_eq!(left(101.0), Some(Prompt::Countdown(9)));
        assert_eq!(left(109.95), Some(Prompt::Countdown(1)));
        assert_eq!(left(110.0), Some(Prompt::Countdown(0)));
        assert_eq!(left(113.0), Some(Prompt::Countdown(0)));
    }

    #[test]
    fn only_a_picture_that_went_out_is_acknowledged_once() {
        for device in [Device::C3, Device::C4] {
            let (now, mut impact) = (notice("7"), Impact::default());
            assert_eq!(impact.presented(1.0), None, "아직 그린 적이 없다");
            assert_eq!(compose(&mut impact, &now, device, 1.0), 4);
            assert_eq!(impact.presented(1.02), feedback("7", ImpactReply::Visible(1.02)));
            assert_eq!(impact.presented(1.07), None, "새 화면을 만들지 않았다");
        }
    }

    #[test]
    fn a_hidden_notice_is_neither_drawn_nor_acknowledged() {
        let mut parked = notice("1");
        parked.drive.started = false;
        let mut none = notice("1");
        none.shell.impact = None;
        for now in [parked, none, changed(notice("1"), |notice| notice.blocked = true)] {
            let mut impact = Impact::default();
            assert_eq!(compose(&mut impact, &now, Device::C3, 1.0), 0);
            assert_eq!(impact.presented(1.0), None);
        }
    }

    #[test]
    fn hiding_ends_the_acknowledgement_but_not_the_countdown() {
        let (now, mut impact) = (notice("1"), Impact::default());
        let blocked = changed(now.clone(), |notice| notice.blocked = true);
        compose(&mut impact, &now, Device::C3, 0.0);
        compose(&mut impact, &blocked, Device::C3, 0.2);
        assert_eq!(impact.presented(0.2), None);
        assert_eq!(impact.resolve(&now, 3.0), Some(Prompt::Countdown(7)));
    }

    #[test]
    fn a_touch_cancels_this_notice_but_not_the_next() {
        let (now, mut impact) = (notice("1"), Impact::default());
        compose(&mut impact, &now, Device::C4, 0.0);
        assert_eq!(impact.touch(&now), feedback("1", ImpactReply::Cancel));
        assert_eq!(impact.presented(0.01), None, "취소를 덮어쓰지 않는다");
        assert_eq!(compose(&mut impact, &now, Device::C4, 0.05), 0);
        assert_eq!(impact.touch(&now), feedback("1", ImpactReply::Cancel), "떼는 손길도 넘기지 않는다");
        assert_eq!(impact.resolve(&notice("2"), 8.0), Some(Prompt::Countdown(10)));
    }

    #[test]
    fn a_touch_cancels_even_while_hidden() {
        let now = changed(notice("1"), |notice| notice.blocked = true);
        assert_eq!(Impact::default().touch(&now), feedback("1", ImpactReply::Cancel));
    }

    #[test]
    fn touches_pass_when_there_is_nothing_to_cancel() {
        let mut impact = Impact::default();
        assert_eq!(impact.touch(&UiSnapshot::default()), None);
        let mut parked = notice("1");
        parked.drive.started = false;
        assert_eq!(impact.touch(&parked), None);
        assert_eq!(impact.touch(&changed(notice("1"), |notice| notice.rebooting = true)), None);
    }

    #[test]
    fn a_decided_reboot_is_shown_without_an_acknowledgement() {
        let now = changed(notice("1"), |notice| notice.rebooting = true);
        let mut impact = Impact::default();
        assert_eq!(impact.resolve(&now, 0.0), Some(Prompt::Rebooting));
        assert_eq!(compose(&mut impact, &now, Device::C3, 0.0), 4);
        assert_eq!(impact.presented(0.0), None);
    }

    #[test]
    fn every_line_stays_inside_the_screen() {
        let (now, fonts) = (notice("1"), fonts());
        for (device, code) in [(Device::C3, "ko"), (Device::C3, "en"), (Device::C4, "ko"), (Device::C4, "de")]
        {
            let mut scene = Scene::default();
            let language = Language::from_code(code);
            Impact::default().draw(&ui(&now, device, 0.0, &fonts), language, &mut Painter::new(&mut scene));
            let Item::Shape(plate) = &scene.items[0] else { panic!("판이 먼저다") };
            for glyph in &scene.glyphs {
                assert!(glyph.x > plate.rect.x && glyph.x < plate.rect.right(), "{device:?} {code}");
                assert!(glyph.y > plate.rect.y && glyph.y < plate.rect.bottom(), "{device:?} {code}");
            }
        }
    }
}
