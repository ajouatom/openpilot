//! 알림 카드가 놓이는 자리와 움직임. 경고와 자동 방향지시등 안내가 같은 카드를 쓴다.
//!
//! 큰 자리는 맨 위 가운데이고 떠 있는 동안 상태 줄이 비킨다. 작은 자리는 상태 줄 아래이고 접힌 안내와 방향지시등 안내가 쓴다.
//! 카드는 위에서 내려와 위로 나간다. 떠 있는 동안 내용이 바뀌면 다시 내려오지 않고 제자리에서 커지거나 줄어든다.

use arrayvec::ArrayVec;
use model::{Alert, AlertSize, AlertStatus};
use scene::{Rect, Rgba};

use crate::motion::jumped;
use crate::safety::figures::CardFigure;
use crate::state::alert_color;
use crate::tokens::font::weight;
use crate::tokens::{alert, auto_signal, layout, motion, notice_card};
use crate::{Look, Phase, Ui, ease_out, lerp, safety};

/// 커질 때는 첫 화면부터 거의 다 커져 있다. 글자가 판 밖으로 나가지 않는다
const GROW_FROM: f32 = 0.7;
/// 상태 줄이 끝나는 높이. 신호등이 작은 자리와 같은 높이에 온다
const STATUS_ROWS_END: f32 = 214.0;
const LOWEST: f32 = 580.0;

/// 무엇을 알리는 카드인지. 바뀌면 제자리에서 모양을 바꾼다.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Alert { size: AlertSize, status: AlertStatus, folded: bool },
    Signal,
}

/// 글 말고 카드의 모양을 정하는 것.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Spec {
    kind: Kind,
    size: f32,
    sub_size: f32,
    /// 카드가 넓어지는 한계
    width: f32,
    center_x: f32,
    figure: Option<CardFigure>,
    color: Rgba,
    sub_color: Rgba,
    is_danger: bool,
}

/// 카드에 담을 것.
#[derive(Clone, Copy, Debug)]
struct Topic<'t> {
    title: &'t str,
    sub: &'t str,
    spec: Spec,
}

#[derive(Clone, Debug, PartialEq)]
pub struct CardLine {
    pub text: String,
    pub size: f32,
    pub weight: u16,
    pub color: Rgba,
}

/// 카드 한 장. 여백과 그림은 모두 첫 줄 글자 크기를 따른다.
#[derive(Clone, Debug, PartialEq)]
pub struct Card {
    title: String,
    sub: String,
    spec: Spec,
    /// 위에서 아래로 놓인 줄들. 제목 뒤에 둘째 문장이 온다
    pub lines: ArrayVec<CardLine, 4>,
    /// 줄들의 높이
    pub tall: f32,
    /// 그림의 폭
    pub picture: f32,
    /// 그림과 글자 사이까지 넣은 폭
    pub side: f32,
    pub pad: f32,
    pub rect: Rect,
}

impl Card {
    fn new(ui: &Ui<'_>, topic: &Topic<'_>, y: f32) -> Self {
        let t = notice_card::get(ui.device);
        let Topic { title, sub, spec } = *topic;
        let size = spec.size;
        let share = if sub.is_empty() { t.icon } else { t.icon_tall };
        let picture = if spec.figure.is_some() { size * share } else { 0.0 };
        let side = if spec.figure.is_some() { picture + size * t.icon_gap } else { 0.0 };
        let pad = size * t.pad_x;
        let room = spec.width - pad * 2.0 - side;
        let rows = [
            (title, Look::value(size, spec.color), size * t.shrink),
            (sub, Look::text(spec.sub_size, spec.sub_color), spec.sub_size.min(t.min_sub_size)),
        ];
        let mut lines = ArrayVec::<CardLine, 4>::new();
        for (text, look, least) in rows.into_iter().filter(|(text, ..)| !text.is_empty()) {
            let (size, fitted) = ui.fit_lines(text, &look.within(room), least);
            lines.extend(fitted.iter().map(|line| CardLine {
                text: line.to_owned(),
                size,
                weight: look.weight,
                color: look.color,
            }));
        }
        let widths = lines.iter().map(|line| ui.number_width(&line.text, line.size, line.weight));
        let width = widths.fold(0.0, f32::max) + side + pad * 2.0;
        let tall = lines.iter().map(|line| line.size * t.line).sum::<f32>();
        let height = tall.max(picture) + size * t.pad_y * 2.0;
        let rect = Rect::new(spec.center_x - width / 2.0, y, width, height);
        Self { title: title.to_owned(), sub: sub.to_owned(), spec, lines, tall, picture, side, pad, rect }
    }

    pub fn figure(&self) -> Option<CardFigure> {
        self.spec.figure
    }

    pub fn color(&self) -> Rgba {
        self.spec.color
    }

    pub fn is_danger(&self) -> bool {
        self.spec.is_danger
    }

    /// 다시 재지 않아도 되는지.
    fn holds(&self, topic: &Topic<'_>) -> bool {
        self.title == topic.title && self.sub == topic.sub && self.spec == topic.spec
    }

    fn says(&self, topic: &Topic<'_>) -> bool {
        lasting(&self.title).eq(lasting(topic.title)) && lasting(&self.sub).eq(lasting(topic.sub))
    }
}

/// 숫자를 모두 0 하나로 본 글. 숫자만 바뀌는 것은 새 소식이 아니다.
fn lasting(text: &str) -> impl Iterator<Item = char> {
    let mut in_number = false;
    text.chars().filter_map(move |c| {
        let was = core::mem::replace(&mut in_number, c.is_ascii_digit());
        match (in_number, was) {
            (true, true) => None,
            (true, false) => Some('0'),
            (false, _) => Some(c),
        }
    })
}

/// 지금 카드가 놓인 모습.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    pub area: Rect,
    /// 0 이면 화면 위 바깥, 1 이면 제자리
    pub slide: f32,
    /// 바뀐 모양으로 얼마나 옮겨 왔나 0 ~ 1
    pub fresh: f32,
    /// 글자의 진하기. 접힐 때만 서서히 또렷해진다. 급해질 때는 첫 화면부터 또렷하다
    pub ink: f32,
    pub was_danger: bool,
}

/// 카드 한 장의 기억.
#[derive(Debug)]
struct Slide {
    last: Option<f64>,
    /// 나간 뒤에도 남긴다. 같은 말이 곧 돌아오면 다시 내려오지 않는다
    card: Option<Card>,
    on: bool,
    /// 켜지거나 꺼진 순간
    at: f64,
    from: f32,
    k: f32,
    /// 바뀌기 전의 자리와 위험 단계였는지
    was: Option<(Rect, bool)>,
    turned: f64,
    pose: Option<Pose>,
}

impl Default for Slide {
    fn default() -> Self {
        let never = f64::NEG_INFINITY;
        Self {
            last: None,
            card: None,
            on: false,
            at: never,
            from: 0.0,
            k: 0.0,
            was: None,
            turned: never,
            pose: None,
        }
    }
}

impl Slide {
    fn follow(&mut self, ui: &Ui<'_>, want: Option<(Topic<'_>, f32)>) {
        let time = ui.time;
        if self.last.is_none_or(|last| jumped(time - last)) {
            let k = if want.is_some() { 1.0 } else { 0.0 };
            *self = Self { on: want.is_some(), from: k, k, ..Self::default() };
        }
        self.last = Some(time);
        match want {
            Some((topic, y)) => self.show(ui, &topic, y),
            None if self.on => (self.on, self.at, self.from) = (false, time, self.k),
            None => {}
        }
        self.pose = self.pose(time);
    }

    fn show(&mut self, ui: &Ui<'_>, topic: &Topic<'_>, y: f32) {
        let old = self.card.take();
        if let Some(old) = &old {
            let same_words = old.says(topic);
            if self.on && (!same_words || old.spec.kind != topic.spec.kind || old.rect.y != y) {
                let area = self.pose.map_or(old.rect, |pose| pose.area);
                (self.was, self.turned) = (Some((area, old.is_danger())), ui.time);
            }
            if !self.on && same_words && ((ui.time - self.at) as f32) < notice_card::get(ui.device).again {
                self.k = 1.0;
            }
        }
        if !self.on {
            (self.on, self.at, self.from, self.was) = (true, ui.time, self.k, None);
        }
        self.card = Some(match old {
            Some(mut card) if card.holds(topic) => {
                card.rect.y = y;
                card
            }
            _ => Card::new(ui, topic, y),
        });
    }

    fn pose(&mut self, time: f64) -> Option<Pose> {
        let card = self.card.as_ref()?;
        let age = |since: f64, length: f32| ((time - since) as f32 / length).clamp(0.0, 1.0);
        self.k = if self.on {
            // 위험은 두 배 빠르게 내려온다.
            let length = if card.is_danger() { motion::SHOW / 2.0 } else { motion::SHOW };
            lerp(self.from, 1.0, ease_out(age(self.at, length)))
        } else {
            self.from * (1.0 - age(self.at, motion::HIDE))
        };
        if !self.on && self.k < 0.01 {
            return None;
        }
        let slide = if self.on { self.k.max(motion::FLOOR) } else { self.k };
        let whole = Pose { area: card.rect, slide, fresh: 1.0, ink: 1.0, was_danger: card.is_danger() };
        let Some((was, was_danger)) = self.was else { return Some(whole) };
        let to = card.rect;
        let grows = to.w * to.h >= was.w * was.h;
        let least = if grows { GROW_FROM } else { motion::FLOOR };
        let fresh = ease_out(age(self.turned, motion::ROLL)).max(least);
        let area = Rect::new(
            lerp(was.x, to.x, fresh),
            lerp(was.y, to.y, fresh),
            lerp(was.w, to.w, fresh),
            lerp(was.h, to.h, fresh),
        );
        Some(Pose { area, fresh, ink: if grows { 1.0 } else { fresh }, was_danger, ..whole })
    }

    fn shown(&self) -> Option<(&Card, &Pose)> {
        self.card.as_ref().zip(self.pose.as_ref())
    }
}

/// 오래 가는 안내를 접는 기억. 주의와 위험은 접지 않는다.
#[derive(Debug, Default)]
struct Fold {
    last: Option<f64>,
    words: Option<String>,
    since: f64,
}

impl Fold {
    fn follow(&mut self, ui: &Ui<'_>, words: Option<&str>) -> bool {
        let time = ui.time;
        let same = match (&self.words, words) {
            (Some(held), Some(words)) => lasting(held).eq(lasting(words)),
            (held, words) => held.is_none() && words.is_none(),
        };
        if !same || self.last.is_none_or(|last| jumped(time - last)) {
            (self.words, self.since) = (words.map(str::to_owned), time);
        }
        self.last = Some(time);
        words.is_some() && (time - self.since) as f32 > notice_card::get(ui.device).fold
    }
}

/// 알림 카드들의 기억.
#[derive(Debug, Default)]
pub struct NoticeMemory {
    alert: Slide,
    signal: Slide,
    fold: Fold,
    above: Phase,
    full: Phase,
    deep: Phase,
    frame_color: Rgba,
}

impl NoticeMemory {
    pub fn alert(&self) -> Option<(&Card, &Pose)> {
        self.alert.shown()
    }

    pub fn signal(&self) -> Option<(&Card, &Pose)> {
        self.signal.shown()
    }

    /// 카드들이 지금 덮는 자리.
    pub fn areas(&self) -> impl Iterator<Item = Rect> {
        [self.alert(), self.signal()].into_iter().flatten().map(|(_, pose)| pose.area)
    }
}

/// 카드들이 화면의 다른 것에 끼치는 것.
#[derive(Clone, Debug, PartialEq)]
pub struct NoticeCards {
    /// 다 내려온 자리
    pub rects: ArrayVec<Rect, 2>,
    /// 큰 자리를 쓰는지
    pub is_above: bool,
    /// 큰 자리를 쓰는 정도 0 ~ 1
    pub above: f32,
    /// 전체 화면 경고인 정도 0 ~ 1
    pub full: f32,
    /// 전체 화면 경고의 테두리 진하기와 색
    pub frame: f32,
    pub frame_color: Rgba,
    /// C4 에서 현재속도까지 내려온 정도 0 ~ 1
    pub deep: f32,
    /// 작은 자리를 쓰는 카드의 반폭. 없으면 0
    pub small_half: f32,
    /// 카드가 끝나는 높이. C3 신호등이 그 아래에 놓인다
    pub end: f32,
}

impl NoticeCards {
    pub(super) fn new(ui: &Ui<'_>, memory: &mut NoticeMemory) -> Self {
        let t = notice_card::get(ui.device);
        // 충격 안내가 위를 덮는 동안에는 그 아래로 내려간다.
        let clear = |y: f32| if ui.covered > 0.0 { y.max(ui.covered + t.gap) } else { y };
        let spoken = ui.now.drive.alert.as_ref().filter(|alert| {
            let (first, second) = ui.alert_text(alert);
            !first.is_empty() || !second.is_empty()
        });
        let lasts = |alert: &&Alert| alert.status == AlertStatus::Normal && alert.system.is_none();
        let folded = memory.fold.follow(ui, spoken.filter(lasts).map(|alert| alert.text1.as_str()));
        let is_above = spoken.is_some() && !folded;
        let signal = safety::auto_signal::resolve(ui);

        // C4 는 좁아서 작은 자리에 하나만 둔다. 큰 카드가 먼저고, 접힌 안내는 방향지시등 안내에 자리를 내준다.
        let wide = ui.is_c3();
        let first = spoken.filter(|_| wide || is_above || signal.is_none()).map(|alert| {
            let y = match (folded, alert.size) {
                (true, _) => t.slot,
                (false, AlertSize::Full) => t.full_top,
                (false, _) => t.top,
            };
            (alert_topic(ui, alert, folded), clear(y))
        });
        memory.alert.follow(ui, first);
        let rect = |slide: &Slide| slide.card.as_ref().filter(|_| slide.on).map(|card| card.rect);
        let alert_rect = rect(&memory.alert);

        let second = signal.filter(|_| wide || !is_above).map(|notice| {
            let y = alert_rect.map_or_else(|| clear(t.slot), |rect| rect.bottom() + t.gap);
            (signal_topic(ui, &notice), y)
        });
        memory.signal.follow(ui, second);
        let signal_rect = rect(&memory.signal);

        let full = spoken.filter(|alert| is_above && alert.size == AlertSize::Full);
        if let Some(alert) = full {
            memory.frame_color = alert_color(alert);
        }
        let whole = memory.full.follow(ui, full.is_some());
        let is_deep =
            !wide && is_above && alert_rect.is_some_and(|rect| rect.bottom() > notice_card::c4::DEEP);
        let small = [alert_rect.filter(|_| folded), signal_rect];
        let rects: ArrayVec<Rect, 2> = [alert_rect, signal_rect].into_iter().flatten().collect();
        Self {
            is_above,
            above: memory.above.follow(ui, is_above).k,
            full: whole.k,
            frame: whole.presence(),
            frame_color: memory.frame_color,
            deep: memory.deep.follow(ui, is_deep).k,
            small_half: small.into_iter().flatten().map(|rect| rect.w / 2.0).fold(0.0, f32::max),
            end: rects.iter().map(Rect::bottom).fold(STATUS_ROWS_END, f32::max).min(LOWEST),
            rects,
        }
    }

    /// 작은 자리를 쓰는 카드가 있는지.
    pub fn is_small(&self) -> bool {
        self.small_half > 0.0
    }
}

/// 사이드바가 열려 도로 화면이 좁아진 만큼.
fn narrowed(ui: &Ui<'_>) -> f32 {
    if ui.is_c3() { layout::c3::WIDTH - ui.width() } else { 0.0 }
}

fn alert_topic<'t>(ui: &Ui<'_>, shown: &'t Alert, folded: bool) -> Topic<'t> {
    let (t, a) = (notice_card::get(ui.device), alert::get(ui.device));
    let (title, sub) = match ui.alert_text(shown) {
        ("", second) => (second, ""),
        (first, _) if folded => (first, ""),
        words => words,
    };
    let is_full = shown.size == AlertSize::Full;
    let size = match shown.size {
        _ if folded => a.folded_size,
        AlertSize::Small => a.small_size,
        AlertSize::Mid => a.mid_size,
        AlertSize::Full => a.full_size,
    };
    let (width, center_x) = match (folded, is_full) {
        (true, _) => (t.slot_width, t.slot_x),
        (false, true) => (t.full_width, t.center_x),
        (false, false) => (t.width, t.center_x),
    };
    let spec = Spec {
        kind: Kind::Alert { size: shown.size, status: shown.status, folded },
        size,
        sub_size: if is_full { a.full_sub_size } else { a.sub_size },
        width: width - narrowed(ui),
        center_x: center_x - narrowed(ui) / 2.0,
        figure: Some(safety::alert::figure(shown)),
        color: if shown.status == AlertStatus::UserPrompt { a.caution } else { a.info },
        sub_color: a.sub,
        is_danger: shown.status == AlertStatus::Critical,
    };
    Topic { title, sub, spec }
}

fn signal_topic<'t>(ui: &Ui<'_>, notice: &safety::auto_signal::Notice<'t>) -> Topic<'t> {
    let (t, a) = (notice_card::get(ui.device), auto_signal::get(ui.device));
    let spec = Spec {
        kind: Kind::Signal,
        size: a.size,
        sub_size: a.sub_size,
        width: t.slot_width - narrowed(ui),
        center_x: t.slot_x - narrowed(ui) / 2.0,
        figure: notice.figure,
        color: notice.color,
        sub_color: a.color,
        is_danger: false,
    };
    Topic { title: notice.title, sub: notice.detail, spec }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shell::Language;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, Indicator, SystemAlert, UiSnapshot};
    use scene::Fonts;

    fn alert(text1: &str, text2: &str, size: AlertSize, status: AlertStatus) -> Alert {
        Alert { text1: text1.into(), text2: text2.into(), size, status, ..Alert::default() }
    }

    fn saying(alert: Alert) -> UiSnapshot {
        let mut now = UiSnapshot::default();
        now.drive.alert = Some(alert);
        now
    }

    /// 20 Hz 로 이어 보여 준다.
    struct Bench {
        fonts: Fonts,
        memory: NoticeMemory,
        time: f64,
        device: Device,
    }

    impl Bench {
        fn new(device: Device) -> Self {
            let mut bench = Self { fonts: fonts(), memory: NoticeMemory::default(), time: 10.0, device };
            bench.next(&UiSnapshot::default());
            bench
        }

        fn next(&mut self, now: &UiSnapshot) -> NoticeCards {
            self.time += 0.05;
            NoticeCards::new(&ui(now, self.device, self.time, &self.fonts), &mut self.memory)
        }

        fn after(&mut self, now: &UiSnapshot, seconds: f64) -> NoticeCards {
            for _ in 1..(seconds * 20.0) as u32 {
                self.next(now);
            }
            self.next(now)
        }

        fn pose(&self) -> Option<Pose> {
            self.memory.alert().map(|(_, pose)| *pose)
        }
    }

    /// 어떤 언어의 어떤 경고도 끝까지 적히고 화면 안에 들어간다.
    #[test]
    fn no_word_of_an_alert_is_ever_cut() {
        let (fonts, plain) = (fonts(), UiSnapshot::default());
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
                    let shown = Alert { system: *system, ..alert(text1, text2, size, AlertStatus::Normal) };
                    for code in languages {
                        let ui = ui(&plain, device, 0.0, &fonts)
                            .beside_sidebar(open)
                            .speaking(Language::from_code(code));
                        let card = Card::new(&ui, &alert_topic(&ui, &shown, false), 12.0);
                        let (first, second) = ui.alert_text(&shown);
                        let joined: String = card.lines.iter().map(|line| line.text.as_str()).collect();
                        let wanted = format!("{first}{second}");
                        assert_eq!(joined.replace(' ', ""), wanted.replace(' ', ""), "{device:?} {code}");
                        let Rect { x, w, .. } = card.rect;
                        assert!(x > 8.0 && x + w < ui.width() - 8.0, "{device:?} {code} {joined} {w}");
                        let least = if ui.is_c3() { 32.0 } else { 12.0 };
                        for line in &card.lines {
                            let width = ui.text_width(&line.text, line.size, line.weight);
                            assert!(
                                width <= w - card.side - card.pad * 1.8,
                                "{device:?} {code} {}",
                                line.text
                            );
                            assert!(line.size > least, "{device:?} {code} {} {}", line.text, line.size);
                        }
                        let deepest = if ui.is_c3() { 640.0 } else { 200.0 };
                        assert!(card.rect.bottom() < deepest, "{device:?} {code} {joined} {:?}", card.rect);
                    }
                }
            }
        }
    }

    #[test]
    fn a_card_comes_down_and_goes_up() {
        let mut bench = Bench::new(Device::C3);
        let now = saying(alert("핸들을 잡으세요", "", AlertSize::Mid, AlertStatus::UserPrompt));
        bench.next(&now);
        assert_eq!(bench.pose().unwrap().slide, motion::FLOOR);
        let cards = bench.after(&now, 0.3);
        assert_eq!((bench.pose().unwrap().slide, cards.above, cards.full), (1.0, 1.0, 0.0));
        let gone = UiSnapshot::default();
        bench.next(&gone);
        assert!(bench.next(&gone).above < 1.0 && bench.pose().is_some());
        assert_eq!((bench.after(&gone, 0.4).above, bench.pose()), (0.0, None));
        bench.next(&now);
        assert_eq!(bench.pose().unwrap().slide, 1.0, "같은 말이 곧 돌아오면 제자리에 있다");
        bench.after(&gone, 2.0);
        bench.next(&now);
        assert_eq!(bench.pose().unwrap().slide, motion::FLOOR);
    }

    #[test]
    fn a_rising_alert_grows_in_place() {
        let mut bench = Bench::new(Device::C3);
        let say = |size, status| saying(alert("핸들을 잡으세요", "조향이 불안정합니다", size, status));
        bench.after(&say(AlertSize::Mid, AlertStatus::UserPrompt), 0.5);
        let before = bench.pose().unwrap();
        let cards = bench.next(&say(AlertSize::Full, AlertStatus::Critical));
        let first = bench.pose().unwrap();
        assert_eq!((first.slide, first.ink, first.was_danger), (1.0, 1.0, false));
        assert!(first.area.w > before.area.w && cards.frame == motion::FLOOR);
        bench.after(&say(AlertSize::Full, AlertStatus::Critical), 0.3);
        let (card, pose) = bench.memory.alert().unwrap();
        assert!(card.is_danger() && pose.fresh == 1.0 && (pose.area.w - card.rect.w).abs() < 0.01);
    }

    #[test]
    fn only_a_long_plain_notice_folds() {
        let say = |text: &str, status| saying(alert(text, "아래 줄", AlertSize::Mid, status));
        for device in [Device::C3, Device::C4] {
            let mut bench = Bench::new(device);
            for percent in 1..=5 {
                let cards = bench.after(&say(&format!("보정 중 {percent}%"), AlertStatus::Normal), 0.75);
                assert!(cards.is_above, "숫자만 바뀌어도 접히기 전까지는 큰 카드다");
            }
            let cards = bench.after(&say("보정 중 60%", AlertStatus::Normal), 1.0);
            assert!(!cards.is_above && cards.is_small(), "{device:?}");
            assert_eq!(bench.memory.alert().unwrap().0.lines.len(), 1);
            let cards = bench.after(&say("핸들을 잡으세요", AlertStatus::UserPrompt), 6.0);
            assert!(cards.is_above, "{device:?}");
        }
    }

    #[test]
    fn a_system_alert_never_folds() {
        let mut bench = Bench::new(Device::C3);
        let pending = Alert { system: Some(SystemAlert::StartupPending), ..Alert::default() };
        assert!(bench.after(&saying(pending), 8.0).is_above);
    }

    #[test]
    fn the_signal_card_gives_way_to_an_alert() {
        let mut now = UiSnapshot::default();
        now.navigation.indicator = Some(Indicator { text1: "우 · 준비".into(), ..Indicator::default() });
        for device in [Device::C3, Device::C4] {
            let mut bench = Bench::new(device);
            let alone = bench.after(&now, 0.5);
            assert!(!alone.is_above && alone.is_small());
            let mut both = now.clone();
            both.drive.alert = Some(alert("핸들을 잡으세요", "", AlertSize::Mid, AlertStatus::UserPrompt));
            let cards = bench.after(&both, 0.5);
            if device == Device::C3 {
                assert!(cards.rects.len() == 2 && !cards.rects[0].overlaps(&cards.rects[1]));
                assert_eq!(cards.end, cards.rects[1].bottom());
            } else {
                assert!(cards.rects.len() == 1 && !cards.is_small());
            }
        }
    }

    #[test]
    fn cards_stand_below_what_covers_the_top() {
        let (fonts, now) =
            (fonts(), saying(alert("핸들을 잡으세요", "", AlertSize::Mid, AlertStatus::UserPrompt)));
        let ui = ui(&now, Device::C3, 0.0, &fonts).covered_to(435.0);
        let cards = NoticeCards::new(&ui, &mut NoticeMemory::default());
        assert!(cards.rects[0].y > 435.0);
    }

    #[test]
    fn numbers_alone_are_not_news() {
        let same = |a: &str, b: &str| lasting(a).eq(lasting(b));
        assert!(same("보정 중 9%", "보정 중 100%"));
        assert!(!same("보정 중 9%", "보정 끝"));
        assert!(!same("a1b", "ab"));
    }
}
