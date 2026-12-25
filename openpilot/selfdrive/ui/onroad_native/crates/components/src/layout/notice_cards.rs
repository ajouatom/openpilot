//! 알림 카드가 놓이는 자리와 움직임. 경고와 자동 방향지시등 안내가 같은 카드를 쓴다.
//!
//! 큰 자리는 맨 위 가운데이고 떠 있는 동안 상태 줄이 비킨다. 작은 자리는 상태 줄 아래이고 접힌 안내와 방향지시등 안내가 쓴다.
//! 카드는 한 번만 내려온다. 떠 있는 동안 내용이 바뀌면 판은 제자리에서 커지거나 줄고 글자는 앞의 것이 옅어진 뒤 새것이 또렷해진다.
//! 접힐 때도 옮겨 가지 않는다. 큰 카드가 옅어지고 작은 자리에서 한 줄이 또렷해진다.

use arrayvec::ArrayVec;
use model::{Alert, AlertSize, AlertStatus};
use scene::{Rect, Rgba};

use crate::motion::jumped;
use crate::safety::figures::CardFigure;
use crate::state::alert_color;
use crate::tokens::{alert, auto_signal, layout, motion, notice_card};
use crate::{Look, Phase, Ui, ease_in, ease_out, lerp, safety};

/// 바뀌는 시간에서 앞의 글자가 옅어지는 몫
const OUT: f32 = 0.35;
const LOWEST: f32 = 580.0;
/// 낮은 화면에서 작은 카드의 양옆에 시각과 당근이 놓이는 폭
const CORNER: f32 = 366.0;
/// 좁은 화면에서 글자 크기를 정할 때의 한계. 긴 말은 여기서 더 줄여 두 줄로 나눈다
const LEAST_SIZE: f32 = 40.0;

/// 무엇을 알리는 카드인지. 바뀌면 제자리에서 모양을 바꾼다.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Alert { size: AlertSize, status: AlertStatus, folded: bool },
    Signal,
}

impl Kind {
    /// 상태 줄 아래 작은 자리를 쓰는지.
    fn is_small(self) -> bool {
        matches!(self, Self::Signal | Self::Alert { folded: true, .. })
    }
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
    /// 숫자가 바뀌어도 그대로인 폭
    pub width: f32,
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
    /// 그림부터 글자 끝까지의 폭
    pub inner: f32,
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
                width: ui.steady_width(line, size, look.weight),
                size,
                weight: look.weight,
                color: look.color,
            }));
        }
        let inner = lines.iter().map(|line| line.width).fold(0.0, f32::max) + side;
        let width = inner + pad * 2.0;
        let tall = lines.iter().map(|line| line.size * t.line).sum::<f32>();
        let height = tall.max(picture) + size * t.pad_y * 2.0;
        let rect = Rect::new(spec.center_x - width / 2.0, y, width, height);
        Self { title: title.to_owned(), sub: sub.to_owned(), spec, lines, tall, picture, side, inner, rect }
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

    /// 같은 소식인지. 숫자는 보지 않는다.
    fn says(&self, kind: Kind, title: &str, sub: &str) -> bool {
        self.spec.kind == kind
            && lasting(&self.title).eq(lasting(title))
            && lasting(&self.sub).eq(lasting(sub))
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

/// 지금 카드가 놓인 모습. 바뀌는 동안에도 한 장만 그린다.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    pub area: Rect,
    /// 0 이면 화면 위 바깥, 1 이면 제자리
    pub slide: f32,
    /// 카드 전체의 진하기. 접히고 펴질 때만 옅어진다
    pub alpha: f32,
    /// 글자와 그림의 진하기
    pub ink: f32,
    /// 판의 바탕. 위험이면 1 이고 바뀌는 동안은 그 사이다
    pub danger: f32,
}

/// 바뀌기 전의 카드와 그때의 모습.
#[derive(Debug)]
struct Was {
    card: Card,
    pose: Pose,
}

/// 카드 한 장의 기억.
#[derive(Debug)]
struct Slide {
    last: Option<f64>,
    card: Option<Card>,
    on: bool,
    /// 마지막으로 띄우라고 한 순간
    seen: f64,
    /// 켜지거나 꺼진 순간
    at: f64,
    from: f32,
    k: f32,
    was: Option<Was>,
    turned: f64,
    /// 지금은 바뀌기 전의 카드를 그린다
    is_leaving: bool,
    pose: Option<Pose>,
}

impl Default for Slide {
    fn default() -> Self {
        let never = f64::NEG_INFINITY;
        Self {
            last: None,
            card: None,
            on: false,
            seen: never,
            at: never,
            from: 0.0,
            k: 0.0,
            was: None,
            turned: never,
            is_leaving: false,
            pose: None,
        }
    }
}

impl Slide {
    /// `waits`면 잠깐 끊긴 것은 그대로 둔다.
    fn follow(&mut self, ui: &Ui<'_>, want: Option<(Topic<'_>, f32)>, waits: bool) {
        let time = ui.time;
        if self.last.is_none_or(|last| jumped(time - last)) {
            let k = if want.is_some() { 1.0 } else { 0.0 };
            *self = Self { on: want.is_some(), from: k, k, ..Self::default() };
        }
        self.last = Some(time);
        let t = notice_card::get(ui.device);
        match want {
            Some((topic, y)) => self.show(ui, &topic, y),
            None if waits && ((time - self.seen) as f32) < t.hold => {}
            None if self.on => (self.on, self.at, self.from) = (false, time, self.k),
            None => {}
        }
        self.pose = self.place(time, t);
    }

    fn show(&mut self, ui: &Ui<'_>, topic: &Topic<'_>, y: f32) {
        let time = ui.time;
        if !self.on {
            (self.on, self.at, self.from) = (true, time, self.k);
        }
        self.seen = time;
        let Some(mut old) = self.card.take() else {
            self.card = Some(Card::new(ui, topic, y));
            return;
        };
        let same = old.says(topic.spec.kind, topic.title, topic.sub);
        let before = self.pose.filter(|_| !same || old.rect.y != y);
        if before.is_none() && old.holds(topic) {
            old.rect.y = y;
            self.card = Some(old);
            return;
        }
        let mut card = Card::new(ui, topic, y);
        if same && old.spec == topic.spec {
            // 숫자만 바뀌면 판은 넓어지기만 한다.
            card.rect.w = card.rect.w.max(old.rect.w);
            card.rect.x = topic.spec.center_x - card.rect.w / 2.0;
        }
        self.card = Some(card);
        if let Some(pose) = before {
            let card = match self.was.take() {
                Some(was) if self.is_leaving => was.card,
                _ => old,
            };
            (self.was, self.turned) = (Some(Was { card, pose }), time);
        }
    }

    fn place(&mut self, time: f64, t: &notice_card::Tokens) -> Option<Pose> {
        let card = self.card.as_ref()?;
        // 첫 화면부터 움직인다.
        let age = |since: f64, length: f32| (((time - since) as f32 + motion::STEP) / length).clamp(0.0, 1.0);
        self.k = if self.on {
            // 위험은 두 배 빠르게 내려온다.
            let length = if card.is_danger() { t.show / 2.0 } else { t.show };
            lerp(self.from, 1.0, ease_out(age(self.at, length)))
        } else {
            self.from * (1.0 - ease_in(age(self.at, t.hide)))
        };
        self.is_leaving = false;
        if !self.on && self.k < 0.01 {
            self.was = None;
            return None;
        }
        let danger = if card.is_danger() { 1.0 } else { 0.0 };
        let whole = Pose { area: card.rect, slide: self.k, alpha: 1.0, ink: 1.0, danger };
        let u = age(self.turned, t.turn);
        let Some(was) = self.was.as_ref().filter(|_| u < 1.0) else {
            self.was = None;
            return Some(whole);
        };
        let is_out = u < OUT;
        let seen = if is_out { 1.0 - u / OUT } else { lerp(motion::FLOOR, 1.0, (u - OUT) / (1.0 - OUT)) };
        // 위험은 첫 화면부터 다 커져 있고 글자도 또렷하다. 바탕만 물든다.
        if card.is_danger() {
            let fresh = ease_out(u).max(motion::FLOOR);
            return Some(Pose { danger: lerp(was.pose.danger, 1.0, fresh), ..whole });
        }
        if was.card.spec.kind.is_small() != card.spec.kind.is_small() {
            self.is_leaving = is_out;
            return Some(match is_out {
                true => Pose { slide: self.k, alpha: was.pose.alpha * seen, ..was.pose },
                false => Pose { alpha: seen, ..whole },
            });
        }
        let fresh = ease_out(u);
        // 커질 때는 판이 먼저 커지고, 줄 때는 글자가 옅어진 뒤에 준다.
        let size =
            |from: f32, to: f32| lerp(from, to, if to < from { u * u * (3.0 - 2.0 * u) } else { fresh });
        let (from, to) = (was.pose.area, card.rect);
        let (w, h) = (size(from.w, to.w), size(from.h, to.h));
        let x = lerp(from.center().x, to.center().x, fresh) - w / 2.0;
        let area = Rect::new(x, lerp(from.y, to.y, fresh), w, h);
        let turning = Pose { area, danger: lerp(was.pose.danger, danger, fresh), ..whole };
        if was.card.says(card.spec.kind, &card.title, &card.sub) {
            return Some(turning);
        }
        self.is_leaving = is_out;
        // 같은 자리에서는 다 꺼지기 전에 갈아 끼운다. 판이 비면 깜박인 것처럼 보인다.
        let ink = if is_out { was.pose.ink * lerp(motion::FLOOR, 1.0, seen) } else { seen };
        Some(Pose { ink, ..turning })
    }

    fn shown(&self) -> Option<(&Card, &Pose)> {
        let card = match &self.was {
            Some(was) if self.is_leaving => Some(&was.card),
            _ => self.card.as_ref(),
        };
        card.zip(self.pose.as_ref())
    }
}

/// 잠깐 끊긴 경고. 그동안은 앞의 것을 그대로 쓴다.
#[derive(Debug, Default)]
struct Held {
    alert: Option<Alert>,
    seen: f64,
}

impl Held {
    fn follow(&mut self, ui: &Ui<'_>, alert: Option<&Alert>) -> Option<&Alert> {
        if let Some(alert) = alert {
            self.seen = ui.time;
            if self.alert.as_ref() != Some(alert) {
                self.alert = Some(alert.clone());
            }
        } else if !(0.0..notice_card::get(ui.device).hold).contains(&((ui.time - self.seen) as f32)) {
            self.alert = None;
        }
        self.alert.as_ref()
    }
}

/// 오래 가는 안내를 접는 기억. 주의와 위험은 접지 않는다.
#[derive(Debug, Default)]
struct Fold {
    words: Option<String>,
    since: f64,
    /// 마지막으로 본 순간. 다른 경고에 잠깐 밀렸다가 돌아온 안내는 이어진 것으로 본다
    seen: f64,
}

impl Fold {
    fn follow(&mut self, ui: &Ui<'_>, words: Option<&str>) -> bool {
        let Some(words) = words else { return false };
        let (time, t) = (ui.time, notice_card::get(ui.device));
        let known = self.words.as_ref().is_some_and(|held| lasting(held).eq(lasting(words)))
            && (-0.02..t.remember).contains(&((time - self.seen) as f32));
        if !known {
            (self.words, self.since) = (Some(words.to_owned()), time);
        }
        self.seen = time;
        (time - self.since) as f32 > t.fold
    }
}

/// 알림 카드들의 기억.
#[derive(Debug, Default)]
pub struct NoticeMemory {
    alert: Slide,
    signal: Slide,
    held: Held,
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
    /// 전체 화면 경고인지
    pub is_full: bool,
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
        let spoken = memory.held.follow(ui, spoken);
        let lasts = |alert: &&Alert| alert.status == AlertStatus::Normal && alert.system.is_none();
        let folded = memory.fold.follow(ui, spoken.filter(lasts).map(|alert| alert.text1.as_str()));
        let is_above = spoken.is_some() && !folded;
        let signal = safety::auto_signal::resolve(ui);

        // 작은 카드는 상태 줄 바로 아래다. 낮은 화면에서는 상태 줄이 없어 맨 위로 올라간다.
        let slot = if ui.is_low() { ui.rows_end() } else { t.slot };

        // C4 는 좁아서 작은 자리에 하나만 둔다. 큰 카드가 먼저고, 접힌 안내는 방향지시등 안내에 자리를 내준다.
        let wide = ui.is_c3();
        let first = spoken.filter(|_| wide || is_above || signal.is_none()).map(|alert| {
            let y = match (folded, alert.size) {
                (true, _) => slot,
                (false, AlertSize::Full) => t.full_top,
                (false, _) => t.top,
            };
            (alert_topic(ui, alert, folded), clear(y))
        });
        memory.alert.follow(ui, first, false);
        let rect = |slide: &Slide| slide.card.as_ref().filter(|_| slide.on).map(|card| card.rect);
        let alert_rect = rect(&memory.alert);

        let full = spoken.filter(|alert| is_above && alert.size == AlertSize::Full);
        // 작은 화면에서는 가장 큰 경고만 남긴다. 둘이면 속도까지 내려온다.
        let has_place = (wide || !is_above) && !(ui.is_tight() && full.is_some());
        let second = signal.filter(|_| has_place).map(|notice| {
            let y = alert_rect.map_or_else(|| clear(slot), |rect| rect.bottom() + t.gap);
            (signal_topic(ui, &notice), y)
        });
        memory.signal.follow(ui, second, alert_rect.is_none());
        let signal_rect = rect(&memory.signal);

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
            is_full: full.is_some(),
            above: memory.above.follow(ui, is_above).k,
            full: whole.k,
            frame: whole.presence(),
            frame_color: memory.frame_color,
            deep: memory.deep.follow(ui, is_deep).k,
            small_half: small.into_iter().flatten().map(|rect| rect.w / 2.0).fold(0.0, f32::max),
            end: rects.iter().map(Rect::bottom).fold(ui.rows_end(), f32::max).min(LOWEST),
            rects,
        }
    }

    /// 작은 자리를 쓰는 카드가 있는지.
    pub fn is_small(&self) -> bool {
        self.small_half > 0.0
    }
}

/// 카드가 넓어지는 한계와 가운데. C3 에서는 사이드바가 열리거나 화면이 작으면 그만큼 좁아진다.
fn place(ui: &Ui<'_>, width: f32, center_x: f32, is_small: bool) -> (f32, f32) {
    if !ui.is_c3() {
        return (width, center_x);
    }
    let side = if is_small && ui.is_low() { CORNER } else { layout::c3::PAD_X };
    let narrowed = ui.room.width - ui.width();
    ((width - narrowed).min(ui.width() - side * 2.0), ui.across(center_x) - narrowed / 2.0)
}

/// 화면이 작으면 카드가 속도까지 내려오지 않게 글자를 줄인다. 기기에서는 그대로다.
fn fitted(ui: &Ui<'_>, size: f32) -> f32 {
    if !ui.is_tight() {
        return size;
    }
    let share = (ui.width() / layout::c3::WIDTH * 1.2).min(ui.height() / layout::c3::HEIGHT).min(1.0);
    (size * share).max(LEAST_SIZE.min(size))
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
    let (width, center_x) = place(ui, width, center_x, folded);
    let spec = Spec {
        kind: Kind::Alert { size: shown.size, status: shown.status, folded },
        size: fitted(ui, size),
        sub_size: fitted(ui, if is_full { a.full_sub_size } else { a.sub_size }),
        width,
        center_x,
        figure: Some(safety::alert::figure(shown)),
        color: if shown.status == AlertStatus::UserPrompt { a.caution } else { a.info },
        sub_color: a.sub,
        is_danger: shown.status == AlertStatus::Critical,
    };
    Topic { title, sub, spec }
}

fn signal_topic<'t>(ui: &Ui<'_>, notice: &safety::auto_signal::Notice<'t>) -> Topic<'t> {
    let (t, a) = (notice_card::get(ui.device), auto_signal::get(ui.device));
    let (width, center_x) = place(ui, t.slot_width, t.slot_x, true);
    let spec = Spec {
        kind: Kind::Signal,
        size: fitted(ui, a.size),
        sub_size: fitted(ui, a.sub_size),
        width,
        center_x,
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
    use crate::Room;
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
                                width <= w - card.side - card.spec.size * 0.9,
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

    const LONG: [&str; 2] =
        ["Calibration Invalid: Remount Device & Recalibrate", "Remount Device (Pitch: -12.3°, Yaw: 10.4°)"];

    fn said(cards: &[&Card]) -> String {
        cards.iter().flat_map(|card| &card.lines).map(|line| line.text.replace(' ', "")).collect()
    }

    /// 왼쪽 아래 속도가 시작하는 높이.
    fn speed_top(room: Room) -> f32 {
        let (block, speed) = (crate::tokens::speed_block::C3, crate::tokens::speed::C3);
        room.height - layout::c3::SPEED_BOTTOM - block.row - speed.size * block.cap
    }

    /// 작은 화면에서도 가장 큰 경고가 끝까지 적히고 왼쪽 아래 속도에 닿지 않는다.
    #[test]
    fn a_big_alert_leaves_the_speed_in_a_small_room() {
        let (fonts, now) = (fonts(), UiSnapshot::default());
        let long = alert(LONG[0], LONG[1], AlertSize::Full, AlertStatus::Critical);
        for (width, height) in [(1240.0, 620.0), (1300.0, 650.0), (1300.0, 2333.0), (2133.0, 1000.0)] {
            let room = Room { width, height };
            let ui = ui(&now, Device::C3, 0.0, &fonts).within(room);
            let card = Card::new(&ui, &alert_topic(&ui, &long, false), notice_card::C3.full_top);
            assert_eq!(said(&[&card]), LONG.concat().replace(' ', ""));
            assert!(card.rect.x > 8.0 && card.rect.right() < width - 8.0, "{:?}", card.rect);
            assert!(card.rect.bottom() < speed_top(room), "{width} {height} {:?}", card.rect);
        }
    }

    /// 낮은 화면의 작은 카드는 시각과 당근 사이에, 큰 카드와 함께 떠도 속도 위에 놓인다.
    #[test]
    fn small_cards_fit_in_a_low_room() {
        let fonts = fonts();
        let room = Room { width: 1240.0, height: 620.0 };
        let notice = "우 · ATC 차선변경 · 점등 확인 · 주변을 확인하세요";
        let shown = |now: &UiSnapshot, folded: bool| {
            let mut memory = NoticeMemory::default();
            let mut cards = None;
            for step in 0..if folded { 200 } else { 20 } {
                let ui = ui(now, Device::C3, 10.0 + f64::from(step) * 0.05, &fonts).within(room);
                cards = Some(NoticeCards::new(&ui, &mut memory));
            }
            let all: Vec<_> = [memory.alert(), memory.signal()]
                .into_iter()
                .flatten()
                .map(|(card, _)| card.clone())
                .collect();
            for line in all.iter().flat_map(|card| &card.lines) {
                assert!(line.size >= 30.0, "{} {}", line.text, line.size);
            }
            (cards.unwrap(), said(&all.iter().collect::<Vec<_>>()))
        };
        let squeezed = |text: &str| text.replace(' ', "");

        let (cards, words) = shown(&saying(alert(LONG[0], "", AlertSize::Mid, AlertStatus::Normal)), true);
        assert!(!cards.is_above && cards.small_half <= room.width / 2.0 - CORNER);
        assert_eq!(words, squeezed(LONG[0]));

        let mut signal = UiSnapshot::default();
        signal.navigation.indicator = Some(Indicator { text1: notice.into(), ..Indicator::default() });
        let (cards, only_signal) = shown(&signal, false);
        assert!(cards.small_half <= room.width / 2.0 - CORNER);
        assert!(cards.end < speed_top(room) - 100.0, "신호등이 그 아래에 놓인다. {}", cards.end);
        assert!(!only_signal.is_empty() && !only_signal.contains('…'));

        for text2 in ["", LONG[1]] {
            let mut both = signal.clone();
            both.drive.alert = Some(alert(LONG[0], text2, AlertSize::Mid, AlertStatus::UserPrompt));
            let (cards, words) = shown(&both, false);
            assert_eq!(words, squeezed(LONG[0]) + &squeezed(text2) + &only_signal);
            assert!(cards.rects.len() == 2 && !cards.rects[0].overlaps(&cards.rects[1]));
            assert!(cards.rects[1].bottom() < speed_top(room), "{:?}", cards.rects);
        }
    }

    #[test]
    fn a_card_comes_down_and_goes_up() {
        let mut bench = Bench::new(Device::C3);
        let now = saying(alert("핸들을 잡으세요", "", AlertSize::Mid, AlertStatus::UserPrompt));
        bench.next(&now);
        let mut slide = bench.pose().unwrap().slide;
        assert!((0.2..0.5).contains(&slide));
        for _ in 0..7 {
            bench.next(&now);
            let next = bench.pose().unwrap().slide;
            assert!((slide..slide + 0.3).contains(&next), "{slide} {next}");
            slide = next;
        }
        let cards = bench.next(&now);
        assert_eq!((bench.pose().unwrap().slide, cards.above, cards.full), (1.0, 1.0, 0.0));
        let gone = UiSnapshot::default();
        bench.after(&gone, 0.6);
        assert!(bench.next(&gone).above < 1.0 && bench.pose().unwrap().slide < 1.0);
        assert_eq!((bench.after(&gone, 0.4).above, bench.pose()), (0.0, None));
        bench.next(&now);
        assert!(bench.pose().unwrap().slide < 0.5);
    }

    #[test]
    fn a_short_break_does_not_bring_the_card_down_again() {
        let mut bench = Bench::new(Device::C3);
        let now = saying(alert("핸들을 잡으세요", "", AlertSize::Mid, AlertStatus::UserPrompt));
        bench.after(&now, 1.0);
        let still = bench.pose();
        for _ in 0..3 {
            for i in 0..12 {
                let gone = UiSnapshot::default();
                let cards = bench.next(if i < 8 { &gone } else { &now });
                assert!(cards.is_above && bench.pose() == still);
            }
        }
    }

    #[test]
    fn a_rising_alert_grows_in_place() {
        let mut bench = Bench::new(Device::C3);
        let say = |size, status| saying(alert("핸들을 잡으세요", "조향이 불안정합니다", size, status));
        bench.after(&say(AlertSize::Mid, AlertStatus::UserPrompt), 0.5);
        let before = bench.pose().unwrap();
        let cards = bench.next(&say(AlertSize::Full, AlertStatus::Critical));
        let first = bench.pose().unwrap();
        assert_eq!((first.slide, first.ink, first.alpha), (1.0, 1.0, 1.0));
        assert!((motion::FLOOR..1.0).contains(&first.danger));
        assert_eq!(first.area, bench.memory.alert().unwrap().0.rect, "글자가 판 밖으로 나가지 않는다");
        assert!(first.area.w > before.area.w && cards.frame == motion::FLOOR);
        bench.after(&say(AlertSize::Full, AlertStatus::Critical), 0.3);
        let (card, pose) = bench.memory.alert().unwrap();
        assert!(card.is_danger() && pose.danger == 1.0 && (pose.area.w - card.rect.w).abs() < 0.01);
    }

    #[test]
    fn new_words_take_over_without_moving_the_card() {
        let mut bench = Bench::new(Device::C3);
        let say =
            |text1: &str, text2: &str| saying(alert(text1, text2, AlertSize::Mid, AlertStatus::UserPrompt));
        let (short, long) =
            (say("핸들을 잡으세요", ""), say("전방을 주시하세요", "차선이 보이지 않아 곧 꺼집니다"));
        bench.after(&short, 0.5);
        for (now, words) in [(&long, "핸들을 잡으세요"), (&short, "전방을 주시하세요")] {
            let (mut title, mut widths) = (Vec::new(), vec![bench.pose().unwrap().area.w]);
            for _ in 0..7 {
                bench.next(now);
                let (card, pose) = bench.memory.alert().unwrap();
                assert_eq!((pose.slide, pose.alpha, pose.area.y), (1.0, 1.0, card.rect.y));
                title.push(card.title.clone());
                widths.push(pose.area.w);
            }
            assert_eq!((title[0].as_str(), bench.pose().unwrap().ink), (words, 1.0));
            assert_ne!(title[6], words);
            assert!(widths.is_sorted() || widths.iter().rev().is_sorted(), "{widths:?}");
        }
    }

    #[test]
    fn a_changing_number_keeps_the_plate() {
        let mut bench = Bench::new(Device::C3);
        let say =
            |percent| saying(alert(&format!("보정 중: {percent}%"), "", AlertSize::Mid, AlertStatus::Normal));
        bench.after(&say(10), 0.5);
        let still = bench.pose().unwrap();
        for percent in [11, 47, 71, 9, 88] {
            bench.next(&say(percent));
            let pose = bench.pose().unwrap();
            assert!((pose.area.w - still.area.w).abs() < 2.0, "{percent} {pose:?} {still:?}");
            assert_eq!((pose.slide, pose.ink), (1.0, 1.0));
        }
    }

    #[test]
    fn only_a_long_plain_notice_folds() {
        let say = |text: &str, status| saying(alert(text, "아래 줄", AlertSize::Mid, status));
        for device in [Device::C3, Device::C4] {
            let mut bench = Bench::new(device);
            for percent in 1..=5 {
                let cards = bench.after(&say(&format!("보정 중 {percent}%"), AlertStatus::Normal), 1.5);
                assert!(cards.is_above, "숫자만 바뀌어도 접히기 전까지는 큰 카드다");
            }
            let (calm, urgent) =
                (say("보정 중 6%", AlertStatus::Normal), say("핸들을 잡으세요", AlertStatus::UserPrompt));
            let big = bench.pose().unwrap().area;
            let mut cards = bench.next(&calm);
            while cards.is_above {
                assert_eq!(bench.pose().unwrap().area, big);
                cards = bench.next(&calm);
            }
            // 큰 자리에서 옅어지고 작은 자리에서 또렷해질 뿐 그 사이를 지나지 않는다.
            let small = cards.rects[0];
            for _ in 0..7 {
                let area = bench.pose().unwrap().area;
                assert!(area == big || area == small, "{device:?} {area:?}");
                cards = bench.next(&calm);
            }
            assert!(cards.is_small() && bench.pose().unwrap().alpha == 1.0, "{device:?}");
            assert_eq!(bench.memory.alert().unwrap().0.lines.len(), 1);
            assert!(bench.after(&urgent, 6.0).is_above, "{device:?}");
            assert!(!bench.next(&calm).is_above, "밀렸다 돌아온 안내는 접힌 채다");
        }
    }

    #[test]
    fn a_system_alert_never_folds() {
        let mut bench = Bench::new(Device::C3);
        let pending = Alert { system: Some(SystemAlert::StartupPending), ..Alert::default() };
        assert!(bench.after(&saying(pending), 12.0).is_above);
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
