//! 왼쪽 아래 속도 묶음. 현재속도·설정속도·속도 이유·기어·차간·DM 의 자리를 한 번에 정한다.
//!
//! C3 는 현재속도, 그 오른쪽에 이유와 작은 설정속도를 위아래로, 그 옆에 세로 차간 막대 / 기어·주행모드·DM 순서다.
//! C4 는 설정속도와 이유 / 현재속도 / 기어·주행모드·눕힌 차간 막대 순서다.

use core::fmt::Write;

use arrayvec::ArrayVec;
use model::MonitorState;
use scene::Rect;

use super::{Placed, Row, row};
use crate::tokens::font::weight;
use crate::tokens::{self, driver_monitor, gap_bar, layout, speed_block, speed_reason};
use crate::{Latch, Ui, drive, round, safety, state};

/// 현재속도 자리를 몇 칸으로 둘지의 기억.
#[derive(Clone, Copy, Debug, Default)]
pub struct SpeedMemory {
    three_digits: Latch,
}

/// 차간 막대 자리.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GapPlace {
    pub rect: Rect,
    pub vertical: bool,
}

/// DM 눈과 글자 자리.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MonitorPlace {
    pub state: MonitorState,
    pub x: f32,
    pub y: f32,
    pub radius: f32,
    pub w: f32,
}

#[derive(Clone, Debug, PartialEq)]
pub struct SpeedBlock {
    pub speed: Placed,
    pub set_speed: Placed,
    /// 설정속도 값이 있는지. 없으면 `--`
    pub is_set: bool,
    pub reason: Option<Placed>,
    /// C4 에서 작은 알림 카드가 이유의 자리를 쓰는 중
    pub is_reason_covered: bool,
    pub gear: Placed,
    pub mode: Placed,
    pub gap: Option<GapPlace>,
    pub monitor: Option<MonitorPlace>,
    /// 현재속도 자리로 비워 둔 칸 수
    pub slots: u8,
}

/// 칸보다 넓은 글자의 줄인 크기. 2px 단위라 숫자가 바뀔 때마다 글자를 새로 굽지 않는다.
fn fitted(size: f32, width: f32, column: f32) -> f32 {
    if width > column { (size * column / width / 2.0).floor() * 2.0 } else { size }
}

/// 좁은 화면에서 두 자리 설정속도에 비워 둘 칸 수. 속도 이유까지 들어간다
const SHORT_COLUMN: f32 = 2.25;

/// 설정속도와 이유가 함께 쓰는 칸의 폭. 좁은 화면에서는 세 자리만 비운다.
fn side_digits(ui: &Ui<'_>) -> f32 {
    if ui.is_tight() { 3.0 } else { speed_block::c3::SIDE_DIGITS }
}

/// 반올림한 속도.
fn whole(speed: f32) -> Row {
    let mut out = Row::new();
    let _ = write!(out, "{}", round(speed));
    out
}

impl SpeedBlock {
    /// `has_card`는 작은 알림 카드가 떠 있는지다.
    pub fn new(ui: &Ui<'_>, memory: &mut SpeedMemory, has_card: bool) -> Self {
        let block = speed_block::get(ui.device);
        let speed_t = tokens::speed::get(ui.device);
        let cap = |size: f32| size * block.cap;
        let (x, baseline) = match ui.is_c3() {
            true => (layout::c3::PAD_X, ui.foot() - layout::c3::BOTTOM),
            false => (speed_block::c4::X, ui.height() - speed_block::c4::BOTTOM),
        };
        let speed_y = baseline - block.row;

        let speed = ui.speed(ui.now.car.speed_kph);
        // 100 근처에서 칸 수가 오락가락하지 않게 99.5 에 넓히고 94.5 아래에서 좁힌다.
        let slots = if memory.three_digits.follow(speed >= 99.5, speed < 94.5) { 3 } else { 2 };
        let size = if !ui.is_c3() && slots == 3 { tokens::speed::c4::SIZE_WIDE } else { speed_t.size };
        let digits = |text: &str, size: f32| text.len() as f32 * ui.digit_width(size, weight::VALUE);
        let text = whole(speed);
        let speed = Placed { x, y: speed_y, size, w: digits(&text, size), text, color: speed_t.color };

        let set_t = tokens::set_speed::get(ui.device);
        let known = state::set_speed(ui.now);
        let text = known.map_or_else(|| row(["--"]), |kph| whole(ui.speed(kph)));
        let color = if known.is_some() { ui.drive.color() } else { set_t.off };
        let (set_x, set_y) = match ui.is_c3() {
            true => {
                let speed_w = f32::from(slots) * ui.digit_width(speed_t.size, weight::VALUE);
                (x + speed_w + speed_block::c3::SIDE, speed_y)
            }
            false => (x, speed_y - cap(speed_block::c4::LIFT_BASE) - speed_block::c4::LIFT),
        };
        // 폭을 정해 두어 글자가 바뀌어도 옆의 막대가 밀리지 않는다.
        let is_short = ui.is_tight() && text.len() < 3;
        let column = if is_short { SHORT_COLUMN } else { side_digits(ui) };
        let column = column * ui.digit_width(set_t.size, weight::VALUE);
        let set_speed =
            Placed { x: set_x, y: set_y, size: set_t.size, w: digits(&text, set_t.size), text, color };

        // C4 는 좁아서 작은 카드가 뜨는 동안 이유가 자리를 내준다.
        let is_reason_covered = has_card && !ui.is_c3();
        let reason = if is_reason_covered { None } else { Self::reason(ui, &set_speed, column) };
        let mode_t = tokens::drive_mode::get(ui.device);
        let gear = match ui.now.car.gear.as_str() {
            "" => "D",
            gear => gear,
        };
        let gear = Placed {
            text: row([gear]),
            color: mode_t.gear,
            x,
            y: baseline,
            size: mode_t.size,
            w: ui.text_width(gear, mode_t.size, weight::VALUE),
        };
        let gap_t = gap_bar::get(ui.device);
        let (text, color) = drive::drive_mode::resolve(ui);
        let mode = Placed {
            x: gear.right() + mode_t.gap,
            y: baseline,
            size: mode_t.size,
            w: ui.text_width(text, mode_t.size, weight::TEXT),
            text: row([text]),
            color,
        };

        let row_end = mode.right();
        let row_middle = baseline - cap(mode_t.size) / 2.0;
        let gap = ui.now.car.gap.is_some().then(|| match ui.is_c3() {
            true => {
                let height = cap(speed_t.size);
                let x = set_x + column + gap_t.offset;
                GapPlace { rect: Rect::new(x, speed_y - height, gap_t.width, height), vertical: true }
            }
            false => {
                let count = gap_t.count as f32;
                let (width, height) =
                    (gap_t.width * count + gap_bar::c4::GAP * (count - 1.0), gap_bar::c4::HEIGHT);
                let rect = Rect::new(row_end + gap_t.offset, row_middle - height / 2.0, width, height);
                GapPlace { rect, vertical: false }
            }
        });
        let monitor = Self::monitor(ui, row_end, row_middle);
        let is_set = known.is_some();
        Self { speed, set_speed, is_set, reason, is_reason_covered, gear, mode, gap, monitor, slots }
    }

    fn reason(ui: &Ui<'_>, set_speed: &Placed, column: f32) -> Option<Placed> {
        let t = tokens::speed_reason::get(ui.device);
        let (text, color) = drive::speed_reason::resolve(ui)?;
        let w = ui.text_width(&text, t.size, weight::TEXT);
        if !ui.is_c3() {
            let x = set_speed.right() + speed_reason::c4::GAP;
            return Some(Placed { x, y: set_speed.y, size: t.size, w, text, color });
        }
        let size = fitted(t.size, w, column);
        let y = set_speed.y - set_speed.size * speed_block::C3.cap - speed_block::c3::STACK;
        Some(Placed { x: set_speed.x, y, size, w: w * size / t.size, text, color })
    }

    /// C3 에서만 이 줄에 선다.
    fn monitor(ui: &Ui<'_>, row_end: f32, row_middle: f32) -> Option<MonitorPlace> {
        let state = ui.now.monitor.state;
        if !ui.is_c3() {
            return None;
        }
        let radius = driver_monitor::get(ui.device).radius;
        let word =
            ui.text_width(safety::driver_monitor::word(state), driver_monitor::c3::WORD_SIZE, weight::TEXT);
        Some(MonitorPlace {
            state,
            x: row_end + driver_monitor::c3::GAP + radius,
            y: row_middle,
            radius,
            w: radius * 2.0 + driver_monitor::c3::WORD_GAP + word,
        })
    }

    /// C3 에서 속도·설정속도·차간 막대가 값과 상관없이 쓰는 자리.
    pub(crate) fn reserved(&self, ui: &Ui<'_>) -> Rect {
        let digit = |size: f32| ui.digit_width(size, weight::VALUE);
        let (set, gap) = (side_digits(ui) * digit(tokens::set_speed::C3.size), gap_bar::C3);
        let width = 3.0 * digit(tokens::speed::C3.size)
            + speed_block::c3::SIDE
            + set
            + gap.offset
            + gap.width
            + gap.grow;
        let height = self.speed.size * speed_block::C3.cap;
        Rect::new(self.speed.x, self.speed.y - height, width, height)
    }

    /// C3 에서 속도·설정속도·차간 막대가 지금 쓰는 자리.
    pub(crate) fn words(&self, ui: &Ui<'_>) -> Rect {
        let reserved = self.reserved(ui);
        let gap = self.gap.map_or(0.0, |gap| gap.rect.right() + gap_bar::C3.grow);
        let reason = self.reason.as_ref().map_or(0.0, |reason| reason.right());
        let right = self.set_speed.right().max(gap).max(reason);
        Rect { w: right - reserved.x, ..reserved }
    }

    /// 도로 그림을 덜어낼 자리.
    pub fn areas(&self, ui: &Ui<'_>) -> ArrayVec<Rect, 7> {
        let cap = speed_block::get(ui.device).cap;
        let pad = tokens::road_layer::get(ui.device).text_pad;
        let words = [
            Some(&self.speed),
            Some(&self.set_speed),
            self.reason.as_ref(),
            Some(&self.gear),
            Some(&self.mode),
        ];
        let words =
            words.into_iter().flatten().map(|w| Rect::new(w.x, w.y - w.size * cap, w.w, w.size * cap));
        let gap = self.gap.map(|gap| gap.rect);
        let monitor = self.monitor.map(|m| Rect::new(m.x - m.radius, m.y - m.radius, m.w, m.radius * 2.0));
        words.chain(gap).chain(monitor).map(|rect| rect.grown(pad)).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, UiSnapshot};

    #[test]
    fn speed_slots_do_not_flicker_around_a_hundred() {
        let fonts = fonts();
        let mut memory = SpeedMemory::default();
        let mut slots = |speed_kph| {
            let mut now = UiSnapshot::default();
            now.car.speed_kph = speed_kph;
            SpeedBlock::new(&ui(&now, Device::C3, 0.0, &fonts), &mut memory, false).slots
        };
        assert_eq!([98.0, 100.0, 97.0, 94.0, 98.0].map(&mut slots), [2, 3, 3, 2, 2]);
    }

    #[test]
    fn the_gap_bar_does_not_move_with_the_speed() {
        let fonts = fonts();
        let place = |speed_kph| {
            let mut now = UiSnapshot::default();
            now.car.speed_kph = speed_kph;
            now.car.gap = Some(2);
            SpeedBlock::new(&ui(&now, Device::C3, 0.0, &fonts), &mut SpeedMemory::default(), false)
                .gap
                .unwrap()
                .rect
                .x
        };
        assert_eq!(place(8.0), place(88.0));
        assert!(place(120.0) > place(88.0));
    }

    /// C3 는 현재속도 오른쪽에 작은 설정속도를, 그 바로 위에 이유를 붙이고 옆에 차간 막대를 세운다.
    #[test]
    fn the_set_speed_stands_beside_the_speed_on_c3() {
        let fonts = fonts();
        let block = |device, set_speed_kph, reason| {
            let mut now = UiSnapshot::default();
            (now.drive.started, now.drive.engaged) = (true, true);
            now.car.gap = Some(2);
            now.car.set_speed_kph = Some(set_speed_kph);
            now.navigation.curve_speed_kph = reason;
            SpeedBlock::new(&ui(&now, device, 0.0, &fonts), &mut SpeedMemory::default(), false)
        };
        let (two, three) = (block(Device::C3, 80.0, None), block(Device::C3, 110.0, Some(40.0)));
        let bar = three.gap.unwrap().rect;
        assert_eq!(two.gap.unwrap().rect, bar, "숫자가 늘어도 막대는 그대로");
        assert!(three.set_speed.x > three.speed.right() && three.set_speed.right() < bar.x);
        assert_eq!(three.set_speed.y, three.speed.y);
        let reason = three.reason.unwrap();
        assert!(reason.x == three.set_speed.x && reason.y < three.set_speed.y && reason.right() < bar.x);
        assert!(three.mode.y > three.speed.y && three.mode.y == three.gear.y);
        let small = block(Device::C4, 80.0, None);
        assert!(small.set_speed.y < small.speed.y && small.set_speed.x == small.speed.x);
    }

    #[test]
    fn a_long_reason_stays_in_its_column() {
        for width in [10.0, 200.0, 201.0, 300.0, 420.0] {
            let size = fitted(44.0, width, 200.0);
            assert!(width * size / 44.0 <= 200.0 && size % 2.0 == 0.0, "{width} {size}");
        }
    }
}
