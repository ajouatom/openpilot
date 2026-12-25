//! 왼쪽 아래 속도 묶음. 현재속도·설정속도·속도 이유·기어·차간·DM 의 자리를 한 번에 정한다.
//!
//! C3 는 설정속도와 이유 / 현재속도와 세로 차간 막대, 그 옆 위쪽에 주행모드 / 기어·DM 순서다.
//! C4 는 설정속도와 이유 / 현재속도 / 기어·주행모드·눕힌 차간 막대 순서다.

use core::fmt::Write;

use arrayvec::ArrayVec;
use model::MonitorState;
use scene::Rect;

use super::{Placed, Row, row};
use crate::tokens::font::weight;
use crate::tokens::{self, driver_monitor, gap_bar, layout, speed_block};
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
    pub gear: Placed,
    pub mode: Placed,
    pub gap: Option<GapPlace>,
    pub monitor: Option<MonitorPlace>,
    /// 현재속도 자리로 비워 둔 칸 수
    pub slots: u8,
}

/// 반올림한 속도.
fn whole(speed: f32) -> Row {
    let mut out = Row::new();
    let _ = write!(out, "{}", round(speed));
    out
}

impl SpeedBlock {
    pub fn new(ui: &Ui<'_>, memory: &mut SpeedMemory) -> Self {
        let block = speed_block::get(ui.device);
        let speed_t = tokens::speed::get(ui.device);
        let cap = |size: f32| size * block.cap;
        let (x, baseline, lift_base) = match ui.is_c3() {
            true => (layout::c3::PAD_X, ui.height() - layout::c3::SPEED_BOTTOM, speed_t.size),
            false => (speed_block::c4::X, ui.height() - speed_block::c4::BOTTOM, speed_block::c4::LIFT_BASE),
        };
        let speed_y = baseline - block.row;
        let set_y = speed_y - cap(lift_base) - block.lift;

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
        let set_speed = Placed { x, y: set_y, size: set_t.size, w: digits(&text, set_t.size), text, color };

        let reason = Self::reason(ui, &set_speed);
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
        // 현재속도 바로 오른쪽.
        let side = x + f32::from(slots) * ui.digit_width(speed_t.size, weight::VALUE) + gap_t.offset;
        let has_gap = ui.now.car.gap.is_some();
        let (mode_x, mode_y) = if ui.is_c3() {
            let after = if has_gap { gap_t.width + mode_t.gap } else { 0.0 };
            (side + after, speed_y - cap(speed_t.size) + cap(mode_t.size))
        } else {
            (gear.right() + mode_t.gap, baseline)
        };
        let (text, color) = drive::drive_mode::resolve(ui);
        let mode = Placed {
            x: mode_x,
            y: mode_y,
            size: mode_t.size,
            w: ui.text_width(text, mode_t.size, weight::TEXT),
            text: row([text]),
            color,
        };

        let row_end = if ui.is_c3() { gear.right() } else { mode.right() };
        let row_middle = baseline - cap(mode_t.size) / 2.0;
        let gap = has_gap.then(|| match ui.is_c3() {
            true => {
                let height = cap(speed_t.size);
                GapPlace { rect: Rect::new(side, speed_y - height, gap_t.width, height), vertical: true }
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
        Self { speed, set_speed, is_set: known.is_some(), reason, gear, mode, gap, monitor, slots }
    }

    fn reason(ui: &Ui<'_>, set_speed: &Placed) -> Option<Placed> {
        // C4 는 좁아서 자동 방향지시등 안내가 뜨는 동안 이유가 자리를 내준다.
        let indicator = ui.now.navigation.indicator.as_ref();
        if !ui.is_c3() && indicator.is_some_and(|indicator| !indicator.text1.is_empty()) {
            return None;
        }
        let t = tokens::speed_reason::get(ui.device);
        let (text, color) = drive::speed_reason::resolve(ui)?;
        Some(Placed {
            x: set_speed.right() + t.gap,
            y: set_speed.y,
            size: t.size,
            w: ui.text_width(&text, t.size, weight::TEXT),
            text,
            color,
        })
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
            SpeedBlock::new(&ui(&now, Device::C3, 0.0, &fonts), &mut memory).slots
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
            SpeedBlock::new(&ui(&now, Device::C3, 0.0, &fonts), &mut SpeedMemory::default())
                .gap
                .unwrap()
                .rect
                .x
        };
        assert_eq!(place(8.0), place(88.0));
        assert!(place(120.0) > place(88.0));
    }

    /// 주행모드는 C3 에서 차간 막대 바로 옆, 현재속도의 위쪽에 맞춰 선다.
    #[test]
    fn the_mode_stands_next_to_the_gap_bar_on_c3() {
        let fonts = fonts();
        let block = |device, gap| {
            let mut now = UiSnapshot::default();
            (now.car.gap, now.car.driving_mode) = (gap, Some(model::DrivingMode::Eco));
            SpeedBlock::new(&ui(&now, device, 0.0, &fonts), &mut SpeedMemory::default())
        };
        let wide = block(Device::C3, Some(2));
        let bar = wide.gap.unwrap().rect;
        let top = wide.mode.y - wide.mode.size * speed_block::C3.cap;
        assert!(wide.mode.x > bar.right() && (top - bar.y).abs() < 0.01, "{:?} {bar:?}", wide.mode);
        assert!(wide.mode.y < wide.gear.y && wide.monitor.unwrap().x < bar.right());
        // 차간 값이 없으면 그 자리로 당긴다.
        assert_eq!(block(Device::C3, None).mode.x, bar.x);
        let small = block(Device::C4, Some(2));
        assert_eq!(small.mode.y, small.gear.y);
    }
}
