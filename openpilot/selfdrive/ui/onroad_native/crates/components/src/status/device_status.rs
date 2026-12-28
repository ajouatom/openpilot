//! SR·CPU·MEM·DISK·VOLT. 칸마다 가장 긴 값의 폭을 잡아 두어 값이 바뀌어도 밀리지 않는다.

use core::fmt::Write;

use arrayvec::{ArrayString, ArrayVec};
use model::UiSnapshot;
use scene::Painter;

use super::clock;
use crate::layout::{CarrotCorner, CompactTop, Layout};
use crate::tokens::device_status;
use crate::tokens::font::weight;
use crate::{Look, Ui, round};

type Value = ArrayString<16>;
type Slots = ArrayVec<Slot, 5>;

/// 이름과 값 한 칸.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Slot {
    pub name: &'static str,
    pub value: Value,
    /// 이 칸에 올 수 있는 가장 긴 값
    pub widest: &'static str,
    /// 살펴봐야 하는 값. 빨간 판에 적는다
    pub is_bad: bool,
}

/// 왼쪽부터 보이는 순서. 없는 값은 칸도 없다.
pub fn resolve(now: &UiSnapshot) -> Slots {
    let t = device_status::C3;
    let device = now.device.unwrap_or_default();
    let ratio = now.lateral.steer_ratio.map(|ratio| Slot {
        name: "SR",
        value: decimal(ratio, ""),
        widest: "88.8",
        is_bad: false,
    });
    let cpu = device.cpu_temp_c.map(|temp| Slot {
        name: "CPU",
        value: whole(round(temp), "°"),
        widest: "88°",
        is_bad: temp > t.cpu_limit,
    });
    let memory = device.memory_pct.map(|used| Slot {
        name: "MEM",
        value: whole(round(used), "%"),
        widest: "88%",
        is_bad: used > t.memory_limit,
    });
    // 기존 화면과 같이 남은 공간이 아니라 쓴 공간의 비율이다.
    let disk = device.free_space_pct.map(|free| Slot {
        name: "DISK",
        value: whole(100 - round(free).clamp(0, 100), "%"),
        widest: "88%",
        is_bad: free < t.disk_free,
    });
    let volt = device.voltage.map(|volt| Slot {
        name: "VOLT",
        value: decimal(volt, "V"),
        widest: "88.8V",
        is_bad: volt < t.voltage_limit,
    });
    [ratio, cpu, memory, disk, volt].into_iter().flatten().collect()
}

// 열여섯 칸이면 화면에 나올 값이 모두 들어간다. 터무니없이 큰 값은 잘린다.

fn whole(value: i32, unit: &str) -> Value {
    let mut out = Value::new();
    let _ = write!(out, "{value}{unit}");
    out
}

fn decimal(value: f32, unit: &str) -> Value {
    let mut out = Value::new();
    let _ = write!(out, "{value:.1}{unit}");
    out
}

#[derive(Debug, Default)]
pub struct DeviceStatus;

impl DeviceStatus {
    pub fn draw(&mut self, ui: &Ui<'_>, layout: &Layout, p: &mut Painter<'_>) {
        if ui.is_c3() {
            draw_wide(ui, p);
        } else {
            draw_compact(ui, layout, p);
        }
    }
}

/// 좁은 화면에 남길 칸. 중요한 것부터 고르고, 하나만 남으면 모두 뺀다.
fn pick(slots: Slots, room: f32, width: impl Fn(&Slot) -> f32) -> Slots {
    let rank = |slot: &Slot| ["CPU", "MEM", "DISK", "VOLT", "SR"].iter().position(|name| *name == slot.name);
    let taken = |last: usize| -> Slots {
        slots.iter().filter(|slot| rank(slot).is_some_and(|rank| rank <= last)).copied().collect()
    };
    let fits = |some: &Slots| some.iter().map(&width).sum::<f32>() <= room;
    let most = (0..slots.capacity()).rev().map(taken).find(fits).unwrap_or_default();
    if most.len() > 1 || most.len() == slots.len() { most } else { Slots::new() }
}

/// 당근 왼쪽에서 시작해 왼쪽으로 늘어놓는다. 사이드바가 열려 자리가 모자라면 먼 칸부터 뺀다.
fn draw_wide(ui: &Ui<'_>, p: &mut Painter<'_>) {
    if ui.now.device.is_none() || ui.now.settings.show_device_state <= 0 {
        return;
    }
    let t = device_status::C3;
    let (name_size, name_gap) = (device_status::c3::NAME_SIZE, device_status::c3::NAME_GAP);
    let mut x = CarrotCorner::new(ui).left_edge - device_status::c3::CARROT_GAP;
    let end = match clock::wide_area(ui) {
        Some(clock) if ui.is_tight() => clock.right() + t.gap,
        _ => clock::wide_end(ui),
    };
    let mut slots = resolve(ui.now);
    if ui.is_tight() {
        slots = pick(slots, x - end + t.gap, |slot| {
            let name = ui.text_width(slot.name, name_size, weight::LABEL);
            ui.number_width(slot.widest, t.size, weight::TEXT) + name_gap + name + t.gap
        });
    }
    for slot in slots.iter().rev() {
        let name = if slot.is_bad { t.value } else { t.name.alpha(t.name_alpha) };
        let value_width = ui.number_width(slot.widest, t.size, weight::TEXT);
        let name_width = ui.text_width(slot.name, name_size, weight::LABEL);
        if x - value_width - name_gap - name_width < end {
            break;
        }
        x -= value_width;
        let value = Look::text(t.size, t.value);
        if slot.is_bad {
            ui.badge(p, &slot.value, x, t.y, value);
        } else {
            ui.number(p, &slot.value, x, t.y, value);
        }
        x -= name_gap;
        ui.text(p, slot.name, x, t.y, Look::label(name_size, name).right());
        x -= name_width + t.gap;
    }
}

/// C4 첫 줄의 CPU 와 SR.
fn draw_compact(ui: &Ui<'_>, layout: &Layout, p: &mut Painter<'_>) {
    let Some(CompactTop { start, .. }) = layout.compact_top.filter(|_| ui.now.settings.show_debug_ui) else {
        return;
    };
    let t = device_status::C4;
    let temp = ui.now.device.and_then(|device| device.cpu_temp_c);
    let cpu = with_name("CPU ", temp.map(|temp| whole(round(temp), "")), "--");
    let look = Look::text(t.size, t.value);
    let width = match temp.is_some_and(|temp| temp > t.cpu_limit) {
        true => ui.badge(p, &cpu, start, t.y, look),
        false => ui.text(p, &cpu, start, t.y, look),
    };
    let ratio = with_name("SR ", ui.now.lateral.steer_ratio.map(|ratio| decimal(ratio, "")), "--.-");
    let x = start + width.max(device_status::c4::MIN_CPU) + t.gap;
    ui.text(p, &ratio, x, t.y, look);
}

fn with_name(name: &str, value: Option<Value>, unknown: &str) -> ArrayString<24> {
    let mut out = ArrayString::new();
    out.push_str(name);
    out.push_str(value.as_deref().unwrap_or(unknown));
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use model::DeviceStatus as Values;

    fn slots(device: Values) -> Vec<(&'static str, String, bool)> {
        let mut now = UiSnapshot { device: Some(device), ..UiSnapshot::default() };
        now.lateral.steer_ratio = Some(15.24);
        resolve(&now).iter().map(|slot| (slot.name, slot.value.to_string(), slot.is_bad)).collect()
    }

    #[test]
    fn values_at_the_limit_are_still_fine() {
        let shown = slots(Values {
            cpu_temp_c: Some(80.0),
            memory_pct: Some(85.0),
            free_space_pct: Some(15.0),
            voltage: Some(11.8),
        });
        let expected = [("SR", "15.2"), ("CPU", "80°"), ("MEM", "85%"), ("DISK", "85%"), ("VOLT", "11.8V")];
        assert_eq!(shown, expected.map(|(name, value)| (name, value.to_owned(), false)));
    }

    #[test]
    fn a_narrow_row_keeps_the_cpu_first_and_never_a_single_value() {
        let mut now = UiSnapshot { device: Some(Values::default()), ..UiSnapshot::default() };
        now.lateral.steer_ratio = Some(15.0);
        now.device = Some(Values {
            cpu_temp_c: Some(60.0),
            memory_pct: Some(50.0),
            free_space_pct: Some(50.0),
            voltage: Some(13.0),
        });
        let names = |room: f32| -> Vec<_> {
            pick(resolve(&now), room, |_| 100.0).iter().map(|slot| slot.name).collect()
        };
        assert_eq!(names(500.0), ["SR", "CPU", "MEM", "DISK", "VOLT"]);
        assert_eq!(names(420.0), ["CPU", "MEM", "DISK", "VOLT"]);
        assert_eq!(names(200.0), ["CPU", "MEM"]);
        assert!(names(199.0).is_empty());
    }

    #[test]
    fn values_past_the_limit_are_bad_and_unknown_ones_are_left_out() {
        let shown = slots(Values {
            cpu_temp_c: Some(80.6),
            memory_pct: None,
            free_space_pct: Some(4.4),
            voltage: Some(11.7),
        });
        let expected = [("SR", "15.2", false), ("CPU", "81°", true), ("DISK", "96%", true)];
        assert_eq!(shown[..3], expected.map(|(name, value, bad)| (name, value.to_owned(), bad)));
        assert_eq!(shown[3], ("VOLT", "11.7V".to_owned(), true));
    }
}
