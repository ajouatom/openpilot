//! OBD 장치가 읽은 배터리. C3 에서 당근과 바퀴 아래에 적는다.
//!
//! 값과 색은 기존 Carrot Web 의 `tpms_badge.js` 와 같다. C4 는 한 줄에 하나씩 적는다([`super::vehicle_rows`]).

use core::fmt::{Arguments, Write};

use arrayvec::ArrayVec;
use model::{ObdProfile, UiSnapshot};
use scene::{Painter, Rect, Rgba};

use super::clock;
use crate::layout::{CarrotCorner, Row};
use crate::tokens::font::weight;
use crate::tokens::{carrot_mark, compute_badge, layout, side_column};
use crate::{Look, Ui, round};

const COLOR: Rgba = Rgba::hex(0x00DC5A);
const SIZE: f32 = 38.0;
const PITCH: f32 = 42.0;
/// 두 칸의 오른쪽 끝 사이
const COLUMN: f32 = 173.0;
/// 첫 줄의 기준선. 바퀴의 온도 아래다
const FIRST: f32 = 224.0;
/// 낮은 화면에서 비어 있는 왼쪽 위에 적을 때
const LOW_FIRST: f32 = 76.0;

type Cell = (Row, Rgba);
/// 전압과 지금 힘, 낼 수 있는 힘과 받을 수 있는 힘, 온도.
type Lines = ArrayVec<[Option<Cell>; 2], 3>;

/// 위에서부터 보여줄 줄. 읽지 못한 값은 칸이 비고, 둘 다 비면 줄이 없다.
pub fn resolve(now: &UiSnapshot) -> Lines {
    let mut lines = Lines::new();
    let Some(obd) = now.car.obd.as_ref().filter(|obd| obd.profile == ObdProfile::Electric) else {
        return lines;
    };
    let charge = side_column::C4.regen;
    let positive = |value: Option<f32>| value.filter(|value| *value > 0.0);
    let volt = positive(obd.pack_voltage).map(|volt| cell(format_args!("{}V", round(volt)), COLOR));
    let power = obd.pack_power_kw.map(|power| {
        let power = round(power);
        cell(format_args!("{power}kW"), if power < 0 { charge } else { COLOR })
    });
    let out = positive(obd.available_discharge_kw).map(|kw| cell(format_args!("{}kW", round(kw)), COLOR));
    let into = positive(obd.available_charge_kw).map(|kw| cell(format_args!("-{}kW", round(kw)), charge));
    let heat = obd.battery_temp_c.map(|heat| cell(format_args!("BAT {}°", round(heat)), COLOR));
    lines.extend(
        [[volt, power], [out, into], [None, heat]]
            .into_iter()
            .filter(|line| line.iter().any(Option::is_some)),
    );
    lines
}

fn cell(text: Arguments<'_>, color: Rgba) -> Cell {
    let mut out = Row::new();
    // 값은 몇 자리뿐이라 자리가 모자라지 않는다.
    let _ = out.write_fmt(text);
    (out, color)
}

fn width(ui: &Ui<'_>) -> f32 {
    COLUMN + ui.number_width("000kW", SIZE, weight::TEXT)
}

/// 오른쪽 끝과 첫 기준선. 낮은 화면의 당근 아래는 옆 차가 지나는 높이라 시각이 없으면 왼쪽 위를 쓴다.
fn place(ui: &Ui<'_>) -> (f32, f32) {
    if ui.is_low() && clock::wide_area(ui).is_none() {
        return (layout::c3::PAD_X + width(ui), LOW_FIRST);
    }
    let t = compute_badge::C3;
    let first = if ui.now.compute.is_some() { t.y + t.line_height + PITCH } else { FIRST };
    (CarrotCorner::new(ui).x + carrot_mark::C3.size / 2.0, first)
}

/// 글자가 놓이는 자리. 도로 위의 숫자가 피한다.
pub(crate) fn area(ui: &Ui<'_>) -> Option<Rect> {
    let lines = resolve(ui.now);
    let ((right, first), width) = (place(ui), width(ui));
    (!lines.is_empty()).then(|| Rect::new(right - width, first - SIZE, width, PITCH * lines.len() as f32))
}

pub fn draw(ui: &Ui<'_>, p: &mut Painter<'_>) {
    let (right, mut y) = place(ui);
    for line in resolve(ui.now) {
        for (shown, x) in line.iter().zip([right - COLUMN, right]) {
            if let Some((text, color)) = shown {
                ui.number(p, text, x, y, Look::text(SIZE, *color).right());
            }
        }
        y += PITCH;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Room;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, Obd};

    fn words(obd: Obd) -> Vec<String> {
        let mut now = UiSnapshot::default();
        now.car.obd = Some(obd);
        let line = |line: [Option<Cell>; 2]| {
            line.map(|cell| cell.map_or(String::new(), |(text, _)| text.to_string()))
        };
        resolve(&now).into_iter().map(|cells| line(cells).join("|")).collect()
    }

    fn electric(power: f32) -> Obd {
        Obd {
            profile: ObdProfile::Electric,
            pack_voltage: Some(741.6),
            pack_power_kw: Some(power),
            available_charge_kw: Some(147.0),
            available_discharge_kw: Some(277.0),
            battery_temp_c: Some(9.6),
            ..Obd::default()
        }
    }

    #[test]
    fn the_lines_are_those_of_the_old_web() {
        assert_eq!(words(electric(13.2)), ["742V|13kW", "277kW|-147kW", "|BAT 10°"]);
        assert_eq!(words(electric(-31.0))[0], "742V|-31kW");
        let none = Obd {
            pack_voltage: Some(0.0),
            available_charge_kw: None,
            battery_temp_c: None,
            ..electric(-0.3)
        };
        assert_eq!(words(none), ["|0kW", "277kW|"]);
        assert!(words(Obd { profile: ObdProfile::Other, ..electric(5.0) }).is_empty());
    }

    #[test]
    fn it_stays_clear_of_the_tires_and_of_the_middle() {
        let fonts = fonts();
        let mut now = UiSnapshot::default();
        now.car.obd = Some(electric(13.2));
        for (width, height, date_time) in
            [(1300.0, 650.0, 0), (1300.0, 650.0, 1), (1300.0, 2333.0, 1), (2160.0, 1080.0, 1)]
        {
            now.settings.show_date_time = date_time;
            let ui = ui(&now, Device::C3, 0.0, &fonts).within(Room { width, height });
            let area = area(&ui).unwrap();
            assert!(
                area.x >= layout::c3::PAD_X - 1.0 && area.right() <= ui.width() - layout::c3::PAD_X,
                "{area:?}"
            );
            // 가운데 안내 카드가 비켜 주는 폭
            assert!(area.right() <= 366.0 || area.x > ui.width() / 2.0 + 100.0, "{width} {height} {area:?}");
            assert_eq!(area.right() < ui.width() / 2.0, height < 700.0 && date_time == 0);
        }
    }

    #[test]
    fn only_charging_is_orange() {
        for (power, color) in [(5.0, COLOR), (-0.3, COLOR), (-5.0, side_column::C4.regen)] {
            let mut now = UiSnapshot::default();
            now.car.obd = Some(electric(power));
            assert_eq!(resolve(&now)[0][1].as_ref().unwrap().1, color, "{power}");
        }
    }
}
