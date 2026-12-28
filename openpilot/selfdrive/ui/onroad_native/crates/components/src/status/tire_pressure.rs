//! 타이어 공기압. 당근을 차로 보고 네 바퀴 자리에 적는다.

use core::fmt::Write;

use model::TireReading;
use scene::Painter;

use crate::layout::{CarrotCorner, Row};
use crate::state::obd_tires;
use crate::tokens::font::weight;
use crate::tokens::{carrot_mark, tire_pressure};
use crate::{Look, Ui, round};

/// OBD 장치가 읽은 바퀴. 압력 아래에 온도를 적고, 아래 배지에 닿지 않는다
const READ_ROWS: [f32; 2] = [76.0, 148.0];
const READ_SIZE: f32 = 46.0;
const READ_MAX: f32 = 100.0;
const HEAT_SIZE: f32 = 32.0;
const HEAT_DROP: f32 = 31.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Level {
    Fine,
    /// 빨간 판에 적는다
    Low,
    Unknown,
}

/// 적을 글자와 상태. 믿기 어려운 값은 적지 않는다.
pub fn resolve(psi: f32) -> (Row, Level) {
    let t = tire_pressure::C3;
    let mut text = Row::new();
    if !(t.min..=t.max).contains(&psi) {
        text.push_str("--");
        return (text, Level::Unknown);
    }
    // 두 자리 수라 자리가 모자라지 않는다.
    let _ = write!(text, "{}", round(psi));
    (text, if psi < t.low_limit { Level::Low } else { Level::Fine })
}

pub fn draw(ui: &Ui<'_>, p: &mut Painter<'_>) {
    let corner = CarrotCorner::new(ui);
    if let Some(tires) = obd_tires(ui.now) {
        return draw_read(ui, &corner, tires, p);
    }
    let Some(tires) = ui.now.car.tires.filter(|_| corner.has_pressure) else { return };
    let t = tire_pressure::C3;
    let reach = carrot_mark::C3.size / 2.0 + t.gap;
    for (pair, shift) in [(tires.front, t.top_offset), (tires.rear, t.bottom_offset)] {
        for (psi, is_left) in [(pair.left, true), (pair.right, false)] {
            let (text, level) = resolve(psi);
            let look = Look::text(t.size, if level == Level::Unknown { t.empty } else { t.color });
            let side = if is_left { -1.0 } else { 1.0 };
            let (x, y) = (corner.x + side * reach, corner.y + shift);
            if level == Level::Low {
                // 두 자리 숫자가 서던 칸의 가운데
                let middle = x + side * ui.digit_width(t.size, weight::TEXT);
                ui.badge(p, &text, middle, y, look.centered());
            } else {
                ui.number(p, &text, x, y, if is_left { look.right() } else { look });
            }
        }
    }
}

/// OBD 장치는 소수점까지 읽고 온도도 준다. 못 읽은 바퀴는 비운다.
fn resolve_read(tire: &TireReading) -> Option<(Row, Level, Row)> {
    let psi = tire.pressure_psi.filter(|psi| (tire_pressure::C3.min..=READ_MAX).contains(psi))?;
    let (mut pressure, mut heat) = (Row::new(), Row::new());
    // 많아야 다섯 글자라 자리가 모자라지 않는다.
    let _ = write!(pressure, "{psi:.1}");
    if let Some(value) = tire.temperature_c {
        let _ = write!(heat, "{}°", round(value));
    }
    Some((pressure, if psi < tire_pressure::C3.low_limit { Level::Low } else { Level::Fine }, heat))
}

fn draw_read(ui: &Ui<'_>, corner: &CarrotCorner, tires: &[TireReading; 4], p: &mut Painter<'_>) {
    let t = tire_pressure::C3;
    for (index, tire) in tires.iter().enumerate() {
        let Some((pressure, level, heat)) = resolve_read(tire) else { continue };
        let is_left = index % 2 == 0;
        let side = if is_left { -1.0 } else { 1.0 };
        let (x, y) = (corner.x + side * (carrot_mark::C3.size / 2.0 + t.gap), READ_ROWS[index / 2]);
        let look = |size| match is_left {
            true => Look::text(size, t.color).right(),
            false => Look::text(size, t.color),
        };
        if level == Level::Low {
            let width = ui.number_width(&pressure, READ_SIZE, weight::TEXT);
            ui.badge(p, &pressure, x + side * width / 2.0, y, look(READ_SIZE).centered());
        } else {
            ui.number(p, &pressure, x, y, look(READ_SIZE));
        }
        ui.number(p, &heat, x, y + HEAT_DROP, look(HEAT_SIZE));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_read_tire_has_a_decimal_and_a_temperature() {
        let read = |pressure_psi, temperature_c| {
            resolve_read(&TireReading { pressure_psi, temperature_c })
                .map(|(psi, level, heat)| (psi.to_string(), level, heat.to_string()))
        };
        let shown = |psi: &str, level, heat: &str| Some((psi.into(), level, heat.into()));
        assert_eq!(read(Some(36.25), Some(21.0)), shown("36.2", Level::Fine, "21°"));
        assert_eq!(read(Some(30.96), None), shown("31.0", Level::Low, ""));
        for psi in [None, Some(4.9), Some(100.5), Some(f32::NAN)] {
            assert_eq!(read(psi, Some(21.0)), None, "{psi:?}");
        }
    }

    #[test]
    fn only_a_low_tire_is_marked_and_odd_values_are_blank() {
        for (psi, text, level) in [
            (36.4, "36", Level::Fine),
            (31.0, "31", Level::Fine),
            (30.9, "31", Level::Low),
            (4.9, "--", Level::Unknown),
            (60.1, "--", Level::Unknown),
            (f32::NAN, "--", Level::Unknown),
        ] {
            let shown = resolve(psi);
            assert_eq!((shown.0.as_str(), shown.1), (text, level), "{psi}");
        }
    }
}
