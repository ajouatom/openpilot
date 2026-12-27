//! C4 오른쪽 열의 차량 값. OBD 장치를 쓰는 차에서만 보인다.
//!
//! 순서와 조건은 기존 `mici/onroad/hud_renderer.py` 의 `obd_side_rows` 와 같다.

use core::fmt::{Arguments, Write};

use arrayvec::{ArrayString, ArrayVec};
use model::{Obd, ObdProfile, TireReading, UiSnapshot};
use scene::{Painter, Point, Rect, Rgba, TextStyle, Under};

use crate::Ui;
use crate::tokens::{color, font::weight, side_column};

const VALUE: f32 = 23.0;
const SMALL: f32 = 16.0;
const UNIT: f32 = 8.0;
/// 기존 글꼴 크기를 지금 글꼴로 옮기는 배율
const SCALE: f32 = 1.16;
const BASELINE: f32 = 0.88;
const FIRST: f32 = 72.0;
const PITCH: f32 = 30.0;
const RIGHT: f32 = 534.0;

/// 이보다 낮은 바퀴가 있으면 평균 대신 그 바퀴를 보여준다. 평균은 한 바퀴가 낮은 것을 가린다.
const LOW_PSI: f32 = 31.0;
const WHEELS: [&str; 4] = ["FL", "FR", "RL", "RR"];
/// 배터리가 낼 수 있는 한도는 지금 값이 아니므로 옅게 둔다.
const LIMIT_ALPHA: f32 = 0.55;
const UNIT_ALPHA: f32 = 0.92;
const PLATE_ALPHA: f32 = 0.67;

/// 값 하나. 색에는 옅기까지 들어 있다.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Row {
    /// 처음 5초와 누른 뒤에만 옆에 적는 이름
    pub name: &'static str,
    pub value: ArrayString<12>,
    pub unit: &'static str,
    pub size: f32,
    pub color: Rgba,
    pub unit_color: Rgba,
}

/// 배터리 네 줄과 타이어 두 줄.
pub type Rows = ArrayVec<Row, 6>;

/// 위에서부터 보여줄 값들. 읽지 못한 값은 줄이 없다.
pub fn resolve(now: &UiSnapshot) -> Rows {
    let mut rows = Rows::new();
    let Some(obd) = now.car.obd.as_ref().filter(|_| now.drive.started && now.settings.obd_paired) else {
        return rows;
    };
    if obd.profile == ObdProfile::Electric {
        battery_rows(obd, &mut rows);
    }
    tire_rows(&obd.tires, &mut rows);
    rows
}

fn battery_rows(obd: &Obd, rows: &mut Rows) {
    let t = side_column::C4;
    if let Some(volt) = obd.pack_voltage.filter(|volt| *volt > 0.0) {
        push(rows, "pack voltage", whole(volt), "V", t.battery);
    }
    if let Some(power) = obd.pack_power_kw {
        let regen = power.round_ties_even() < 0.0;
        let (color, sign, name, limit) = match regen {
            true => (t.regen, "-", "max charge", obd.available_charge_kw),
            false => (t.battery, "", "max discharge", obd.available_discharge_kw),
        };
        push(rows, "power", whole(power), "kW", color);
        if let Some(limit) = limit.filter(|limit| *limit > 0.0) {
            let value = text(format_args!("{sign}{}", limit.round_ties_even() as i32));
            let (color, unit_color) = (color.alpha(LIMIT_ALPHA), t.unit.alpha(LIMIT_ALPHA));
            rows.push(Row { name, value, unit: "max", size: SMALL, color, unit_color });
        }
    }
    if let Some(heat) = obd.battery_temp_c {
        push(rows, "battery temperature", whole(heat), "°C", t.battery);
    }
}

fn tire_rows(tires: &[TireReading; 4], rows: &mut Rows) {
    let t = side_column::C4;
    let known = || tires.iter().zip(WHEELS).filter_map(|(tire, name)| Some((tire.pressure_psi?, name)));
    match known().min_by(|a, b| a.0.total_cmp(&b.0)) {
        Some((psi, name)) if psi < LOW_PSI => {
            let value = text(format_args!("{psi:.1}"));
            let color = t.tire_low;
            rows.push(Row {
                name: "tire pressure",
                value,
                unit: name,
                size: VALUE,
                color,
                unit_color: color,
            });
        }
        _ => {
            if let Some(psi) = average(known().map(|(psi, _)| psi)) {
                push(rows, "tire pressure", text(format_args!("{psi:.1}")), "psi", t.tire);
            }
        }
    }
    if let Some(heat) = average(tires.iter().filter_map(|tire| tire.temperature_c)) {
        push(rows, "tire temperature", whole(heat as f32), "°C", t.tire);
    }
}

fn push(rows: &mut Rows, name: &'static str, value: ArrayString<12>, unit: &'static str, color: Rgba) {
    let unit_color = side_column::C4.unit.alpha(UNIT_ALPHA);
    rows.push(Row { name, value, unit, size: VALUE, color, unit_color });
}

/// 기존 화면의 `round` 처럼 딱 절반이면 짝수로 간다.
fn whole(value: f32) -> ArrayString<12> {
    text(format_args!("{}", value.round_ties_even() as i32))
}

fn text(value: Arguments<'_>) -> ArrayString<12> {
    let mut out = ArrayString::new();
    // i32 는 열한 자를 넘지 않고, 공기압은 그보다 훨씬 짧다.
    let _ = out.write_fmt(value);
    out
}

fn average(values: impl Iterator<Item = f32>) -> Option<f64> {
    let (sum, count) = values.fold((0.0, 0), |(sum, count), v| (sum + f64::from(v), count + 1));
    (count > 0).then(|| sum / f64::from(count))
}

/// `named`면 값의 왼쪽에 이름을 적는다.
pub fn draw(ui: &Ui<'_>, named: bool, p: &mut Painter<'_>) {
    let rows = resolve(ui.now);
    let mut left = RIGHT;
    for (index, row) in rows.iter().enumerate() {
        let height = row.size * SCALE;
        let baseline = FIRST + PITCH * index as f32 + height * (BASELINE - 0.5);
        let width = draw_text(ui, p, row.unit, Point::new(RIGHT, baseline), UNIT, row.unit_color, Edge::UNIT);
        let right = Point::new(RIGHT - width - 1.0, baseline);
        left = left.min(right.x - draw_text(ui, p, &row.value, right, row.size, row.color, Edge::VALUE));
    }
    if named && !rows.is_empty() {
        draw_names(ui, &rows, left - 8.0, p);
    }
}

fn draw_names(ui: &Ui<'_>, rows: &Rows, right: f32, p: &mut Painter<'_>) {
    let widths = rows.iter().map(|row| ui.fonts.shape(row.name, weight::LABEL).width * VALUE * SCALE);
    let width = widths.fold(0.0, f32::max);
    let height = PITCH * (rows.len() - 1) as f32 + 34.0;
    let plate = Rect::new(right - width - 8.0, FIRST - 17.0, width + 14.0, height);
    p.fill_rounded(plate, height.min(width) * 0.075, color::SCRIM.alpha(PLATE_ALPHA));
    for (index, row) in rows.iter().enumerate() {
        let baseline = FIRST + PITCH * index as f32 + VALUE * SCALE * (BASELINE - 0.5);
        draw_text(ui, p, row.name, Point::new(right, baseline), VALUE, row.color.alpha(1.0), Edge::VALUE);
    }
}

/// 기존 글자의 검은 테두리 두께와 오른쪽 아래 그림자가 밀린 거리.
#[derive(Clone, Copy)]
struct Edge {
    border: f32,
    shift: f32,
}

impl Edge {
    const VALUE: Self = Self { border: 1.0, shift: 2.0 };
    const UNIT: Self = Self { border: 0.0, shift: 1.0 };
}

/// 오른쪽 끝을 맞춘 글자. 그린 폭을 돌려준다.
fn draw_text(
    ui: &Ui<'_>,
    p: &mut Painter<'_>,
    text: &str,
    right: Point,
    size: f32,
    color: Rgba,
    edge: Edge,
) -> f32 {
    let size = size * SCALE;
    let run = ui.fonts.shape(text, weight::LABEL);
    let width = run.width * size;
    let at = Point::new(right.x - width, right.y);
    // 그림자가 테두리가 아니라 글자 모양이라 공용 외곽선의 그림자를 쓰지 않는다.
    let shadow = TextStyle { size, color: color::SCRIM.alpha(color.a), under: None };
    p.text(weight::LABEL, &shadow, |put| put(&run, at + Point::new(edge.shift, edge.shift)));
    let under = (edge.border > 0.0).then_some(Under {
        color: color::SCRIM,
        outline: edge.border,
        outline_alpha: 1.0,
        shadow_alpha: 0.0,
        shadow_shift: Point::default(),
        shadow_sigma: 0.0,
    });
    p.text(weight::LABEL, &TextStyle { size, color, under }, |put| put(&run, at));
    width
}

#[cfg(test)]
mod tests {
    use super::*;

    fn driving(obd: Obd) -> UiSnapshot {
        let mut now = UiSnapshot::default();
        (now.drive.started, now.settings.obd_paired, now.car.obd) = (true, true, Some(obd));
        now
    }

    fn tires(psi: [f32; 4], heat: [f32; 4]) -> [TireReading; 4] {
        [0, 1, 2, 3].map(|i| TireReading { pressure_psi: Some(psi[i]), temperature_c: Some(heat[i]) })
    }

    fn electric(power: f32) -> Obd {
        Obd {
            profile: ObdProfile::Electric,
            pack_voltage: Some(697.4),
            pack_power_kw: Some(power),
            available_charge_kw: Some(147.0),
            available_discharge_kw: Some(277.0),
            battery_temp_c: Some(24.0),
            tires: tires([36.0, 36.2, 35.8, 36.0], [21.0, 22.0, 23.0, 24.0]),
        }
    }

    fn words(rows: &Rows) -> Vec<(&str, &str)> {
        rows.iter().map(|row| (row.value.as_str(), row.unit)).collect()
    }

    #[test]
    fn battery_comes_before_tires() {
        let rows = resolve(&driving(electric(42.6)));
        let expected =
            [("697", "V"), ("43", "kW"), ("277", "max"), ("24", "°C"), ("36.0", "psi"), ("22", "°C")];
        assert_eq!(words(&rows), expected);
        assert_eq!(rows[1].color, side_column::C4.battery);
        assert_eq!((rows[2].size, rows[2].color.a), (SMALL, LIMIT_ALPHA));
    }

    #[test]
    fn braking_shows_the_charge_limit_with_a_minus() {
        let rows = resolve(&driving(electric(-31.0)));
        assert_eq!(words(&rows)[1..3], [("-31", "kW"), ("-147", "max")]);
        assert!(rows[1..3].iter().all(|row| row.color.alpha(1.0) == side_column::C4.regen));
        // 0 으로 보이는 값은 회생이 아니다.
        assert_eq!(words(&resolve(&driving(electric(-0.4))))[1..3], [("0", "kW"), ("277", "max")]);
    }

    #[test]
    fn one_low_tire_replaces_the_average() {
        let obd = Obd { tires: tires([40.0, 40.0, 40.0, 29.84], [20.0; 4]), ..Obd::default() };
        let rows = resolve(&driving(obd));
        assert_eq!(words(&rows), [("29.8", "RR"), ("20", "°C")]);
        assert_eq!(rows[0].unit_color, side_column::C4.tire_low);
    }

    #[test]
    fn halves_round_like_the_old_screen() {
        let obd = Obd { tires: tires([35.25; 4], [24.5; 4]), ..Obd::default() };
        assert_eq!(words(&resolve(&driving(obd))), [("35.2", "psi"), ("24", "°C")]);
    }

    #[test]
    fn missing_values_leave_no_row() {
        let mut obd = Obd { pack_voltage: Some(0.0), ..electric(5.0) };
        (obd.available_discharge_kw, obd.battery_temp_c) = (None, None);
        obd.tires = [TireReading::default(); 4];
        assert_eq!(words(&resolve(&driving(obd))), [("5", "kW")]);
    }

    #[test]
    fn other_cars_only_show_tires() {
        let obd = Obd { profile: ObdProfile::Other, ..electric(5.0) };
        assert_eq!(words(&resolve(&driving(obd))), [("36.0", "psi"), ("22", "°C")]);
    }

    #[test]
    fn needs_a_paired_device_and_a_started_car() {
        for (started, paired) in [(false, true), (true, false)] {
            let mut now = driving(electric(5.0));
            (now.drive.started, now.settings.obd_paired) = (started, paired);
            assert!(resolve(&now).is_empty());
        }
    }
}
