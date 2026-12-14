//! The OBD side column of the C4 (ObdBleDongle -> obdData), from
//! joongyu01/carrot-wip-dev `mici/onroad/hud_renderer.py` (`obd_side_rows`,
//! `show_side_labels`, `draw_obd_tires_side`) and `augmented_road_view.py`.
//! Display only.
use super::*;
use crate::{
    onroad::{
        hud::{
            common::WHITE,
            style::{self, Anchor, Text},
        },
        model_renderer::math,
    },
    paint::color,
};
use num_traits::ToPrimitive;
use openpilot_ui_framework::{geometry::Rect, text::Font, text_layout};

/// A tire read (tiresMonoTime) older than this draws no tire rows.
const TIRE_STALE_NS: u64 = 30_000_000_000;
/// Below this the column shows that tire instead of the average, in red.
const TIRE_LOW_PSI: f64 = 31.0;
const TIRE_NAMES: [&str; 4] = ["FL", "FR", "RL", "RR"];
/// The names of the numbers stay this long after the driving screen comes
/// into view or a tap.
const LABEL_SECONDS: f64 = 5.0;
/// Battery rows are light green; the power and the BMS limit turn orange
/// while charging (regen).
const BATTERY_RGB: [u8; 3] = [200, 255, 215];
const CHARGE_RGB: [u8; 3] = [255, 160, 60];
const RED: u32 = color(255, 70, 70, 255);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Kind {
    Volt,
    Power,
    /// The BMS limit: smaller and translucent, a side value under the power.
    Limit,
    BatteryTemp,
    Psi,
    /// One low tire, with its position in the unit slot ("29.8RR").
    Low,
    TireTemp,
}

#[derive(Debug, PartialEq)]
pub(super) struct Row {
    pub value: String,
    pub unit: &'static str,
    /// The English name shown left of the row for LABEL_SECONDS.
    pub label: &'static str,
    pub kind: Kind,
    /// The battery group's colour; None for the fixed tire colours.
    pub rgb: Option<[u8; 3]>,
}

/// BMS values of an EV; NaN = not read. The caller passes NaN unless an EV
/// profile is publishing, so these rows only exist on EVs.
#[derive(Clone, Copy)]
pub(super) struct Battery {
    /// battTempMax, degC
    pub temp: f64,
    /// V
    pub voltage: f64,
    /// kW: + driving, - regen
    pub power: f64,
    /// Available discharge / charge power, kW
    pub limit_out: f64,
    pub limit_in: f64,
}

/// Python round(): half to even, as an integer (so no "-0"). None for NaN.
fn rounded(value: f64) -> Option<i64> {
    value.round_ties_even().to_i64()
}

/// (sum, count) of the values.
fn total(values: impl Iterator<Item = f64>) -> (f64, f64) {
    values.fold((0.0, 0.0), |(sum, count), value| (sum + value, count + 1.0))
}

/// The rows, top to bottom: the battery group (pack voltage, power, BMS
/// limit, battery temperature), then the tire group (pressure, temperature).
/// A row without a value is left out (no "--"), so no fresh tire read gives
/// no tire rows at all.
/// - limit: follows the power row's sign. Driving: the available discharge
///   power ("277"). Regen (the power row shows a minus): the available
///   charge power with the same minus ("-147"), orange like the regen power.
/// - tire pressure: the 4-tire average. An average hides one low tire
///   (30 + 40 x 3 = 37.5), so when any tire is below TIRE_LOW_PSI the lowest
///   one shows instead, with its position, in red.
/// - tire temperature: the 4-tire average.
///
/// `tires`: (psi, degC) of FL, FR, RL, RR; NaN values are left out of the
/// averages. `tires_mono_ns` and `now_ns` are both CLOCK_MONOTONIC.
pub(super) fn rows(
    tires: &[(f64, f64)],
    tires_mono_ns: u64,
    now_ns: u64,
    battery: Battery,
) -> Vec<Row> {
    let fresh = tires.len() == 4
        && tires_mono_ns > 0
        && now_ns
            .checked_sub(tires_mono_ns)
            .is_some_and(|age| age <= TIRE_STALE_NS);
    let tires = if fresh { tires } else { &[] };
    let psi: Vec<(f64, &str)> = tires
        .iter()
        .zip(TIRE_NAMES)
        .filter(|((psi, _), _)| psi.is_finite())
        .map(|((psi, _), name)| (*psi, name))
        .collect();
    let (temp_sum, temp_count) = total(
        tires
            .iter()
            .map(|(_, temp)| *temp)
            .filter(|temp| temp.is_finite()),
    );
    let mut rows = Vec::new();
    let mut push = |value: String, unit, label, kind, rgb| {
        rows.push(Row {
            value,
            unit,
            label,
            kind,
            rgb,
        });
    };
    if let Some(voltage) = rounded(battery.voltage).filter(|_| battery.voltage > 0.0) {
        push(
            voltage.to_string(),
            "V",
            "pack voltage",
            Kind::Volt,
            Some(BATTERY_RGB),
        );
    }
    let power = rounded(battery.power);
    // the same test as the "-5" the power row shows
    let regen = power.is_some_and(|power| power < 0);
    let flow = Some(if regen { CHARGE_RGB } else { BATTERY_RGB });
    if let Some(power) = power {
        push(power.to_string(), "kW", "power", Kind::Power, flow);
    }
    let limit = if regen {
        battery.limit_in
    } else {
        battery.limit_out
    };
    if let Some(limit) = rounded(limit).filter(|_| limit > 0.0) {
        let (sign, label) = if regen {
            ("-", "max charge")
        } else {
            ("", "max discharge")
        };
        push(format!("{sign}{limit}"), "max", label, Kind::Limit, flow);
    }
    if let Some(temp) = rounded(battery.temp) {
        push(
            temp.to_string(),
            "°C",
            "battery temperature",
            Kind::BatteryTemp,
            Some(BATTERY_RGB),
        );
    }
    // of equally low tires the first, as Python's min() over (psi, name)
    let lowest = psi
        .iter()
        .copied()
        .reduce(|low, tire| if tire.0 < low.0 { tire } else { low });
    match lowest {
        Some((low, name)) if low < TIRE_LOW_PSI => {
            push(format!("{low:.1}"), name, "tire pressure", Kind::Low, None);
        }
        Some(_) => {
            let (sum, count) = total(psi.iter().map(|(psi, _)| *psi));
            push(
                format!("{:.1}", sum / count),
                "psi",
                "tire pressure",
                Kind::Psi,
                None,
            );
        }
        None => {}
    }
    if let Some(temp) = rounded(temp_sum / temp_count) {
        push(
            temp.to_string(),
            "°C",
            "tire temperature",
            Kind::TireTemp,
            None,
        );
    }
    rows
}

/// Names the side numbers once each time the driving screen comes into view
/// while onroad (the hand-over after boot, or back from home).
#[derive(Default)]
pub(super) struct Entry {
    shown: bool,
}
impl Entry {
    /// True on the frame the screen comes into view. In view = more than half
    /// of it, not exactly settled: the scroller can rest a few px off 0.
    pub(super) fn update(&mut self, started: bool, x: f64, width: f64) -> bool {
        let shown = started && x.abs() < width / 2.0;
        let entered = shown && !self.shown;
        self.shown = shown;
        entered
    }
}

/// When the labels end if they start now; None while they are already up.
fn labels_until(until: f64, now: f64) -> Option<f64> {
    (now >= until).then_some(now + LABEL_SECONDS)
}

impl Hud {
    /// Starts the labels. False when they are already up, so a tap then does
    /// its normal job.
    pub fn show_side_labels(&mut self) -> bool {
        let until = labels_until(self.side_labels_until, (self.context.now_monotonic)());
        self.side_labels_until = until.unwrap_or(self.side_labels_until);
        until.is_some()
    }

    /// A tap on the driving screen. True: it named the side numbers and the
    /// screen stays (the first tap with the OBD dongle connected). False: the
    /// tap goes home as before (the labels already show, or no dongle).
    pub fn tap_shows_side_labels(&mut self) -> Result<bool, Error> {
        let connected = {
            let ui = self.context.ui.borrow();
            let messages = self.context.messages.borrow();
            ui.started
                && ui.slow.obd_ble_dongle
                && messages
                    .state
                    .topic("obdData")
                    .map_err(crate::Error::from)?
                    .alive
                && messages::obd_data(&messages.state)?.get_connected()
        };
        Ok(connected && self.show_side_labels())
    }

    /// The OBD rows (battery group light green, tire group white), one line
    /// each in the black 60 px column right of the HUD: a 23 px value with a
    /// tiny unit on its baseline, right-aligned. `rect` is the whole road
    /// view. The traffic light and the confidence ball are drawn after it,
    /// so a ball sliding down on low confidence covers the text. For
    /// LABEL_SECONDS after show_side_labels() the English names show left of
    /// the rows.
    pub fn draw_obd_side(&mut self, rect: Rect, draw: &mut dyn Draw) -> Result<(), Error> {
        let now = (self.context.now_monotonic)();
        let (started, dongle) = {
            let ui = self.context.ui.borrow();
            (ui.started, ui.slow.obd_ble_dongle)
        };
        let (x, width) = (f64::from(rect.x), f64::from(rect.width));
        if self.side_entry.update(started, x, width) {
            self.show_side_labels();
        }
        if !(started && dongle) {
            return Ok(());
        }
        let rows = {
            let messages = self.context.messages.borrow();
            let obd = messages::obd_data(&messages.state)?;
            let ev = messages
                .state
                .topic("obdData")
                .map_err(crate::Error::from)?
                .alive
                && obd
                    .get_profile()
                    .map_err(crate::Error::from)?
                    .to_str()
                    .map_err(crate::Error::from)?
                    == "ev";
            let bms = |value: f32| if ev { f64::from(value) } else { f64::NAN };
            let tires: Vec<(f64, f64)> = obd
                .get_tires()
                .map_err(crate::Error::from)?
                .iter()
                .map(|tire| {
                    (
                        f64::from(tire.get_pressure_psi()),
                        f64::from(tire.get_temperature_c()),
                    )
                })
                .collect();
            rows(
                &tires,
                obd.get_tires_mono_time(),
                (now * 1e9)
                    .to_u64()
                    .ok_or(Error::Contract("monotonic clock"))?,
                Battery {
                    temp: bms(obd.get_batt_temp_max()),
                    voltage: bms(obd.get_pack_voltage()),
                    power: bms(obd.get_pack_power()),
                    limit_out: bms(obd.get_avail_discharge_power()),
                    limit_in: bms(obd.get_avail_charge_power()),
                },
            )
        };
        if rows.is_empty() {
            return Ok(());
        }
        let tint = |row: &Row, alpha: u8| match row.rgb {
            Some([r, g, b]) => color(r, g, b, alpha),
            None if row.kind == Kind::Low => RED,
            None => WHITE,
        };
        // 30 px rows from y 72: the top row's digits start under the
        // confidence ball's black ring (y ~59), six rows end at y ~235.
        let (first, pitch) = (f64::from(rect.y) + 72.0, 30.0);
        let right = x + width - 2.0;
        let mut left = f64::INFINITY;
        let mut last = 0.0;
        for (row, index) in rows.iter().zip(0u8..) {
            let side = row.kind == Kind::Limit;
            let size = if side { 16.0 } else { 23.0 };
            let value = text_layout::measure(draw, Font::Display, &row.value, size, 0.0);
            let unit = text_layout::measure(draw, Font::Display, row.unit, 8.0, 0.0);
            last = f64::from(index);
            let top = first + pitch * last - f64::from(value.y) / 2.0;
            // KaiGenGothicKR ascent / (ascent + descent): the unit sits on
            // the digits' baseline.
            let baseline = top + f64::from(value.y) * 0.88;
            let value_right = right - f64::from(unit.x) - 1.0;
            left = left.min(value_right - f64::from(value.x));
            style::text(
                draw,
                Text {
                    value: &row.value,
                    position: [value_right, top],
                    size,
                    font: Font::Display,
                    color: tint(row, if side { 140 } else { 255 }),
                    anchor: Anchor::RightTop,
                    border: 1.0,
                    shadow: 2.0,
                    y_offset: 0.0,
                },
            )?;
            style::text(
                draw,
                Text {
                    value: row.unit,
                    position: [right, baseline - f64::from(unit.y) * 0.88],
                    size: 8.0,
                    font: Font::Display,
                    color: if row.kind == Kind::Low {
                        RED
                    } else {
                        color(170, 170, 170, if side { 140 } else { 235 })
                    },
                    anchor: Anchor::RightTop,
                    border: 0.0,
                    shadow: 1.0,
                    y_offset: 0.0,
                },
            )?;
        }
        if now < self.side_labels_until {
            let label_right = left - 8.0;
            let label_width = rows
                .iter()
                .map(|row| text_layout::measure(draw, Font::Display, row.label, 23.0, 0.0).x)
                .fold(0.0, f32::max);
            let label_width = f64::from(label_width);
            draw.rounded_segments(
                Rect {
                    x: math::float(label_right - label_width - 8.0),
                    y: math::float(first - 17.0),
                    width: math::float(label_width + 14.0),
                    height: math::float(pitch * last + 34.0),
                },
                0.15,
                8,
                color(0, 0, 0, 170),
                false,
            )?;
            for (row, index) in rows.iter().zip(0u8..) {
                style::text(
                    draw,
                    Text {
                        value: row.label,
                        position: [label_right, first + pitch * f64::from(index)],
                        size: 23.0,
                        font: Font::Display,
                        color: tint(row, 255),
                        anchor: Anchor::RightCenter,
                        border: 1.0,
                        shadow: 2.0,
                        y_offset: 0.0,
                    },
                )?;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    //! selfdrive/ui/tests/test_obd_tire_panel.py: the rules of the rows, the
    //! label timer and the entry trigger (the drawing needs a device).
    use super::{
        labels_until, rows, Battery, Entry, Kind, Row, BATTERY_RGB, CHARGE_RGB, TIRE_STALE_NS,
    };

    const NOW: u64 = 1_000 * 1_000_000_000;
    const NAN: f64 = f64::NAN;

    /// (battTempMax, pack voltage, pack power, discharge limit, charge limit)
    fn battery(values: [f64; 5]) -> Battery {
        let [temp, voltage, power, limit_out, limit_in] = values;
        Battery {
            temp,
            voltage,
            power,
            limit_out,
            limit_in,
        }
    }

    fn no_battery() -> Battery {
        battery([NAN; 5])
    }

    /// (value, unit, label, kind) of each row; the colours are checked
    /// separately.
    fn shown(rows: &[Row]) -> Vec<(&str, &str, &str, Kind)> {
        rows.iter()
            .map(|row| (row.value.as_str(), row.unit, row.label, row.kind))
            .collect()
    }

    const GOOD: [(f64, f64); 4] = [(40.0, 15.0); 4];

    #[test]
    fn real_22c00b_read_shows_the_averages() {
        let tires = [(40.4, 15.0), (40.2, 15.0), (40.2, 16.0), (40.0, 16.0)];
        assert_eq!(
            shown(&rows(&tires, NOW - 1_000_000_000, NOW, no_battery())),
            [
                ("40.2", "psi", "tire pressure", Kind::Psi),
                ("16", "°C", "tire temperature", Kind::TireTemp),
            ]
        );
    }

    #[test]
    fn battery_row_only_with_a_value() {
        let with = rows(&GOOD, NOW, NOW, battery([23.6, NAN, NAN, NAN, NAN]));
        assert_eq!(
            shown(&with)[0],
            ("24", "°C", "battery temperature", Kind::BatteryTemp)
        );
        // non-EV / not read: NaN -> no row
        assert_eq!(rows(&GOOD, NOW, NOW, no_battery()).len(), 2);
        // not tied to the tire reads
        assert_eq!(
            shown(&rows(&[], 0, NOW, battery([-5.0, NAN, NAN, NAN, NAN]))),
            [("-5", "°C", "battery temperature", Kind::BatteryTemp)]
        );
    }

    #[test]
    fn missing_or_stale_reads_draw_no_tire_rows() {
        let nan = [(NAN, NAN); 4];
        let cases: [(&[(f64, f64)], u64); 6] = [
            // no read yet
            (&[], 0),
            (&GOOD, 0),
            // older than 30 s
            (&GOOD, NOW - 30_000_000_000 - 1),
            // not from this clock
            (&GOOD, NOW + 1_000_000_000),
            // incomplete list
            (&[(25.0, 15.0); 3], NOW),
            (&nan, NOW),
        ];
        for (tires, mono) in cases {
            // nothing instead of "--"
            assert!(rows(tires, mono, NOW, no_battery()).is_empty(), "{mono}");
        }
    }

    #[test]
    fn thirty_seconds_old_is_still_shown() {
        let old = rows(&GOOD, NOW - TIRE_STALE_NS, NOW, no_battery());
        assert_eq!(old[0].value, "40.0");
    }

    #[test]
    fn one_low_tire_is_not_hidden_by_the_average() {
        let first = |tires: [(f64, f64); 4]| {
            let rows = rows(&tires, NOW, NOW, no_battery());
            (rows[0].value.clone(), rows[0].unit, rows[0].kind)
        };
        // the average 37.5 would look fine: the low tire with its position
        let low = [(40.0, 15.0), (40.0, 15.0), (40.0, 15.0), (30.0, 16.0)];
        assert_eq!(first(low), ("30.0".into(), "RR", Kind::Low));
        assert_eq!(rows(&low, NOW, NOW, no_battery())[0].label, "tire pressure");
        let two = [(30.5, 15.0), (40.0, 15.0), (40.0, 15.0), (29.84, 16.0)];
        assert_eq!(first(two), ("29.8".into(), "RR", Kind::Low));
        let front = [(30.9, 15.0), (31.0, 15.0), (40.0, 15.0), (40.0, 16.0)];
        assert_eq!(first(front), ("30.9".into(), "FL", Kind::Low));
        // 31 itself is fine
        assert_eq!(first([(31.0, 15.0); 4]).2, Kind::Psi);
        // the temperature stays the average
        let warm = [(40.0, 15.0), (40.0, 15.0), (40.0, 15.0), (30.0, 17.0)];
        assert_eq!(rows(&warm, NOW, NOW, no_battery())[1].value, "16");
    }

    #[test]
    fn pack_voltage_and_power_on_top() {
        let all = rows(&GOOD, NOW, NOW, battery([10.0, 742.4, 12.6, NAN, NAN]));
        assert_eq!(
            all.iter().map(|row| row.kind).collect::<Vec<_>>(),
            [
                Kind::Volt,
                Kind::Power,
                Kind::BatteryTemp,
                Kind::Psi,
                Kind::TireTemp
            ]
        );
        assert_eq!((all[0].value.as_str(), all[0].unit), ("742", "V"));
        assert_eq!((all[1].value.as_str(), all[1].unit), ("13", "kW"));
        // regen = a minus sign
        assert_eq!(
            shown(&rows(&[], 0, NOW, battery([NAN, 740.0, -5.4, NAN, NAN]))),
            [
                ("740", "V", "pack voltage", Kind::Volt),
                ("-5", "kW", "power", Kind::Power),
            ]
        );
        // non-EV / not read: nothing
        assert!(rows(&[], 0, NOW, no_battery()).is_empty());
        // 0 V is no reading
        assert!(rows(&[], 0, NOW, battery([NAN, 0.0, NAN, NAN, NAN])).is_empty());
    }

    #[test]
    fn limit_row_follows_discharge_or_charge_with_fixed_colours() {
        let driving = rows(&GOOD, NOW, NOW, battery([24.0, 742.4, 95.0, 277.0, 147.0]));
        assert_eq!(
            driving.iter().map(|row| row.kind).collect::<Vec<_>>(),
            [
                Kind::Volt,
                Kind::Power,
                Kind::Limit,
                Kind::BatteryTemp,
                Kind::Psi,
                Kind::TireTemp
            ]
        );
        // driving: how much more it can give
        assert_eq!(shown(&driving)[2].0, "277");
        assert_eq!(shown(&driving)[2].1, "max");
        assert_eq!(shown(&driving)[2].2, "max discharge");
        // driving: the battery rows are all light green, the tires fixed
        assert!(driving[..4].iter().all(|row| row.rgb == Some(BATTERY_RGB)));
        assert!(driving[4..].iter().all(|row| row.rgb.is_none()));
        // regen: how much it can take, with a minus like the kW row
        let regen = rows(&[], 0, NOW, battery([24.0, 740.0, -42.0, 277.0, 147.0]));
        assert_eq!(shown(&regen)[2], ("-147", "max", "max charge", Kind::Limit));
        // the charging power and limit are orange, the rest stays green
        assert_eq!(
            regen.iter().map(|row| row.rgb).collect::<Vec<_>>(),
            [BATTERY_RGB, CHARGE_RGB, CHARGE_RGB, BATTERY_RGB].map(Some)
        );
        // the colour does not scale with the value
        let strong = rows(&[], 0, NOW, battery([NAN, 740.0, 120.0, NAN, NAN]));
        assert_eq!(strong[1].rgb, Some(BATTERY_RGB));
        // the power row shows "0", not "-0": still the discharge limit
        let idle = rows(&[], 0, NOW, battery([NAN, 740.0, -0.4, 277.0, 147.0]));
        assert_eq!(
            (idle[1].value.as_str(), idle[2].value.as_str()),
            ("0", "277")
        );
        // the limit was not read: no row
        let unread = rows(&[], 0, NOW, battery([NAN, 740.0, -42.0, 277.0, NAN]));
        assert_eq!(unread.len(), 2);
    }

    #[test]
    fn nan_tires_are_left_out_of_the_averages() {
        let tires = [(NAN, 18.0), (40.0, NAN), (41.0, 20.0), (42.0, 22.0)];
        let values: Vec<_> = rows(&tires, NOW, NOW, no_battery())
            .into_iter()
            .map(|row| row.value)
            .collect();
        assert_eq!(values, ["41.0", "20"]);
    }

    #[test]
    fn first_tap_shows_labels_second_tap_goes_home() {
        // the first tap: labels, stay on the driving screen
        assert_eq!(labels_until(0.0, 100.0), Some(105.0));
        // a tap while they show: a normal tap (home)
        assert_eq!(labels_until(105.0, 104.9), None);
        // after 5 s the next tap shows them again
        assert_eq!(labels_until(105.0, 105.0), Some(110.0));
    }

    #[test]
    fn labels_on_entering_the_driving_screen() {
        let mut entry = Entry::default();
        // settled on the driving screen while onroad: once, not every frame
        assert!(entry.update(true, 0.0, 540.0));
        assert!(!entry.update(true, 0.0, 540.0));
        // scrolled away to home (more than half out)
        assert!(!entry.update(true, -400.0, 540.0));
        // back, resting a few px off 0: still counts
        assert!(entry.update(true, -3.0, 540.0));
        // less than half out and back: the same visit
        assert!(!entry.update(true, -200.0, 540.0));
        assert!(!entry.update(true, 0.0, 540.0));
        // offroad: nothing to name
        assert!(!Entry::default().update(false, 0.0, 540.0));
    }
}
