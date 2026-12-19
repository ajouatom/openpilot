use super::{side_fit, usage_bars, Hud, TrafficInfo};
use crate::{
    mici::onroad::layout::{self, fit_text},
    onroad::model_renderer::math,
    paint::color,
    params::Read,
    state::messages,
};
use chrono::Datelike;
use openpilot_ui_framework::{
    draw::Draw,
    geometry::{Point, Rect},
    text::Font,
    text_layout, Error,
};

const WHITE: u32 = color(248, 251, 255, 255);
const SOFT: u32 = color(195, 211, 221, 255);

fn divider(draw: &mut dyn Draw, x: f32, top: f32) -> Result<(), Error> {
    draw.line(
        Point { x, y: top + 6. },
        Point {
            x,
            y: top + layout::HEADER - 6.,
        },
        1.,
        color(51, 68, 80, 255),
    )
}

impl Hud {
    pub(super) fn side(&self, draw: &mut dyn Draw) -> Result<(), Error> {
        let rect = self.state.rect;
        let left = rect.x + layout::SPEED;
        let mid = rect.y + layout::HEADER / 2.;
        let right = math::float(self.badges_left).min(rect.x + rect.width - 6.);
        let ui = self.context.ui.borrow();
        let mode = ui.slow.show_date_time;
        let debug = ui.slow.show_debug_ui;
        drop(ui);
        let clock = matches!(mode, 1..=3);
        if clock {
            let now = (self.context.now_wall)();
            let stacked = mode == 1;
            let width = side_fit::CLOCK_WIDTH - 6.;
            if mode != 3 {
                let time = now.format("%H:%M").to_string();
                fit_text(
                    draw,
                    &time,
                    [left + 3., if stacked { mid - 10. } else { mid }, width],
                    if stacked { 20. } else { 23. },
                    -0.5,
                    WHITE,
                    false,
                )?;
            }
            if mode != 2 {
                let weekdays = ["월", "화", "수", "목", "금", "토", "일"];
                let day = now.weekday().num_days_from_monday() as usize;
                let date = format!("{}({})", now.format("%m-%d"), weekdays[day]);
                fit_text(
                    draw,
                    &date,
                    [left + 3., if stacked { mid + 10. } else { mid }, width],
                    if stacked { 13. } else { 16. },
                    -0.4,
                    SOFT,
                    false,
                )?;
            }
            if self.traffic.is_some() || debug != 0 {
                divider(draw, left + side_fit::CLOCK_WIDTH - 0.5, rect.y)?;
            }
        }
        if let Some((lamp, remain, _)) = &self.traffic {
            let x = left + if clock { side_fit::CLOCK_WIDTH } else { 0. };
            return traffic(draw, [x + 5., mid, right], lamp, remain);
        }
        if debug == 0 {
            return Ok(());
        }

        let messages = self.context.messages.borrow();
        let device = messages::device_state(&messages.state)?;
        let usage = device.get_cpu_usage_percent().map_err(crate::Error::from)?;
        let road = messages::carrot_man(&messages.state)?
            .get_sz_pos_road_name()
            .map_err(crate::Error::from)?
            .to_str()
            .map_err(crate::Error::from)?;
        let (road, route) = side_fit::road_and_route(road);
        if !road.is_empty() && !self.lane_notice {
            road_name(draw, road, [left + 5., rect.y + 97.])?;
        }
        let Some(row) = side_fit::row(left, right, clock, route.is_some(), usage.len()) else {
            return Ok(());
        };
        let temps = device.get_cpu_temp_c().map_err(crate::Error::from)?;
        let mean = temps.iter().map(f64::from).sum::<f64>() / f64::from(temps.len().max(1));
        let cpu = if temps.is_empty() || !mean.is_finite() {
            "--".into()
        } else {
            format!("{mean:.0}")
        };
        let ratio = format!(
            "{:.1}",
            messages::live_parameters(&messages.state)?.get_steer_ratio()
        );
        divider(draw, row.x + 53.5 * row.scale, rect.y)?;
        if route.is_some() {
            divider(draw, row.x + 116.5 * row.scale, rect.y)?;
        }
        // Fixed column centers keep short and three-digit readings aligned.
        let mut cell = |label: &str, value: &str, center: f32, widths: [f32; 2], spacing| {
            let slot = |y, width: f32| {
                [
                    row.x + (center - width / 2.) * row.scale,
                    rect.y + y,
                    width * row.scale,
                ]
            };
            fit_text(draw, label, slot(9.5, widths[0]), 16., spacing, SOFT, false)?;
            fit_text(draw, value, slot(32.5, widths[1]), 24., -0.65, WHITE, false)
        };
        cell("CPU", &cpu, 26.56, [42., 44.], 0.)?;
        cell("SR", &ratio, 85.36, [50., 50.], 0.)?;
        if let Some(route) = route {
            cell("Route", &route, 148.6, [48., 44.], -0.4)?;
        }
        usage_bars::paint(
            draw,
            [row.bars_x, rect.y + 4.],
            right,
            usage,
            device.get_gpu_usage_percent(),
        )
    }

    pub(super) fn traffic_info(&self) -> Result<Option<TrafficInfo>, crate::Error> {
        if self.debug_traffic {
            let stamps: [f64; 5] = std::array::from_fn(|_| (self.context.now_monotonic)());
            let now = (self.context.now_monotonic)();
            let index = math::integer((now / 2.0).floor())?.rem_euclid(5);
            let (lamp, remain) = match index {
                0 => ("red", "13"),
                1 => ("green", "8"),
                2 => ("left", "7"),
                3 => ("right", "5"),
                _ => ("uturn", "4"),
            };
            return Ok(Some((
                lamp.into(),
                remain.into(),
                Some(stamps[index as usize]),
            )));
        }
        let Some(raw) = self.context.memory.bytes("TrafficLight")? else {
            return Ok(None);
        };
        use openpilot_logmessaged::{JsonValue, JsonView};
        let Some(value) = std::str::from_utf8(&raw)
            .ok()
            .and_then(|raw| JsonValue::parse(raw).ok())
        else {
            return Ok(None);
        };
        let Some(lamp) = value.get("lamp").and_then(|value| value.to_utf8()) else {
            return Ok(None);
        };
        let lamp = openpilot_ui_framework::text::trim(&lamp);
        if !matches!(lamp, "red" | "green" | "left" | "right" | "uturn") {
            return Ok(None);
        }
        let remain = value
            .get("remain")
            .map_or(Some("0".into()), |value| match value.view() {
                JsonView::Text(_) => crate::params::typed::integer_text(&value.to_utf8()?),
                JsonView::Bool(value) => Some(i32::from(value).to_string()),
                JsonView::Integer(value) => Some(value.to_owned()),
                JsonView::Float(value) if value.is_finite() => {
                    Some(format!("{:.0}", value.trunc()))
                }
                JsonView::Null | JsonView::Float(_) | JsonView::Array(_) | JsonView::Object(_) => {
                    None
                }
            });
        let Some(remain) = remain.filter(|value| value != "0" && !value.starts_with('-')) else {
            return Ok(None);
        };
        let timestamp = value
            .get("ts")
            .map_or(Some(0.0), |value| match value.view() {
                JsonView::Text(_) => openpilot_hardware_info::parse_float(&value.to_utf8()?).ok(),
                JsonView::Bool(value) => Some(f64::from(value)),
                JsonView::Integer(value) => {
                    value.parse::<f64>().ok().filter(|value| value.is_finite())
                }
                JsonView::Float(value) => Some(value),
                JsonView::Null | JsonView::Array(_) | JsonView::Object(_) => None,
            });
        let Some(timestamp) = timestamp else {
            return Ok(None);
        };
        if timestamp > 0.0 && (self.context.now_monotonic)() - timestamp > 2.5 {
            return Ok(None);
        }
        Ok(Some((lamp.into(), remain.to_string(), None)))
    }
}

fn road_name(draw: &mut dyn Draw, road: &str, [x, y]: [f32; 2]) -> Result<(), Error> {
    // 119..310, below the turn badge and clear of the driver monitor.
    let font = 13.;
    let road = text_layout::elide(
        draw,
        Font::Display,
        road,
        f64::from(font) / draw.font_scale(),
        0.,
        179.,
        false,
    );
    let width = draw.measure(Font::Display, &road, font, 0.).x.min(179.);
    draw.rounded(
        Rect {
            x,
            y,
            width: width + 12.,
            height: 18.,
        },
        0.4,
        color(9, 18, 25, 225),
    )?;
    fit_text(draw, &road, [x + 6., y + 9., width], font, 0., WHITE, false)
}

/// A live countdown takes the debug row, never the status icons or the clock.
fn traffic(
    draw: &mut dyn Draw,
    [x, y, right]: [f32; 3],
    lamp: &str,
    remain: &str,
) -> Result<(), Error> {
    let green = color(0, 220, 80, 255);
    let (label, mark, tint) = match lamp {
        "red" => ("적색", None, color(255, 95, 95, 255)),
        "green" => ("녹색", None, green),
        "left" => ("좌회전", Some("<-"), green),
        "right" => ("우회전", Some("->"), green),
        "uturn" => ("유턴", Some("U"), color(255, 220, 80, 255)),
        _ => return Ok(()),
    };
    let scale = ((right - x) / 166.).clamp(0., 1.);
    if scale <= 0. {
        return Ok(());
    }
    if let Some(mark) = mark {
        fit_text(draw, mark, [x, y, 28. * scale], 26., 0., tint, false)?;
    } else {
        draw.circle(
            Point {
                x: x + 14. * scale,
                y,
            },
            10. * scale,
            tint,
        )?;
    }
    fit_text(
        draw,
        label,
        [x + 30. * scale, y, 56. * scale],
        19.,
        0.,
        WHITE,
        false,
    )?;
    fit_text(
        draw,
        remain,
        [x + 90. * scale, y, 54. * scale],
        29.,
        -0.65,
        tint,
        false,
    )?;
    fit_text(
        draw,
        "초",
        [x + 146. * scale, y, 20. * scale],
        17.,
        0.,
        SOFT,
        false,
    )
}
