use super::*;
use crate::{onroad::model_renderer::math, paint::color, params::Read};
use chrono::Datelike;
use openpilot_ui_framework::{
    draw::TextDraw,
    geometry::{Point, Rect},
    text::Font,
    text_layout,
};

const WHITE: u32 = color(246, 250, 251, 255);
const SOFT: u32 = color(182, 197, 207, 255);

/// Header slots are in C4 display pixels. Fit only the overflowing field so
/// other values do not jump when, e.g., the temperature gains another digit.
fn field(
    draw: &mut dyn Draw,
    value: &str,
    [left, y, width]: [f64; 3],
    size: f64,
    tint: u32,
) -> Result<(), Error> {
    if width <= 0. || value.is_empty() {
        return Ok(());
    }
    let measure = draw.measure(Font::Display, value, math::float(size), 0.);
    let scale = width / f64::from(measure.x).max(width);
    draw.text(TextDraw {
        text: value,
        font: Font::Display,
        position: Point {
            x: math::float(left + (width - f64::from(measure.x) * scale) / 2.),
            y: math::float(y - f64::from(measure.y) * scale / 2.),
        },
        size: math::float(size * scale),
        spacing: 0.,
        color: tint,
    })
}

impl Hud {
    pub(super) fn side(&self, draw: &mut dyn Draw) -> Result<(), Error> {
        let rect = self.state.rect;
        let left = f64::from(rect.x) + 125.;
        let y = f64::from(rect.y) + 16.;
        let right = self.badges_left.min(f64::from(rect.x + rect.width) - 6.);
        let ui = self.context.ui.borrow();
        let mode = ui.slow.show_date_time;
        let debug = ui.slow.show_debug_ui;
        drop(ui);
        let clock = matches!(mode, 1..=3);
        if clock {
            let now = (self.context.now_wall)();
            let stacked = mode == 1;
            if mode != 3 {
                let time = now.format("%H:%M").to_string();
                field(
                    draw,
                    &time,
                    [left, if stacked { y - 6. } else { y }, 46.],
                    if stacked { 15. } else { 18. },
                    WHITE,
                )?;
            }
            if mode != 2 {
                let weekdays = ["월", "화", "수", "목", "금", "토", "일"];
                let day = now.weekday().num_days_from_monday() as usize;
                let date = format!("{}({})", now.format("%m-%d"), weekdays[day]);
                field(
                    draw,
                    &date,
                    [left, if stacked { y + 8. } else { y }, 46.],
                    if stacked { 10. } else { 13. },
                    SOFT,
                )?;
            }
        }
        if let Some((lamp, remain, _)) = &self.traffic {
            let x = left + if clock { 52. } else { 0. };
            return traffic(draw, [x, y, right], lamp, remain);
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
            road_name(
                draw,
                road,
                [f64::from(rect.x) + 127., f64::from(rect.y) + 75.],
            )?;
        }
        let Some(row) = side_fit::row(left, right, clock, route.is_some(), usage.len()) else {
            return Ok(());
        };
        let temps = device.get_cpu_temp_c().map_err(crate::Error::from)?;
        let mean = temps.iter().map(f64::from).sum::<f64>() / f64::from(temps.len().max(1));
        let cpu = if temps.is_empty() || !mean.is_finite() {
            "--".into()
        } else {
            format!("{mean:.0}°")
        };
        let ratio = format!(
            "{:.1}",
            messages::live_parameters(&messages.state)?.get_steer_ratio()
        );
        let mut cell = |value: &str, offset: f64, width: f64, size: f64, tint| {
            field(
                draw,
                value,
                [row.x + row.scale * offset, y, width * row.scale],
                size * row.scale,
                tint,
            )
        };
        cell("CPU", 0., 25., 12., SOFT)?;
        cell(&cpu, 29., 29., 15., WHITE)?;
        cell("SR", 68., 17., 12., SOFT)?;
        cell(&ratio, 89., 30., 15., WHITE)?;
        if let Some(route) = route {
            cell("rte", 127., 17., 12.5, SOFT)?;
            cell(&route, 148., 25., 15., WHITE)?;
        }
        usage_bars::paint(
            draw,
            [row.bars_x, y - 9.],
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

fn road_name(draw: &mut dyn Draw, road: &str, [x, y]: [f64; 2]) -> Result<(), Error> {
    let font = 13.;
    let road = text_layout::elide(
        draw,
        Font::Display,
        road,
        font / draw.font_scale(),
        0.,
        170.,
        false,
    );
    let width = f64::from(draw.measure(Font::Display, &road, math::float(font), 0.).x).min(170.);
    draw.rounded(
        Rect {
            x: math::float(x),
            y: math::float(y),
            width: math::float(width + 12.),
            height: 18.,
        },
        0.4,
        color(9, 18, 25, 225),
    )?;
    field(draw, &road, [x + 6., y + 9., width], font, WHITE)
}

/// A live countdown takes the debug row, never the status icons or the clock.
fn traffic(
    draw: &mut dyn Draw,
    [x, y, right]: [f64; 3],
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
    let scale = ((right - x) / 132.).clamp(0., 1.);
    if scale <= 0. {
        return Ok(());
    }
    if let Some(mark) = mark {
        field(draw, mark, [x, y, 21. * scale], 21. * scale, tint)?;
    } else {
        draw.circle(
            Point {
                x: math::float(x + 10. * scale),
                y: math::float(y),
            },
            math::float(8. * scale),
            tint,
        )?;
    }
    field(
        draw,
        label,
        [x + 23. * scale, y, 44. * scale],
        15. * scale,
        WHITE,
    )?;
    field(
        draw,
        remain,
        [x + 70. * scale, y, 44. * scale],
        23. * scale,
        tint,
    )?;
    field(
        draw,
        "초",
        [x + 116. * scale, y, 16. * scale],
        14. * scale,
        SOFT,
    )
}
