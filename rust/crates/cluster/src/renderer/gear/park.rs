//! Parked screen (gear P), carrot `_ev6_draw_park_screen` (v13/v16/v17).
use super::{weather, Palette, DESIGN_HEIGHT, DESIGN_WIDTH};
use crate::models::{ClusterUiState, EnergyGaugeLabel};
use crate::renderer::{
    display::{display_speed, format_trip_distance, speed_unit},
    graphics::{color, rect},
    Anchor, ClusterUiRenderer, Point, Rect, Result,
};
use chrono::{Datelike, Timelike};

const WEEKDAYS_KO: [&str; 7] = ["월", "화", "수", "목", "금", "토", "일"];

fn rgb(color: [u8; 3]) -> [u8; 4] {
    [color[0], color[1], color[2], 255]
}

/// `_ev6_park_duration_text`.
fn duration_text(seconds: f64, korean: bool) -> String {
    let rounded = (seconds.max(0.0) / 60.0).round_ties_even();
    #[expect(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "non-negative whole minutes"
    )]
    let minutes = rounded as u64;
    match (minutes >= 60, korean) {
        (true, true) => format!("{}시간 {:02}분", minutes / 60, minutes % 60),
        (false, true) => format!("{minutes}분"),
        (true, false) => format!("{}h {:02}m", minutes / 60, minutes % 60),
        (false, false) => format!("{minutes}m"),
    }
}

struct LocalTime {
    month: u32,
    day: u32,
    weekday: usize,
    clock: String,
    english_date: String,
}

fn local_time(offset: Option<i32>) -> LocalTime {
    fn parts<T: Datelike + Timelike>(now: &T, english_date: String) -> LocalTime {
        LocalTime {
            month: now.month(),
            day: now.day(),
            weekday: usize::try_from(now.weekday().num_days_from_monday()).unwrap_or(0),
            clock: format!("{:02}:{:02}", now.hour(), now.minute()),
            english_date,
        }
    }
    if let Some(offset) = offset.and_then(chrono::FixedOffset::east_opt) {
        let now = chrono::Utc::now().with_timezone(&offset);
        parts(&now, now.format("%a, %b %d").to_string())
    } else {
        let now = chrono::Local::now();
        parts(&now, now.format("%a, %b %d").to_string())
    }
}

impl ClusterUiRenderer {
    pub(super) fn gear_background(&mut self, colors: Palette) -> Result<()> {
        self.gfx.clear(rgb(colors.bg_bot))?;
        self.gfx.push_matrix()?;
        let result = self
            .gfx
            .scale(self.width / DESIGN_WIDTH, self.height / DESIGN_HEIGHT, 1.0)
            .and_then(|()| {
                let top = color(rgb(colors.bg_top));
                let bottom = color(rgb(colors.bg_bot));
                self.gfx.backend()?.gradient(
                    rect(Rect::new(0.0, 0.0, DESIGN_WIDTH, DESIGN_HEIGHT))?,
                    // Surface order is (top-left, bottom-left, top-right,
                    // bottom-right) onto raylib's (tl, bl, br, tr).
                    [top, bottom, bottom, top],
                );
                Ok(())
            });
        let pop = self.gfx.pop_matrix();
        result.and(pop)
    }

    /// `rl.draw_ellipse` with integer centre and radii.
    pub(super) fn gear_ellipse(
        &mut self,
        center: (f64, f64),
        radii: (f64, f64),
        tint: [u8; 4],
    ) -> Result<()> {
        let (rx, ry) = (radii.0.trunc(), radii.1.trunc());
        if rx <= 0.0 || ry <= 0.0 {
            return Ok(());
        }
        self.gfx.push_matrix()?;
        let result = self
            .gfx
            .translate(center.0.trunc(), center.1.trunc(), 0.0)
            .and_then(|()| self.gfx.scale(rx / ry, 1.0, 1.0))
            .and_then(|()| self.gfx.circle(Point { x: 0.0, y: 0.0 }, ry, tint));
        let pop = self.gfx.pop_matrix();
        result.and(pop)
    }

    pub(super) fn draw_park_screen(&mut self, state: &ClusterUiState) -> Result<()> {
        let colors = self.palette();
        self.gear_background(colors)?;
        self.gfx.push_matrix()?;
        let result = self
            .gfx
            .scale(self.width / DESIGN_WIDTH, self.height / DESIGN_HEIGHT, 1.0)
            .and_then(|()| self.draw_park_contents(state, colors));
        let pop = self.gfx.pop_matrix();
        result.and(pop)
    }

    fn draw_park_contents(&mut self, state: &ClusterUiState, colors: Palette) -> Result<()> {
        let korean = self.korean();
        let dark = self.current_theme().is_dark;
        // left: date, clock, gear
        let now = local_time(self.gear.utc_offset_seconds);
        let date = if korean {
            format!(
                "{}월 {}일 {}요일",
                now.month,
                now.day,
                WEEKDAYS_KO[now.weekday % 7]
            )
        } else {
            now.english_date.clone()
        };
        self.draw_text(&date, 70.0, 92.0, 34.0, rgb(colors.muted), Anchor::Left)?;
        self.draw_text(
            &now.clock,
            64.0,
            170.0,
            108.0,
            rgb(colors.text),
            Anchor::Left,
        )?;
        let weather = weather::snapshot(state.weather_position);
        let mut gear_y = 300.0;
        if let Some(weather) = &weather {
            self.draw_weather(weather, colors, dark)?;
            gear_y = 400.0;
        }
        self.draw_text("P", 70.0, gear_y, 64.0, rgb(colors.accent), Anchor::Left)?;
        self.draw_text(
            if korean { "주차" } else { "Park" },
            130.0,
            gear_y + 4.0,
            30.0,
            rgb(colors.muted),
            Anchor::Left,
        )?;
        // Never infer the EV6 CAN layout from the fallback picture.
        if state.energy_gauge_label == EnergyGaugeLabel::Battery {
            if let Some(soc) = state.fuel_gauge {
                self.draw_battery(soc, 236.0, gear_y + 2.0, colors)?;
            }
        }

        // centre: car image on a soft floor shadow
        let (car_cx, car_bottom, car_h) = (790.0, 412.0, 350.0);
        for i in 0..12 {
            let k = 1.0 - f64::from(i) * 0.045;
            self.gear_ellipse(
                (car_cx, car_bottom - 10.0),
                (330.0 * k, 30.0 * k),
                [0, 0, 0, if dark { 8 } else { 7 }],
            )?;
        }
        self.draw_park_car(state, (car_cx, car_bottom, car_h), dark)?;
        self.draw_park_tyres(state, colors, dark)?;
        self.draw_park_trip(state, colors)
    }

    fn draw_park_tyres(
        &mut self,
        state: &ClusterUiState,
        colors: Palette,
        dark: bool,
    ) -> Result<()> {
        let korean = self.korean();
        // tyre pressures, top view
        let (cx, cy) = (1290.0, 290.0);
        self.draw_top_view_car(cx, cy, dark, colors)?;
        let tpms = &state.tpms;
        for (value, dx, dy) in [
            (tpms.fl, -70.0, -34.0),
            (tpms.fr, 70.0, -34.0),
            (tpms.rl, -70.0, 34.0),
            (tpms.rr, 70.0, 34.0),
        ] {
            let text = value
                .filter(|value| *value > 0.0)
                .map_or_else(|| "--".to_owned(), |value| format!("{value:.0}"));
            self.draw_text(
                &text,
                cx + dx,
                cy + dy,
                30.0,
                rgb(colors.text),
                Anchor::Center,
            )?;
        }
        self.draw_text(
            if korean {
                "공기압 (psi)"
            } else {
                "Tyres (psi)"
            },
            cx,
            cy + 86.0,
            22.0,
            rgb(colors.muted),
            Anchor::Center,
        )
    }

    fn draw_park_trip(&mut self, state: &ClusterUiState, colors: Palette) -> Result<()> {
        let korean = self.korean();
        // right: this trip
        let trip = state.trip_report.as_ref();
        let (x0, x1) = (1420.0, 1860.0);
        self.draw_text(
            if korean { "이번 주행" } else { "This trip" },
            x0,
            70.0,
            30.0,
            rgb(colors.muted),
            Anchor::Left,
        )?;
        let metric = self.is_metric;
        let none = || "--".to_owned();
        let rows = [
            (
                if korean { "거리" } else { "Distance" },
                trip.map_or_else(none, |t| format_trip_distance(t.distance_m, metric)),
            ),
            (
                if korean { "시간" } else { "Time" },
                trip.map_or_else(none, |t| duration_text(t.duration_s, korean)),
            ),
            (
                if korean { "평균" } else { "Average" },
                trip.map_or_else(none, |t| {
                    format!(
                        "{:.1} {}",
                        display_speed(t.average_speed_kph, metric),
                        speed_unit(metric)
                    )
                }),
            ),
            (
                if korean { "자동주행" } else { "Automatic" },
                trip.map_or_else(none, |t| format!("{:.0} %", t.auto_ratio_percent)),
            ),
        ];
        let count = rows.len();
        for (i, (label, value)) in rows.into_iter().enumerate() {
            let y = 135.0 + 78.0 * f64::from(u8::try_from(i).unwrap_or(0));
            self.draw_text(label, x0, y, 28.0, rgb(colors.muted), Anchor::Left)?;
            self.draw_text(&value, x1, y, 40.0, rgb(colors.text), Anchor::Right)?;
            if i + 1 < count {
                self.gfx.line(
                    Point { x: x0, y: y + 39.0 },
                    Point { x: x1, y: y + 39.0 },
                    2.0,
                    rgb(colors.line),
                )?;
            }
        }
        if let Some(trip) = trip {
            let summary = if korean {
                format!(
                    "급가속 {} · 급감속 {} · 급코너 {}",
                    trip.hard_accel_count, trip.hard_brake_count, trip.hard_corner_count
                )
            } else {
                format!(
                    "Hard accel {} · brake {} · corner {}",
                    trip.hard_accel_count, trip.hard_brake_count, trip.hard_corner_count
                )
            };
            self.draw_text(&summary, x0, 445.0, 24.0, rgb(colors.muted), Anchor::Left)?;
        }
        Ok(())
    }

    fn draw_park_car(
        &mut self,
        state: &ClusterUiState,
        (car_cx, car_bottom, car_h): (f64, f64, f64),
        dark: bool,
    ) -> Result<()> {
        let ev6 = super::vehicle::ego_model_name(&state.car_fingerprint) == "ev6";
        let photo = if ev6 { self.park_photo(dark) } else { None };
        let texture = match (photo, &self.gear.photo, &self.gear.park_sprite) {
            (Some(index), Some(textures), _) => Some(&textures[index]),
            (_, _, Some((_, Some(sprite)))) => Some(&sprite.texture),
            _ => None,
        };
        let Some(texture) = texture else {
            return Ok(());
        };
        let (width, height) = (f64::from(texture.width), f64::from(texture.height));
        let car_w = car_h * width / height.max(1.0);
        let view = Self::texture_view(texture);
        let source = Rect::new(0.0, 0.0, width, height);
        let destination = Rect::new(car_cx - car_w / 2.0, car_bottom - car_h, car_w, car_h);
        self.gfx
            .texture_pro(view, source, destination, Point::default(), 0.0, [255; 4])
    }

    /// `_ev6_draw_top_view_car`: small top view (front up) for the pressures.
    fn draw_top_view_car(&mut self, cx: f64, cy: f64, dark: bool, colors: Palette) -> Result<()> {
        let tyre = if dark {
            [88, 92, 100, 255]
        } else {
            [70, 74, 82, 255]
        };
        let glass = if dark {
            [70, 76, 86, 255]
        } else {
            [92, 100, 112, 255]
        };
        let body = rgb(colors.card);
        for sx in [-1.0, 1.0] {
            for sy in [-1.0, 1.0] {
                self.gfx.rounded(
                    Rect::new(cx + sx * 25.0 - 5.0, cy + sy * 31.0 - 11.0, 10.0, 22.0),
                    0.6,
                    6,
                    tyre,
                )?;
            }
            self.gear_ellipse((cx + sx * 27.0, cy - 15.0), (5.0, 3.0), body)?;
        }
        self.rounded_rect(
            Rect::new(cx - 24.0, cy - 54.0, 48.0, 108.0),
            22.0,
            rgb(colors.card),
            Some(rgb(colors.line)),
            2.0,
        )?;
        let p = |x: f64, y: f64| Point {
            x: cx + x,
            y: cy + y,
        };
        // windscreen, roof and rear window
        self.gfx
            .triangle(p(-18.0, -24.0), p(-15.0, -9.0), p(18.0, -24.0), glass)?;
        self.gfx
            .triangle(p(18.0, -24.0), p(-15.0, -9.0), p(15.0, -9.0), glass)?;
        self.gfx.rounded(
            Rect::new(cx - 15.0, cy - 6.0, 30.0, 30.0),
            0.25,
            6,
            rgb(colors.line),
        )?;
        self.gfx
            .triangle(p(-15.0, 27.0), p(-17.0, 37.0), p(15.0, 27.0), glass)?;
        self.gfx
            .triangle(p(15.0, 27.0), p(-17.0, 37.0), p(17.0, 37.0), glass)
    }

    /// `_ev6_draw_weather`: [icon] 18°  맑음 / 최고 21°  최저 12°  ● 미세먼지 좋음
    fn draw_weather(
        &mut self,
        weather: &weather::Weather,
        colors: Palette,
        dark: bool,
    ) -> Result<()> {
        self.draw_weather_icon(&weather.kind, 100.0, 272.0, 62.0, dark)?;
        self.draw_text(
            &format!("{:.0}°", weather.temp),
            150.0,
            272.0,
            52.0,
            rgb(colors.text),
            Anchor::Left,
        )?;
        self.draw_text(
            &weather.label,
            262.0,
            276.0,
            30.0,
            rgb(colors.text),
            Anchor::Left,
        )?;
        let line = match (weather.max, weather.min) {
            (Some(max), Some(min)) => format!("최고 {max:.0}°  최저 {min:.0}°"),
            _ => String::new(),
        };
        self.draw_text(&line, 70.0, 330.0, 22.0, rgb(colors.muted), Anchor::Left)?;
        if let Some((label, color)) = weather
            .dust
            .and_then(|grade| weather::DUST_GRADES.get(grade))
        {
            self.gfx
                .circle(Point { x: 262.0, y: 330.0 }, 7.0, rgb(*color))?;
            self.draw_text(
                &format!("미세먼지 {label}"),
                278.0,
                330.0,
                22.0,
                rgb(colors.muted),
                Anchor::Left,
            )?;
        }
        Ok(())
    }

    fn weather_cloud(&mut self, x: f64, y: f64, k: f64, color: [u8; 4]) -> Result<()> {
        let circle = |dx: f64, dy: f64| Point {
            x: (x + dx * k).trunc(),
            y: (y + dy * k).trunc(),
        };
        self.gfx.circle(circle(-0.30, 0.05), 0.26 * k, color)?;
        self.gfx.circle(circle(0.02, -0.12), 0.34 * k, color)?;
        self.gfx.circle(circle(0.34, 0.06), 0.24 * k, color)?;
        self.gfx.rounded(
            Rect::new(x - 0.56 * k, y + 0.02 * k, 1.14 * k, 0.30 * k),
            1.0,
            8,
            color,
        )
    }

    /// `_ev6_draw_weather_icon`.
    fn draw_weather_icon(
        &mut self,
        kind: &str,
        cx: f64,
        cy: f64,
        s: f64,
        dark: bool,
    ) -> Result<()> {
        let sun = [255, 184, 0, 255];
        let cloud = if dark {
            [208, 213, 220, 255]
        } else {
            [176, 184, 194, 255]
        };
        let cloud_hi = if dark {
            [236, 238, 241, 255]
        } else {
            [214, 219, 226, 255]
        };
        if matches!(kind, "clear" | "partly") {
            let (sx, sy, r) = if kind == "clear" {
                (cx, cy, 0.36 * s)
            } else {
                (cx - 0.18 * s, cy - 0.16 * s, 0.26 * s)
            };
            for i in 0..8 {
                let a = f64::from(i) * std::f64::consts::FRAC_PI_4;
                self.gfx.line(
                    Point {
                        x: sx + a.cos() * r * 1.35,
                        y: sy + a.sin() * r * 1.35,
                    },
                    Point {
                        x: sx + a.cos() * r * 1.75,
                        y: sy + a.sin() * r * 1.75,
                    },
                    0.07 * s,
                    sun,
                )?;
            }
            self.gfx.circle(
                Point {
                    x: sx.trunc(),
                    y: sy.trunc(),
                },
                r,
                sun,
            )?;
            if kind == "partly" {
                self.weather_cloud(cx + 0.10 * s, cy + 0.12 * s, s * 0.85, cloud_hi)?;
            }
            return Ok(());
        }
        self.weather_cloud(cx, cy - 0.08 * s, s, cloud)?;
        if kind == "rain" {
            for i in 0..3 {
                let x = cx - 0.30 * s + f64::from(i) * 0.30 * s;
                self.gfx.line(
                    Point {
                        x: x + 0.06 * s,
                        y: cy + 0.36 * s,
                    },
                    Point {
                        x: x - 0.04 * s,
                        y: cy + 0.56 * s,
                    },
                    0.07 * s,
                    [64, 156, 255, 255],
                )?;
            }
        } else if kind == "snow" {
            for i in 0..3 {
                self.gfx.circle(
                    Point {
                        x: (cx - 0.30 * s + f64::from(i) * 0.30 * s).trunc(),
                        y: (cy + 0.48 * s).trunc(),
                    },
                    0.07 * s,
                    [170, 205, 255, 255],
                )?;
            }
        }
        Ok(())
    }

    /// `_ev6_draw_battery`: the existing normalized `fuelGauge` (0..1).
    fn draw_battery(&mut self, soc: f64, x: f64, cy: f64, colors: Palette) -> Result<()> {
        let level = soc.clamp(0.0, 1.0) * 100.0;
        let color = if level < 15.0 {
            [255, 59, 48, 255]
        } else if level < 30.0 {
            [255, 159, 10, 255]
        } else {
            [52, 199, 89, 255]
        };
        let (w, h) = (50.0, 24.0);
        self.rounded_rect(
            Rect::new(x, cy - h / 2.0, w, h),
            6.0,
            rgb(colors.card),
            Some(rgb(colors.muted)),
            2.0,
        )?;
        self.gfx.rounded(
            Rect::new(x + w + 1.0, cy - 5.0, 4.0, 10.0),
            0.5,
            4,
            rgb(colors.muted),
        )?;
        if level > 0.0 {
            self.gfx.rounded(
                Rect::new(
                    x + 4.0,
                    cy - h / 2.0 + 4.0,
                    ((w - 8.0) * level / 100.0).max(3.0),
                    h - 8.0,
                ),
                0.3,
                4,
                color,
            )?;
        }
        self.draw_text(
            &format!("{}%", level.trunc()),
            x + w + 16.0,
            cy,
            34.0,
            rgb(colors.text),
            Anchor::Left,
        )
    }

    /// Draws a sprite (already placed for the frame) in window pixels.
    pub(super) fn draw_sprite(
        &mut self,
        view: crate::renderer::TextureView,
        size: (f64, f64),
        placement: (f64, f64, f64, f64),
    ) -> Result<()> {
        let (x, y, w, h) = placement;
        self.gfx.texture_pro(
            view,
            Rect::new(0.0, 0.0, size.0, size.1),
            Rect::new(x, y, w, h),
            Point::default(),
            0.0,
            [255; 4],
        )
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn duration_text_follows_carrot() {
        assert_eq!(super::duration_text(59.0 * 60.0, true), "59분");
        assert_eq!(super::duration_text(125.0 * 60.0, true), "2시간 05분");
        assert_eq!(super::duration_text(30.0, false), "0m");
        assert_eq!(super::duration_text(-5.0, false), "0m");
    }
}
