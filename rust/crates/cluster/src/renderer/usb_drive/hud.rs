//! Widgets of the USB driving screen, in the 1920x480 design space.
use super::path::BLINK;
use crate::{
    config::{AMBER, GREEN, MAX_SPEED_KPH, RED, VEHICLE_NAVI},
    models::{ClusterUiState, CruiseDisplayState, DriverEyes},
    renderer::{
        display::{display_speed, format_navi_distance, speed_unit},
        tokens::{NAVI_LIVE_PANEL_X, SPEED_EV_FONT_SIZE, TPMS_STATUS_VALUE_CENTER_Y},
        world::vehicle_distance_m,
        Anchor, ClusterUiRenderer, Point, Rect, Result, Ring, StrokeStyle,
    },
    scene::{math::clamp, VehicleBox},
};
use num_traits::{AsPrimitive, ToPrimitive};
use openpilot_startup_ui::renderer::RawTextDraw;

const WHITE: [u8; 3] = [247, 245, 242];
const LIVE: [u8; 3] = [82, 242, 154];
const GOLD: [u8; 3] = [245, 200, 76];
const DANGER: [u8; 3] = [240, 56, 78];
const ENGAGED: [u8; 3] = [240, 130, 62];
const DIM: [u8; 3] = [154, 148, 138];
const LINK_OFF: [u8; 3] = [126, 123, 118];
const LINK_SKY: [u8; 3] = [131, 214, 255];
const ROUTE_MINT: [u8; 3] = [101, 225, 204];
const VEHICLE_NAV_PINK: [u8; 3] = [255, 137, 213];
const TEMP_WARNING: [u8; 3] = [199, 125, 255];
const INK: [u8; 3] = [6, 10, 14];
const STROKE: StrokeStyle = StrokeStyle {
    color: [6, 10, 14, 255],
    width: 2,
    anchor: Anchor::Center,
    cache: false,
};

/// How `usb_type` places and fits one text.
#[derive(Clone, Copy)]
pub(in crate::renderer) struct Type {
    /// 0 left of `x`, 0.5 centred, 1 right of it.
    pub align: f64,
    pub heavy: bool,
    pub shadow: bool,
    /// Shrinks the text to this width, 0 for no limit.
    pub room: f64,
}
impl Type {
    pub const PLAIN: Self = Self {
        align: 0.,
        heavy: false,
        shadow: true,
        room: 0.,
    };
}

/// C4 `lead_box::LeadLevel`, in metres and seconds.
#[must_use]
pub(in crate::renderer) fn lead_text_color(vehicle: &VehicleBox, ego_kph: f64) -> [u8; 4] {
    let distance = vehicle_distance_m(vehicle);
    let relative = vehicle
        .relative_speed_mps
        .or_else(|| vehicle.absolute_speed_kph.map(|kph| (kph - ego_kph) / 3.6));
    let ttc = relative
        .filter(|relative| *relative < -0.3)
        .map_or(f64::INFINITY, |relative| distance / -relative);
    let [r, g, b] = if vehicle.longitudinal_m.is_none() || distance < 0. {
        WHITE
    } else if distance < 6.5 || ttc < 3. {
        [242, 103, 119]
    } else if distance < 11. || ttc < 6. {
        GOLD
    } else {
        WHITE
    };
    [r, g, b, 255]
}

fn temperature_color(celsius: Option<f64>) -> [u8; 3] {
    match celsius.filter(|value| value.is_finite()) {
        None => LINK_OFF,
        Some(value) if value >= 90. => RED,
        Some(value) if value >= 75. => TEMP_WARNING,
        Some(_) => LIVE,
    }
}

fn cruise_visible(state: &ClusterUiState) -> bool {
    state.cruise_kph.is_some() && state.cruise_display_state != CruiseDisplayState::Off
}

fn whole(value: f64) -> String {
    let value = value.round_ties_even();
    if value == 0. {
        "0".into()
    } else {
        format!("{value:.0}")
    }
}

impl ClusterUiRenderer {
    /// Text in a HUD face, centred on `y`. Returns its right edge and baseline.
    pub(in crate::renderer) fn usb_type(
        &mut self,
        text: &str,
        [x, y]: [f64; 2],
        mut size: f64,
        color: [u8; 3],
        options: Type,
    ) -> Result<(f64, f64)> {
        let Some(faces) = self.usb.faces else {
            return Ok((x, y));
        };
        let font = faces[usize::from(options.heavy)];
        let measure = |renderer: &mut Self, size: f64| -> Result<(f64, f64)> {
            let value = renderer.gfx.backend()?.raw_font_measure(
                font,
                text,
                size.as_(),
                (-size * 0.025).as_(),
            )?;
            Ok((f64::from(value.x), f64::from(value.y)))
        };
        let mut extent = measure(self, size)?;
        if options.room > 0. && extent.0 > options.room {
            size *= options.room / extent.0;
            extent = measure(self, size)?;
        }
        let x = (x - extent.0 * options.align).round_ties_even();
        let y = (y - extent.1 * 0.5).round_ties_even();
        let mut draw = |dx: f64, dy: f64, color: [u8; 4]| -> Result<()> {
            Ok(self.gfx.backend()?.raw_text(RawTextDraw {
                font,
                text,
                position: openpilot_startup_ui::geometry::Point {
                    x: (x + dx).as_(),
                    y: (y + dy).as_(),
                },
                size: size.as_(),
                spacing: (-size * 0.025).as_(),
                color: u32::from_le_bytes(color),
            })?)
        };
        if options.shadow {
            for (dx, dy) in [(-1., -1.), (1., -1.), (-1., 2.), (1., 2.)] {
                draw(dx, dy, [INK[0], INK[1], INK[2], 210])?;
            }
        }
        draw(0., 0., [color[0], color[1], color[2], 255])?;
        Ok((x + extent.0, y + extent.1 * 0.8))
    }

    pub(in crate::renderer) fn draw_usb_speed_block(
        &mut self,
        state: &ClusterUiState,
        tpms_offset: f64,
    ) -> Result<()> {
        self.draw_usb_side_warnings(state)?;
        self.draw_usb_cruise(state)?;
        let speed = state.display_speed_kph.unwrap_or(state.speed_kph);
        let speed = whole(display_speed(
            clamp(speed, 0., MAX_SPEED_KPH),
            self.is_metric,
        ));
        let centred = Type {
            align: 0.5,
            heavy: true,
            room: 211.,
            ..Type::PLAIN
        };
        let (right, baseline) = self.usb_type(&speed, [110., 328.], 202., WHITE, centred)?;
        self.usb_type(
            speed_unit(self.is_metric),
            [right + 6., baseline - 10.],
            25.,
            WHITE,
            Type::PLAIN,
        )?;
        let heavy = Type {
            heavy: true,
            ..Type::PLAIN
        };
        let gear = state.gear_text.as_deref().unwrap_or("");
        self.usb_type(gear, [34., 435.], 46., WHITE, heavy)?;
        self.draw_usb_mode(state)?;
        self.draw_usb_gap(state)?;
        self.draw_usb_speed_sign(state)?;
        if let Some((turn, distance)) = state.usb.turn_guide {
            self.draw_usb_turn_guide(turn, distance.as_())?;
        }
        self.draw_usb_signal_lamp(state.traffic_state)?;
        if state.ev_mode_valid && state.ev_mode_active {
            self.draw_text_with_stroke(
                "EV",
                right + 37.,
                baseline - 45.,
                SPEED_EV_FONT_SIZE,
                GREEN,
                StrokeStyle {
                    color: [5, 9, 12, 255],
                    cache: true,
                    ..STROKE
                },
            )?;
        }
        self.gfx.push_matrix()?;
        let tpms = self
            .gfx
            .translate(tpms_offset, 0., 0.)
            .and_then(|()| self.draw_tpms_status(state));
        let pop = self.gfx.pop_matrix();
        tpms.and(pop)?;
        let badge_y = if state.usb.speed_camera.is_some() {
            187.
        } else {
            144.
        };
        if let Some(curve) = state
            .vehicle_navi_curve_speed_kph
            .filter(|speed| *speed > 0. && *speed < 250.)
        {
            let label = if state.vehicle_navi_curve_is_ramp {
                "RAMP"
            } else {
                "CURVE"
            };
            let text = format!("{label} {:.0}", display_speed(curve, self.is_metric));
            let right_aligned = Type {
                align: 1.,
                ..Type::PLAIN
            };
            self.usb_type(&text, [900., badge_y], 28., VEHICLE_NAVI, right_aligned)?;
        }
        if !state.vehicle_navi_junction_badge.is_empty() {
            self.draw_text_with_stroke(
                &state.vehicle_navi_junction_badge,
                850.,
                badge_y + 37.,
                25.,
                VEHICLE_NAVI,
                STROKE,
            )?;
        }
        Ok(())
    }

    /// Both hazard lights share a phase; a blind spot wins only on its side.
    fn draw_usb_side_warnings(&mut self, state: &ClusterUiState) -> Result<()> {
        let phase = (self.started.elapsed().as_secs_f64() * 1.5).fract() / 0.65;
        for (index, (spot, signal)) in [
            (state.left_blindspot, state.left_signal),
            (state.right_blindspot, state.right_signal),
        ]
        .into_iter()
        .enumerate()
        {
            let x = if index == 0 { 0. } else { NAVI_LIVE_PANEL_X };
            if spot {
                let color = if state.usb.blindspot_confirmed[index] {
                    DANGER
                } else {
                    GOLD
                };
                self.draw_side_light(x, color, None)?;
            } else if signal && phase < 1. {
                self.draw_side_light(x, BLINK, Some(phase))?;
            }
        }
        Ok(())
    }

    fn draw_usb_cruise(&mut self, state: &ClusterUiState) -> Result<()> {
        let cruise = cruise_visible(state);
        let target = state.cruise_override_kph.filter(|_| cruise);
        let engaged = state.cruise_display_state == CruiseDisplayState::Engaged;
        let color = match (cruise, state.usb.driver_override, engaged) {
            (true, true, _) => WHITE,
            (true, false, true) => LIVE,
            _ => DIM,
        };
        let text = match state.cruise_kph.filter(|_| cruise) {
            Some(kph) => whole(display_speed(kph.as_(), self.is_metric)),
            None => "--".into(),
        };
        let set = Type {
            heavy: true,
            room: if target.is_some() { 116. } else { 196. },
            ..Type::PLAIN
        };
        self.usb_type(&text, [17., 219.], 77., color, set)?;
        let Some(target) = target else {
            return Ok(());
        };
        let tint = if matches!(state.cruise_override_color_mode, 0 | 2) {
            GOLD
        } else {
            [230, 226, 218]
        };
        let centred = Type {
            align: 0.5,
            heavy: true,
            room: 81.,
            ..Type::PLAIN
        };
        let value = whole(display_speed(target, self.is_metric));
        self.usb_type(&value, [181., 225.], 50., tint, centred)?;
        let reason = state.cruise_override_label.as_deref().unwrap_or("");
        if reason.is_ascii() {
            let label = Type {
                align: 0.5,
                room: 98.,
                ..Type::PLAIN
            };
            self.usb_type(reason, [181., 185.], 25., tint, label)?;
        } else {
            let reason = self.ellipsize_text(reason, 23., 98.)?;
            self.draw_text_with_stroke(&reason, 181., 185., 23., tint, STROKE)?;
        }
        Ok(())
    }

    fn draw_usb_mode(&mut self, state: &ClusterUiState) -> Result<()> {
        let (text, color) = if let Some(color) = state.carrot_cruise_color {
            let text = if state.usb.carrot_plus {
                "Carrot+"
            } else {
                "Carrot"
            };
            if color == [0, 255, 0, 230] {
                (text, LIVE)
            } else {
                (text, [color[0], color[1], color[2]])
            }
        } else {
            let key = match state.driving_mode {
                Some(1) => "driving_mode_eco",
                Some(2) => "driving_mode_safe",
                Some(3) => "driving_mode_normal",
                Some(4) => "driving_mode_sport",
                _ => return Ok(()),
            };
            (self.text(key), WHITE)
        };
        if text.is_ascii() {
            let options = Type {
                heavy: true,
                room: 169.,
                ..Type::PLAIN
            };
            self.usb_type(text, [81., 435.], 43., color, options)?;
        } else {
            let text = self.ellipsize_text(text, 30., 163.)?;
            let style = StrokeStyle {
                anchor: Anchor::Left,
                ..STROKE
            };
            self.draw_text_with_stroke(&text, 81., 435., 30., color, style)?;
        }
        Ok(())
    }

    fn draw_usb_gap(&mut self, state: &ClusterUiState) -> Result<()> {
        let Some(gap) = state.cruise_gap.filter(|gap| *gap != 0) else {
            return Ok(());
        };
        let on = if state.usb.driver_override {
            WHITE
        } else if state.cruise_display_state == CruiseDisplayState::Engaged {
            ENGAGED
        } else {
            DIM
        };
        for (index, x) in [266., 295., 324., 353.].into_iter().enumerate() {
            let color = if i64::try_from(index).is_ok_and(|index| index < gap) {
                on
            } else {
                [82, 85, 87]
            };
            self.rounded_rect(Rect::new(x, 428., 24., 14.), 5., color, None, 0.)?;
        }
        Ok(())
    }

    fn draw_usb_speed_sign(&mut self, state: &ClusterUiState) -> Result<()> {
        const DARK: [u8; 3] = [17, 21, 26];
        let (cx, cy) = (860., 61.);
        let (limit, distance) = match state.usb.speed_camera {
            Some((limit, distance)) => (limit, Some(distance)),
            None => (state.speed_limit_kph, None),
        };
        let distance = distance.filter(|distance| *distance != 0);
        let limit = limit.filter(|limit| *limit != 0);
        if let Some(limit) = limit {
            let rings: &[(f64, [u8; 3])] = if distance.is_some() {
                &[
                    (48., DARK),
                    (46., WHITE),
                    (43., [224, 47, 52]),
                    (34., WHITE),
                ]
            } else {
                &[(40., [177, 187, 197]), (37., [30, 34, 39])]
            };
            for (radius, color) in rings {
                self.gfx.circle(Point::new(cx, cy), *radius, *color)?;
            }
            let value = whole(display_speed(limit.as_(), self.is_metric));
            let options = Type {
                align: 0.5,
                heavy: true,
                shadow: false,
                room: 59.,
            };
            let (size, color) = if distance.is_some() {
                (49., INK)
            } else {
                (42., WHITE)
            };
            self.usb_type(&value, [cx, cy + 1.], size, color, options)?;
        }
        let Some(distance) = distance else {
            return Ok(());
        };
        let distance: f64 = distance.as_();
        // An older sender may give only the distance: never guess a limit.
        let y = if limit.is_some() { 136. } else { cy };
        self.rounded_rect(Rect::new(cx - 70., y - 22., 140., 45.), 41., DARK, None, 0.)?;
        let x = cx - 43.;
        let color = if distance <= 100. { DANGER } else { GOLD };
        self.rounded_rect(Rect::new(x - 14., y - 9., 28., 20.), 8., color, None, 0.)?;
        self.rounded_rect(Rect::new(x - 8., y - 13., 13., 7.), 4., color, None, 0.)?;
        self.gfx.circle(Point::new(x, y + 1.), 7., DARK)?;
        self.gfx.circle(Point::new(x, y + 1.), 4., color)?;
        let text = format_navi_distance(distance, self.is_metric);
        let options = Type {
            align: 0.5,
            shadow: false,
            room: 83.,
            ..Type::PLAIN
        };
        self.usb_type(&text, [cx + 16., y + 1.], 34., WHITE, options)?;
        Ok(())
    }

    /// Below the traffic light, above TPMS. Left and right mirror one shape.
    fn draw_usb_turn_guide(&mut self, turn: i64, distance: f64) -> Result<()> {
        let (x, y) = (1008., 208.);
        if turn == 6 {
            let options = Type {
                align: 0.5,
                heavy: true,
                ..Type::PLAIN
            };
            self.usb_type("TG", [x, y], 64., WHITE, options)?;
        } else {
            let side = if matches!(turn, 1 | 3) { -1. } else { 1. };
            self.draw_usb_arrow(turn, [x, y], side, 21., 4., INK)?;
            self.draw_usb_arrow(turn, [x, y], side, 15., 0., WHITE)?;
        }
        let text = format_navi_distance(distance, self.is_metric);
        let options = Type {
            align: 0.5,
            room: 165.,
            ..Type::PLAIN
        };
        self.usb_type(&text, [x, 288.], 46., WHITE, options)?;
        Ok(())
    }

    fn draw_usb_arrow(
        &mut self,
        turn: i64,
        [x, y]: [f64; 2],
        side: f64,
        width: f64,
        pad: f64,
        color: [u8; 3],
    ) -> Result<()> {
        let point = |(dx, dy): (f64, f64)| Point::new(x + side * dx, y + dy);
        let line = |renderer: &mut Self, a, b| -> Result<()> {
            let (a, b) = (point(a), point(b));
            renderer.gfx.line(a, b, width, color)?;
            renderer.gfx.circle(a, width * 0.5, color)?;
            renderer.gfx.circle(b, width * 0.5, color)
        };
        let arc = |renderer: &mut Self, center, radius: f64, start, end| {
            renderer.gfx.ring(Ring {
                center: point(center),
                inner: radius - width / 2.,
                outer: radius + width / 2.,
                start,
                end,
                segments: 24,
                color: [color[0], color[1], color[2], 255],
            })
        };
        let head = |renderer: &mut Self, a, mut b, mut c| {
            if side < 0. {
                std::mem::swap(&mut b, &mut c);
            }
            renderer.gfx.triangle(point(a), point(b), point(c), color)
        };
        match turn {
            1 | 2 => {
                line(self, (-22., 29.), (-22., 1.))?;
                let (start, end) = if side > 0. {
                    (180., 270.)
                } else {
                    (270., 360.)
                };
                arc(self, (-4., 1.), 18., start, end)?;
                line(self, (-4., -17.), (14., -17.))?;
                head(
                    self,
                    (44. + pad, -17.),
                    (10. - pad, -46. - pad),
                    (10. - pad, 12. + pad),
                )
            }
            3 | 4 => {
                line(self, (-23., 30.), (-23., 8.))?;
                line(self, (-23., 8.), (13., -21.))?;
                head(
                    self,
                    (39. + pad, -43. - pad),
                    (-9. - pad, -37. - pad),
                    (34. + pad, 5. + pad),
                )
            }
            5 => {
                arc(self, (0., -5.), 24., 0., 360.)?;
                for (dx, dy) in [(0., 1.), (-1., 0.), (0., -1.), (1., 0.)] {
                    line(self, (24. * dx, -5. + 24. * dy), (36. * dx, -5. + 36. * dy))?;
                }
                Ok(())
            }
            7 => {
                line(self, (23., 32.), (23., -10.))?;
                arc(self, (0., -10.), 23., 180., 360.)?;
                line(self, (-23., -10.), (-23., 6.))?;
                head(
                    self,
                    (-23., 38. + pad),
                    (1. + pad, 4. - pad),
                    (-47. - pad, 4. - pad),
                )
            }
            8 => {
                line(self, (-24., 32.), (-24., -37.))?;
                head(
                    self,
                    (35. + pad, -19.),
                    (-24. - pad, -44. - pad),
                    (-24. - pad, 6. + pad),
                )
            }
            _ => Ok(()),
        }
    }

    fn draw_usb_signal_lamp(&mut self, state: i64) -> Result<()> {
        let center = Point::new(1010., 60.);
        if openpilot_ui_core::signal_display::display_requested() {
            let (color, held, _) = openpilot_ui_core::signal_display::signal_display_status();
            let [r, g, b] = [
                [160, 165, 170],
                [255, 75, 75],
                [60, 255, 120],
                [255, 185, 40],
            ]
            .get(usize::from(color))
            .copied()
            .unwrap_or([160, 165, 170]);
            let mut ring = Ring {
                center,
                inner: 31.,
                outer: 35.,
                start: 0.,
                end: 360.,
                segments: 64,
                color: [INK[0], INK[1], INK[2], 255],
            };
            self.gfx.ring(ring)?;
            ring.inner = 32.;
            ring.color = [r, g, b, if held { 140 } else { 255 }];
            self.gfx.ring(ring)?;
        }
        match state {
            1 => self.gfx.circle(center, 27., DANGER),
            2 => self.gfx.circle(center, 27., [66, 194, 133]),
            _ => Ok(()),
        }
    }

    /// Replaces the top status row of the old screen.
    pub(in crate::renderer) fn draw_usb_drive_status(
        &mut self,
        state: &ClusterUiState,
    ) -> Result<()> {
        self.draw_lfa_status_icon(state, 100.)?;
        if let Some(clock) = state.center_clock_text.as_deref().filter(|t| !t.is_empty()) {
            let clock: String = clock.chars().take(5).collect();
            let heavy = Type {
                heavy: true,
                ..Type::PLAIN
            };
            self.usb_type(&clock, [121., 54.], 59., WHITE, heavy)?;
            let date = self.usb_date(chrono::Local::now().date_naive());
            self.usb_type(&date, [123., 100.], 32., WHITE, Type::PLAIN)?;
        }
        self.draw_usb_links(state)?;
        if let Some(celsius) = state.cpu_temp_c {
            let color = temperature_color(Some(celsius).filter(|_| state.usb.cpu_temp_current));
            let text = format!("CPU {celsius:.0}°");
            let options = Type {
                room: 104.,
                ..Type::PLAIN
            };
            self.usb_type(&text, [299., 84.], 26., color, options)?;
        }
        if state.egpu_active || !state.external_compute_label.is_empty() {
            let label = if state.egpu_active {
                "eGPU"
            } else {
                &state.external_compute_label
            };
            self.usb_type(label, [415., 84.], 26., LIVE, Type::PLAIN)?;
        }
        if state.alert.as_ref().is_none_or(|alert| alert.size == 0) {
            if let Some(eyes) = &state.usb.eyes {
                self.draw_usb_eyes(eyes)?;
            }
        }
        Ok(())
    }

    fn usb_date(&self, date: chrono::NaiveDate) -> String {
        if self.language == "ko" {
            let day = chrono::Datelike::weekday(&date).num_days_from_monday();
            let day = "월화수목금토일"
                .chars()
                .nth(day.to_usize().unwrap_or(0))
                .unwrap_or(' ');
            format!("{}({day})", date.format("%m-%d"))
        } else {
            date.format("%m-%d %a").to_string()
        }
    }

    /// The four C3 indicators keep fixed slots, then the network.
    fn draw_usb_links(&mut self, state: &ClusterUiState) -> Result<()> {
        let centred = Type {
            align: 0.5,
            ..Type::PLAIN
        };
        let on = |active, color| if active { color } else { LINK_OFF };
        self.usb_type(
            "GPS",
            [326., 41.],
            31.,
            on(state.usb.gps_fix, LINK_SKY),
            centred,
        )?;
        let external = state.external_nav_active
            || state
                .navi_dashboard
                .as_ref()
                .is_some_and(|dashboard| dashboard.connected);
        let (label, color) = if external {
            ("NAVI", AMBER)
        } else if state.vehicle_navi_available {
            ("vNAVI", VEHICLE_NAV_PINK)
        } else {
            ("NAVI", LINK_OFF)
        };
        self.usb_type(label, [414., 41.], 31., color, centred)?;
        let route = on(state.usb.external_route_active, ROUTE_MINT);
        self.usb_type("ROUTE", [522., 41.], 31., route, centred)?;
        let app = if state.usb.active_carrot == 1 {
            "APM"
        } else {
            "APN"
        };
        let linked = on(state.usb.active_carrot > 0, ROUTE_MINT);
        self.usb_type(app, [623., 41.], 31., linked, centred)?;
        let kind = state.usb.network_type.as_str();
        let network = on(!matches!(kind, "OFF" | "?"), LINK_SKY);
        self.usb_type(kind, [733., 39.], 29., network, centred)?;
        if matches!(kind, "Wi-Fi" | "2G" | "3G" | "4G" | "5G") {
            for (index, x) in [701., 717., 733., 749., 765.].into_iter().enumerate() {
                let lit = index < usize::from(state.usb.network_strength);
                self.gfx.circle(Point::new(x, 67.), 5., on(lit, network))?;
            }
        }
        Ok(())
    }

    fn draw_usb_eyes(&mut self, eyes: &DriverEyes) -> Result<()> {
        const PEARL: [u8; 3] = [244, 237, 223];
        const UNKNOWN: [u8; 3] = [145, 145, 153];
        let (cx, cy) = (941., TPMS_STATUS_VALUE_CENTER_Y - 13.);
        let label = eyes.label.as_str();
        let warning = matches!(label, "DM ALERT" | "DM LIMIT");
        let color = if warning {
            [255, 151, 105]
        } else if label == "DM FACE" {
            PEARL
        } else if label == "DM HANDS" {
            [160, 204, 229]
        } else {
            UNKNOWN
        };
        if label == "DM HANDS" {
            self.gfx.ring(Ring {
                center: Point::new(cx, cy),
                inner: 21.,
                outer: 24.,
                start: 0.,
                end: 360.,
                segments: 32,
                color: [color[0], color[1], color[2], 255],
            })?;
            for (dx, dy) in [(-21., -5.), (21., -5.), (0., 21.)] {
                self.gfx
                    .line(Point::new(cx, cy), Point::new(cx + dx, cy + dy), 3., color)?;
            }
        } else {
            // An unknown eyelid has no pupil.
            for (ex, open) in [(cx - 25., eyes.left), (cx + 25., eyes.right)] {
                let height = 22. * open.unwrap_or(1.);
                let eye = if warning || open.is_some() {
                    color
                } else {
                    UNKNOWN
                };
                self.usb_ellipse([ex, cy.trunc()], [20., height + 2.], INK)?;
                self.usb_ellipse([ex, cy.trunc()], [18., height], eye)?;
                if open.is_some_and(|open| open > 0.22) {
                    let px = (ex + eyes.x * 5.).round_ties_even();
                    let py = (cy + eyes.y * height * 0.14).round_ties_even();
                    let radius = (height * 0.55).min(10.);
                    self.gfx
                        .circle(Point::new(px, py), radius.trunc(), [42, 36, 32])?;
                    let shine = Point::new(px + radius * 0.28, py - radius * 0.32);
                    self.gfx.circle(shine, radius * 0.28, WHITE)?;
                }
            }
        }
        let centred = Type {
            align: 0.5,
            ..Type::PLAIN
        };
        self.usb_type(label, [cx, cy + 37.], 21., color, centred)?;
        Ok(())
    }

    fn usb_ellipse(&mut self, [x, y]: [f64; 2], [rx, ry]: [f64; 2], color: [u8; 3]) -> Result<()> {
        self.gfx.push_matrix()?;
        let result = self
            .gfx
            .translate(x, y, 0.)
            .and_then(|()| self.gfx.scale(1., ry / rx, 1.))
            .and_then(|()| self.gfx.circle(Point::new(0., 0.), rx, color));
        let cleanup = self.gfx.pop_matrix();
        result.and(cleanup)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn blank_vehicle() -> VehicleBox {
        serde_json::from_value(serde_json::json!({
            "center": {"x": 0, "y": 0, "z": 0}, "right_x": 1, "right_y": 0, "forward_x": 0,
            "forward_y": 1, "width_m": 2, "length_m": 4, "height_m": 1.5,
            "body_color": [0, 0, 0, 0], "side_color": [0, 0, 0, 0], "rear_color": [0, 0, 0, 0],
            "top_highlight": [0, 0, 0, 0], "outline_color": [0, 0, 0, 0], "confidence": 1,
            "label": "L1", "source": "radar", "longitudinal_m": null,
            "relative_speed_mps": null, "absolute_speed_kph": null, "acceleration_mps2": null,
            "ttc_s": null, "cut_in": false, "primary": false, "annotate": true
        }))
        .unwrap()
    }

    /// `test_cluster_scene.py` `lead_text_color` cases.
    #[test]
    fn lead_colour_follows_distance_and_time_to_collision() {
        let mut vehicle = crate::scene::VehicleBox {
            primary: true,
            ..blank_vehicle()
        };
        for (distance, relative, want) in [
            (20., Some(0.), WHITE),
            (10., Some(0.), GOLD),
            (6., Some(0.), [242, 103, 119]),
            (20., Some(-4.), GOLD),
            (20., Some(-8.), [242, 103, 119]),
        ] {
            vehicle.longitudinal_m = Some(distance);
            vehicle.relative_speed_mps = relative;
            let [r, g, b, _] = lead_text_color(&vehicle, 60.);
            assert_eq!([r, g, b], want, "{distance} {relative:?}");
        }
        assert_eq!(temperature_color(None), LINK_OFF);
        assert_eq!(temperature_color(Some(74.)), LIVE);
        assert_eq!(temperature_color(Some(75.)), TEMP_WARNING);
        assert_eq!(temperature_color(Some(90.)), RED);
    }
}
