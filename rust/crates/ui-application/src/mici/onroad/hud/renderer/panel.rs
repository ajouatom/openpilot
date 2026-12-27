//! C4 speed rail. TGT changes the layout only when its number is shown.
//! The navigation notice uses the camera area below the diagnostic row.
use super::*;
use crate::{
    mici::onroad::{
        layout::{fit_text, HEADER, LANE_GUIDANCE, SPEED, SPEED_HEADER},
        model_renderer::GUIDANCE_AGE,
    },
    onroad::hud::presentation::{self, SetSpeed},
    paint::color,
    params::Read,
};
use openpilot_ui_framework::{
    geometry::{Point, Rect},
    text::Font,
};

const INK: u32 = color(9, 18, 25, 255);
const WHITE: u32 = color(248, 251, 255, 255);
const SOFT: u32 = color(195, 211, 221, 255);
const MINT: u32 = color(100, 228, 190, 255);
const AMBER: u32 = color(255, 189, 88, 255);
const LAVENDER: u32 = color(199, 125, 255, 255);
const RED: u32 = color(255, 114, 106, 255);
const DIVIDER: u32 = color(56, 80, 92, 255);
const FOOTER: f32 = 199.5;

// The change animation lives on the common divider in either SET layout.
pub(super) fn set_label(rect: Rect) -> [f64; 2] {
    [f64::from(rect.x + SPEED * 0.5), f64::from(rect.y + FOOTER)]
}

fn distinct_target(speeds: &SetSpeed<'_>, active: bool, scale: f64) -> Option<f64> {
    speeds.plan_target(active).filter(|target| {
        (target * scale).round_ties_even() != (speeds.set_speed_kph * scale).round_ties_even()
    })
}

// GpsSpeedRatio is learned against vEgo, not vEgoCluster. Use the learned
// ratio even through a tunnel, never substitute an uncalibrated estimate.
fn calibrated_speed(ego_ms: f64, ratio: f64, scale: f64) -> Option<f64> {
    (ego_ms.is_finite() && (0.90..=1.05).contains(&ratio))
        .then(|| ego_ms.max(0.) * 3.6 * ratio * scale)
}

// The target stays amber on a matching cap. Preserve the source distinction
// on its reason (e.g. vehicle navigation vs external guidance).
fn reason_ink(mode: u8) -> u32 {
    use presentation::ColorMode;
    match mode {
        m if m == ColorMode::Vehicle.code() => LAVENDER,
        m if m == ColorMode::Eco.code() => MINT,
        m if m == ColorMode::External.code() => color(244, 172, 54, 255),
        _ => AMBER,
    }
}

fn reason_label(label: &str, ko: bool) -> &str {
    if !ko {
        return label;
    }
    match label {
        "ramp" => "램프",
        "curve" => "커브",
        "section" => "구간",
        "cam" => "단속",
        "school" => "어린이",
        "bump" => "방지턱",
        "road" => "도로",
        "turn" => "회전",
        "fork" => "분기",
        "uturn" => "유턴",
        "route" => "경로",
        "eco" => "연비",
        "model" => "모델",
        _ => label,
    }
}

fn gear_badge(draw: &mut dyn Draw, rect: Rect, gear: &str) -> Result<(), Error> {
    let x = rect.x + SPEED - 31.;
    draw.rounded(
        Rect {
            x,
            y: rect.y + 6.,
            width: 27.,
            height: 30.,
        },
        10. / 27.,
        color(39, 59, 71, 255),
    )?;
    fit_text(
        draw,
        gear,
        [x + 1., rect.y + 20.5, 25.],
        28.,
        -1.,
        WHITE,
        false,
    )
}

fn gap_text(personality: Option<i32>) -> &'static str {
    match personality {
        Some(0) => "1",
        Some(1) => "2",
        Some(2) => "3",
        Some(3) => "4",
        _ => "-",
    }
}

fn footer(
    draw: &mut dyn Draw,
    rect: Rect,
    mode: &str,
    tint: u32,
    status: Option<(&str, u32)>,
    gap: &str,
) -> Result<(), Error> {
    let (x, y) = (rect.x, rect.y);
    let border = SPEED - 27.;
    let width = if status.is_some() { 29. } else { border - 8. };
    // Keep the hold indication readable even beside a connected navigator.
    if let Some(kind) = mode.strip_suffix(" hold") {
        for (text, dy) in [(kind, 211.), ("hold", 227.)] {
            fit_text(draw, text, [x + 2., y + dy, width], 15., -0.55, tint, false)?;
        }
    } else if !mode.is_empty() {
        let size = if mode == "Carrot" { 16. } else { 19. };
        fit_text(
            draw,
            mode,
            [x + 2., y + 219., width],
            size,
            -0.75,
            tint,
            false,
        )?;
    }
    if let Some((name, ink)) = status {
        let (offset, space) = if mode.is_empty() {
            (2., border - 8.)
        } else {
            (10. + width, border - width - 17.)
        };
        fit_text(
            draw,
            name,
            [x + offset, y + 219., space],
            21.,
            -0.35,
            ink,
            false,
        )?;
    }
    let bx = x + border;
    draw.rounded(
        Rect {
            x: bx,
            y: y + 207.,
            width: 24.,
            height: 25.,
        },
        0.25,
        color(189, 210, 220, 255),
    )?;
    draw.rounded(
        Rect {
            x: bx + 1.,
            y: y + 208.,
            width: 22.,
            height: 23.,
        },
        4. / 22.,
        INK,
    )?;
    fit_text(draw, gap, [bx + 1., y + 219., 22.], 23., 0., WHITE, false)
}

impl Hud {
    fn gps_row(
        &self,
        draw: &mut dyn Draw,
        metric: bool,
        scale: f64,
        compact: bool,
    ) -> Result<(), Error> {
        let rect = self.state.rect;
        let x = rect.x;
        let y = rect.y + if compact { 111. } else { 119. };
        let unit = if metric { "km/h" } else { "mph" };
        let ui = self.context.ui.borrow();
        let slow = &ui.slow;
        if !(ui.started && slow.gps_speed_calib) {
            return fit_text(draw, unit, [x + 3., y, SPEED - 6.], 19., -0.4, SOFT, false);
        }
        let ratio = slow.gps_speed_ratio;
        if ratio <= 0. {
            let progress = speed_calib::calibrating_text(true, ratio, slow.gps_speed_samples);
            return fit_text(
                draw,
                &progress,
                [x + 3., y, SPEED - 6.],
                17.,
                -0.5,
                AMBER,
                false,
            );
        }
        let messages = self.context.messages.borrow();
        let topic = messages
            .state
            .topic("carState")
            .map_err(crate::Error::from)?;
        let car = messages::car_state(&messages.state)?;
        let reading = if topic.valid
            && topic.alive
            && topic.receive_frame >= ui.started_frame
            && car.get_can_valid()
        {
            calibrated_speed(f64::from(car.get_v_ego()), ratio, scale)
        } else {
            None
        };
        let value = reading.map_or_else(|| "--".into(), |v| format!("{v:.0}"));

        fit_text(
            draw,
            "GPS",
            [x + 3., y - 7., 31.],
            if compact { 16. } else { 19. },
            -0.6,
            SOFT,
            false,
        )?;
        fit_text(
            draw,
            unit,
            [x + 3., y + 9., 31.],
            if compact { 12. } else { 14. },
            -0.4,
            SOFT,
            false,
        )?;
        fit_text(
            draw,
            &value,
            [x + 40., y, SPEED - 44.],
            if compact { 36. } else { 45. },
            -1.3,
            WHITE,
            true,
        )
    }

    pub(super) fn panel(&self, draw: &mut dyn Draw) -> Result<(), Error> {
        let rect = self.state.rect;
        let (x, y) = (rect.x, rect.y);
        let metric = self.context.ui.borrow().realtime.value.is_metric;
        let speed_scale = if metric { 1. } else { 0.621371 };
        let active = self.engaged && self.cruise_set;
        let messages = self.context.messages.borrow();
        let man = messages::carrot_man(&messages.state)?;
        let source = man
            .get_desired_source()
            .map_err(crate::Error::from)?
            .to_str()
            .map_err(crate::Error::from)?;
        let speeds = SetSpeed {
            cruise_target: Some(f64::from(
                messages::longitudinal_plan(&messages.state)?.get_cruise_target(),
            )),
            desired_speed: Some(f64::from(man.get_desired_speed())),
            source,
            // carrot labels the reason alone ("cam", not "HDA cam").
            provider: "",
            set_speed_kph: self.set_speed,
            max_label: &self.context.tr("MAX"),
            vehicle_navi_active: false,
        };
        let plan = messages
            .state
            .topic("longitudinalPlan")
            .map_err(crate::Error::from)?;
        let target = if self.debug_speed {
            Some(111.)
        } else {
            distinct_target(&speeds, active && plan.alive && plan.valid, speed_scale)
        };

        let compact = target.is_some();
        let at = |dx, dy| Point {
            x: x + dx,
            y: y + dy,
        };
        draw.line(
            at(SPEED - 0.5, 0.),
            at(SPEED - 0.5, rect.height),
            1.,
            DIVIDER,
        )?;
        let gps_divider = if compact { 128.5 } else { 141.5 };
        for (inset, dy) in [(0., SPEED_HEADER - 0.5), (5., gps_divider), (5., FOOTER)] {
            draw.line(at(inset, dy), at(SPEED - inset, dy), 1., DIVIDER)?;
        }
        gear_badge(draw, rect, &common::gear(&self.context)?)?;
        let speed = if self.debug_speed {
            "123".into()
        } else {
            format!("{:.0}", self.speed)
        };
        fit_text(
            draw,
            &speed,
            [x + 3., y + 69., SPEED - 6.],
            67.,
            -2.,
            WHITE,
            false,
        )?;
        self.gps_row(draw, metric, speed_scale, compact)?;
        let set = if self.debug_speed {
            "123".into()
        } else if active {
            format!("{:.0}", self.set_speed * speed_scale)
        } else {
            "--".into()
        };
        let tone = if active || self.debug_speed {
            MINT
        } else {
            SOFT
        };
        let row = y + if compact { 147. } else { 169. };
        fit_text(draw, "SET", [x + 3., row + 3., 32.], 21., -0.7, tone, false)?;
        fit_text(
            draw,
            &set,
            [x + 41., row, SPEED - 45.],
            if compact { 43. } else { 46. },
            -1.45,
            tone,
            true,
        )?;
        if let Some(target) = target {
            // Never display a preview as the current plan's target or reason.
            let reason = speeds.compute();
            let matches = reason.active && (target - reason.speed_kph).abs() < 0.5;
            let number = format!("{:.0}", target * speed_scale);
            let ink = if matches { AMBER } else { WHITE };
            fit_text(draw, "TGT", [x + 3., y + 182., 29.], 19., -0.7, ink, false)?;
            if matches {
                let ko = self.context.translations.update(|t| t.language() == "ko");
                fit_text(
                    draw,
                    reason_label(&reason.label, ko),
                    [x + 38., y + 182., 26.],
                    16.,
                    -0.7,
                    reason_ink(reason.speed_color_mode),
                    false,
                )?;
            }
            let size = if number.len() >= 3 { 28. } else { 33. };
            fit_text(
                draw,
                &number,
                [x + 70., y + 181., SPEED - 74.],
                size,
                -0.65,
                ink,
                true,
            )?;
        }
        let topic = messages
            .state
            .topic("carrotNavi")
            .map_err(crate::Error::from)?;
        let connected =
            topic.alive && topic.valid && messages::carrot_navi(&messages.state)?.get_connected();
        let remote = man
            .get_remote()
            .map_err(crate::Error::from)?
            .to_str()
            .map_err(crate::Error::from)?;
        // navigation_status_presentation: any external navigation connection
        // shows NAVI, else available stock navigation vNAVI (no guidance state).
        let status = if presentation::external_connected(remote, connected) {
            Some(("NAVI", AMBER))
        } else {
            man.get_vehicle_navi_available()
                .then_some(("vNAVI", LAVENDER))
        };

        let gap = gap_text(self.context.params.integer("LongitudinalPersonality").ok());
        let (mode, tint) = if self.debug_speed {
            ("safe".into(), AMBER)
        } else {
            let (text, tint) = common::driving_mode(&messages.state)?;
            (self.context.tr(text), tint)
        };
        // Use the common status precedence and translations with the C4 palette.
        let tint = match tint.to_le_bytes() {
            [0, 255, 0, _] => MINT,
            [255, 165, 0, _] => AMBER,
            [255, 0, 0, _] => RED,
            [255, 255, 255, _] => WHITE,
            _ => tint,
        };
        footer(draw, rect, &mode, tint, status, gap)?;
        if !self.top_icons && !self.lane_notice {
            return Ok(());
        }
        // Guidance does not depend on whether the target row is visible.
        if let Some((kind, side, distance)) = self.junction()? {
            let ko = self.context.translations.update(|t| t.language() == "ko");
            junction_badge(draw, rect, kind, side, &distance, ko, self.lane_notice)?;
        }
        Ok(())
    }

    /// Kind, side and distance of the junction that the car's navigation announces.
    pub(crate) fn junction(&self) -> Result<Option<(u64, u64, String)>, Error> {
        let messages = self.context.messages.borrow();
        let topic = messages
            .state
            .topic("carrotMan")
            .map_err(crate::Error::from)?;
        if !topic.fresh((self.context.now_monotonic)(), GUIDANCE_AGE) {
            return Ok(None);
        }
        let man = messages::carrot_man(&messages.state)?;
        let kind = u64::from(man.get_vehicle_navi_junction_type());
        let side = u64::from(man.get_vehicle_navi_junction_side());
        let text = presentation::vehicle_navi_junction(
            kind,
            side,
            f64::from(man.get_vehicle_navi_junction_distance()),
        );
        Ok(text
            .rsplit_once(' ')
            .map(|(_, distance)| (kind, side, distance.to_owned())))
    }

    /// Header and speed rail, or the ground of the engine screen, under the glow
    /// of a warning. The letters over them come later from `paint`.
    pub(crate) fn background(&self, rect: Rect, draw: &mut dyn Draw) -> Result<(), Error> {
        if self.engine_mode()?.is_some() {
            return engine::Engine::background(draw, rect);
        }
        for (width, height) in [(rect.width, HEADER), (SPEED, rect.height)] {
            draw.rounded(
                Rect {
                    width,
                    height,
                    ..rect
                },
                0.,
                INK,
            )?;
        }
        Ok(())
    }
}

/// Beside a lane notice it takes the right part of the picture. Alone it is
/// small, right of the speed limit sign, and as wide as its words.
fn junction_rect(rect: Rect, beside_lane: bool, words: f32) -> Rect {
    let (left, top, width, height) = if beside_lane {
        let left = SPEED + LANE_GUIDANCE;
        (left, 8., rect.width - left, 40.)
    } else {
        (SPEED + 46., 7., words, 30.)
    };
    Rect {
        x: rect.x + left,
        y: rect.y + HEADER + top,
        width,
        height,
    }
}

/// Size of the words of the small badge.
const SMALL: f32 = 17.;
/// Left end of name and distance in the small badge, and its width.
fn small_places([name, distance]: [f32; 2], glyph: bool) -> [f32; 5] {
    let left = if glyph { 33. } else { 12. };
    let next = left + name + 9.;
    [left, name, next, distance, next + distance + 11.]
}

fn junction_badge(
    draw: &mut dyn Draw,
    rect: Rect,
    kind: u64,
    side: u64,
    distance: &str,
    ko: bool,
    beside_lane: bool,
) -> Result<(), Error> {
    let name = match (kind, ko) {
        (1, true) => "분기",
        (2, true) => "합류",
        (1, false) => "FORK",
        _ => "MERGE",
    };
    let now = if ko && distance == "NOW" {
        "지금"
    } else {
        distance
    };
    let glyph = matches!(side, 1 | 2);
    let widths = [name, now].map(|text| draw.measure(Font::Display, text, SMALL, -0.4).x.ceil());
    let small = small_places(widths, glyph);
    let badge = junction_rect(rect, beside_lane, small[4]);
    let (x, y) = (badge.x, badge.y);
    draw.rounded(badge, 0.3, color(11, 21, 32, 255))?;
    if glyph {
        let k = badge.height / 40.;
        let sign = if side == 1 { -1_f32 } else { 1. };
        // Mirror the full glyph, keeping its forward arrow upright.
        let at = |dx: f32, dy: f32| Point {
            x: x + (if side == 1 { 29. } else { 13. } + sign * dx) * k,
            y: y + dy * k,
        };
        draw.line(at(0., 31.), at(0., 8.), 2.5, SOFT)?;
        draw.line(at(-6., 14.), at(0., 8.), 2., SOFT)?;
        draw.line(at(0., 8.), at(6., 14.), 2., SOFT)?;
        if kind == 1 {
            draw.line(at(0., 25.), at(13., 10.), 2.6, LAVENDER)?;
            draw.line(at(5., 10.), at(13., 10.), 2., LAVENDER)?;
            draw.line(at(13., 10.), at(13., 18.), 2., LAVENDER)?;
        } else {
            draw.line(at(13., 31.), at(13., 25.), 2.6, LAVENDER)?;
            draw.line(at(13., 25.), at(0., 16.), 2.6, LAVENDER)?;
        }
    }
    if !beside_lane {
        let [left, name_w, next, distance_w, _] = small;
        for (text, at, width, ink) in [
            (name, left, name_w, WHITE),
            (now, next, distance_w, LAVENDER),
        ] {
            fit_text(
                draw,
                text,
                [x + at, y + 15., width],
                SMALL,
                -0.4,
                ink,
                false,
            )?;
        }
        return Ok(());
    }
    let dir = match (side, ko) {
        (1, true) => "좌측 ",
        (2, true) => "우측 ",
        (1, false) => "L ",
        (2, false) => "R ",
        _ => "",
    };
    let pad = if glyph { 32. } else { 7. };
    fit_text(
        draw,
        &format!("{dir}{name}"),
        [x + pad, y + 19., 85. - pad],
        24.,
        -0.9,
        WHITE,
        false,
    )?;
    if let Some(value) = distance.strip_suffix('m') {
        fit_text(
            draw,
            value,
            [x + 89., y + 19., 35.],
            26.,
            -0.65,
            LAVENDER,
            false,
        )?;
        fit_text(
            draw,
            "m",
            [x + 126., y + 23., 14.],
            17.,
            0.,
            LAVENDER,
            false,
        )
    } else {
        fit_text(
            draw,
            now,
            [x + 89., y + 19., 51.],
            24.,
            -0.65,
            LAVENDER,
            false,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn junction_stays_clear_of_lane_notice_and_dm() {
        for x in [-536., 0., 74., 536.] {
            let rect = Rect {
                x,
                y: 7.,
                width: 476.,
                height: 240.,
            };
            let solo = junction_rect(rect, false, 118.);
            let lane = junction_rect(rect, true, 118.);
            assert_eq!((solo.x - x, solo.y, solo.width), (160., 60., 118.));
            assert_eq!(lane.x, rect.x + SPEED + LANE_GUIDANCE);
            assert_eq!(lane.width, 144.);
            assert_eq!(lane.x + lane.width, rect.x + rect.width);
            assert_eq!(set_label(rect), [f64::from(x) + 57., 206.5]);
        }
    }

    #[test]
    fn the_small_junction_badge_ends_before_the_eyes() {
        let font = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../../openpilot/selfdrive/assets/fonts/KaiGenGothicKR-Bold.ttf"
        );
        let font = std::fs::read(font).unwrap();
        let face = openpilot_ui_framework::ttf_parser::Face::parse(&font, 0).unwrap();
        let wide = |text: &str| {
            let units = |c| {
                f32::from(
                    face.glyph_hor_advance(face.glyph_index(c).unwrap())
                        .unwrap(),
                )
            };
            text.chars().map(units).sum::<f32>() * SMALL / f32::from(face.units_per_em())
        };
        for name in ["분기", "합류", "FORK", "MERGE"] {
            for distance in ["지금", "NOW", "300m", "2000m", "65535m"] {
                for glyph in [false, true] {
                    let [left, name_w, next, distance_w, all] =
                        small_places([wide(name), wide(distance)], glyph);
                    assert!(left + name_w < next && next + distance_w < all);
                    let eyes = 399.;
                    assert!(SPEED + 46. + all < eyes - 40., "{name} {distance} {all}");
                }
            }
        }
        let [.., all] = small_places([wide("분기"), wide("지금")], false);
        assert!((85. ..100.).contains(&all), "{all}");
    }

    #[test]
    fn gap_box_does_not_invent_a_level_when_unavailable() {
        assert_eq!(
            [0, 1, 2, 3].map(|v| gap_text(Some(v))),
            ["1", "2", "3", "4"]
        );
        for invalid in [None, Some(-1), Some(4)] {
            assert_eq!(gap_text(invalid), "-");
        }
    }

    #[test]
    fn gps_uses_wheel_speed_and_the_learned_ratio_in_both_units() {
        assert_eq!(calibrated_speed(25., 0.978, 1.).unwrap().round(), 88.);
        assert_eq!(calibrated_speed(25., 0.978, 0.621371).unwrap().round(), 55.);
        assert_eq!(calibrated_speed(0., 1., 1.), Some(0.));
        assert_eq!(calibrated_speed(25., 0., 1.), None);
        assert_eq!(calibrated_speed(25., f64::NAN, 1.), None);
        assert_eq!(calibrated_speed(f64::INFINITY, 1., 1.), None);
    }

    #[test]
    fn target_reason_keeps_the_source_colour() {
        for (source, tint) in [
            ("hda_ramp", LAVENDER),
            ("hda_section", LAVENDER),
            ("eco", MINT),
        ] {
            let mode = if source == "eco" {
                presentation::ColorMode::Eco
            } else {
                presentation::reason(source, "", false).1
            };
            assert_eq!(reason_ink(mode.code()), tint);
        }
        assert_ne!(
            reason_ink(presentation::ColorMode::External.code()),
            LAVENDER
        );
    }

    #[test]
    fn reason_labels_preserve_unmapped_sources() {
        assert_eq!(reason_label("ramp", true), "램프");
        assert_eq!(reason_label("section", true), "구간");
        assert_eq!(reason_label("ramp", false), "ramp");
        assert_eq!(reason_label("custom", true), "custom");
    }

    #[test]
    fn only_distinct_live_targets_use_the_second_row() {
        let mut speeds = SetSpeed {
            cruise_target: Some(115.),
            desired_speed: Some(40.),
            source: "hda_ramp",
            provider: "",
            set_speed_kph: 115.,
            max_label: "",
            vehicle_navi_active: false,
        };
        for same in [114.6, 115., 115.4] {
            speeds.cruise_target = Some(same);
            assert_eq!(distinct_target(&speeds, true, 1.), None);
        }
        for target in [0., 30., 40., 100., 120.] {
            speeds.cruise_target = Some(target);
            assert_eq!(distinct_target(&speeds, true, 1.), Some(target));
            assert_eq!(distinct_target(&speeds, false, 1.), None);
        }
        // 100 and 99.4 km/h round to 62 mph, but remain distinct in metric.
        speeds.set_speed_kph = 100.;
        speeds.cruise_target = Some(99.4);
        assert_eq!(distinct_target(&speeds, true, 0.621371), None);
        assert_eq!(distinct_target(&speeds, true, 1.), Some(99.4));
        for missing in [None, Some(255.), Some(f64::NAN)] {
            speeds.cruise_target = missing;
            assert_eq!(distinct_target(&speeds, true, 1.), None);
        }
    }
}
