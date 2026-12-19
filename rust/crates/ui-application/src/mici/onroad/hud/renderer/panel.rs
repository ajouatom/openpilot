//! Fixed 119 × 240 C4 speed rail. Road notices live in camera coordinates,
//! to the right of this rail and below the diagnostics row.
use super::*;
use crate::{
    mici::onroad::layout::{HEADER, SPEED},
    onroad::hud::{
        common::WHITE,
        presentation::{self, SetSpeed},
        slots,
    },
    paint::color,
    params::Read,
};
use openpilot_ui_framework::{
    draw::TextDraw,
    geometry::{Point, Rect},
    text::Font,
};

const INK: u32 = color(9, 18, 25, 255);
const SOFT: u32 = color(182, 197, 207, 255);
const MINT: u32 = color(105, 226, 188, 255);
const AMBER: u32 = color(255, 196, 102, 255);
const NOTICE: u32 = color(9, 18, 25, 224);

pub(super) fn set_label(rect: Rect) -> [f64; 2] {
    [f64::from(rect.x) + 59., f64::from(rect.y) + 128.]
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

// Fixed logical pixel slots, measured with the actual display font. Large
// values shrink in place, so their neighbours never move between frames.
fn label(
    draw: &mut dyn Draw,
    text: &str,
    [x, y, width]: [f32; 3],
    px: f32,
    tint: u32,
    right: bool,
) -> Result<(), Error> {
    if text.is_empty() {
        return Ok(());
    }
    let font = Font::Display;
    let measured = draw.measure(font, text, px, 0.);
    let factor = width / measured.x.max(width);
    let offset = measured.x * factor * if right { 1. } else { 0.5 };
    draw.text(TextDraw {
        font,
        text,
        position: Point {
            x: x - offset,
            y: y - measured.y * factor * 0.5,
        },
        size: px * factor,
        spacing: 0.,
        color: tint,
    })
}

fn gear_row(draw: &mut dyn Draw, rect: Rect, gear: &str, gap: i64) -> Result<(), Error> {
    let (x, y) = (rect.x, rect.y);
    draw.rounded(
        Rect {
            x: x + 8.,
            y: y + 202.,
            width: 29.,
            height: 29.,
        },
        0.4,
        color(36, 55, 64, 255),
    )?;
    label(draw, gear, [x + 22.5, y + 216.5, 25.], 22., WHITE, false)?;

    let at = |dx, dy| Point {
        x: x + dx,
        y: y + dy,
    };
    // Rear of the lead car, followed by the selected following distance.
    for (dx, dy, w, h, c) in [
        (49., 215., 16., 7., SOFT),
        (50., 221., 3., 2., SOFT),
        (61., 221., 3., 2., SOFT),
        (51., 217., 3., 1.5, INK),
        (60., 217., 3., 1.5, INK),
    ] {
        draw.rounded(
            Rect {
                x: x + dx,
                y: y + dy,
                width: w,
                height: h,
            },
            0.4,
            c,
        )?;
    }
    for (a, b) in [
        (at(50., 216.), at(52., 211.)),
        (at(52., 211.), at(62., 211.)),
        (at(62., 211.), at(64., 216.)),
    ] {
        draw.line(a, b, 1.8, SOFT)?;
    }
    label(
        draw,
        &gap.to_string(),
        [x + 79., y + 217., 19.],
        22.,
        WHITE,
        false,
    )?;
    for i in 0u8..4 {
        draw.rounded(
            Rect {
                x: x + 91. + f32::from(i) * 5.5,
                y: y + 209.,
                width: 3.65,
                height: 16.,
            },
            0.5,
            if i64::from(i) < gap {
                MINT
            } else {
                color(52, 71, 85, 255)
            },
        )?;
    }
    Ok(())
}

impl Hud {
    fn gps_row(&self, draw: &mut dyn Draw, metric: bool, scale: f64) -> Result<(), Error> {
        let rect = self.state.rect;
        let (x, y) = (rect.x, rect.y + 106.);
        let unit = if metric { "km/h" } else { "mph" };
        let ui = self.context.ui.borrow();
        let slow = &ui.slow;
        if !(ui.started && slow.gps_speed_calib) {
            return label(draw, unit, [x + 59., y, 102.], 14., SOFT, false);
        }
        let ratio = slow.gps_speed_ratio;
        if ratio <= 0. {
            let progress = speed_calib::calibrating_text(true, ratio, slow.gps_speed_samples);
            return label(draw, &progress, [x + 59., y, 108.], 14., AMBER, false);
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
        label(
            draw,
            "GPS",
            [x + 21., y + 1., 28.],
            14.,
            color(191, 212, 223, 255),
            false,
        )?;
        label(
            draw,
            &value,
            [x + 57., y, 39.],
            24.,
            color(216, 231, 238, 255),
            false,
        )?;
        label(draw, unit, [x + 113., y + 1., 34.], 13., SOFT, true)
    }

    pub(super) fn panel(&self, draw: &mut dyn Draw) -> Result<(), Error> {
        let rect = self.state.rect;
        let (x, y) = (rect.x, rect.y);
        draw.rounded(
            Rect {
                width: SPEED,
                ..rect
            },
            0.,
            INK,
        )?;
        let at = |dx, dy| Point {
            x: x + dx,
            y: y + dy,
        };
        let divider = color(54, 76, 86, 255);
        draw.line(
            at(SPEED - 0.5, 0.),
            at(SPEED - 0.5, rect.height),
            1.,
            divider,
        )?;
        for (inset, dy) in [(0., HEADER + 0.5), (9., 122.5), (9., 194.5)] {
            draw.line(at(inset, dy), at(SPEED - inset, dy), 1.2, divider)?;
        }
        let speed = if self.debug_speed {
            "123".into()
        } else {
            format!("{:.0}", self.speed)
        };
        label(draw, &speed, [x + 59., y + 65., 110.], 65., WHITE, false)?;
        let metric = self.context.ui.borrow().realtime.value.is_metric;
        let speed_scale = if metric { 1.0 } else { 0.621371 };
        self.gps_row(draw, metric, speed_scale)?;
        let active = self.engaged && self.cruise_set;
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
        label(draw, "SET", [x + 25.5, y + 146., 33.], 18., tone, false)?;
        label(draw, &set, [x + 110., y + 142., 65.], 37., tone, true)?;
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
        if let Some(target) = target {
            // The plan already includes temporary caps. Never substitute the preview speed.
            let reason = speeds.compute();
            let matches = reason.active && (target - reason.speed_kph).abs() < 0.5;
            let tint = if matches {
                match reason.speed_color_mode {
                    2 => AMBER,
                    3 => slots::LAVENDER,
                    4 => color(244, 172, 54, 230),
                    _ => MINT,
                }
            } else {
                WHITE
            };

            let number = format!("{:.0}", target * speed_scale);
            let digits = if number.len() >= 3 { 42. } else { 31. };
            label(draw, "TGT", [x + 22.5, y + 177., 27.], 14., tint, false)?;
            label(draw, &number, [x + 110., y + 175., digits], 25., tint, true)?;
            if matches {
                let ko = self.context.translations.update(|t| t.language() == "ko");
                let width = 68. - digits;
                label(
                    draw,
                    reason_label(&reason.label, ko),
                    [x + 39. + width * 0.5, y + 177., width],
                    14.,
                    tint,
                    false,
                )?;
            }
        }
        let gap = self
            .context
            .params
            .integer("LongitudinalPersonality")
            .map_or(8, |value| i64::from(value) + 1);
        gear_row(draw, rect, &common::gear(&self.context)?, gap)?;
        if !self.top_icons && !self.lane_notice {
            return Ok(());
        }
        // Guidance is independent of SET and TGT. A fork must remain visible
        // even when there is no active target cap.
        let kind = u64::from(man.get_vehicle_navi_junction_type());
        let side = u64::from(man.get_vehicle_navi_junction_side());
        let junction = presentation::vehicle_navi_junction(
            kind,
            side,
            f64::from(man.get_vehicle_navi_junction_distance()),
        );
        if let Some((_, distance)) = junction.rsplit_once(' ') {
            let ko = self.context.translations.update(|t| t.language() == "ko");
            junction_badge(draw, rect, kind, side, distance, ko, self.lane_notice)?;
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
            Some(("NAVI", color(244, 172, 54, 230)))
        } else {
            man.get_vehicle_navi_available().then_some(("vNAVI", MINT))
        };

        drop(messages);
        let (mode, tint) = if self.debug_speed {
            ("safe".into(), MINT)
        } else {
            common::driving_mode(&self.context)?
        };
        if mode.is_empty() && status.is_none() {
            return Ok(());
        }
        let mode_width = if mode.is_empty() {
            0.
        } else {
            draw.measure(Font::Display, &mode, 12., 0.)
                .x
                .clamp(25., 59.)
                + 10.
        };
        let nav_width = if status.is_some() { 38. } else { 0. };
        let width = mode_width + nav_width;
        let edge = x + if self.lane_notice { 469. } else { 397. };
        let top = y + if self.lane_notice { 68. } else { 40. };
        let left = edge - width;
        draw.rounded(
            Rect {
                x: left,
                y: top,
                width,
                height: 23.,
            },
            0.42,
            NOTICE,
        )?;
        if !mode.is_empty() {
            label(
                draw,
                &mode,
                [left + mode_width * 0.5, top + 11.5, mode_width - 8.],
                12.,
                tint,
                false,
            )?;
        }
        if let Some((text, tint)) = status {
            label(draw, text, [edge - 4., top + 11.5, 33.], 12., tint, true)?;
        }
        Ok(())
    }
}

// Draw a mirrored split or merge only when the source supplied a side.
fn junction_badge(
    draw: &mut dyn Draw,
    rect: Rect,
    kind: u64,
    side: u64,
    distance: &str,
    ko: bool,
    beside_lane: bool,
) -> Result<(), Error> {
    let (x, y, width) = if beside_lane {
        let left = SPEED + crate::mici::onroad::layout::LANE_GUIDANCE + 4.;
        (rect.x + left, rect.y + HEADER + 2., rect.width - left - 6.)
    } else {
        (rect.x + SPEED + 8., rect.y + HEADER + 8., 157.)
    };
    let name = match (kind, ko) {
        (1, true) => "분기",
        (2, true) => "합류",
        (1, false) => "FORK",
        _ => "MERGE",
    };
    let dir = match (side, ko) {
        (1, true) => "좌측 ",
        (2, true) => "우측 ",
        (1, false) => "L ",
        (2, false) => "R ",
        _ => "",
    };
    let distance = if ko && distance == "NOW" {
        "지금"
    } else {
        distance
    };
    let text = format!("{dir}{name}    {distance}");
    let glyph = matches!(side, 1 | 2);
    let pad = if glyph { 29. } else { 7. };
    draw.rounded(
        Rect {
            x,
            y,
            width,
            height: 32.,
        },
        0.38,
        NOTICE,
    )?;
    if glyph {
        let s: f32 = if side == 1 { -1. } else { 1. };
        let at = |dx, dy| Point {
            x: x + 14. + s * dx,
            y: y + dy,
        };
        let (tail, head) = if kind == 1 { (3., 7.) } else { (7., -3.) };
        draw.line(at(-3., 24.), at(-3., 8.), 1.7, SOFT)?;
        draw.line(at(-7., 13.), at(-3., 8.), 1.7, SOFT)?;
        draw.line(at(-3., 8.), at(1., 13.), 1.7, SOFT)?;
        if kind == 1 {
            draw.line(at(-3., 21.), at(tail, 16.), 2., WHITE)?;
            draw.line(at(tail, 16.), at(head, 8.), 2., WHITE)?;
            draw.line(at(head, 8.), at(2., 10.), 2., WHITE)?;
            draw.line(at(head, 8.), at(9., 13.), 2., WHITE)?;
        } else {
            draw.line(at(tail, 24.), at(7., 20.), 2., WHITE)?;
            draw.line(at(7., 20.), at(head, 14.), 2., WHITE)?;
        }
    }
    let available = width - pad - 7.;
    label(
        draw,
        &text,
        [x + pad + available * 0.5, y + 16., available],
        16.,
        WHITE,
        false,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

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
