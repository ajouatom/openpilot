//! The alert card on the camera picture and the glow around the screen. Look and
//! figures from the native on-road UI (jominki354, carrot-wip `onroad_native`).
use super::{case::mici_case, lane_notice, Alerts, Side};
use crate::{
    mici::onroad::layout::{HEADER, LANE_GUIDANCE, SPEED},
    onroad::alert::Alert,
    paint::{self, color},
};
use num_traits::ToPrimitive;
use openpilot_ui_framework::{
    draw::{Draw, ImageDraw, TextDraw},
    geometry::{Point, Rect},
    text::Font,
    text_layout, Error,
};

/// Line height over the font size.
const LINE: f32 = 1.16;
/// No text gets smaller; what still does not fit ends in "...".
const LEAST: f32 = 11.;
/// The blind spot bars at both edges of the camera picture stay in view.
const EDGE: f32 = 12.;
/// Side of one figure in `alert_figures.png`.
const CELL: f32 = 48.;

/// The place of a figure in `alert_figures.png`.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Figure {
    Info,
    No,
    Warn,
    Eye,
    Wheel,
    Left,
    Right,
}

/// A picture that tells the meaning without the words.
fn figure(alert: &Alert, side: Option<Side>) -> Figure {
    let (name, kind) = alert
        .alert_type
        .split_once('/')
        .unwrap_or((&alert.alert_type, ""));
    let has = |word| name.to_ascii_lowercase().contains(word);
    if name.starts_with("driverDistracted") {
        Figure::Eye
    } else if side == Some(Side::Left) {
        Figure::Left
    } else if side == Some(Side::Right) {
        Figure::Right
    } else if kind == "noEntry" {
        Figure::No
    } else if matches!(kind, "softDisable" | "immediateDisable")
        || has("steer")
        || has("unresponsive")
        || alert.visual_alert == 2
    {
        Figure::Wheel
    } else if alert.status == 0 {
        Figure::Info
    } else {
        Figure::Warn
    }
}

struct Line {
    text: String,
    width: f32,
    size: f32,
    title: bool,
}

/// Laid out for a road view at the origin.
pub(super) struct Card {
    area: Rect,
    lines: Vec<Line>,
    /// Left edge and side of the figure.
    picture: [f32; 2],
    text_x: f32,
}

/// The text on one line, or on two when one would have to shrink too much.
fn fit(draw: &dyn Draw, text: &str, size: f32, room: f32) -> Vec<(String, f32)> {
    let width = |text: &str, size| draw.measure(Font::Display, text, size, 0.).x;
    let whole = width(text, size);
    if whole * 0.7 <= room {
        return vec![(text.into(), size * (room / whole).min(1.))];
    }
    let split = text
        .match_indices(' ')
        .map(|(at, _)| (width(&text[..at], size), at))
        .min_by(|a, b| a.0.max(whole - a.0).total_cmp(&b.0.max(whole - b.0)));
    let parts = split.map_or(vec![text], |(_, at)| {
        vec![&text[..at], text[at..].trim_start()]
    });
    let widest = parts
        .iter()
        .map(|part| width(part, size))
        .fold(1., f32::max);
    let size = (size * (room / widest).min(0.85)).max(LEAST);
    parts
        .into_iter()
        .map(|part| {
            let scale = draw.font_scale();
            let part = text_layout::elide(
                draw,
                Font::Display,
                part,
                f64::from(size) / scale,
                0.,
                // The line that set the size is as wide as the room.
                f64::from(room) + 0.01,
                false,
            );
            (part, size)
        })
        .collect()
}

impl Card {
    /// `beside`: the junction badge holds the right part of the camera picture.
    fn new(draw: &dyn Draw, alert: &Alert, view: f32, beside: bool) -> Self {
        let (title, sub) = match (mici_case(&alert.text1), mici_case(&alert.text2)) {
            (title, sub) if title.is_empty() => (sub, title),
            texts => texts,
        };
        let size = match (lane_notice(alert), alert.size) {
            (true, _) => 28.,
            (_, 3) => 38.,
            _ => 30.,
        };
        let picture = size * if sub.is_empty() { 0.96 } else { 1.16 };
        let side = picture + size * 0.32;
        let pad = size * 0.5;
        let (left, pane) = if beside {
            (2., LANE_GUIDANCE - 4.)
        } else {
            (EDGE, view - SPEED - EDGE * 2.)
        };
        let room = pane - pad * 2. - side;
        let lines: Vec<_> = [(title, size, true), (sub, size * 0.66, false)]
            .into_iter()
            .filter(|(text, ..)| !text.is_empty())
            .flat_map(|(text, size, title)| {
                fit(draw, &text, size, room)
                    .into_iter()
                    .map(move |(text, size)| (text, size, title))
            })
            .map(|(text, size, title)| Line {
                width: draw.measure(Font::Display, &text, size, 0.).x,
                text,
                size,
                title,
            })
            .collect();
        let wide = lines.iter().map(|line| line.width).fold(0., f32::max);
        let tall: f32 = lines.iter().map(|line| line.size * LINE).sum();
        let width = wide + side + pad * 2.;
        let x = (SPEED + left + (pane - width) * 0.5).round();
        Self {
            area: Rect {
                x,
                y: HEADER + 5.,
                width,
                height: (tall.max(picture) + size * 0.5).round(),
            },
            lines,
            picture: [x + pad, picture],
            text_x: x + pad + side + wide * 0.5,
        }
    }
}

impl Alerts {
    /// The light of a warning at the edges of the whole screen. Drawn over the
    /// backgrounds and under every letter. Lane notices come and go in normal
    /// driving and have none.
    pub fn glow(&self, rect: Rect, draw: &mut dyn Draw) -> Result<(), Error> {
        let Some(alert) = self.shown.as_ref().filter(|alert| !lane_notice(alert)) else {
            return Ok(());
        };
        let [r, g, b] = match alert.status {
            0 => return Ok(()),
            1 => [250, 190, 40],
            _ => [240, 40, 62],
        };
        paint::image(
            draw,
            paint::Image {
                texture: self.glow,
                rect,
                origin: Point::default(),
                rotation: 0.,
                tint: color(r, g, b, self.alpha(1.)),
            },
        )
    }

    /// The place of the card on the screen while one shows.
    pub fn area(&self, rect: Rect) -> Option<Rect> {
        self.shown.as_ref()?;
        let area = self.laid.as_ref()?.1.area;
        Some(Rect {
            x: rect.x + area.x,
            y: rect.y + area.y,
            ..area
        })
    }

    fn alpha(&self, share: f64) -> u8 {
        (255. * share * self.level).round().to_u8().unwrap_or(255)
    }

    pub(super) fn card(&mut self, draw: &mut dyn Draw, alert: &Alert) -> Result<(), Error> {
        let Rect {
            x: left,
            y: top,
            width: view,
            ..
        } = self.state.rect;
        // Measuring scans the thousands of glyphs of the font for each letter.
        let key = (alert.clone(), self.beside_junction);
        let card = match self.laid.take() {
            Some((old, card)) if old == key => card,
            _ => Card::new(draw, alert, view, self.beside_junction),
        };
        let area = Rect {
            x: card.area.x + left,
            y: card.area.y + top,
            ..card.area
        };
        // The steering needs a hand now: as red as a critical alert.
        let danger = alert.status == 2 || alert.alert_type == "steeringAssistNeeded/warning";
        let body = if danger {
            color(201, 37, 59, self.alpha(0.92))
        } else {
            color(10, 10, 9, self.alpha(0.92))
        };
        let white = color(247, 245, 242, self.alpha(1.));
        let ink = if danger || alert.status == 0 {
            white
        } else {
            color(245, 200, 76, self.alpha(1.))
        };
        let roundness = 28. / area.height.max(28.);
        draw.rounded(area, roundness, body)?;
        draw.border(area, roundness, color(247, 245, 242, self.alpha(0.22)))?;
        let [x, side] = card.picture;
        let middle = area.y + area.height * 0.5;
        draw.image(ImageDraw {
            id: self.figures.id,
            source: Rect {
                x: CELL * f32::from(figure(alert, self.side) as u8),
                y: 0.,
                width: CELL,
                height: CELL,
            },
            destination: Rect {
                x: (left + x).round(),
                y: (middle - side * 0.5).round(),
                width: side.round(),
                height: side.round(),
            },
            origin: Point::default(),
            rotation: 0.,
            tint: ink,
        })?;
        let tall: f32 = card.lines.iter().map(|line| line.size * LINE).sum();
        let mut y = middle - tall * 0.5;
        for line in &card.lines {
            draw.text(TextDraw {
                font: Font::Display,
                text: &line.text,
                position: Point {
                    x: left + card.text_x - line.width * 0.5,
                    y: y + line.size * (LINE - 1.) * 0.5,
                },
                size: line.size,
                spacing: 0.,
                color: if line.title { ink } else { white },
            })?;
            y += line.size * LINE;
        }
        self.laid = Some((key, card));
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_ui_framework::{multilang::Multilang, text::Measure, ttf_parser::Face};
    use serde_json::Value;

    const ROOT: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../../openpilot/selfdrive/");

    /// Measures with the advances of the font that the C4 draws, as raylib does:
    /// whole pixels of the 48 px atlas, scaled.
    struct Pen<'a>(Face<'a>);
    impl Measure for Pen<'_> {
        fn measure(&self, _: Font, text: &str, size: f32, _: f32) -> Point {
            let advance = |c| {
                let glyph = self.0.glyph_index(c).expect("glyph in the font");
                let units = f32::from(self.0.glyph_hor_advance(glyph).unwrap());
                (units * 48. / f32::from(self.0.units_per_em())).round()
            };
            Point {
                x: text.chars().map(advance).sum::<f32>() * size / 48.,
                y: size,
            }
        }
    }
    impl Draw for Pen<'_> {
        fn font_scale(&self) -> f64 {
            1.16
        }
        fn text(&mut self, _: TextDraw<'_>) -> Result<(), Error> {
            Ok(())
        }
        fn rounded(&mut self, _: Rect, _: f32, _: u32) -> Result<(), Error> {
            Ok(())
        }
        fn border(&mut self, _: Rect, _: f32, _: u32) -> Result<(), Error> {
            Ok(())
        }
        fn texture(&mut self, _: bool, _: Rect, _: Point, _: f32) -> Result<(), Error> {
            Ok(())
        }
        fn scissor(&mut self, _: Option<Rect>) -> Result<(), Error> {
            Ok(())
        }
    }

    /// Texts that code builds: the callbacks of selfdrived with long values, the
    /// steering advisory, the policy of this screen and the signal notice.
    /// `(type, text1, text2, size, status, values)`
    type Built = (
        &'static str,
        &'static str,
        &'static str,
        u16,
        u16,
        &'static [(&'static str, &'static str)],
    );
    const BUILT: &[Built] = &[
        (
            "wrongCarMode/noEntry",
            "Enable Adaptive Cruise to Engage",
            "openpilot Unavailable",
            2,
            0,
            &[],
        ),
        (
            "wrongCarMode/noEntry",
            "Enable Main Switch to Engage",
            "openpilot Unavailable",
            2,
            0,
            &[],
        ),
        (
            "startup/permanent",
            "WARNING: This branch is not tested",
            "joongyu01/carrot-wip-optimized",
            2,
            1,
            &[],
        ),
        (
            "belowEngageSpeed/noEntry",
            "Drive above {speed} to engage",
            "openpilot Unavailable",
            2,
            0,
            &[("{speed}", "100 km/h")],
        ),
        (
            "belowSteerSpeed/warning",
            "Steer Assist Unavailable Below {speed}",
            "",
            1,
            1,
            &[("{speed}", "100 km/h")],
        ),
        (
            "calibrationIncomplete/permanent",
            "{calibration_state}: {percent:.0f}%",
            "Drive Above {speed}",
            2,
            0,
            &[
                ("{calibration_state}", "Recalibrating"),
                ("{percent:.0f}", "100"),
                ("{speed}", "100 km/h"),
            ],
        ),
        (
            "audioFeedback/permanent",
            "Recording Audio Feedback",
            "{seconds} seconds remaining. Press again to save early.",
            2,
            0,
            &[("{seconds}", "10")],
        ),
        (
            "torqueNNLoad/permanent",
            "NNFF Torque Controller not available",
            "Donate logs to Twilsonco to get it added!",
            2,
            1,
            &[],
        ),
        (
            "outOfSpace/permanent",
            "Out of Storage",
            "{percent}% full",
            2,
            0,
            &[("{percent}", "100")],
        ),
        (
            "posenetInvalid/noEntry",
            "Posenet Speed Invalid",
            "Speed Error: {error:.1f} m/s",
            2,
            0,
            &[("{error:.1f}", "-12.3")],
        ),
        (
            "processNotRunning/noEntry",
            "Process Not Running",
            "dmonitoringmodeld, longitudinal_plannerd, radard",
            2,
            0,
            &[],
        ),
        (
            "commIssue/noEntry",
            "Communication Issue Between Processes",
            "driverMonitoringState, longitudinalPlan, liveTorqueParameters, wideRoadCameraState",
            2,
            0,
            &[],
        ),
        (
            "cameraMalfunction/permanent",
            "Camera Malfunction",
            "roadCamera, driverCamera, wideRoadCamera",
            2,
            0,
            &[],
        ),
        (
            "calibrationInvalid/permanent",
            "Calibration Invalid",
            "Remount Device (Pitch: {pitch:.1f}°, Yaw: {yaw:.1f}°)",
            2,
            0,
            &[("{pitch:.1f}", "-12.3"), ("{yaw:.1f}", "-10.4")],
        ),
        (
            "paramsdInvalid/noEntry",
            "Steering misalignment detected",
            "Angle offset too high (Offset: {angle_offset:.1f}°)",
            2,
            0,
            &[("{angle_offset:.1f}", "-12.3")],
        ),
        (
            "paramsdInvalid/noEntry",
            "Steer ratio mismatch",
            "Steering rack geometry may be off (Ratio: {steer_ratio:.1f})",
            2,
            0,
            &[("{steer_ratio:.1f}", "22.5")],
        ),
        (
            "paramsdInvalid/noEntry",
            "Abnormal tire stiffness",
            "Check tires, pressure, or alignment (Factor: {stiffness_factor:.1f})",
            2,
            0,
            &[("{stiffness_factor:.1f}", "12.3")],
        ),
        (
            "paramsdInvalid/noEntry",
            "paramsd Temporary Error",
            "openpilot Unavailable",
            2,
            0,
            &[],
        ),
        (
            "overheat/permanent",
            "System Overheated",
            "{temperature:.0f} °C",
            2,
            0,
            &[("{temperature:.0f}", "105")],
        ),
        (
            "lowMemory/permanent",
            "Low Memory",
            "{percent}% used",
            2,
            0,
            &[("{percent}", "100")],
        ),
        (
            "modeldLagging/permanent",
            "Driving Model Lagging",
            "{percent:.1f}% frames dropped",
            2,
            0,
            &[("{percent:.1f}", "100.0")],
        ),
        (
            "joystickDebug/warning",
            "Joystick Mode",
            "Gas: {gas}%, Steer: {steer}%",
            2,
            0,
            &[("{gas}", "-100"), ("{steer}", "-100")],
        ),
        (
            "personalityChanged/warning",
            "Driving Personality: {personality}",
            "",
            1,
            0,
            &[("{personality}", "Morerelaxed")],
        ),
        (
            "invalidLkasSetting/permanent",
            "Invalid LKAS setting",
            "Switch to Traffic-Aware Cruise Control to engage",
            2,
            0,
            &[],
        ),
        (
            "invalidLkasSetting/permanent",
            "Invalid LKAS setting",
            "Toggle stock LKAS on or off to engage",
            2,
            0,
            &[],
        ),
        (
            "canError/permanent",
            "CAN Error: Check Connections!!",
            "",
            1,
            0,
            &[],
        ),
        (
            "canError/permanent",
            "CAN Error: Enable CameraSCC",
            "SCC detected on camera bus",
            2,
            0,
            &[],
        ),
        ("", "openpilot Unavailable", "Waiting to start", 2, 0, &[]),
        (
            "",
            "TAKE CONTROL IMMEDIATELY",
            "System Unresponsive",
            3,
            2,
            &[],
        ),
        ("", "System Unresponsive", "Reboot Device", 3, 2, &[]),
        (
            "laneChangeBlocked/warning",
            "Car in Blindspot",
            "",
            1,
            1,
            &[],
        ),
        ("parallaxBlinkerLeft/warning", "Blinker seen", "", 1, 0, &[]),
    ];

    /// Every alert that can reach the screen, in the source language.
    fn alerts() -> Vec<(Alert, &'static [(&'static str, &'static str)])> {
        let made = |kind: String, text1: &str, text2: &str, size, status| Alert {
            text1: text1.into(),
            text2: text2.into(),
            size,
            status,
            visual_alert: 0,
            alert_type: kind,
        };
        let mut all: Vec<_> = BUILT
            .iter()
            .map(|&(kind, a, b, size, status, values)| {
                (made(kind.into(), a, b, size, status), values)
            })
            .collect();
        let data: Value =
            serde_json::from_str(include_str!("../../../../../selfdrived/data/alerts.json"))
                .unwrap();
        for event in ["tici", "mici"]
            .iter()
            .flat_map(|key| data[key].as_array().unwrap())
        {
            for entry in event["definitions"].as_array().unwrap() {
                let kind = format!(
                    "{}/{}",
                    event["name"].as_str().unwrap(),
                    entry["category"].as_str().unwrap()
                );
                let shown = &entry["definition"]["alert"];
                let short = |key: &str| shown[key].as_u64().unwrap().try_into().unwrap();
                if shown.is_object() {
                    let text = |key: &str| shown[key].as_str().unwrap_or_default();
                    let alert = made(
                        kind,
                        text("alert_text_1"),
                        text("alert_text_2"),
                        short("alert_size"),
                        short("alert_status"),
                    );
                    all.push((alert, &[]));
                } else if let Some(text) = entry["definition"]["callback"]["text"].as_str() {
                    for (title, status) in [
                        ("openpilot will disengage", 1),
                        ("TAKE CONTROL IMMEDIATELY", 2),
                    ] {
                        all.push((made(kind.clone(), title, text, 3, status), &[]));
                    }
                }
            }
        }
        for (name, title) in [
            ("steeringLimitExpected", "Steering assist near limit"),
            ("steeringLimitReached", "Steering assist at limit"),
            ("steeringAssistNeeded", "Steer manually"),
        ] {
            all.push((made(format!("{name}/warning"), title, "", 1, 1), &[]));
        }
        for title in ["No lane on that side", "This line is not to be crossed"] {
            all.push((
                made("laneChangeDenied/warning".into(), title, "", 1, 0),
                &[],
            ));
        }
        all
    }

    #[test]
    fn every_alert_is_read_to_its_last_letter_in_every_language() {
        let font = std::fs::read(format!("{ROOT}assets/fonts/KaiGenGothicKR-Bold.ttf")).unwrap();
        let pen = Pen(Face::parse(&font, 0).unwrap());
        let (mut count, mut least, mut deepest) = (0, f32::MAX, 0_f32);
        for language in ["en", "ko", "zh-CHS", "zh-CHT"] {
            let words =
                Multilang::new(format!("{ROOT}ui/translations").as_ref(), Some(language)).unwrap();
            for (source, values) in alerts() {
                let say = |text: &str| {
                    let mut text = words.tr(text).to_owned();
                    for (key, value) in values {
                        text = text.replace(key, words.tr(value));
                    }
                    text
                };
                let alert = Alert {
                    text1: say(&source.text1),
                    text2: say(&source.text2),
                    ..source
                };
                if alert.size == 0 || (alert.text1.is_empty() && alert.text2.is_empty()) {
                    continue;
                }
                assert!(!alert.text1.contains(['{', '\n']), "{}", alert.text1);
                for beside in [false, true] {
                    if beside && !lane_notice(&alert) {
                        continue;
                    }
                    let card = Card::new(&pen, &alert, 476., beside);
                    let area = card.area;
                    let name = format!("{language} {beside} {} {}", alert.text1, alert.text2);
                    let shown: String = card.lines.iter().map(|line| line.text.as_str()).collect();
                    let wanted = mici_case(&alert.text1) + &mici_case(&alert.text2);
                    assert_eq!(shown.replace(' ', ""), wanted.replace(' ', ""), "{name}");
                    for title in [true, false] {
                        assert!(card.lines.iter().filter(|line| line.title == title).count() <= 2);
                    }
                    let right = if beside { SPEED + LANE_GUIDANCE } else { 476. };
                    assert!(
                        area.x >= SPEED + 2. && area.x + area.width <= right,
                        "{name}"
                    );
                    assert!(
                        area.y >= HEADER && area.y + area.height <= 200.,
                        "{name} {area:?}"
                    );
                    let [x, side] = card.picture;
                    for line in &card.lines {
                        let left = card.text_x - line.width * 0.5;
                        assert!(left >= x + side && left + line.width <= area.x + area.width - 10.);
                        assert!(line.size >= LEAST, "{name}");
                        least = least.min(line.size);
                    }
                    let tall: f32 = card.lines.iter().map(|line| line.size * LINE).sum();
                    assert!(tall + 10. <= area.height, "{name}");
                    deepest = deepest.max(area.y + area.height);
                    count += 1;
                }
            }
        }
        println!("{count} cards, smallest letter {least}, lowest edge {deepest}");
        assert!(count > 600, "{count}");
    }

    #[test]
    fn a_text_without_a_break_ends_in_dots_and_never_leaves_the_card() {
        let font = std::fs::read(format!("{ROOT}assets/fonts/KaiGenGothicKR-Bold.ttf")).unwrap();
        let pen = Pen(Face::parse(&font, 0).unwrap());
        let alert = Alert {
            text1: "W".repeat(200),
            size: 3,
            ..Default::default()
        };
        let card = Card::new(&pen, &alert, 476., false);
        assert!(card.lines[0].text.ends_with("..."));
        assert!(card.area.x >= SPEED && card.area.x + card.area.width <= 476.);
    }

    #[test]
    fn the_figure_tells_the_meaning() {
        let of = |kind: &str, status, side| {
            let alert = Alert {
                alert_type: kind.into(),
                status,
                ..Default::default()
            };
            figure(&alert, side)
        };
        for (kind, status, side, expected) in [
            ("driverDistracted2/warning", 1, None, Figure::Eye),
            ("driverUnresponsive1/warning", 1, None, Figure::Wheel),
            (
                "preLaneChangeLeft/warning",
                0,
                Some(Side::Left),
                Figure::Left,
            ),
            ("laneChange/warning", 0, Some(Side::Right), Figure::Right),
            ("laneChangeBlocked/warning", 1, None, Figure::Warn),
            ("seatbeltNotLatched/noEntry", 0, None, Figure::No),
            ("seatbeltNotLatched/softDisable", 1, None, Figure::Wheel),
            ("steerSaturated/warning", 1, None, Figure::Wheel),
            ("fcw/permanent", 2, None, Figure::Warn),
            ("startup/permanent", 0, None, Figure::Info),
            ("", 0, None, Figure::Info),
        ] {
            assert_eq!(of(kind, status, side), expected, "{kind}");
        }
    }
}
