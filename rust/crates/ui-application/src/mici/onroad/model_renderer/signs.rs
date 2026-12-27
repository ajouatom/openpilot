//! The speed limit in the upper left corner of the camera picture and the next
//! turn in the lower right one. After `guide/speed_limit.rs`, `turn_guide.rs`
//! and `turn_arrow.rs` of `onroad_native` (by jominki354), sized for the picture.
use super::{
    mesh::{number_width, Ink, Painter, Point, Ribbon, Row},
    radar::overlaps,
};
use crate::mici::onroad::layout::fit_text;
use openpilot_ui_framework::{draw::Draw, geometry::Rect, Error};
use std::f32::consts::{PI, TAU};

const FACE: Ink = Ink::hex(0xF6F4EF);
const DARK: Ink = Ink::hex(0x121110);
const RING: Ink = Ink::hex(0xA3211E);
const TEXT: Ink = Ink::hex(0xF7F5F2);
const CAUTION: Ink = Ink::hex(0xF5C84C);

const CENTER: Point = Point::new(22., 22.);
const RADIUS: f32 = 16.;
/// The road sign's own place, left of the junction badge.
pub const SIGN: Rect = Rect {
    x: CENTER.x - RADIUS,
    y: CENTER.y - RADIUS,
    width: RADIUS * 2.,
    height: RADIUS * 2.,
};

/// An alert card that needs the place gets it.
pub fn free(area: &Rect, card: Option<Rect>) -> bool {
    !card.is_some_and(|card| overlaps(area, &card))
}

/// The road's limit as its source says it now, 0 when it is silent. Without an
/// app carrotMan starts with a made-up 30 and keeps the last limit of the car or
/// of an app that has gone, so then only the car's own word counts. With an app
/// it publishes 0 for a limit it does not know.
pub fn road(app: bool, told: i32, car: f32) -> i32 {
    if app {
        told
    } else {
        car as i32
    }
}

/// The limit to show: of the camera ahead, else of the road. A speed bump
/// (kind 22) is no camera; at a Waze report (100, 101) carrotMan writes its
/// last road limit, also one that nobody told.
pub fn limit(camera: i32, kind: i32, road: i32, metric: bool) -> Option<i32> {
    // carrotMan takes no road limit over 200 from an app either.
    let real = |kph: &i32| (1..=200).contains(kph);
    let kph = Some(camera)
        .filter(|kph| real(kph) && !matches!(kind, 22 | 100 | 101))
        .or(Some(road).filter(real))?;
    Some(if metric {
        kph
    } else {
        (f64::from(kph) * 0.621371).round() as i32
    })
}

/// A disk with a softened rim; `inner` leaves a hole.
fn disk(p: &mut Painter<'_>, [inner, outer]: [f32; 2], [first, last]: [Ink; 2], soft: bool) {
    const STEPS: usize = 48;
    let rows: [Row; STEPS] = std::array::from_fn(|i| {
        let (sin, cos) = (TAU * i as f32 / STEPS as f32).sin_cos();
        [outer, inner].map(|r| CENTER + Point::new(cos * r, sin * r))
    });
    let ribbon = Ribbon {
        sides: [soft, false],
        ..Ribbon::new(&rows).closed()
    };
    p.ribbon(ribbon, |at| if at.column == 0 { last } else { first });
}

pub fn draw_limit(p: &mut Painter<'_>, digits: u32, limit: i32) -> Result<(), Error> {
    let shade = Ink::hex(0x050504);
    disk(
        p,
        [RADIUS * 0.9, RADIUS * 1.2],
        [shade.alpha(0.5), shade.alpha(0.)],
        false,
    );
    for (r, ink) in [(1., FACE), (0.955, RING), (0.735, FACE)] {
        disk(p, [0., RADIUS * r], [ink; 2], true);
    }
    let text = limit.to_string();
    let size = if text.len() > 2 { 11. } else { 15. };
    let at = [CENTER.x, CENTER.y + size * 0.355];
    p.number(digits, &text, at, size, DARK, false)
}

const PLATE: f32 = 33.;
const EDGE: f32 = 9.;
const SIZE: f32 = 20.;
/// Room for the arrow, up to the number.
const ARROW: f32 = 35.;
const END: f32 = 6.;
/// The farthest turn that carrotMan takes from an app (`ingress/naver.rs`), m.
const FARTHEST: i32 = 2_000_000;

/// The next turn of the navigation, laid out in the picture.
pub struct Turn {
    pub area: Rect,
    kind: i32,
    distance: String,
    cancelled: bool,
}
impl Turn {
    /// `picture`: width and height of the camera picture.
    pub fn new(kind: i32, meters: i32, atc: &str, metric: bool, picture: [f32; 2]) -> Option<Self> {
        if kind <= 0 || !(1..=FARTHEST).contains(&meters) {
            return None;
        }
        let distance = distance_text(meters, metric);
        // The digits keep their size; a longer number makes the plate longer.
        let width = (ARROW + number_width(&distance, SIZE) + END).max(96.);
        Some(Self {
            area: Rect {
                x: picture[0] - EDGE - width,
                y: picture[1] - EDGE - PLATE,
                width,
                height: PLATE,
            },
            kind,
            distance,
            cancelled: atc.to_ascii_lowercase().contains("cancel"),
        })
    }

    pub fn draw(&self, p: &mut Painter<'_>, digits: u32, ko: bool) -> Result<(), Error> {
        let Rect { x, y, width, .. } = self.area;
        let screen = Rect {
            x: p.origin.x + x,
            y: p.origin.y + y,
            ..self.area
        };
        let back = Ink::hex(0x0C0F13).alpha(0.75).packed();
        p.draw.rounded(screen, 16. / PLATE, back)?;
        let ink = if self.cancelled { CAUTION } else { TEXT };
        match arrow(self.kind) {
            Some(arrow) => arrow.draw(p, Point::new(x + 19., y + 15.4), 28., ink),
            None => word_fit(p.draw, word(self.kind, ko), screen, ink)?,
        }
        let middle = x + (ARROW + width - END) / 2.;
        let base = y + PLATE / 2. + SIZE * 0.355;
        p.number(digits, &self.distance, [middle, base], SIZE, TEXT, false)
    }
}

/// As the C3 writes it: meters up to 999, feet up to 1608.
fn distance_text(meters: i32, metric: bool) -> String {
    let far = f64::from(meters);
    match (metric, meters) {
        (true, ..1000) => format!("{meters}m"),
        (true, _) => format!("{:.1}km", far / 1000.),
        (false, ..1609) => format!("{:.0}ft", (far * 3.28084).trunc()),
        (false, _) => format!("{:.1}mi", far / 1609.344),
    }
}

/// Written where no arrow is known: a roundabout must not look like a turn.
fn word(kind: i32, ko: bool) -> &'static str {
    match (kind, ko) {
        (6, _) => "TG",
        (8, true) => "도착",
        (8, false) => "DEST",
        (_, true) => "감속",
        (_, false) => "SLOW",
    }
}
fn word_fit(draw: &mut dyn Draw, word: &str, at: Rect, ink: Ink) -> Result<(), Error> {
    let slot = [at.x + 5., at.y + PLATE / 2., ARROW - 7.];
    fit_text(draw, word, slot, 16., 0., ink.packed(), false)
}

/// Drawn in a square of 1 around its middle.
struct Arrow {
    line: Vec<Point>,
    tip: Point,
    toward: Point,
    /// Length and half width of the head.
    head: [f32; 2],
    /// -1 mirrors it.
    side: f32,
}
fn arrow(kind: i32) -> Option<Arrow> {
    let at = Point::new;
    let side = if matches!(kind, 1 | 3) { -1. } else { 1. };
    Some(match kind {
        1 | 2 => Arrow {
            line: vec![
                at(-0.28, 0.46),
                at(-0.28, 0.02),
                at(-0.18, -0.08),
                at(0.08, -0.08),
            ],
            tip: at(0.42, -0.08),
            toward: at(1., 0.),
            head: [0.4, 0.3],
            side,
        },
        // Keeps on ahead one lane over.
        3 | 4 => Arrow {
            line: vec![
                at(-0.24, 0.46),
                at(-0.24, 0.24),
                at(0.1, 0.),
                at(0.1, -0.18),
            ],
            tip: at(0.1, -0.5),
            toward: at(0., -1.),
            head: [0.38, 0.29],
            side,
        },
        7 => {
            let mut line = vec![at(0.3, 0.46)];
            line.extend((0..=12).map(|i| {
                let (sin, cos) = (PI * i as f32 / 12.).sin_cos();
                at(0.04 + 0.26 * cos, -0.12 - 0.26 * sin)
            }));
            line.push(at(-0.22, 0.18));
            Arrow {
                line,
                tip: at(-0.22, 0.46),
                toward: at(0., 1.),
                head: [0.34, 0.27],
                side,
            }
        }
        _ => return None,
    })
}
impl Arrow {
    fn draw(&self, p: &mut Painter<'_>, center: Point, size: f32, ink: Ink) {
        let place = |at: Point| Point::new(at.x * self.side, at.y) * size;
        let line: Vec<_> = self.line.iter().map(|at| center + place(*at)).collect();
        p.stroke(&line, size * 0.2, false, |_| ink);
        let (tip, toward) = (center + place(self.tip), place(self.toward));
        let base = tip - toward * self.head[0];
        let across = toward.turned();
        // One pixel wide at the tip: a row without a width would fade out.
        let half = across * (0.5 / size);
        let wide = across * self.head[1];
        let rows = [[tip + half, tip - half], [base + wide, base - wide]];
        p.ribbon(Ribbon::new(&rows), |_| ink);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_camera_limit_wins_and_a_bump_is_no_camera() {
        assert_eq!(limit(60, 1, 80, true), Some(60));
        assert_eq!(limit(30, 22, 80, true), Some(80));
        assert_eq!(limit(0, 1, 80, true), Some(80));
        assert_eq!(limit(-1, -1, 0, true), None);
        assert_eq!(limit(100, 1, 0, false), Some(62));
    }

    #[test]
    fn a_limit_no_road_has_is_no_sign() {
        for wrong in [999, i32::MAX, 201, 0, -60, i32::MIN] {
            assert_eq!(limit(wrong, 1, 50, true), Some(50), "{wrong}");
            assert_eq!(limit(wrong, 1, 50, false), Some(31), "{wrong}");
            assert_eq!(limit(0, -1, wrong, true), None, "{wrong}");
            assert_eq!(limit(wrong, 1, wrong, true), None, "{wrong}");
        }
        assert_eq!(limit(200, 1, 50, true), Some(200));
    }

    #[test]
    fn a_waze_report_has_no_limit_of_its_own() {
        // carrotMan's first 30 times the camera factor of 105 %.
        for kind in [100, 101] {
            assert_eq!(limit(31, kind, 0, true), None);
            assert_eq!(limit(63, kind, 60, true), Some(60));
        }
    }

    #[test]
    fn only_a_source_that_speaks_now_gives_the_road_limit() {
        // The app said 30 and has gone, or carrotMan has started anew.
        assert_eq!(road(false, 30, 0.), 0);
        assert_eq!(road(false, 60, 0.), 0);
        // The car's word, also while carrotMan has not taken it over yet.
        assert_eq!(road(false, 30, 60.), 60);
        assert_eq!(road(true, 80, 60.), 80);
        assert_eq!(road(true, 0, 60.), 0);
        assert_eq!(road(false, 60, f32::NAN), 0);
    }

    #[test]
    fn an_alert_takes_the_place_of_the_sign() {
        let card = |x, width| {
            Some(Rect {
                x,
                y: 5.,
                width,
                height: 78.,
            })
        };
        assert!(free(&SIGN, None));
        assert!(free(&SIGN, card(57., 248.)));
        assert!(!free(&SIGN, card(12., 338.)));
        // The junction badge begins 46 px in.
        const { assert!(SIGN.x + SIGN.width < 46.) };
    }

    #[test]
    fn the_distance_reads_as_on_the_c3() {
        for (meters, metric, text) in [
            (179, true, "179m"),
            (999, true, "999m"),
            (1250, true, "1.2km"),
            (12345, true, "12.3km"),
            (100, false, "328ft"),
            (3219, false, "2.0mi"),
        ] {
            assert_eq!(distance_text(meters, metric), text);
        }
    }

    #[test]
    fn the_plate_holds_every_distance_and_stays_in_its_corner() {
        let picture = [362., 194.];
        for metric in [true, false] {
            for meters in (1..2000).chain([9_999, 99_999, 999_999, FARTHEST]) {
                let turn = Turn::new(2, meters, "", metric, picture).unwrap();
                let area = turn.area;
                let wide = number_width(&turn.distance, SIZE);
                assert!(ARROW + wide + END <= area.width + 0.01, "{meters}");
                assert_eq!(area.x + area.width, 353.);
                assert_eq!(area.y + area.height, 185.);
                // The left half is for the VISION card and the road.
                assert!(area.x > 181., "{meters} {}", area.x);
            }
        }
        let usual = Turn::new(2, 179, "", true, picture).unwrap().area;
        assert!(usual.width < 102., "{}", usual.width);
        assert!(Turn::new(2, 0, "", true, picture).is_none());
        assert!(Turn::new(-1, 100, "", true, picture).is_none());
        for meters in [-1, i32::MIN, FARTHEST + 1, i32::MAX] {
            assert!(Turn::new(2, meters, "", true, picture).is_none());
        }
    }

    #[test]
    fn left_and_right_never_swap_and_unknown_turns_are_words() {
        for (kind, side) in [(1, -1.), (2, 1.), (3, -1.), (4, 1.)] {
            assert_eq!(arrow(kind).unwrap().side, side, "{kind}");
        }
        // Without mirroring, both kinds end right of where they start.
        for kind in [2, 4] {
            let arrow = arrow(kind).unwrap();
            assert!(arrow.tip.x > arrow.line[0].x);
        }
        for kind in [5, 6, 8, 9, 50] {
            assert!(arrow(kind).is_none(), "{kind}");
        }
        assert_eq!([6, 8, 9].map(|k| word(k, true)), ["TG", "도착", "감속"]);
        let plain = Turn::new(2, 50, "turn left prepare", true, [362., 194.]).unwrap();
        let cancelled = Turn::new(2, 50, "Turn right CANCELED", true, [362., 194.]).unwrap();
        assert!(!plain.cancelled && cancelled.cancelled);
    }
}
