//! C4 screen of the engine mode (`VirtualShiftTest`, carState.virtualGear): a bar
//! of engine speed, the gears and the speed. It stands in for the header and the
//! speed rail; the camera, the path and the OBD column stay, and alerts are drawn
//! on top of it. All numbers are pixels of the approved 536x240 drawing.
use crate::{
    mici::onroad::layout::{HEADER, SPEED},
    paint::color,
};
use openpilot_ui_framework::{
    animation::Filter,
    assets::Texture,
    canvas::Canvas,
    draw::{Draw, ImageDraw},
    geometry::{Point, Rect},
    Error,
};

const WHITE: u32 = color(244, 248, 250, 255);
const SOFT: u32 = color(190, 200, 206, 255);
const UNIT_INK: u32 = color(170, 182, 190, 255);
const TICK_PASSED: u32 = color(120, 130, 134, 255);
const RED: u32 = color(255, 66, 40, 255);
const ORANGE: u32 = color(255, 140, 30, 255);
const YELLOW: u32 = color(255, 196, 40, 255);
const GREEN: u32 = color(70, 226, 120, 255);

/// Bottom of the bar's band over the camera.
const BAND: f32 = 110.;
/// x of 0 rpm on the upper rail, px per 1000 rpm, and the y of that rail.
const ZERO: f32 = 22.;
const STEP: f32 = 53.5;
const RAIL: f32 = 52.;
/// Everything leans to the right by this much of its height.
const LEAN: f32 = 0.2;

/// Thousand rpm: start of the red part, all lights flash, first light, end.
const REDLINE: f32 = 6.7;
const HOT: f32 = 6.65;
const FIRST_LIGHT: f32 = 4.8;
const END: f32 = 8.;

/// The engine mode while it is on, as carState has it.
#[derive(Clone, Copy, Debug)]
pub(super) struct Reading {
    pub gear: u8,
    /// P, R or N. Empty in D.
    pub lever: &'static str,
    /// The gearbox shifts by itself: D1, D2 and so on. Else the paddles' gear and
    /// the ones next to it.
    pub auto: bool,
    /// Revs that D uses: 0 eco, 1 normal, 2 sport.
    pub range: u8,
    pub rpm: f32,
    /// Trial of the last upshift with the gas down: 1 A, 2 B, 3 C, 0 none.
    pub trial: u8,
    /// An alert covers the screen. Its text has to stand out from the bar.
    pub alert: bool,
}

/// A quarter of the opacity.
const fn faint(ink: u32) -> u32 {
    (ink & 0x00ff_ffff) | ((ink >> 26) << 24)
}

/// Glyphs of one size in `engine_digits.png` (Inter, OFL, leaning by `LEAN`):
/// equal cells side by side, each glyph in the middle of its cell.
struct Sheet {
    origin: [f32; 2],
    cell: [f32; 2],
    glyphs: &'static str,
    advance: &'static [f32],
}
/// The gear, with an outline to stand out from the camera.
const GEAR: Sheet = Sheet {
    origin: [0., 0.],
    cell: [118., 106.],
    glyphs: "12345678",
    advance: &[63.8, 81.6, 85.5, 88.2, 84.1, 86.1, 77.1, 86.5],
};
/// The lever, as large as the gear.
const LEVER: Sheet = Sheet {
    origin: [0., 198.],
    cell: [122., 106.],
    glyphs: "PRND",
    advance: &[83.4, 84.6, 93.2, 93.4],
};
/// e is "ECO", n "NORMAL" and s "SPORT".
const RANGE: Sheet = Sheet {
    origin: [488., 198.],
    cell: [118., 24.],
    glyphs: "ens",
    advance: &[51.9, 107.0, 82.8],
};
/// The gears next to it and the letter of the trial.
const NEXT: Sheet = Sheet {
    origin: [0., 156.],
    cell: [50., 42.],
    glyphs: "12345678ABC",
    advance: &[
        23.0, 29.4, 30.6, 31.6, 30.2, 31.0, 27.8, 31.0, 35.5, 30.5, 34.9,
    ],
};
const DIGITS: Sheet = Sheet {
    origin: [0., 106.],
    cell: [56., 50.],
    glyphs: "0123456789",
    advance: &[42.6, 29.9, 38.2, 40.0, 41.4, 39.2, 40.4, 36.2, 40.5, 40.2],
};
const SCALE: Sheet = Sheet {
    origin: [560., 106.],
    cell: [24., 22.],
    glyphs: "012345678",
    advance: &[16.4, 11.4, 14.8, 15.2, 15.9, 15.1, 15.4, 13.9, 15.5],
};
/// k is "km/h" and m is "mph".
const UNIT: Sheet = Sheet {
    origin: [776., 106.],
    cell: [54., 24.],
    glyphs: "km",
    advance: &[47.0, 40.8],
};

struct Glyph {
    source: Rect,
    place: Rect,
}

impl Sheet {
    fn width(&self, text: &str) -> f32 {
        let found = text.chars().filter_map(|glyph| self.glyphs.find(glyph));
        found.map(|index| self.advance[index]).sum()
    }

    /// Where the glyphs of `text` go, centred on `x`, `y`.
    fn lay(&self, text: &str, [x, y]: [f32; 2], scale: f32) -> Vec<Glyph> {
        let found = || text.chars().filter_map(|glyph| self.glyphs.find(glyph));
        let mut left = x - self.width(text) * scale * 0.5;
        let [cell, height] = self.cell;
        found()
            .map(|index| {
                let advance = self.advance[index] * scale;
                let middle = left + advance * 0.5;
                left += advance;
                Glyph {
                    source: Rect {
                        x: self.origin[0] + cell * index as f32,
                        y: self.origin[1],
                        width: cell,
                        height,
                    },
                    // Whole pixels keep the edges sharp.
                    place: Rect {
                        x: (middle - cell * scale * 0.5).round(),
                        y: (y - height * scale * 0.5).round(),
                        width: cell * scale,
                        height: height * scale,
                    },
                }
            })
            .collect()
    }
}

/// Colour of the shift light `near` places from the closer end of the row, and
/// whether it is lit. From `HOT` on the whole row flashes.
fn light(revs: f32, near: u8, flash: bool) -> (u32, bool) {
    if revs >= HOT {
        return (if flash { RED } else { color(90, 24, 18, 255) }, true);
    }
    let lit = if revs < FIRST_LIGHT {
        0.
    } else {
        1. + (revs - FIRST_LIGHT) / (REDLINE - FIRST_LIGHT) * 5.
    };
    if f32::from(near) + 1. <= lit {
        let colors = [GREEN, GREEN, YELLOW, ORANGE, RED];
        (colors[usize::from(near)], true)
    } else {
        (color(150, 176, 160, 150), false)
    }
}

/// x of the letter and of the number of "D3".
fn d_gear(gear: u8) -> [f32; 2] {
    let (letter, number) = (LEVER.width("D"), GEAR.width(&gear.to_string()));
    let left = 372. - (letter + number) * 0.5;
    [left + letter * 0.5, left + letter + number * 0.5]
}

pub(super) struct Engine {
    glyphs: Texture,
    /// Thousand rpm. carState already makes the glide of a shift.
    revs: Filter,
}

impl Engine {
    pub fn new(canvas: &mut Canvas, fps: f64) -> Result<Self, Error> {
        Ok(Self {
            glyphs: canvas.texture("icons_mici/onroad/engine_digits.png", Default::default())?,
            revs: Filter::new(0., 0.06, fps),
        })
    }

    /// The mode is off; the bar rises from zero the next time.
    pub fn reset(&mut self) {
        self.revs.x = 0.;
    }

    /// `speed` in the unit of the screen, metric or not.
    pub fn paint(
        &mut self,
        draw: &mut dyn Draw,
        rect: Rect,
        now: f64,
        (speed, metric): (f64, bool),
        reading: Reading,
    ) -> Result<(), Error> {
        let revs = self.revs.update(f64::from(reading.rpm) * 0.001) as f32;
        let flash = now.rem_euclid(0.2) < 0.1;
        let fade = |ink| if reading.alert { faint(ink) } else { ink };
        Self::background(draw, rect)?;
        Self::bar(draw, rect, revs, fade)?;
        for index in 0..10_u8 {
            let (ink, lit) = light(revs, index.min(9 - index), flash);
            let from = f32::from(index) * 0.82;
            let [top, bottom] = if lit { [9., 16.] } else { [11., 14.] };
            block(
                draw,
                rect,
                [from + 0.02, from + 0.79],
                [top, bottom],
                fade(ink),
            )?;
        }
        let texture = self.glyphs.id;
        let mut text = |sheet: &Sheet, text: &str, [x, y]: [f32; 2], scale, tint| {
            for glyph in sheet.lay(text, [rect.x + x, rect.y + y], scale) {
                draw.image(ImageDraw {
                    id: texture,
                    source: glyph.source,
                    destination: glyph.place,
                    origin: Point::default(),
                    rotation: 0.,
                    tint,
                })?;
            }
            Ok::<_, Error>(())
        };
        for mark in 0..=8_u8 {
            let (at, y) = (f32::from(mark), RAIL - 19.);
            let ink = if at > REDLINE { RED } else { WHITE };
            text(&SCALE, &mark.to_string(), [across(at, y), y], 1., fade(ink))?;
        }
        let shown = format!("{speed:.0}");
        let size = if shown.len() > 2 { 52. / 60. } else { 1. };
        text(&DIGITS, &shown, [57., 163.], size, WHITE)?;
        text(
            &UNIT,
            if metric { "k" } else { "m" },
            [60., 205.],
            1.,
            UNIT_INK,
        )?;
        let (word, ink) = match reading.range {
            0 => ("e", GREEN),
            1 => ("n", SOFT),
            _ => ("s", ORANGE),
        };
        text(&RANGE, word, [196., 222.], 1., fade(ink))?;
        let gear = reading.gear;
        if !reading.lever.is_empty() {
            text(&LEVER, reading.lever, [388., 172.], 1., fade(WHITE))?;
        } else if reading.auto {
            let [letter, number] = d_gear(gear);
            text(&LEVER, "D", [letter, 172.], 1., fade(WHITE))?;
            text(&GEAR, &gear.to_string(), [number, 172.], 1., fade(WHITE))?;
        } else {
            // Gear 0 and 9 are in no sheet: nothing is drawn beside 1 and 8.
            for (gear, x) in [
                (gear.saturating_sub(1), 322.),
                (gear.saturating_add(1), 452.),
            ] {
                text(&NEXT, &gear.to_string(), [x, 190.], 1., fade(SOFT))?;
            }
            text(&GEAR, &gear.to_string(), [388., 172.], 1., fade(WHITE))?;
        }
        let trial = ["", "A", "B", "C"].get(usize::from(reading.trial));
        text(&NEXT, trial.unwrap_or(&""), [322., 138.], 0.7, fade(YELLOW))
    }

    /// Header and rail in black, and the bar's band over the camera.
    fn background(draw: &mut dyn Draw, rect: Rect) -> Result<(), Error> {
        for (x, y, width, height, ink) in [
            (0., 0., rect.width, HEADER, color(5, 8, 11, 255)),
            (0., HEADER, SPEED, rect.height - HEADER, color(0, 0, 0, 255)),
            (0., HEADER, rect.width, BAND - HEADER, color(5, 8, 11, 205)),
        ] {
            let area = Rect {
                x: rect.x + x,
                y: rect.y + y,
                width,
                height,
            };
            draw.rounded(area, 0., ink)?;
        }
        Ok(())
    }

    fn bar(
        draw: &mut dyn Draw,
        rect: Rect,
        revs: f32,
        fade: impl Fn(u32) -> u32,
    ) -> Result<(), Error> {
        let mut block = |span, rows, ink| block(draw, rect, span, rows, fade(ink));
        block(
            [0., END],
            [RAIL + 20., RAIL + 52.],
            color(255, 255, 255, 20),
        )?;
        let fill = if revs >= HOT { RED } else { WHITE };
        block([0., revs.min(END)], [RAIL - 2., RAIL + 52.], fill)?;
        block([0., REDLINE], [RAIL - 2., RAIL + 2.], WHITE)?;
        block([REDLINE, END], [RAIL - 2., RAIL + 2.], RED)?;
        block(
            [0., REDLINE],
            [RAIL + 17., RAIL + 19.],
            color(200, 214, 214, 255),
        )?;
        block([REDLINE, END], [RAIL + 17., RAIL + 19.], RED)?;
        let mut tick = |revs: f32, rows, width: f32, ink| {
            let half = width * 0.5 / STEP;
            block([revs - half, revs + half], rows, ink)
        };
        for mark in 0..=8_u8 {
            let at = f32::from(mark);
            let ink = if at > 6. {
                RED
            } else if at > revs {
                WHITE
            } else {
                TICK_PASSED
            };
            tick(at, [RAIL - 7., RAIL + 22.], 4.2, ink)?;
        }
        for at in [REDLINE, 7.35] {
            tick(at, [RAIL - 5., RAIL + 20.], 2.2, RED)?;
        }
        Ok(())
    }
}

/// x of an engine speed (thousand rpm) at the height `y`.
fn across(revs: f32, y: f32) -> f32 {
    ZERO + revs * STEP + (RAIL - y) * LEAN
}

/// A leaning block between two engine speeds and two heights.
fn block(
    draw: &mut dyn Draw,
    rect: Rect,
    [from, to]: [f32; 2],
    [top, bottom]: [f32; 2],
    ink: u32,
) -> Result<(), Error> {
    let at = |revs, y| Point {
        x: rect.x + across(revs, y),
        y: rect.y + y,
    };
    let corners = [at(from, top), at(from, bottom), at(to, top), at(to, bottom)];
    draw.triangle_strip(&corners, ink)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_shift_lights_close_in_from_both_ends() {
        let row = |revs| {
            (0..10_u8)
                .map(|index| light(revs, index.min(9 - index), true).1)
                .collect::<Vec<_>>()
        };
        let lit = |revs| row(revs).into_iter().filter(|lit| *lit).count();
        for (revs, expected) in [
            (0.8, 0),
            (4.79, 0),
            (4.8, 2),
            (5.2, 4),
            (5.6, 6),
            (6.0, 8),
            (6.4, 10),
            (6.65, 10),
            (7.5, 10),
        ] {
            assert_eq!(lit(revs), expected, "{revs}");
        }
        let six = [
            true, true, true, false, false, false, false, true, true, true,
        ];
        assert_eq!(row(5.6), six);
        assert_eq!(light(6.6, 0, true).0, GREEN);
        assert_eq!(light(6.6, 4, true).0, RED);
        assert_eq!(light(6.65, 0, true).0, RED);
        assert_ne!(light(6.65, 0, false), light(6.65, 0, true));
        assert_eq!(faint(color(1, 2, 3, 255)), color(1, 2, 3, 63));
    }

    #[test]
    fn every_glyph_lies_on_the_sheet_and_in_the_middle_of_its_text() {
        let png = include_bytes!(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../../openpilot/selfdrive/assets/icons_mici/onroad/engine_digits.png"
        ));
        let side = |at: usize| u32::from_be_bytes(png[at..at + 4].try_into().unwrap()) as f32;
        for sheet in [&GEAR, &LEVER, &RANGE, &NEXT, &DIGITS, &SCALE, &UNIT] {
            assert_eq!(sheet.glyphs.len(), sheet.advance.len());
            let count = sheet.advance.len() as f32;
            assert!(sheet.origin[0] + sheet.cell[0] * count <= side(16));
            assert!(sheet.origin[1] + sheet.cell[1] <= side(20));
            assert!(sheet.advance.iter().all(|width| *width < sheet.cell[0]));
        }
        for (text, scale) in [("7", 1.), ("88", 1.), ("188", 52. / 60.)] {
            let glyphs = DIGITS.lay(text, [57., 163.], scale);
            let middle = |glyph: &Glyph| glyph.place.x + glyph.place.width * 0.5;
            let [first, last] = [&glyphs[0], &glyphs[glyphs.len() - 1]].map(middle);
            // Half a digit and what it leans, from the middle of the outer ones.
            let reach = (40.5 * 0.5 + 50. * LEAN * 0.5) * scale;
            assert!(first - reach >= 0. && last + reach <= SPEED, "{text} fits");
            assert!((first + last - 114.).abs() < 12., "{text} is centred");
        }
        // "D1" to "D8" between the speed and the OBD column, clear of the range.
        for gear in 1..=8 {
            let [letter, number] = d_gear(gear);
            let (d, n) = (LEVER.width("D"), GEAR.width(&gear.to_string()));
            assert!(letter - d * 0.5 >= 196. + RANGE.width("n") * 0.5);
            assert!(number + n * 0.5 <= 488., "{gear}");
            assert!((number - letter - (d + n) * 0.5).abs() < 0.01);
        }
        // Every number of the scale is there, and none touches the next one.
        for mark in 0..=8 {
            let glyphs = SCALE.lay(&mark.to_string(), [100., 33.], 1.);
            assert_eq!(glyphs.len(), 1, "{mark}");
            assert!(glyphs[0].place.width < STEP);
        }
        // One glyph sits exactly around the point; unknown ones are left out.
        let place = &GEAR.lay("3", [388., 172.], 1.)[0].place;
        assert_eq!((place.x, place.y), (329., 119.));
        assert!(NEXT.lay("0", [322., 190.], 1.).is_empty());
        assert!(NEXT.lay("9", [452., 190.], 1.).is_empty());
    }
}
