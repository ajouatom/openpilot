//! Lane lines painted as they are on the road, and the soft edge of the road.
//! After `road/lane_line.rs` and `road/road_edge.rs` of `onroad_native` (by
//! jominki354).
use super::{
    line::{aside, dashes, heights, joined, smooth, Fade, Line, Spot, View},
    mesh::{lerp, Ink, Painter, Point, Ribbon, Row},
    motion::Settle,
    path, Scene,
};
use crate::state::Status;

const WHITE: Ink = Ink::hex(0xF7F5F2);
const YELLOW: Ink = Ink::hex(0xF5C84C);
/// Bus lane.
const BLUE: Ink = Ink::hex(0x4FA3FF);
const UNDER: Ink = Ink::hex(0x050504);
const UNKNOWN: i16 = -1;

/// Paint and gap of a broken line, m; `None` for a full one.
fn broken(kind: i16) -> Option<[f32; 2]> {
    match kind.rem_euclid(10) {
        _ if kind < 0 => None,
        0 | 5 => Some([5.2, 4.2]),
        7 => Some([0.5, 1.3]),
        _ => None,
    }
}
fn ink(kind: i16) -> Ink {
    match kind.div_euclid(10) {
        2 => YELLOW,
        3 => BLUE,
        _ => WHITE,
    }
}

/// How much a line shows. It takes more to appear than to stay, so that it
/// does not flicker.
#[derive(Clone, Copy, Default)]
struct Seen {
    time: Option<f64>,
    on: bool,
    show: f32,
    /// Slowly followed, so that one doubtful frame changes nothing.
    probability: f32,
}
impl Seen {
    fn follow(&mut self, time: f64, probability: f32) -> f32 {
        let step = self.time.map(|last| time - last);
        self.time = Some(time);
        match step.filter(|dt| (0. ..=0.6).contains(dt)) {
            None => {
                self.probability = probability;
                self.on = probability >= 0.25;
                self.show = f32::from(u8::from(self.on));
            }
            Some(dt) => {
                // A fifth of the way per frame of the model, 20 a second.
                let share = 1. - 0.8_f32.powf(dt as f32 * 20.);
                self.probability = lerp(self.probability, probability, share);
                self.on = self.probability > if self.on { 0.15 } else { 0.32 };
                let step = dt as f32 / 0.35;
                self.show = (self.show + if self.on { step } else { -step }).clamp(0., 1.);
            }
        }
        self.show
    }
}

struct Stripe<'a> {
    kind: i16,
    ego: bool,
    strength: f32,
    /// Away from the own lane: -1 left, 1 right.
    outward: f32,
    view: View<'a>,
    line: &'a Line,
}
impl Stripe<'_> {
    fn half(&self) -> f32 {
        match (self.ego, ink(self.kind) == WHITE) {
            (false, _) => 0.1,
            (true, true) => 0.135,
            (true, false) => 0.145,
        }
    }
    fn paint(&self, p: &mut Painter<'_>, rows: &[Row], span: [f32; 2], ink: Ink, near: f32) {
        let fade = Fade {
            near: span[0],
            far: span[1],
            stops: [(0., near), (0.68, near * 0.88), (1., 0.22)],
        };
        p.ribbon(Ribbon::new(&fade.split(rows)), |at| {
            ink.alpha(fade.at(at.point.y))
        });
    }
    fn draw(&self, p: &mut Painter<'_>, lock: Option<(Ink, f32)>) {
        let (half, shown) = (self.half(), p.alpha);
        let band = |sides: [f32; 2]| self.view.stripe(self.line, sides);
        if let Some((lock, seen)) = lock.filter(|_| self.ego) {
            // Lane mode: this is the line the car follows.
            let rows = band([-half * 1.75, half * 1.75]);
            p.alpha = shown * seen;
            self.paint(p, &rows, heights(&rows), lock, 0.92);
            p.alpha = shown;
        }
        if matches!(self.kind.rem_euclid(10), 4..=6) && self.kind >= 0 {
            // A double line: the outer one is always full.
            let shift = self.outward * 0.38;
            let rows = band([shift - half, shift + half]);
            self.paint(
                p,
                &rows,
                heights(&rows),
                ink(self.kind),
                self.strength * 0.98,
            );
        }
        let Some([dash, gap]) = broken(self.kind) else {
            let core = band([-half, half]);
            let span = heights(&core);
            let under = if self.ego { 0.48 } else { 0.3 };
            self.paint(p, &band([-half * 1.5, half * 1.5]), span, UNDER, under);
            self.paint(p, &core, span, ink(self.kind), self.strength);
            return;
        };
        for piece in dashes(self.line, dash, gap) {
            for (half, ink) in [
                (half * 1.5, UNDER.alpha(0.48)),
                (half, ink(self.kind).alpha(self.strength)),
            ] {
                let rows = apart(&self.view.stripe(&piece, [-half, half]));
                p.ribbon(Ribbon::new(&rows), |_| ink);
            }
        }
    }
}

/// Far dashes are a few pixels: rows closer than one pixel would flicker.
fn apart(rows: &[Row]) -> Vec<Row> {
    let [first, middle @ .., last] = rows else {
        return rows.to_vec();
    };
    let mut out = vec![*first];
    for row in middle {
        let clear = |other: &Row| (0..2).all(|side| (row[side] - other[side]).length() >= 1.);
        if clear(&out[out.len() - 1]) && clear(last) {
            out.push(*row);
        }
    }
    out.push(*last);
    out
}

#[derive(Default)]
pub struct Lanes {
    kinds: [Settle<i16>; 2],
    seen: [Seen; 4],
    edges: [Option<(f64, f32)>; 2],
}
impl Lanes {
    pub fn draw(&mut self, p: &mut Painter<'_>, scene: &Scene<'_>) {
        let far = scene.lanes[0].last().map_or(0., |p| p.x).clamp(10., 95.);
        let lock = match scene.drive {
            _ if scene.braking => path::BRAKE,
            Status::Override => path::OVERRIDE,
            _ => path::ON,
        };
        let lock = (scene.lane_mode && scene.leaving < 1.).then_some((lock, 1. - scene.leaving));
        for (i, source) in scene.lanes.iter().enumerate() {
            let shown = self.seen[i].follow(scene.time, scene.probabilities[i]);
            let probability = self.seen[i].probability;
            let near = source.iter().filter(|p| p.x >= 1.6 && p.x <= far);
            let line = smooth(&near.copied().collect::<Line>());
            // The kind is known only for the lines of the own lane.
            let side = i.wrapping_sub(1);
            let ego = side < 2;
            let (from, to, k) = match self.kinds.get_mut(side) {
                Some(kind) => kind.follow(scene.time, scene.kinds[side], 0., 0.35),
                None => (UNKNOWN, UNKNOWN, 1.),
            };
            if shown <= 0. || line.len() < 2 {
                continue;
            }
            let strength = if ego { 1. } else { 0.88 };
            for (kind, part) in [(from, 1. - k), (to, k)] {
                p.alpha = shown * part;
                if p.alpha > 0. {
                    let stripe = Stripe {
                        kind,
                        ego,
                        strength: (strength * (0.86 + 0.14 * probability)).clamp(0.78, 1.) * 0.84,
                        outward: if i < 2 { -1. } else { 1. },
                        view: scene.view,
                        line: &line,
                    };
                    stripe.draw(p, lock);
                }
            }
        }
        p.alpha = 1.;
    }

    /// Not a line but a haze to the outside, so that it is no lane line.
    pub fn draw_edges(&mut self, p: &mut Painter<'_>, scene: &Scene<'_>) {
        for (side, outward) in [(0, -1.), (1, 1.)] {
            let (line, std) = (&scene.edges[side], scene.deviations[side]);
            let show = {
                let k = ((std - 1.5) / 0.9).clamp(0., 1.);
                1. - k * k * (3. - 2. * k)
            };
            if line.len() < 2 || show <= 0.01 {
                continue;
            }
            let goal = (1.15 - 0.42 * std).clamp(0.25, 1.);
            let strength = match self.edges[side] {
                Some((last, value)) if (0. ..=0.6).contains(&(scene.time - last)) => {
                    let dt = (scene.time - last) as f32;
                    lerp(value, goal, 1. - (-dt / 0.5).exp())
                }
                _ => goal,
            };
            self.edges[side] = Some((scene.time, strength));
            draw_edge(p, scene.view, line, outward, strength * show);
        }
    }
}

fn draw_edge(p: &mut Painter<'_>, view: View<'_>, line: &[Spot], outward: f32, strength: f32) {
    const COLOR: Ink = Ink::hex(0xB8B2A7);
    const LAYERS: f32 = 14.;
    const COLUMNS: usize = 15;
    const SPREAD: f32 = 1.5;
    let line = smooth(
        &line
            .iter()
            .filter(|p| p.x <= 95.)
            .copied()
            .collect::<Line>(),
    );
    let at = |i: usize, by: f32| view.visible(aside(&line, i, outward * by));
    let pairs = |from: f32, to: f32| -> Vec<Row> {
        joined(
            &(0..line.len())
                .map(|i| [at(i, from), at(i, to)])
                .collect::<Vec<_>>(),
        )
    };
    let base: Vec<Point> = (0..line.len()).filter_map(|i| at(i, 0.)).collect();
    let [first, .., last] = base[..] else {
        return;
    };
    let fade = Fade {
        near: first.y,
        far: last.y,
        stops: [(0., 1.), (0.6, 0.94), (0.82, 0.66), (0.94, 0.24), (1., 0.)],
    };
    let columns: [f32; COLUMNS] =
        std::array::from_fn(|i| (i as f32 / (COLUMNS - 1) as f32).powf(SPREAD));
    let layers = columns.map(|u| (LAYERS * (1. - u.powf(1. / SPREAD)) + 0.5).clamp(1., LAYERS));
    let haze = fade.split(&pairs(0., 1.1));
    p.ribbon(Ribbon::new(&haze).columns(&columns), |at| {
        let layer = 0.052 * strength * fade.at(at.point.y);
        COLOR.alpha(1. - (1. - layer).powf(layers[at.column]))
    });
    for ([from, to], ink, alpha) in [([-0.05, 0.11], UNDER, 0.3), ([-0.01, 0.07], COLOR, 0.92)] {
        p.ribbon(Ribbon::new(&fade.split(&pairs(from, to))), |at| {
            ink.alpha(alpha * strength * fade.at(at.point.y))
        });
    }
    let rim: Vec<Point> = fade
        .split(&pairs(0.03, 0.03))
        .iter()
        .map(|r| r[0])
        .collect();
    p.stroke(&rim, 1.3, false, |at| {
        COLOR.alpha(0.8 * strength * fade.at(at.y))
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lane_kinds_follow_the_car() {
        // Last digit: 0 broken, 1 full, 4 double, 5 double with a broken inner
        // line, 7 dots. First digit: 1 white, 2 yellow, 3 blue.
        assert!(broken(10).is_some() && broken(25).is_some());
        assert_eq!(broken(17), Some([0.5, 1.3]));
        assert!([-1, 11, 21, 24, 31].iter().all(|k| broken(*k).is_none()));
        assert_eq!([-1, 11, 21, 30].map(ink), [WHITE, WHITE, YELLOW, BLUE]);
    }

    #[test]
    fn a_lane_line_does_not_flicker_at_the_limit() {
        let mut seen = Seen::default();
        assert_eq!(seen.follow(0., 0.9), 1.);
        for i in 1..20_u8 {
            let probability = if i % 2 == 0 { 0.2 } else { 0.3 };
            assert_eq!(seen.follow(f64::from(i) * 0.05, probability), 1.);
        }
        // One doubtful frame is passed over, a lost line fades.
        assert_eq!(seen.follow(1., 0.), 1.);
        for i in 1..20_u8 {
            seen.follow(1. + f64::from(i) * 0.05, 0.);
        }
        assert_eq!(seen.show, 0.);
    }
}
