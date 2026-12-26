//! The frame around the car ahead with its distance below. After
//! `road/lead_box.rs`, `lead_place.rs` and `car_frame.rs` of `onroad_native`
//! (by jominki354). The frame colour tells what sees the car, the colour of
//! the number how near it is.
use super::{
    line::{point_at, Fade, Spot},
    mesh::{lerp, number_width, Ink, Painter, Point, Ribbon, Row},
    motion::{Hold, Phase, Settle, Shown},
    Scene,
};
use openpilot_ui_framework::{geometry::Rect, Error};
use std::f64::consts::TAU;

const TEXT: Ink = Ink::hex(0xF7F5F2);
const CAUTION: Ink = Ink::hex(0xF5C84C);
const DANGER: Ink = Ink::hex(0xF0384E);
pub const SIZE: f32 = 34.;
const RADIUS: f32 = 8.;
const MARGIN: f32 = 8.;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Source {
    Vision,
    Scc,
    Track,
}
impl Source {
    /// Lower and upper end of the frame.
    fn inks(self) -> [Ink; 2] {
        match self {
            Self::Vision => [0x4F9DF7, 0x86C6F7],
            Self::Scc => [0xF4576D, 0xF58A86],
            Self::Track => [0xF5A13C, 0xF8C577],
        }
        .map(Ink::hex)
    }
}
#[derive(Clone, Copy, Debug)]
pub struct Lead {
    pub distance: f32,
    pub lateral: f32,
    pub closing: f32,
    pub source: Source,
}

/// Cut, not rounded: 9.99 reads 9.9m, 41.9 reads 41m.
pub fn meters_text(meters: f32) -> String {
    // 9.9 as f32 is 9.8999996; the small part keeps it from reading 9.8.
    let tenths = (f64::from(meters) * 10. + 1e-3).floor() / 10.;
    if tenths < 10. {
        format!("{tenths:.1}m")
    } else {
        format!("{:.0}m", tenths.floor())
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Level {
    Normal,
    Caution,
    Danger,
}
fn level(lead: &Lead) -> Level {
    let time = if lead.closing < -0.3 {
        lead.distance / -lead.closing
    } else {
        f32::INFINITY
    };
    if lead.distance < 6.5 || time < 3. {
        Level::Danger
    } else if lead.distance < 11. || time < 6. {
        Level::Caution
    } else {
        Level::Normal
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Place {
    left: f32,
    right: f32,
    top: f32,
    bottom: f32,
}
fn bound(value: f32, low: f32, high: f32) -> f32 {
    value.min(high).max(low)
}
/// The back of the car and whether its middle is in the picture.
fn place(scene: &Scene<'_>, lead: &Lead, foot: f32) -> Option<(Place, bool)> {
    let z = point_at(&scene.path, lead.distance).z + scene.lift - 0.18;
    let side = |shift: f32| {
        scene.view.project(Spot {
            x: lead.distance,
            y: shift - lead.lateral,
            z,
        })
    };
    let (a, b) = (side(-1.2)?, side(1.2)?);
    let middle = a.mix(b, 0.5);
    let width = scene.view.rect.width;
    let place = framed(middle, (b.x - a.x).abs() / 2., width, foot);
    Some((place, (0. ..=width).contains(&middle.x)))
}
/// Whole and inside the picture even when very near. The number below stands
/// on `foot` at the lowest.
fn framed(middle: Point, half: f32, width: f32, foot: f32) -> Place {
    let half = bound(half, 30., 190.);
    let x = bound(middle.x, MARGIN, width - 48.);
    let bottom = bound(middle.y, 40., foot - SIZE);
    // The speed limit sign ends at 38.
    let top = bound(bottom - half * 1.6, 42., bottom - 38.);
    let left = bound(x - half, MARGIN, width - MARGIN - 56.);
    Place {
        left,
        right: bound(x + half, left + 56., width - MARGIN),
        top,
        bottom,
    }
}

/// Ignores the shake of the road and follows the car.
#[derive(Default)]
struct Follower {
    seen: Option<(f64, f32, Place)>,
    settled: Option<Place>,
}
impl Follower {
    fn follow(&mut self, time: f64, distance: f32, want: Place) -> Place {
        let same = self.seen.filter(|(last, before, _)| {
            (0. ..=0.35).contains(&(time - last)) && (distance - before).abs() <= 8.
        });
        let mix = |a: Place, b: Place, f: &dyn Fn(f32, f32, f32) -> f32| {
            let middle = f((a.left + a.right) / 2., (b.left + b.right) / 2., 2.16);
            let half = f((a.right - a.left) / 2., (b.right - b.left) / 2., 1.8);
            Place {
                left: middle - half,
                right: middle + half,
                top: f(a.top, b.top, 3.24),
                bottom: f(a.bottom, b.bottom, 3.24),
            }
        };
        let smooth = same.map_or(want, |(.., last)| {
            mix(last, want, &|a, b, _| lerp(a, b, 0.28))
        });
        self.seen = Some((time, distance, smooth));
        let near = |place: &Place| {
            let middle = |p: &Place| (p.left + p.right) / 2.;
            (middle(place) - middle(&smooth)).abs() <= 79.2
                && (place.bottom - smooth.bottom).abs() <= 54.
        };
        let settled = self.settled.filter(|_| same.is_some()).filter(near);
        let out = settled.map_or(smooth, |place| {
            // Within the band it rests; past it, it moves a part of the way.
            mix(place, smooth, &|a, b, band| {
                let gap = b - a;
                if gap.abs() > band {
                    a + (gap - gap.signum() * band) * 0.16
                } else {
                    a
                }
            })
        });
        self.settled = Some(out);
        out
    }
}

/// The middle line of the frame with rounded corners, from the bottom middle
/// round over the left, and the way inside at each point.
fn outline(at: Place) -> Vec<(Point, Point)> {
    const STEPS: usize = 8;
    let r = RADIUS
        .min((at.right - at.left) / 2.)
        .min((at.bottom - at.top) / 2.);
    let p = Point::new;
    let knot = lerp(at.bottom, at.top, 0.45);
    let mut out = vec![(p((at.left + at.right) / 2., at.bottom), p(0., -1.))];
    let corner = |out: &mut Vec<_>, from: Point, via: Point, to: Point| {
        for i in 0..=STEPS {
            let t = i as f32 / STEPS as f32;
            let place = from.mix(via, t).mix(via.mix(to, t), t);
            let along = (via - from).mix(to - via, t);
            out.push((place, along.unit().unwrap_or_default().turned()));
        }
    };
    let (l, t, b) = (at.left, at.top, at.bottom);
    corner(&mut out, p(l + r, b), p(l, b), p(l, b - r));
    out.push((p(l, knot), p(1., 0.)));
    corner(&mut out, p(l, t + r), p(l, t), p(l + r, t));
    let e = at.right;
    corner(&mut out, p(e - r, t), p(e, t), p(e, t + r));
    out.push((p(e, knot), p(-1., 0.)));
    corner(&mut out, p(e, b - r), p(e, b), p(e - r, b));
    out
}

/// A line `width` wide, blurred: how strong it is `far` from its middle.
fn blurred(far: f32, width: f32, sigma: f32) -> f32 {
    let below = |z: f32| 1. / (1. + (-1.702 * z).exp());
    below((far + width / 2.) / sigma) - below((far - width / 2.) / sigma)
}

fn draw_frame(p: &mut Painter<'_>, at: Place, [low, high]: [Ink; 2], danger: bool, breath: f32) {
    let line = outline(at);
    let points: Vec<Point> = line.iter().map(|spot| spot.0).collect();
    let share = |y: f32| ((at.bottom - y) / (at.bottom - at.top)).clamp(0., 1.);
    let strength = |y: f32| {
        let u = share(y);
        if u < 0.45 {
            lerp(1., 0.92, u / 0.45)
        } else {
            lerp(0.92, 0.86, (u - 0.45) / 0.55)
        }
    };
    let stroke = if danger { 4. } else { 2.8 };

    // Inside a touch darker, so that the eye goes to the car.
    let count = points.len();
    let left = &points[1..count / 2];
    let rows: Vec<Row> = left
        .iter()
        .rev()
        .map(|spot| [*spot, Point::new(at.left + at.right - spot.x, spot.y)])
        .collect();
    let fade = Fade {
        near: at.bottom,
        far: at.top,
        stops: [(0., 0.12), (0.35, 0.06), (0.65, 0.06), (1., 0.1)],
    };
    let rows = fade.split(&rows);
    p.ribbon(Ribbon::new(&rows), |spot| {
        Ink::hex(0x100F0E).alpha(fade.at(rows[spot.row][0].y))
    });

    // A soft light and a soft shadow follow the line.
    let mut around = |shift: f32, sigma: f32, width: f32, ink: &dyn Fn(f32, f32) -> Ink| {
        const COLUMNS: [f32; 11] = [0., 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.];
        let reach = (width / 2. + sigma * 2.6).min(RADIUS);
        let rows: Vec<Row> = line
            .iter()
            .map(|(spot, inward)| {
                let spot = *spot + Point::new(0., shift);
                [spot - *inward * reach, spot + *inward * reach]
            })
            .collect();
        let ribbon = Ribbon::new(&rows).columns(&COLUMNS).hard_sides().closed();
        p.ribbon(ribbon, |spot| {
            let far = (spot.u - 0.5).abs() * 2. * reach;
            ink(points[spot.row].y, blurred(far, width, sigma))
        });
    };
    let (halo, glow) = (lerp(0.08, 0.16, breath), lerp(0.22, 0.5, breath));
    around(0., lerp(2., 4., breath), 3.8, &|_, k| {
        low.alpha(halo * glow * k)
    });
    around(1., 1.5, stroke, &|y, k| {
        Ink::hex(0x050504).alpha(0.52 * strength(y) * k)
    });
    p.stroke(&points, 3.8, true, |_| low.alpha(halo));
    p.stroke(&points, stroke, true, |spot| {
        low.mix(high, share(spot.y)).alpha(strength(spot.y))
    });
    let thick = if danger { 5.2 } else { 3.64 };
    let width = at.right - at.left;
    let half = ((width * 0.74).max(width - RADIUS * 2.2) - thick) / 2.;
    let middle = (at.left + at.right) / 2.;
    let bar = [middle - half, middle + half].map(|x| Point::new(x, at.bottom));
    p.stroke(&bar, thick, false, |_| low.alpha(0.98));
}

#[derive(Default)]
pub struct LeadBox {
    follower: Follower,
    lock: Phase,
    source: Settle<Source>,
    meters: Hold,
}
impl LeadBox {
    /// Gives the place of the number, which others keep clear of. `keep` is a
    /// place on the lower right that the number leaves free, `foot` the lowest
    /// line it stands on. A lead beside the picture, as in a turn, has only the
    /// number at that edge: a frame would lie on something else.
    pub fn draw(
        &mut self,
        p: &mut Painter<'_>,
        digits: u32,
        scene: &Scene<'_>,
        lead: Option<Lead>,
        keep: Option<Rect>,
        foot: f32,
    ) -> Result<Option<Rect>, Error> {
        let found = lead.and_then(|lead| Some((lead, place(scene, &lead, foot)?)));
        let seen = found.is_some_and(|(_, (_, seen))| seen);
        let shown = self.lock.follow(scene.time, seen);
        let Some((lead, (want, _))) = found else {
            self.follower = Follower::default();
            return Ok(None);
        };
        let at = self.follower.follow(scene.time, lead.distance, want);
        let (from, to, k) = self.source.follow(scene.time, lead.source, 0.3, 0.3);
        let inks = [0, 1].map(|i| from.inks()[i].mix(to.inks()[i], k));
        let level = level(&lead);
        let danger = level == Level::Danger;
        let breath = if danger {
            1.
        } else {
            (0.5 - 0.5 * (scene.time / 3.6 * TAU).cos()) as f32
        };
        if shown.presence() > 0. {
            p.alpha = shown.presence();
            draw_frame(p, gripped(at, shown), inks, danger, breath);
            p.alpha = 1.;
        }

        let text = meters_text(self.meters.follow(scene.time, lead.distance, 0.2, 3.));
        let ink = match level {
            Level::Danger => DANGER.mix(TEXT, 0.25),
            Level::Caution => CAUTION,
            Level::Normal => TEXT,
        };
        let width = number_width(&text, SIZE);
        let y = at.bottom + SIZE;
        let x = number_x(
            [(at.left + at.right) / 2., y],
            width,
            scene.view.rect.width,
            keep,
        );
        p.number(digits, &text, [x, y], SIZE, ink, true)?;
        Ok(Some(Rect {
            x: x - width / 2. - 10.,
            y: y - SIZE * 0.85,
            width: width + 20.,
            height: SIZE * 1.1,
        }))
    }
}
/// The middle of the number: below the frame, but inside the picture and left
/// of `keep` when it reaches down that far.
fn number_x([x, y]: [f32; 2], width: f32, picture: f32, keep: Option<Rect>) -> f32 {
    let end = keep
        .filter(|keep| y > keep.y)
        .map_or(picture, |keep| keep.x);
    bound(x, 6. + width / 2., end - 6. - width / 2.)
}
/// A new lead is gripped once from outside.
fn gripped(at: Place, shown: Shown) -> Place {
    let grip = shown
        .flow
        .filter(|_| shown.on)
        .map_or(0., |flow| (1. - (flow * 2.).min(1.)).powi(3) * 14.);
    Place {
        left: at.left - grip,
        right: at.right + grip,
        top: (at.top - grip).max(42.),
        ..at
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_distance_leaves_the_next_turn_free() {
        let turn = Rect {
            x: 251.,
            y: 152.,
            width: 102.,
            height: 33.,
        };
        assert_eq!(number_x([300., 170.], 80., 362., Some(turn)), 205.);
        assert_eq!(number_x([300., 150.], 80., 362., Some(turn)), 300.);
        assert_eq!(number_x([350., 170.], 80., 362., None), 316.);
    }

    #[test]
    fn the_frame_leaves_the_sign_above_and_the_number_below() {
        for foot in [176., 161.] {
            for y in [20., 80., 130., 400.] {
                for half in [5., 60., 400.] {
                    let at = framed(Point::new(180., y), half, 362., foot);
                    assert!(at.bottom + SIZE <= foot, "{at:?}");
                    assert!(at.top >= 42. || at.bottom < 80., "{at:?}");
                    assert!(at.left >= MARGIN && at.right <= 362. - MARGIN);
                }
            }
        }
    }

    #[test]
    fn distance_is_cut_and_never_reads_too_short() {
        for (meters, text) in [
            (9.99, "9.9m"),
            (9.9, "9.9m"),
            (7., "7.0m"),
            (0.34, "0.3m"),
            (10., "10m"),
            (41.9, "41m"),
            (110.74, "110m"),
        ] {
            assert_eq!(meters_text(meters), text);
        }
        // Every tenth, written as the f32 nearest to it, reads as itself.
        for tenth in 0..100_u8 {
            let meters = f32::from(tenth) / 10.;
            assert_eq!(meters_text(meters), format!("{meters:.1}m"));
        }
        for meters in 10..=250_u8 {
            assert_eq!(meters_text(f32::from(meters)), format!("{meters}m"));
        }
    }

    #[test]
    fn near_or_closing_leads_warn() {
        let of = |distance, closing| {
            level(&Lead {
                distance,
                lateral: 0.,
                closing,
                source: Source::Track,
            })
        };
        assert_eq!(of(40., 0.), Level::Normal);
        assert_eq!(of(10.9, 0.), Level::Caution);
        assert_eq!(of(6.4, 0.), Level::Danger);
        assert_eq!(of(40., -8.), Level::Caution);
        assert_eq!(of(40., -14.), Level::Danger);
    }

    #[test]
    fn the_frame_rests_while_the_place_shakes() {
        let at = |x: f32| Place {
            left: x - 40.,
            right: x + 40.,
            top: 50.,
            bottom: 110.,
        };
        let mut follower = Follower::default();
        let first = follower.follow(0., 30., at(180.));
        for i in 1..40_u8 {
            let x = if i % 2 == 0 { 181.5 } else { 178.5 };
            assert_eq!(follower.follow(f64::from(i) * 0.05, 30., at(x)), first);
        }
        // Another car: no slide from one to the other.
        assert_eq!(follower.follow(2., 60., at(100.)), at(100.));
    }
}
