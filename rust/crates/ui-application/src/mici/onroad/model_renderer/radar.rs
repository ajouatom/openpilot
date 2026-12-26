//! Speed of the cars around, written over their roofs with a short light
//! below. After `road/radar_target.rs` of `onroad_native` (by jominki354).
use super::{
    line::{point_at, Spot},
    mesh::{number_width, Ink, Painter, Point, Ribbon, Row},
    Scene,
};
use openpilot_ui_framework::{geometry::Rect, Error};
use std::f32::consts::PI;

const WHITE: Ink = Ink::hex(0xF7F5F2);
const CAUTION: Ink = Ink::hex(0xF5C84C);
const DANGER: Ink = Ink::hex(0xF0384E);
const SIZE: f32 = 20.;
const ROW: f32 = 17.;
const GAP: f32 = 4.;
const BAR: f32 = 2.;

#[derive(Clone, Copy, Debug)]
pub struct Target {
    pub distance: f32,
    pub lateral: f32,
    pub speed: f32,
    pub sideways: f32,
}
impl Target {
    fn still(&self) -> bool {
        self.speed.hypot(self.sideways) <= 3.
    }
    /// Oncoming cars have a minus sign and are red, slower ones yellow.
    fn mark(&self, v_ego: f32, scale: f32) -> (String, Ink) {
        if self.still() {
            return ("*".into(), WHITE);
        }
        let speed = (self.speed * scale).abs().round();
        let sign = if self.speed < 0. && speed > 0. {
            "-"
        } else {
            ""
        };
        let ink = match self.speed {
            v if v < 0. => DANGER,
            v if v < v_ego - 2.5 => CAUTION,
            _ => WHITE,
        };
        (format!("{sign}{speed:.0}"), ink)
    }
}

pub fn overlaps(a: &Rect, b: &Rect) -> bool {
    a.x < b.x + b.width + GAP
        && a.x + a.width + GAP > b.x
        && a.y < b.y + b.height + GAP
        && a.y + a.height + GAP > b.y
}
/// The nearest free place, else up to three rows higher, else none.
fn claim(taken: &mut Vec<Rect>, rect: Rect, top: f32) -> Option<Rect> {
    let spot = (0..=3_u8)
        .map(|k| Rect {
            y: (rect.y - (rect.height + GAP + 4.) * f32::from(k)).max(top.min(rect.y)),
            ..rect
        })
        .find(|spot| !taken.iter().any(|other| overlaps(spot, other)))?;
    taken.push(spot);
    Some(spot)
}

/// A number that the alert card would cover stands right below it.
fn below(card: Option<Rect>, rect: Rect) -> Rect {
    match card {
        Some(card) if overlaps(&rect, &card) => Rect {
            y: card.y + card.height + GAP,
            ..rect
        },
        _ => rect,
    }
}

pub fn draw(
    p: &mut Painter<'_>,
    digits: u32,
    scene: &Scene<'_>,
    targets: &mut [Target],
    [v_ego, scale]: [f32; 2],
    card: Option<Rect>,
    taken: &mut Vec<Rect>,
) -> Result<(), Error> {
    let (width, height) = (scene.view.rect.width, scene.view.rect.height);
    // The points of a lane line already lie on the ground.
    let (ground, lift) = if scene.lanes[2].len() > 1 {
        (&scene.lanes[2], 0.)
    } else {
        (&scene.path, scene.lift)
    };
    targets.sort_unstable_by(|a, b| a.distance.total_cmp(&b.distance));
    for target in targets {
        let roof = if target.still() { 0.6 } else { 1.75 };
        let Some(at) = scene.view.project(Spot {
            x: target.distance,
            y: -target.lateral,
            z: point_at(ground, target.distance).z + lift - roof,
        }) else {
            continue;
        };
        if !(-360. ..=width + 360.).contains(&at.x) || !(-40. ..=height + 40.).contains(&at.y) {
            continue;
        }
        let (text, ink) = target.mark(v_ego, scale);
        let wide = number_width(&text, SIZE);
        let rect = Rect {
            x: (at.x - wide / 2.).min(width - wide - 8.).max(8.),
            y: (at.y - ROW - 2.).min(height - ROW - 40.).max(48.),
            width: wide + 12.,
            height: ROW,
        };
        // The driver's eyes look on from the upper right.
        let top = if rect.x + rect.width > width - 80. {
            66.
        } else {
            46.
        };
        let rect = Rect {
            y: rect.y.max(top),
            ..rect
        };
        let rect = below(card, rect);
        let Some(spot) = claim(taken, rect, top) else {
            continue;
        };
        let x = spot.x + spot.width / 2.;
        bar(
            p,
            Point::new(x, spot.y + ROW + BAR),
            (wide * 0.55).max(10.),
            ink,
        );
        p.number(digits, &text, [x, spot.y + ROW * 0.78], SIZE, ink, true)?;
    }
    Ok(())
}

/// A short light below the number that melts into the road.
fn bar(p: &mut Painter<'_>, center: Point, half: f32, ink: Ink) {
    let stops = [(-1., 0.), (-0.56, 0.55), (0., 1.), (0.56, 0.55), (1., 0.)];
    let rows: [Row; 5] = stops.map(|(k, _)| {
        let x = center.x + half * k;
        [
            Point::new(x, center.y - BAR / 2.),
            Point::new(x, center.y + BAR / 2.),
        ]
    });
    p.ribbon(Ribbon::new(&rows).ends(false, false), |at| {
        ink.alpha(0.78 * stops[at.row].1)
    });
    const STEPS: usize = 24;
    let reach = BAR * 3.2;
    let rows: [Row; STEPS + 1] = std::array::from_fn(|i| {
        let (sin, cos) = (PI * i as f32 / STEPS as f32).sin_cos();
        let tall = reach * 0.65 * sin.max(0.01);
        let x = center.x - half * 0.95 * cos;
        [
            Point::new(x, center.y - tall),
            Point::new(x, center.y + tall),
        ]
    });
    p.ribbon(
        Ribbon::new(&rows)
            .columns(&[0., 0.5, 1.])
            .ends(false, false),
        |at| ink.alpha(0.78 * 0.36 * (1. - (at.point.y - center.y).abs() / reach)),
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn marks_tell_oncoming_slower_and_standing_cars() {
        let of = |speed: f32| {
            Target {
                distance: 20.,
                lateral: 3.,
                speed,
                sideways: 0.,
            }
            .mark(20., 3.6)
        };
        assert_eq!(of(20.), ("72".into(), WHITE));
        assert_eq!(of(15.), ("54".into(), CAUTION));
        assert_eq!(of(-15.), ("-54".into(), DANGER));
        assert_eq!(of(1.), ("*".into(), WHITE));
    }

    #[test]
    fn a_number_under_the_alert_card_goes_below_it() {
        let at = |x: f32, y: f32| Rect {
            x,
            y,
            width: 40.,
            height: ROW,
        };
        let card = Rect {
            x: 48.,
            y: 6.,
            width: 266.,
            height: 70.,
        };
        let spot = below(Some(card), at(20., 50.));
        assert_eq!([spot.x, spot.y], [20., 80.]);
        // Its place is free, while the first one is not.
        let mut taken = vec![card];
        assert!(claim(&mut taken, at(20., 50.), 46.).is_none());
        assert_eq!(claim(&mut taken, spot, 46.).map(|at| at.y), Some(80.));
        for [x, y] in [[20., 100.], [2., 50.]] {
            assert_eq!(below(Some(card), at(x, y)).y, y);
        }
        assert_eq!(below(None, at(20., 50.)).y, 50.);
    }

    #[test]
    fn numbers_never_lie_on_each_other() {
        let rect = Rect {
            x: 100.,
            y: 100.,
            width: 40.,
            height: ROW,
        };
        let mut taken = Vec::new();
        for _ in 0..8 {
            claim(&mut taken, rect, 46.);
        }
        assert!(taken.len() >= 2);
        for (i, a) in taken.iter().enumerate() {
            assert!(a.y >= 46.);
            assert!(taken[..i].iter().all(|b| !overlaps(a, b)));
        }
    }
}
