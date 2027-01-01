//! The light of a car beside us: a veil that rises from the lane line on that
//! side. After `safety/blindspot.rs` of `onroad_native` (by jominki354); the
//! colours keep their meaning here: blue camera only, yellow car sensor only,
//! red both. Orange, beside the lane only: the corner radar keeps a lane change
//! from that side.
use super::{
    line::{joined, point_at, stops_at, Spot},
    mesh::{lerp, Ink, Painter, Point, Ribbon},
    motion::{ease_out, Linger, Phase, Settle, Shown},
    Scene,
};

pub fn color((car, camera): Sources) -> Ink {
    match (car, camera) {
        (true, true) => Ink::hex(0xF0384E),
        (false, true) => Ink::hex(0x4F9DF7),
        _ => Ink::hex(0xF5C84C),
    }
}

/// Car sensor and camera. A warning without a source counts as the car's.
pub type Sources = (bool, bool);
pub fn sources(active: bool, named: Sources) -> Sources {
    match (active, named) {
        (false, _) => (false, false),
        (true, (false, false)) => (true, false),
        (true, named) => named,
    }
}

/// One side. A short gap in the news of a source does not make it blink.
#[derive(Default)]
pub struct Side {
    /// Car sensor, camera, corner radar.
    held: [Settle<bool>; 3],
    phase: Phase,
    ink: Option<Ink>,
}
impl Side {
    pub fn follow(&mut self, time: f64, now: Sources) -> Option<(Ink, Shown)> {
        self.follow_with(time, now, false)
    }
    fn follow_with(&mut self, time: f64, now: Sources, corner: bool) -> Option<(Ink, Shown)> {
        let mut hold = |i: usize, seen: bool| {
            let wait = if seen { 0. } else { 0.5 };
            self.held[i].follow(time, seen, wait, 0.).1
        };
        let held = (hold(0, now.0), hold(1, now.1));
        let corner = hold(2, corner);
        let shown = self.phase.follow(time, held.0 || held.1 || corner);
        if shown.on {
            self.ink = Some(if held.0 || held.1 {
                color(held)
            } else {
                Ink::hex(0xFF861C)
            });
        } else if shown.k < 0.01 {
            self.ink = None;
        }
        self.ink.map(|ink| (ink, shown))
    }
}

/// Where the light stands: beside the lane line, or beside the path while the
/// line is lost or the car crosses it.
struct Wall<'a> {
    scene: &'a Scene<'a>,
    lane: &'a [Spot],
    outward: f32,
    on_path: f32,
    end: f32,
}
const NEAR: f32 = 2.4;
impl Wall<'_> {
    fn at(&self, distance: f32, height: f32) -> Option<Point> {
        let p = point_at(&self.scene.path, distance);
        let q = point_at(self.lane, distance);
        let y = p.y + self.outward * 1.82;
        let z = p.z + self.scene.lift;
        let foot = Spot {
            x: distance,
            y: lerp(q.y + self.outward * 0.26, y, self.on_path),
            z: lerp(q.z, z, self.on_path) - height,
        };
        let (w, h) = (self.scene.view.rect.width, self.scene.view.rect.height);
        self.scene
            .view
            .project(foot)
            .filter(|at| (-w..=w * 2.).contains(&at.x) && (-h..=h * 2.).contains(&at.y))
    }
    fn distances(&self) -> Vec<f32> {
        let (mut d, mut out) = (NEAR, Vec::with_capacity(48));
        while d < self.end {
            out.push(d);
            d += match d {
                _ if d < 6. => 0.35,
                _ if d < 12. => 0.8,
                _ => 1.6,
            };
        }
        out.push(self.end);
        out
    }
}

fn draw_side(p: &mut Painter<'_>, wall: &Wall<'_>, ink: Ink, shown: Shown) {
    const LAYERS: f32 = 16.;
    const COLUMNS: usize = 17;
    const SPREAD: f32 = 1.7;
    let grow = shown.flow.filter(|_| shown.on).map_or(1., ease_out);
    let reach = wall.end - NEAR;
    let front = NEAR + reach * grow * 1.6;
    let strength = |d: f32| {
        (1. - ((d - NEAR) / reach).powf(2.2)) * ((front - d) / (0.45 * front)).clamp(0., 1.)
    };
    // The strength runs along the ground line on the screen.
    let ground: Vec<(f32, Point)> = (0..15_u8)
        .map(|i| lerp(NEAR, wall.end, (f32::from(i) / 14.).powf(1.8)))
        .filter_map(|d| Some((d, wall.at(d, 0.)?)))
        .collect();
    let [(_, from), .., (_, to)] = ground[..] else {
        return;
    };
    let way = to - from;
    let axis = way * (1. / way.dot(way).max(1e-3));
    let mut stops: Vec<(f32, f32)> = ground
        .iter()
        .map(|(d, at)| ((*at - from).dot(axis).clamp(0., 1.), strength(*d)))
        .collect();
    stops.sort_by(|a, b| a.0.total_cmp(&b.0));
    let along = |at: Point| stops_at(&stops, (at - from).dot(axis));

    let presence = shown.presence();
    let pairs: Vec<_> = wall
        .distances()
        .iter()
        .map(|d| [wall.at(*d, 0.), wall.at(*d, 0.78)])
        .collect();
    let columns: [f32; COLUMNS] =
        std::array::from_fn(|i| (i as f32 / (COLUMNS - 1) as f32).powf(SPREAD));
    let layers = columns.map(|u| (LAYERS * (1. - u.powf(1. / SPREAD)) + 0.5).clamp(1., LAYERS));
    p.ribbon(Ribbon::new(&joined(&pairs)).columns(&columns), |at| {
        let layer = 0.062 * presence * along(at.point);
        ink.alpha(1. - (1. - layer).powf(layers[at.column]))
    });
    let foot: Vec<Point> = pairs.iter().filter_map(|pair| pair[0]).collect();
    p.stroke(&foot, 5.4, false, |_| {
        Ink::hex(0x050504).alpha(0.3 * grow * presence)
    });
    p.stroke(&foot, 3.6, false, |at| ink.alpha(along(at) * presence));
}

#[derive(Default)]
pub struct Blindspot {
    sides: [Side; 2],
    lost: [Linger; 2],
}
impl Blindspot {
    pub fn draw(
        &mut self,
        p: &mut Painter<'_>,
        scene: &Scene<'_>,
        now: [Sources; 2],
        corner: [bool; 2],
    ) {
        for (i, outward) in [(0, -1.), (1, 1.)] {
            let lane = &scene.lanes[i + 1];
            let seen = lane.len() >= 4;
            let lost = !seen || scene.probabilities[i + 1] < 0.25;
            let lost = self.lost[i].follow(scene.time, lost, 0.3, 0.35);
            let lit = self.sides[i].follow_with(scene.time, now[i], corner[i]);
            let (Some((ink, shown)), true) = (lit, scene.path.len() >= 3) else {
                continue;
            };
            let on_path = if seen { scene.leaving.max(lost) } else { 1. };
            let reach = |line: &[Spot]| line.last().map_or(0., |p| p.x).clamp(12., 27.);
            let wall = Wall {
                scene,
                lane,
                outward,
                on_path,
                end: lerp(reach(lane), reach(&scene.path), on_path),
            };
            draw_side(p, &wall, ink, shown);
        }
    }
}

/// The light at the left or right edge of the camera picture.
pub fn draw_edge(
    p: &mut Painter<'_>,
    [width, height]: [f32; 2],
    left: bool,
    ink: Ink,
    shown: Shown,
) {
    const REACH: f32 = 78.;
    const RIM: f32 = 4.;
    let strength = 0.5 * shown.presence();
    let x = if left { 0. } else { width };
    // The car comes from behind and leaves to the front.
    let (center, stretch) = match shown.flow.map(ease_out) {
        None => (0.5, 1.),
        Some(u) if shown.on => (0.92 - 0.42 * u, 0.45 + 0.55 * u),
        Some(u) => (0.5 - 0.42 * u, 1. - 0.5 * u),
    };
    p.glow(
        Point::new(x, height * center),
        [REACH, height * 0.56 * stretch],
        ink.alpha(strength * 1.05),
    );
    let left = if left { 0. } else { width - RIM };
    let stops = [0., 0.28, 0.5, 0.72, 1.];
    let light = [
        0.,
        (strength * 1.9).min(0.95),
        (strength * 2.1).min(1.),
        (strength * 1.9).min(0.95),
        0.,
    ];
    let rows = stops.map(|k| {
        let y = height * (center - 0.38 * stretch + 0.76 * stretch * k);
        [Point::new(left, y), Point::new(left + RIM, y)]
    });
    p.ribbon(Ribbon::new(&rows).hard_sides().ends(false, false), |at| {
        ink.alpha(light[at.row])
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn colours_name_the_source_and_a_short_gap_does_not_blink() {
        let [red, blue, yellow] = [(true, true), (false, true), (true, false)].map(color);
        assert!(red != blue && blue != yellow && red != yellow);
        assert_eq!(color(sources(true, (false, false))), yellow);
        assert_eq!(sources(false, (true, true)), (false, false));
        let none = (false, false);
        let mut side = Side::default();
        assert_eq!(side.follow(0., none), None);
        let (ink, shown) = side.follow(0.05, (true, false)).unwrap();
        assert_eq!(ink, yellow);
        assert!(shown.presence() >= 0.35);
        assert!(side.follow(0.1, none).unwrap().1.on);
        assert_eq!(side.follow(0.15, (true, true)).unwrap().0, red);
        for i in 1..=30_u8 {
            side.follow(0.15 + f64::from(i) * 0.05, none);
        }
        assert_eq!(side.follow(1.7, none), None);
    }

    #[test]
    fn the_corner_radar_is_orange_and_yields_to_the_blindspot() {
        let (none, orange) = ((false, false), Ink::hex(0xFF861C));
        let mut side = Side::default();
        assert_eq!(side.follow_with(0., none, false), None);
        assert_eq!(side.follow_with(0.05, none, true).unwrap().0, orange);
        for now in [(true, false), (false, true), (true, true)] {
            let mut side = Side::default();
            assert_eq!(side.follow_with(0., now, true).unwrap().0, color(now));
        }
    }
}
