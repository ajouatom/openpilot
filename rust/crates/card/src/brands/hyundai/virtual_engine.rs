//! The engine and the gearbox behind the virtual gears (`virtual_shift`): Hyundai
//! Avante N 2.0T. The gearbox can be changed (`VirtualShiftGears`). Speeds are
//! km/h as the car shows them.
use openpilot_engine_sound::gears::{Gears, AVANTE_N};

/// Rolling circumference (m) of the 245/35R19 tyre: 3.05 times its diameter.
const CIRCUMFERENCE: f64 = 1.995;
pub const IDLE: f64 = 800.;
pub const REDLINE: f64 = 6700.;
/// Below this the engine lugs: no upshift into it, and it shifts down itself.
const LUGGING: f64 = 1000.;
/// A gear picked for the driver turns at least this fast.
const ENTRY: f64 = 1800.;
/// Engine braking (m/s2) with the foot off: the least, at `LUGGING`, and what
/// comes on top up to the redline. The car follows such requests within 0.11
/// m/s2 rms (317 min of steady requests, 12-16 to 12-22).
const BRAKE: f64 = 0.2;
const BRAKE_REDLINE: f64 = 1.3;
/// From a stop the clutch slips: the engine goes to `launch` and stays there until the
/// wheels have caught up. So much above idle at full pedal, and how the pedal counts.
const LAUNCH: f64 = 2100.;
const LAUNCH_PEDAL: f64 = 0.7;
/// The part of those revs that the biting clutch takes, half-way to being closed.
const BITE: f64 = 0.15;
/// The clutch gives a little under a push of the pedal, in every gear: rpm for a full
/// pedal that is held, for one that has just come down, and at most.
const SLIP: f64 = 100.;
const SLIP_PUSH: f64 = 1200.;
const SLIP_MOST: f64 = 350.;
/// The revs D uses, by `VirtualShiftRange` (eco, normal, sport): where it shifts
/// down and up, first with the foot resting on the pedal, then with `FLOORED`.
const RANGES: [[[f64; 2]; 2]; 3] = [
    [[1050., 1600.], [2000., 4500.]],
    [[1200., 1950.], [3000., 6000.]],
    [[1800., 3100.], [3900., 6600.]],
];
/// The pedal that counts as all the way down. In between the revs follow it by its
/// square: this car needs a third of its pedal for 0.6 m/s2 at 35 km/h. In a straight
/// line that took eco to 3000 rpm (owner, 12-23: "2500, 3500, however gently").
const FLOORED: [f64; 3] = [1., 0.9, 0.8];
/// A shift has to leave this much room (rpm) to the one that would undo it.
const APART: f64 = 100.;

/// The revs at which the clutch slips from a stop.
fn launch(gas: f64) -> f64 {
    IDLE + LAUNCH * gas.clamp(0., 1.).powf(LAUNCH_PEDAL)
}

/// Engine speed with nothing to turn but itself, in P and N: only the pedal counts.
pub fn free_rpm(gas: f64) -> f64 {
    IDLE + (REDLINE - IDLE) * gas.clamp(0., 1.)
}

pub struct Gearbox {
    /// Turns of the engine for one of the wheels, first gear first.
    totals: [f64; 8],
    top: u8,
}

impl Default for Gearbox {
    fn default() -> Self {
        Self::new(&AVANTE_N)
    }
}

impl Gearbox {
    pub fn new(gears: &Gears) -> Self {
        Self {
            totals: gears.totals(),
            top: u8::try_from(gears.count()).unwrap_or(1),
        }
    }

    /// Engine speed the wheels ask for, without the idle floor.
    pub fn wheel_rpm(&self, kph: f64, gear: u8) -> f64 {
        let total = self.totals[usize::from(gear.clamp(1, self.top)) - 1];
        kph / 3.6 / CIRCUMFERENCE * 60. * total
    }

    /// What the slipping clutch adds to the revs of the wheels. `gas`: accelerator
    /// pedal, 0 to 1; `push`: how far it is ahead of where it was a moment ago.
    pub fn slip(&self, kph: f64, gear: u8, gas: f64, push: f64) -> f64 {
        let (wheels, launch) = (self.wheel_rpm(kph, gear), launch(gas));
        if gear == 1 && wheels < launch {
            let way = std::f64::consts::PI * wheels / launch;
            return (launch * (1. - BITE * way.sin()) - wheels.max(IDLE)).max(0.);
        }
        (SLIP * gas.clamp(0., 1.) + SLIP_PUSH * push.max(0.)).min(SLIP_MOST)
    }

    /// Deceleration of the overrunning engine (m/s2, positive), fading out from 20
    /// to 10 km/h.
    pub fn brake(&self, kph: f64, gear: u8) -> f64 {
        let revs = (self.wheel_rpm(kph, gear) - LUGGING) / (REDLINE - LUGGING);
        let fade = ((kph - 10.) / 10.).clamp(0., 1.);
        (BRAKE + BRAKE_REDLINE * revs.clamp(0., 1.)) * fade
    }

    pub fn entry_gear(&self, kph: f64) -> u8 {
        (1..=self.top)
            .rev()
            .find(|&gear| self.wheel_rpm(kph, gear) >= ENTRY)
            .unwrap_or(1)
    }

    /// The next gear up, unless the engine would lug in it.
    pub fn upshift(&self, kph: f64, gear: u8) -> Option<u8> {
        (gear < self.top && self.wheel_rpm(kph, gear + 1) >= LUGGING).then_some(gear + 1)
    }

    /// The next gear down, unless it would over-rev the engine.
    pub fn downshift(&self, kph: f64, gear: u8) -> Option<u8> {
        (gear > 1 && self.wheel_rpm(kph, gear - 1) <= REDLINE).then_some(gear - 1)
    }

    /// The engine lugs, so the gearbox shifts down without being asked. Also a gear
    /// that the box no longer has.
    pub fn lugs(&self, kph: f64, gear: u8) -> bool {
        gear > 1 && (gear > self.top || self.wheel_rpm(kph, gear) < LUGGING)
    }

    /// The gear D wants. `pedal` 0 to 1; `foot`: it is on the pedal.
    ///
    /// Up one gear at a time, and only with the foot on the pedal: off it the
    /// engine brakes in the gear it has, up to the redline. Down as many as it
    /// takes. No shift is made that the opposite rule would take back.
    pub fn automatic(&self, kph: f64, gear: u8, pedal: f64, foot: bool, range: u8) -> u8 {
        let range = usize::from(range).min(RANGES.len() - 1);
        let [rest, floored] = RANGES[range];
        let part = (pedal / FLOORED[range]).clamp(0., 1.).powi(2);
        let [down, up] = [0, 1].map(|index| rest[index] + (floored[index] - rest[index]) * part);
        let rpm = |gear| self.wheel_rpm(kph, gear);
        let climbs = foot && rpm(gear) >= up && rpm(gear + 1) >= down + APART;
        if gear < self.top && (climbs || rpm(gear) >= REDLINE) {
            return gear + 1;
        }
        let stays = |gear: &u8| rpm(*gear) >= down || rpm(*gear - 1) > up - APART;
        (2..=gear).rev().find(stays).unwrap_or(1)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn avante() -> Gearbox {
        Gearbox::default()
    }

    #[test]
    fn the_gear_table_of_the_specification() {
        for (gear, total, per_kph, redline_kph) in [
            (1, 14.113, 117.9, 57.),
            (2, 8.592, 71.8, 93.),
            (3, 5.900, 49.3, 136.),
            (4, 4.399, 36.8, 182.),
            (5, 3.523, 29.4, 228.),
            (6, 2.915, 24.4, 275.),
            (7, 2.383, 19.9, 336.),
            (8, 1.894, 15.8, 423.),
        ] {
            assert!((avante().totals[usize::from(gear) - 1] - total).abs() < 6e-4);
            assert!(
                (avante().wheel_rpm(1., gear) - per_kph).abs() < 0.06,
                "{gear}"
            );
            let kph = REDLINE / avante().wheel_rpm(1., gear);
            assert!((kph - redline_kph).abs() < 0.6, "{gear}: {kph}");
        }
        assert!((avante().wheel_rpm(60., 3) - 2957.).abs() < 1.);
        assert!((avante().wheel_rpm(100., 8) - 1582.).abs() < 1.);
        assert!((avante().wheel_rpm(93.3, 2) - 6700.).abs() < 10.);
    }

    #[test]
    fn from_a_stop_the_clutch_slips_until_the_wheels_have_caught_up() {
        let revs =
            |kph: f64, gas| avante().wheel_rpm(kph, 1).max(IDLE) + avante().slip(kph, 1, gas, 0.);
        assert_eq!(
            (revs(0., 0.), revs(5., 0.)),
            (800., 800.),
            "the foot off: it idles"
        );
        for (gas, launch) in [
            (0.1, 1219.),
            (0.2, 1481.),
            (0.5, 2093.),
            (1., 2900.),
            (7., 2900.),
        ] {
            assert!(
                (revs(0., gas) - launch).abs() < 1.,
                "{gas}: {}",
                revs(0., gas)
            );
            // The clutch bites: the engine gives way by a seventh, half-way.
            let closed = launch / avante().wheel_rpm(1., 1);
            let least = (0..100)
                .map(|part| revs(closed * f64::from(part) * 0.01, gas))
                .fold(f64::MAX, f64::min);
            assert!((0.84..0.88).contains(&(least / launch)), "{gas}: {least}");
            // And closed there is no step.
            assert!((revs(closed * 0.999, gas) - launch).abs() < 8.);
            assert!((revs(closed * 1.001, gas) - launch).abs() < 110.);
        }
    }

    #[test]
    fn a_push_of_the_pedal_moves_the_needle_before_the_car() {
        let slip = |gas, push| avante().slip(60., 4, gas, push);
        assert_eq!((slip(0., 0.), slip(0., -0.5)), (0., 0.));
        assert_eq!(slip(0.3, 0.), 30.);
        assert_eq!(slip(0.3, 0.2), 270.);
        assert_eq!(slip(1., 1.), 350.);
    }

    #[test]
    fn out_of_gear_the_pedal_alone_sets_the_revs() {
        for (gas, rpm) in [
            (-1., 800.),
            (0., 800.),
            (0.5, 3750.),
            (1., 6700.),
            (7., 6700.),
        ] {
            assert_eq!(free_rpm(gas), rpm);
        }
    }

    #[test]
    fn shifts_that_would_lug_or_over_rev_the_engine_are_refused() {
        assert_eq!(avante().upshift(60., 3), Some(4));
        assert_eq!(avante().upshift(62., 7), None, "982 rpm in 8th");
        assert_eq!(avante().upshift(64., 7), Some(8), "1013 rpm in 8th");
        assert_eq!(avante().upshift(200., 8), None);
        assert_eq!(avante().downshift(90., 3), Some(2));
        assert_eq!(avante().downshift(94., 3), None, "6747 rpm in 2nd");
        assert_eq!(avante().downshift(10., 1), None);
    }

    #[test]
    fn it_shifts_down_itself_only_when_it_lugs() {
        assert!(avante().lugs(62., 8));
        assert!(!avante().lugs(64., 8));
        assert!(!avante().lugs(0., 1));
        // Never into a gear it would leave upwards again: no hunting.
        for tenth in 0..2500 {
            let kph = f64::from(tenth) * 0.1;
            for gear in 1..=8 {
                if let Some(up) = avante().upshift(kph, gear) {
                    assert!(!avante().lugs(kph, up), "{kph} km/h, gear {up}");
                }
            }
        }
    }

    #[test]
    fn it_brakes_in_proportion_to_its_speed() {
        for (kph, gear, expected) in [
            (60., 2, 0.95),
            (60., 3, 0.65),
            (60., 4, 0.47),
            (60., 6, 0.31),
            (100., 3, 1.10),
            (100., 4, 0.81),
            (100., 5, 0.64),
            (100., 8, 0.33),
        ] {
            let brake = avante().brake(kph, gear);
            assert!((brake - expected).abs() < 0.006, "{kph} {gear}: {brake}");
        }
        assert_eq!(avante().brake(200., 1), 1.5, "no more than at the redline");
        // 20 -> 10 km/h: down to nothing.
        assert!((avante().brake(15., 1) - 0.5 * (0.2 + 1.3 * 769. / 5700.)).abs() < 1e-3);
        assert_eq!((avante().brake(10., 1), avante().brake(0., 1)), (0., 0.));
    }

    #[test]
    fn the_entry_gear_is_the_highest_that_pulls() {
        for (kph, gear) in [(0., 1), (20., 1), (30., 2), (60., 4), (100., 7), (120., 8)] {
            assert_eq!(avante().entry_gear(kph), gear, "{kph}");
        }
    }
}
