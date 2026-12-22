//! The engine behind the virtual gears (`virtual_shift`): Hyundai Avante N
//! 2.0T with the 8-speed wet DCT. Two final drives, 3.800 for gears 1, 2, 5, 6
//! and 2.714 for 3, 4, 7, 8. Speeds are km/h as the car shows them.

/// Gear ratio times its own final drive.
const RATIOS: [f64; 8] = [
    3.714 * 3.800,
    2.261 * 3.800,
    2.174 * 2.714,
    1.621 * 2.714,
    0.927 * 3.800,
    0.767 * 3.800,
    0.878 * 2.714,
    0.698 * 2.714,
];
pub const TOP_GEAR: u8 = 8;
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
/// How far the slipping clutch lets the engine rev from a stop at full pedal.
const LAUNCH: f64 = 2200.;

/// Engine speed the wheels ask for, without the idle floor.
pub fn wheel_rpm(kph: f64, gear: u8) -> f64 {
    let ratio = RATIOS[usize::from(gear.clamp(1, TOP_GEAR)) - 1];
    kph / 3.6 / CIRCUMFERENCE * 60. * ratio
}

/// `gas`: accelerator pedal, 0 to 1.
pub fn rpm(kph: f64, gear: u8, gas: f64) -> f64 {
    let rpm = wheel_rpm(kph, gear).max(IDLE);
    if gear == 1 {
        rpm.max(IDLE + LAUNCH * gas.clamp(0., 1.))
    } else {
        rpm
    }
}

/// Engine speed with nothing to turn but itself, in P and N: only the pedal counts.
pub fn free_rpm(gas: f64) -> f64 {
    IDLE + (REDLINE - IDLE) * gas.clamp(0., 1.)
}

/// Deceleration of the overrunning engine (m/s2, positive), fading out from 20
/// to 10 km/h.
pub fn brake(kph: f64, gear: u8) -> f64 {
    let revs = (wheel_rpm(kph, gear) - LUGGING) / (REDLINE - LUGGING);
    let fade = ((kph - 10.) / 10.).clamp(0., 1.);
    (BRAKE + BRAKE_REDLINE * revs.clamp(0., 1.)) * fade
}

pub fn entry_gear(kph: f64) -> u8 {
    (1..=TOP_GEAR)
        .rev()
        .find(|&gear| wheel_rpm(kph, gear) >= ENTRY)
        .unwrap_or(1)
}

/// The next gear up, unless the engine would lug in it.
pub fn upshift(kph: f64, gear: u8) -> Option<u8> {
    (gear < TOP_GEAR && wheel_rpm(kph, gear + 1) >= LUGGING).then_some(gear + 1)
}

/// The next gear down, unless it would over-rev the engine.
pub fn downshift(kph: f64, gear: u8) -> Option<u8> {
    (gear > 1 && wheel_rpm(kph, gear - 1) <= REDLINE).then_some(gear - 1)
}

/// The engine lugs, so the gearbox shifts down without being asked.
pub fn lugs(kph: f64, gear: u8) -> bool {
    gear > 1 && wheel_rpm(kph, gear) < LUGGING
}

#[cfg(test)]
mod tests {
    use super::*;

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
            assert!((RATIOS[usize::from(gear) - 1] - total).abs() < 6e-4);
            assert!((wheel_rpm(1., gear) - per_kph).abs() < 0.06, "{gear}");
            let kph = REDLINE / wheel_rpm(1., gear);
            assert!((kph - redline_kph).abs() < 0.6, "{gear}: {kph}");
        }
        assert!((rpm(60., 3, 0.) - 2957.).abs() < 1.);
        assert!((rpm(100., 8, 0.) - 1582.).abs() < 1.);
        assert!((rpm(93.3, 2, 0.) - 6700.).abs() < 10.);
    }

    #[test]
    fn it_idles_and_only_first_gear_slips_the_clutch() {
        assert_eq!(rpm(0., 1, 0.), 800.);
        assert_eq!(rpm(0., 1, 0.5), 1900.);
        assert_eq!(rpm(0., 1, 7.), 3000.);
        assert_eq!(rpm(0., 2, 1.), 800.);
        // Above the slip the wheels decide.
        assert_eq!(rpm(40., 1, 1.), wheel_rpm(40., 1));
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
        assert_eq!(upshift(60., 3), Some(4));
        assert_eq!(upshift(62., 7), None, "982 rpm in 8th");
        assert_eq!(upshift(64., 7), Some(8), "1013 rpm in 8th");
        assert_eq!(upshift(200., 8), None);
        assert_eq!(downshift(90., 3), Some(2));
        assert_eq!(downshift(94., 3), None, "6747 rpm in 2nd");
        assert_eq!(downshift(10., 1), None);
    }

    #[test]
    fn it_shifts_down_itself_only_when_it_lugs() {
        assert!(lugs(62., 8));
        assert!(!lugs(64., 8));
        assert!(!lugs(0., 1));
        // Never into a gear it would leave upwards again: no hunting.
        for tenth in 0..2500 {
            let kph = f64::from(tenth) * 0.1;
            for gear in 1..=TOP_GEAR {
                if let Some(up) = upshift(kph, gear) {
                    assert!(!lugs(kph, up), "{kph} km/h, gear {up}");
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
            let brake = brake(kph, gear);
            assert!((brake - expected).abs() < 0.006, "{kph} {gear}: {brake}");
        }
        assert_eq!(brake(200., 1), 1.5, "no more than at the redline");
        // 20 -> 10 km/h: down to nothing.
        assert!((brake(15., 1) - 0.5 * (0.2 + 1.3 * 769. / 5700.)).abs() < 1e-3);
        assert_eq!((brake(10., 1), brake(0., 1)), (0., 0.));
    }

    #[test]
    fn the_entry_gear_is_the_highest_that_pulls() {
        for (kph, gear) in [(0., 1), (20., 1), (30., 2), (60., 4), (100., 7), (120., 8)] {
            assert_eq!(entry_gear(kph), gear, "{kph}");
        }
    }
}
