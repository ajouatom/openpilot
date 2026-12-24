//! The N16 navigation input: the next maneuver as a Valhalla command one-hot
//! plus its distance. Port of carrot's `selfdrive/navigation/helpers.py`
//! (`valhalla_type`, `navigation_input`).

/// Valhalla's command count; the input has one more slot for the distance.
pub const VALHALLA_COMMAND_COUNT: usize = 46;
pub const NAVIGATION_LEN: usize = VALHALLA_COMMAND_COUNT + 1;
/// carrot 2e2c28f3: long highway distances (10-56 km) would push the distance
/// slot (distance / 100) far outside the training range, so a maneuver beyond
/// this is not fed to the model.
pub const MAX_NAVIGATION_DISTANCE_M: f32 = 3000.;

/// Mapbox step type/modifier to the Valhalla enum the model was trained on.
pub fn valhalla_type(maneuver: &str, modifier: &str) -> Option<usize> {
    let sided = match maneuver {
        "depart" => Some((1, 2, 3)),
        "arrive" => Some((4, 5, 6)),
        "on ramp" => Some((17, 18, 19)),
        "off ramp" => Some((20, 20, 21)),
        "fork" => Some((22, 23, 24)),
        "roundabout" | "rotary" | "roundabout turn" => Some((26, 26, 26)),
        "exit roundabout" | "exit rotary" => Some((27, 27, 27)),
        "turn" | "continue" | "new name" | "end of road" => None,
        // Valhalla gives no maneuver at a merge, so the model never saw one; a
        // straight/tollgate notification is not Valhalla 28 either (that is
        // kFerryEnter), carrot 2e2c28f3.
        _ => return None,
    };
    if let Some((straight, right, left)) = sided {
        return Some(if modifier.contains("right") {
            right
        } else if modifier.contains("left") {
            left
        } else {
            straight
        });
    }
    Some(match modifier {
        "straight" => 8,
        "slight right" => 9,
        "right" => 10,
        "sharp right" => 11,
        "uturn" => 13,
        "sharp left" => 14,
        "left" => 15,
        "slight left" => 16,
        _ => 8,
    })
}

/// One maneuver of `navInstruction.allManeuvers`.
#[derive(Clone, Copy)]
pub struct Maneuver<'a> {
    pub distance: f32,
    pub kind: &'a str,
    pub modifier: &'a str,
}

/// The first maneuver ahead (after `traveled` metres since the instruction)
/// that is a turn-like command: its one-hot and distance / 100.
pub fn navigation_input<'a>(
    maneuvers: impl IntoIterator<Item = Maneuver<'a>>,
    traveled: f32,
) -> [f32; NAVIGATION_LEN] {
    let mut navigation = [0.; NAVIGATION_LEN];
    for maneuver in maneuvers {
        let distance = maneuver.distance - traveled;
        if let Some(command) = valhalla_type(maneuver.kind, maneuver.modifier) {
            if command > 6
                && distance.is_finite()
                && (0. ..=MAX_NAVIGATION_DISTANCE_M).contains(&distance)
            {
                navigation[command] = 1.;
                navigation[NAVIGATION_LEN - 1] = distance / 100.;
                break;
            }
        }
    }
    navigation
}

/// K-model Nav's maneuver input (commaai k-model 5ee4d510 `odin.py`, carrot-wip
/// 683732e11): its own Mapbox to Valhalla table, arrivals included, and the
/// distance as ln(1 + m / 100). N16 takes `navigation_input` instead.
#[must_use]
pub fn odin_log_input(kind: &str, modifier: &str, distance: f32) -> [f32; NAVIGATION_LEN] {
    let mut navigation = [0.; NAVIGATION_LEN];
    let command = odin_command(&kind.trim().to_lowercase(), &modifier.trim().to_lowercase());
    if command >= 4 && distance.is_finite() {
        navigation[command] = 1.;
        navigation[NAVIGATION_LEN - 1] = (distance.max(0.) / 100.).ln_1p();
    }
    navigation
}

/// `odin.py` `mapbox_to_odin`; 0 is no command.
fn odin_command(kind: &str, modifier: &str) -> usize {
    // (right, left, straight, any other modifier)
    let (right, left, straight, other) = match kind {
        "turn" | "end of road" | "new name" | "continue" => {
            return match modifier {
                "straight" => 8,
                "slight right" => 9,
                "right" => 10,
                "sharp right" => 11,
                "uturn" => 13,
                "sharp left" => 14,
                "left" => 15,
                "slight left" => 16,
                _ if kind == "new name" => 7,
                _ => 8,
            }
        }
        "exit rotary" | "exit roundabout" => return 27,
        "roundabout" | "rotary" | "roundabout turn" => return 26,
        "on ramp" => (18, 19, 17, 17),
        "off ramp" => (20, 21, 17, 20),
        "fork" => (23, 24, 22, 22),
        "merge" => {
            return match modifier {
                "right" | "slight right" => 37,
                "left" | "slight left" => 38,
                _ => 25,
            }
        }
        "arrive" => {
            return match modifier {
                "right" => 5,
                "left" => 6,
                _ => 4,
            }
        }
        _ => return 0,
    };
    match modifier {
        "right" | "slight right" | "sharp right" => right,
        "left" | "slight left" | "sharp left" => left,
        "straight" => straight,
        _ => other,
    }
}

// carrot helpers.py zero-distance arrival policy for `NavigationInputTracker`:
// the turn direction is kept apart from the confidence in a 0 m distance. A
// maneuver reaching 0 m after a positive countdown keeps its turn input
// (traveled subtraction must not drop it), but a source stuck at 0 m while
// moving (CarPlay 0x2A3 held 0 m for 66 m, 000003a2 seg 36) stops repeating
// "turn now" once the bounded arrival window expires.
const ZERO_DIST_APPROACH_MAX_M: f64 = 60.0;
const ZERO_DIST_APPROACH_MAX_AGE_S: f64 = 5.0;
const ZERO_DIST_FRESH_MAX_M: f64 = 20.0;
const ZERO_DIST_FRESH_MAX_S: f64 = 4.0;
const ZERO_DIST_MAPPED_MAX_M: f64 = 35.0;
const ZERO_DIST_MAPPED_MAX_S: f64 = 6.0;
const ZERO_DIST_STOPPED_MAX_S: f64 = 60.0;
const ZERO_DIST_MOVING_SPEED_MS: f64 = 0.5;
/// right, sharp right: a tight inner-corner arc.
const CITY_RIGHT_TURN_COMMANDS: [usize; 2] = [10, 11];
/// right, sharp right, sharp left, left.
const CITY_TURN_COMMANDS: [usize; 4] = [10, 11, 14, 15];
const CITY_TURN_ZERO_MAX_SPEED_MS: f64 = 60.0 / 3.6;

/// carrot helpers.py `NavigationInputTracker`: the navigation input with a
/// fresh 0 m arrival held briefly, but never a stuck 0 m.
#[derive(Debug)]
pub struct NavigationInputTracker {
    last_time: Option<f64>,
    pos_cmd: Option<usize>,
    pos_dist: Option<f64>,
    pos_time: f64,
    zero_cmd: Option<usize>,
    zero_start_time: Option<f64>,
    zero_moving_s: f64,
    zero_traveled_m: f64,
}

impl Default for NavigationInputTracker {
    fn default() -> Self {
        Self {
            last_time: None,
            pos_cmd: None,
            pos_dist: None,
            pos_time: -1e9,
            zero_cmd: None,
            zero_start_time: None,
            zero_moving_s: 0.,
            zero_traveled_m: 0.,
        }
    }
}

impl NavigationInputTracker {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    fn clear_zero(&mut self) {
        self.zero_cmd = None;
        self.zero_start_time = None;
        self.zero_moving_s = 0.;
        self.zero_traveled_m = 0.;
    }

    /// `traveled`: metres since the instruction was received; `speed` m/s;
    /// `nav_map_valid`: the model has a fresh route map.
    pub fn update(
        &mut self,
        maneuvers: &[Maneuver<'_>],
        traveled: f64,
        now: f64,
        speed: f64,
        nav_map_valid: bool,
    ) -> [f32; NAVIGATION_LEN] {
        self.update_with_arrival(maneuvers, None, traveled, now, speed, nav_map_valid)
    }

    /// Carrot may count the first maneuver past zero using odometry while
    /// the instruction itself still reports this turn at 0 m.
    pub fn update_with_arrival(
        &mut self,
        maneuvers: &[Maneuver<'_>],
        arrival_modifier: Option<&str>,
        traveled: f64,
        now: f64,
        speed: f64,
        nav_map_valid: bool,
    ) -> [f32; NAVIGATION_LEN] {
        let mut navigation = [0.; NAVIGATION_LEN];
        let speed = if speed.is_finite() { speed.max(0.) } else { 0. };
        let traveled = if traveled.is_finite() {
            traveled.max(0.)
        } else {
            0.
        };
        if self
            .last_time
            .is_some_and(|last| !(0. ..2.).contains(&(now - last)))
        {
            self.reset();
        }
        let dt = self.last_time.map_or(0., |last| now - last);
        self.last_time = Some(now);
        // Only the current instruction can establish an arrival at zero.
        let steps = || {
            maneuvers
                .iter()
                .skip(1)
                .filter(|m| m.distance > 0.)
                .copied()
        };
        let fallback = || navigation_input(steps(), traveled as f32);
        let primary = maneuvers.first();
        let raw = primary.map_or(f64::NAN, |m| f64::from(m.distance));
        let limit = f64::from(MAX_NAVIGATION_DISTANCE_M) + traveled;
        let signed_arrival = raw.is_finite()
            && raw < 0.
            && primary.is_some_and(|m| m.kind == "turn" && Some(m.modifier) == arrival_modifier);
        let Some(cmd) = primary
            .and_then(|m| valhalla_type(m.kind, m.modifier))
            .filter(|&cmd| {
                (cmd > 6 && (0. ..=limit).contains(&raw))
                    || (signed_arrival && CITY_TURN_COMMANDS.contains(&cmd))
            })
        else {
            self.reset();
            return fallback();
        };
        if Some(cmd) != self.pos_cmd && Some(cmd) != self.zero_cmd {
            self.pos_cmd = None;
            self.clear_zero();
        }
        let rem = raw - traveled;
        // Even if the car crossed zero since receipt, a positive distance
        // confirms the approach for subsequent 0 m reports.
        if raw > 0. {
            if raw <= ZERO_DIST_APPROACH_MAX_M {
                (self.pos_cmd, self.pos_dist, self.pos_time) = (Some(cmd), Some(raw), now);
            } else {
                self.pos_cmd = None;
            }
        }
        if raw > 0. && rem >= 0. {
            if raw > 2. {
                self.clear_zero();
            }
            navigation[cmd] = 1.;
            navigation[NAVIGATION_LEN - 1] = (rem / 100.) as f32;
            return navigation;
        }
        if !CITY_TURN_COMMANDS.contains(&cmd) {
            let upcoming = fallback();
            if upcoming.iter().any(|&v| v != 0.) {
                self.clear_zero();
                return upcoming;
            }
        }
        // Only keep 0 m after a positive countdown for this maneuver.
        let approached_before = self.pos_cmd == Some(cmd)
            && self.pos_dist.is_some_and(|d| d <= ZERO_DIST_APPROACH_MAX_M)
            && (self.zero_cmd == Some(cmd)
                || (0. ..=ZERO_DIST_APPROACH_MAX_AGE_S).contains(&(now - self.pos_time)));
        if !approached_before {
            self.clear_zero();
            return fallback();
        }
        let moving = speed >= ZERO_DIST_MOVING_SPEED_MS;
        if self.zero_cmd != Some(cmd) {
            self.zero_cmd = Some(cmd);
            self.zero_start_time = Some(now);
            self.zero_moving_s = if moving { dt } else { 0. };
            self.zero_traveled_m = (traveled - raw).max(0.);
        } else if moving {
            self.zero_moving_s += dt;
            self.zero_traveled_m += speed * dt;
        }
        if signed_arrival {
            // A packet gap can skip metres. Never lose that distance, even
            // if a subsequent report steps back towards zero.
            self.zero_traveled_m = self.zero_traveled_m.max(traveled - raw);
        }
        // A high-speed straight pass-through never keeps emitting a 0 m city turn.
        if CITY_TURN_COMMANDS.contains(&cmd) && speed > CITY_TURN_ZERO_MAX_SPEED_MS {
            self.reset();
            return fallback();
        }
        // Tight inner-corner city right turns finish within 20 m; wide left
        // turns and ramps may need up to 35 m with map backing.
        let (max_m, max_moving_s) = if nav_map_valid && !CITY_RIGHT_TURN_COMMANDS.contains(&cmd) {
            (ZERO_DIST_MAPPED_MAX_M, ZERO_DIST_MAPPED_MAX_S)
        } else {
            (ZERO_DIST_FRESH_MAX_M, ZERO_DIST_FRESH_MAX_S)
        };
        let wall_elapsed = self.zero_start_time.map_or(0., |start| now - start);
        if self.zero_traveled_m <= max_m
            && self.zero_moving_s <= max_moving_s
            && (0. ..=ZERO_DIST_STOPPED_MAX_S).contains(&wall_elapsed)
        {
            navigation[cmd] = 1.;
            navigation[NAVIGATION_LEN - 1] = 0.;
            return navigation;
        }
        if signed_arrival {
            self.reset();
        }
        fallback()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn m<'a>(distance: f32, kind: &'a str, modifier: &'a str) -> Maneuver<'a> {
        Maneuver {
            distance,
            kind,
            modifier,
        }
    }

    #[test]
    fn k_model_takes_the_odin_table_and_a_log_distance() {
        let command = |kind, modifier| {
            odin_log_input(kind, modifier, 100.)[..VALHALLA_COMMAND_COUNT]
                .iter()
                .position(|&v| v == 1.)
        };
        for (kind, modifier, expected) in [
            ("turn", "left", Some(15)),
            ("end of road", "sharp right", Some(11)),
            ("new name", "", Some(7)),
            ("continue", "", Some(8)),
            ("on ramp", "slight left", Some(19)),
            ("off ramp", "straight", Some(17)),
            ("off ramp", "", Some(20)),
            ("fork", "slight right", Some(23)),
            ("merge", "left", Some(38)),
            ("merge", "", Some(25)),
            ("exit rotary", "right", Some(27)),
            ("roundabout", "", Some(26)),
            ("arrive", "right", Some(5)),
            ("arrive", "", Some(4)),
            ("depart", "left", None),
            ("notification", "straight", None),
        ] {
            assert_eq!(command(kind, modifier), expected, "{kind} {modifier}");
        }
        let distance = |m| odin_log_input("turn", "left", m)[VALHALLA_COMMAND_COUNT];
        assert!((distance(100.) - 2f32.ln()).abs() < 1e-6);
        assert_eq!(distance(-5.), 0.);
        assert_eq!(
            odin_log_input("turn", "left", f32::NAN),
            [0.; NAVIGATION_LEN]
        );
    }

    #[test]
    fn matches_carrot_helpers() {
        assert_eq!(valhalla_type("turn", "left"), Some(15));
        assert_eq!(valhalla_type("turn", "weird"), Some(8));
        assert_eq!(valhalla_type("off ramp", "slight right"), Some(20));
        assert_eq!(valhalla_type("fork", "left"), Some(24));
        assert_eq!(valhalla_type("merge", "left"), None);
        assert_eq!(valhalla_type("notification", "straight"), None);
        assert_eq!(valhalla_type("unknown", "left"), None);
        // depart/arrive (<= 6) are skipped; a passed maneuver too.
        let input = navigation_input(
            [
                m(50., "depart", "left"),
                m(80., "turn", "right"),
                m(300., "turn", "left"),
            ],
            100.,
        );
        assert_eq!(input[15], 1.);
        assert_eq!(input[10], 0.);
        assert!((input[46] - 2.).abs() < 1e-6);
        assert_eq!(
            navigation_input([m(f32::NAN, "turn", "left")], 0.),
            [0.; NAVIGATION_LEN]
        );
        // carrot 2e2c28f3: nothing beyond 3 km reaches the model.
        assert_eq!(
            navigation_input([m(3500., "turn", "left")], 0.),
            [0.; NAVIGATION_LEN]
        );
        assert_eq!(navigation_input([m(3000., "turn", "left")], 0.)[15], 1.);
    }

    fn turn(modifier: &str, distance: f32) -> Maneuver<'_> {
        m(distance, "turn", modifier)
    }

    const ZERO: [f32; NAVIGATION_LEN] = [0.; NAVIGATION_LEN];

    #[test]
    fn signed_city_arrivals_keep_the_current_turn_within_the_existing_limits() {
        for (side, cmd, next, next_cmd, mapped, limit) in [
            ("left", 15, "right", 10, true, 35.),
            ("left", 15, "right", 10, false, 20.),
            ("right", 10, "left", 15, true, 20.),
        ] {
            let mut tracker = NavigationInputTracker::default();
            let mut report = |t, distance| {
                tracker.update_with_arrival(
                    &[turn(side, distance), turn(next, 80.)],
                    Some(side),
                    0.1,
                    t,
                    8.,
                    mapped,
                )
            };
            assert_eq!(report(1., -0.1)[next_cmd], 1.); // no approach yet
            assert_eq!(report(1.05, 0.3)[cmd], 1.);
            let crossing = report(1.1, -0.07);
            assert_eq!((crossing[cmd], crossing[46]), (1., 0.));
            assert_eq!(report(2.1, -15.26)[cmd], 1.);
            assert_eq!(report(3.1, -limit)[next_cmd], 1.);
            assert_eq!(report(3.15, -0.2)[next_cmd], 1.);
        }
    }

    #[test]
    fn a_negative_distance_cannot_start_or_revive_a_turn() {
        for (modifier, speed, now) in [
            (None, 8., 1.05),
            (Some("right"), 8., 1.05),
            (Some("left"), 18., 1.05),
            (Some("left"), 8., 3.),
        ] {
            let mut tracker = NavigationInputTracker::default();
            tracker.update(&[turn("left", 0.3)], 0., 1., 8., true);
            let passed = [turn("left", -0.1)];
            assert_eq!(
                tracker.update_with_arrival(&passed, modifier, 0., now, speed, true),
                ZERO
            );
            assert_eq!(
                tracker.update_with_arrival(&passed, Some("left"), 0., now + 0.05, 8., true),
                ZERO
            );
        }
    }

    #[test]
    fn the_tracker_keeps_a_fresh_zero_arrival_and_blocks_a_stuck_zero() {
        let mut tracker = NavigationInputTracker::default();
        // A cold-start 0 m without a positive countdown fails closed.
        assert_eq!(
            tracker.update(&[turn("right", 0.)], 0.2, 1.0, 8.0, false),
            ZERO
        );
        // A countdown, then a fresh 0 m crossing (1.0 m - 1.3 m < 0) and the 0 m arrival.
        let out = tracker.update(&[turn("right", 6.)], 0.1, 2.0, 8.0, false);
        assert!(out[10] == 1. && (out[46] - 0.059).abs() < 1e-6);
        let out = tracker.update(&[turn("right", 1.)], 1.3, 2.6, 8.0, false);
        assert!(out[10] == 1. && out[46] == 0.);
        // At 8 m/s on 0 m: kept within the 20 m window, then cut (no 66 m stuck hold).
        let mut t = 2.6;
        let mut kept = 0;
        for _ in 0..80 {
            t += 0.05;
            if tracker.update(&[turn("right", 0.)], 0.15, t, 8.0, false)[10] == 1. {
                kept += 1;
            }
        }
        assert!((40..=52).contains(&kept), "{kept}");
        assert_eq!(
            tracker.update(&[turn("right", 0.)], 0.0, t + 0.05, 8.0, false),
            ZERO
        );
        // A U-turn replaces the held right turn at once.
        let uturn = tracker.update(&[turn("uturn", 170.)], 0.1, t + 0.1, 7.0, false);
        assert!(uturn[13] == 1. && uturn[10] == 0. && (uturn[46] - 1.699).abs() < 1e-5);
    }

    #[test]
    fn the_tracker_window_follows_the_map_a_red_light_and_the_speed() {
        let held = |modifier: &str, command: usize| {
            let mut tracker = NavigationInputTracker::default();
            tracker.update(&[turn(modifier, 5.)], 0.1, 1.0, 8.0, true);
            (1..=120)
                .filter(|&i| {
                    let t = 1.0 + f64::from(i) * 0.05;
                    tracker.update(&[turn(modifier, 0.)], 0.1, t, 8.0, true)[command] == 1.
                })
                .count()
        };
        // With a map a wide left turn holds up to 35 m, a tight right turn 20 m.
        let left = held("left", 15);
        assert!((80..=92).contains(&left), "{left}");
        let right = held("right", 10);
        assert!((45..=55).contains(&right), "{right}");
        // Stopped at a red light on 0 m the turn stays without using moving distance.
        let mut tracker = NavigationInputTracker::default();
        tracker.update(&[turn("right", 5.)], 0.1, 10.0, 5.0, false);
        for i in 1..200 {
            let t = 10.0 + f64::from(i) * 0.05;
            assert_eq!(
                tracker.update(&[turn("right", 0.)], 0.0, t, 0.0, false)[10],
                1.
            );
        }
        assert_eq!(
            tracker.update(&[turn("right", 0.)], 0.1, 20.05, 5.0, false)[10],
            1.
        );
        // Above 60 km/h a 0 m city turn is not held.
        let mut tracker = NavigationInputTracker::default();
        tracker.update(&[turn("right", 10.)], 0.2, 30.0, 20.0, true);
        assert_eq!(
            tracker.update(&[turn("right", 0.)], 0.2, 30.5, 20.0, true),
            ZERO
        );
    }

    #[test]
    fn the_current_zero_turn_precedes_the_next_until_it_expires() {
        for (modifier, command, next, next_command) in [
            ("right", 10, "left", 15),
            ("left", 15, "right", 10),
            ("sharp left", 14, "right", 10),
        ] {
            for mapped in [false, true] {
                let mut tracker = NavigationInputTracker::default();
                tracker.update(&[turn(modifier, 2.), turn(next, 80.)], 0.1, 1., 10., mapped);
                let limit = if mapped && modifier.ends_with("left") {
                    35.
                } else {
                    20.
                };
                for frame in 1..=80 {
                    let t = 1. + f64::from(frame) / 20.;
                    let result =
                        tracker.update(&[turn(modifier, 0.), turn(next, 80.)], 0.2, t, 10., mapped);
                    let expected = if 0.2 + f64::from(frame - 1) * 0.5 <= limit {
                        command
                    } else {
                        next_command
                    };
                    assert_eq!(result[expected], 1., "{modifier} {mapped} {frame}");
                }
            }
        }
    }

    #[test]
    fn a_zero_turn_cannot_resume_after_a_cancel_or_a_direction_change() {
        let arrive = [m(0., "arrive", "straight")];
        let left = [turn("left", 0.)];
        for interrupt in [&[][..], &arrive[..], &left[..]] {
            let mut tracker = NavigationInputTracker::default();
            tracker.update(&[turn("right", 2.)], 0.1, 1., 8., false);
            tracker.update(interrupt, 0.1, 1.05, 8., false);
            assert_eq!(
                tracker.update(&[turn("right", 0.)], 0.1, 1.1, 8., false),
                ZERO
            );
        }
    }

    #[test]
    fn an_unconfirmed_secondary_zero_does_not_request_the_turn() {
        let mut tracker = NavigationInputTracker::default();
        let maneuvers = [m(0., "arrive", "straight"), turn("right", 0.)];
        assert_eq!(tracker.update(&maneuvers, 0., 1., 0., false), ZERO);
    }
}
