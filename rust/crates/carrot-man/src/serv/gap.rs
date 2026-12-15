//! ATC gap seek (`AtcGapSeek`, default 0 = off): an ATC lane change toward a
//! turn waits in preLaneChange because a car sits in that side's blind spot,
//! and the turn comes closer. 00000cf5 TURN-070-23: "atc right" from 337 m,
//! the right BSD lit for 30 s at 24-36 km/h beside a slow queue, the change
//! never started and the right turn was missed. A driver eases off and lets
//! that car pass, then slots in behind it. This caps the speed a little below
//! the speed at which the wait began, so the car beside passes and the side
//! clears; the lane change itself still starts only by its own checks (BSD,
//! lane, side objects) in the desire helper. In a queue where the next car
//! closes up at once it does not help, and it gives up after GAP_MAX_S.
use super::types::CarState;

/// Blind spot lit this long with the change waiting before easing off.
const GAP_BLOCKED_S: f64 = 2.0;
/// Speed given up from where the wait began (cluster km/h).
const GAP_DROP_KPH: f64 = 12.;
/// Never asks for less than this, nor acts below it.
const GAP_MIN_KPH: f64 = 20.;
/// The blind spot clear this long ends it (the change can start).
const GAP_CLEAR_S: f64 = 1.5;
/// At most this long per request; then the request is left alone.
const GAP_MAX_S: f64 = 25.;
/// Distance to the turn point within which it acts.
const GAP_NEAR_M: f64 = 60.;
/// As far as an ATC lane change can start (turn::LANE_START_MAX).
const GAP_FAR_M: f64 = super::turn::LANE_START_MAX;

#[derive(Clone, Debug, Default)]
pub struct GapSeek {
    kind: String,
    blocked_since: Option<f64>,
    clear_since: Option<f64>,
    entry_kph: f64,
    started: Option<f64>,
    last_tick: Option<f64>,
    done: bool,
}

/// What the tick knows for one decision.
pub struct GapInput<'a> {
    pub enabled: bool,
    pub now: f64,
    /// ATC kind after the setting filter ("atc left", "atc right", ...).
    pub kind: &'a str,
    pub car: Option<&'a CarState>,
    /// The desire helper waiting in preLaneChange: 1 left, 2 right, 0 not.
    pub waiting: u8,
    /// Metres to the turn point.
    pub turn_distance: f64,
    /// The car's speed in cluster km/h.
    pub ego_kph: f64,
}

impl GapSeek {
    /// Speed cap (cluster km/h), 250 when not acting.
    pub fn update(&mut self, i: &GapInput<'_>) -> f64 {
        if i.kind != self.kind {
            *self = Self {
                kind: i.kind.to_owned(),
                ..Self::default()
            };
        }
        let side = match i.kind {
            "atc left" => 1,
            "atc right" => 2,
            _ => 0,
        };
        let Some(car) = i.car.filter(|_| i.enabled && side != 0) else {
            self.end();
            return 250.;
        };
        if car.gas_pressed || car.brake_pressed {
            // The driver decides this one.
            self.done = true;
            self.end();
            return 250.;
        }
        if !i.now.is_finite()
            || self.last_tick.is_some_and(|last| i.now < last)
            || !i.ego_kph.is_finite()
            || i.ego_kph < GAP_MIN_KPH
        {
            self.end();
            return 250.;
        }
        self.last_tick = Some(i.now);
        let bsd = if side == 1 {
            car.left_blindspot
        } else {
            car.right_blindspot
        };
        let waiting = i.waiting == side;
        let in_range = (GAP_NEAR_M..=GAP_FAR_M).contains(&i.turn_distance);
        if self.done || !waiting || !in_range {
            self.end();
            return 250.;
        }
        if bsd {
            self.clear_since = None;
            if self.blocked_since.is_none() {
                self.blocked_since = Some(i.now);
                self.entry_kph = i.ego_kph;
            }
        } else if self.started.is_none() {
            // Only an active cap may bridge a blinking blind-spot indication.
            self.end();
            return 250.;
        } else {
            let since = *self.clear_since.get_or_insert(i.now);
            if i.now - since >= GAP_CLEAR_S {
                self.end();
                return 250.;
            }
        }
        let blocked_for = self.blocked_since.map_or(0., |s| i.now - s);
        if self.started.is_none() {
            if blocked_for < GAP_BLOCKED_S {
                return 250.;
            }
            self.started = Some(i.now);
        }
        if self.started.is_some_and(|s| i.now - s > GAP_MAX_S) {
            self.done = true;
            self.end();
            return 250.;
        }
        (self.entry_kph - GAP_DROP_KPH).max(GAP_MIN_KPH)
    }

    fn end(&mut self) {
        self.blocked_since = None;
        self.clear_since = None;
        self.started = None;
        self.last_tick = None;
        self.entry_kph = 0.;
    }

    pub fn active(&self) -> bool {
        self.started.is_some()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn car(kph: f64, right_bsd: bool) -> CarState {
        CarState {
            v_ego: kph / 3.6,
            right_blindspot: right_bsd,
            ..CarState::default()
        }
    }

    fn step(g: &mut GapSeek, now: f64, kind: &str, c: &CarState, waiting: u8, dist: f64) -> f64 {
        g.update(&GapInput {
            enabled: true,
            now,
            kind,
            car: Some(c),
            waiting,
            turn_distance: dist,
            ego_kph: c.v_ego * 3.6,
        })
    }

    /// TURN-070-23: "atc right" waiting, right BSD lit at 36 km/h, 320 m out.
    #[test]
    fn a_blocked_change_eases_off_until_the_side_clears() {
        let mut g = GapSeek::default();
        let c = car(36., true);
        assert_eq!(step(&mut g, 0.0, "atc right", &c, 2, 320.), 250.);
        assert_eq!(
            step(&mut g, 1.9, "atc right", &c, 2, 300.),
            250.,
            "not before 2 s"
        );
        let cap = step(&mut g, 2.1, "atc right", &c, 2, 298.);
        assert!((cap - 24.).abs() < 0.5, "36 - 12 km/h, got {cap}");
        // Still blocked at a lower speed: the cap holds where it began.
        assert!((step(&mut g, 6.0, "atc right", &car(28., true), 2, 260.) - 24.).abs() < 0.5);
        // Cleared briefly (blinking BSD) keeps it; clear 1.5 s ends it.
        let clear = car(25., false);
        assert!(step(&mut g, 7.0, "atc right", &clear, 2, 250.) < 250.);
        assert_eq!(step(&mut g, 8.6, "atc right", &clear, 2, 240.), 250.);
    }

    #[test]
    fn a_clear_side_breaks_the_wait_before_the_cap_starts() {
        let mut g = GapSeek::default();
        let blocked = car(36., true);
        let clear = car(36., false);
        step(&mut g, 0., "atc right", &blocked, 2, 320.);
        assert_eq!(step(&mut g, 1.9, "atc right", &clear, 2, 310.), 250.);
        assert_eq!(step(&mut g, 2.1, "atc right", &blocked, 2, 300.), 250.);
        assert!(!g.active());
        let cap = step(&mut g, 4.2, "atc right", &car(31., true), 2, 290.);
        assert!((cap - 24.).abs() < 1e-9, "speed at the start of the wait");
        assert!(g.active());
    }

    #[test]
    fn an_override_while_waiting_cancels_this_request() {
        let mut g = GapSeek::default();
        let mut c = car(36., true);
        step(&mut g, 0., "atc right", &c, 2, 320.);
        c.brake_pressed = true;
        step(&mut g, 1., "atc right", &c, 2, 310.);
        c.brake_pressed = false;
        step(&mut g, 2., "atc right", &c, 2, 300.);
        assert_eq!(step(&mut g, 4.5, "atc right", &c, 2, 290.), 250.);
    }

    #[test]
    fn bad_clock_or_speed_cannot_sustain_a_cap() {
        for (time, kph) in [(1., 36.), (f64::NAN, 36.), (3., f64::NAN), (3., 19.)] {
            let mut g = GapSeek::default();
            let c = car(36., true);
            step(&mut g, 0., "atc right", &c, 2, 320.);
            assert!(step(&mut g, 2.1, "atc right", &c, 2, 300.) < 250.);
            let next = car(kph, true);
            assert_eq!(step(&mut g, time, "atc right", &next, 2, 290.), 250.);
            assert!(!g.active());
        }
    }

    #[test]
    fn it_never_acts_off_target_or_out_of_range() {
        for (kind, waiting, dist, kph, why) in [
            ("atc left", 1, 300., 36., "BSD on the other side"),
            ("atc right", 0, 300., 36., "change not waiting"),
            ("atc right", 2, 1100., 36., "turn too far"),
            ("atc right", 2, 40., 36., "too close to the turn"),
            ("atc right", 2, 300., 15., "already slow"),
            ("turn right", 2, 300., 36., "turn phase"),
        ] {
            let mut g = GapSeek::default();
            let c = car(kph, true);
            let mut cap: f64 = 250.;
            for k in 0..60 {
                cap = cap.min(step(&mut g, f64::from(k) * 0.1, kind, &c, waiting, dist));
            }
            assert_eq!(cap, 250., "{why}");
        }
    }

    #[test]
    fn the_driver_or_the_time_limit_ends_it_for_that_request() {
        let mut g = GapSeek::default();
        let c = car(36., true);
        step(&mut g, 0.0, "atc right", &c, 2, 320.);
        assert!(step(&mut g, 2.5, "atc right", &c, 2, 300.) < 250.);
        let gas = CarState {
            gas_pressed: true,
            ..car(30., true)
        };
        assert_eq!(step(&mut g, 3.0, "atc right", &gas, 2, 290.), 250.);
        assert_eq!(
            step(&mut g, 6.0, "atc right", &c, 2, 280.),
            250.,
            "not again"
        );
        // A new request (other kind in between) may act again.
        step(&mut g, 7.0, "none", &c, 0, 270.);
        step(&mut g, 8.0, "atc right", &c, 2, 260.);
        assert!(step(&mut g, 10.5, "atc right", &c, 2, 250.) < 250.);
        let mut t = 10.5;
        while t < 40. {
            t += 0.5;
            step(&mut g, t, "atc right", &c, 2, 200.);
        }
        assert_eq!(
            step(&mut g, 40.5, "atc right", &c, 2, 200.),
            250.,
            "after GAP_MAX_S"
        );
    }
}
