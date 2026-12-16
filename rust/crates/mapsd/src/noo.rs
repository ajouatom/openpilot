//! Whether a navigation model is driving and the route reaches it, for the
//! NOO badge of the C3 and C4 screens and of Carrot Web. `drivingd` touches
//! the map demand while such a model is connected, `mapsd` writes the map it
//! is given and why there is none. Display only.
use crate::{output, preview};
use std::path::Path;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// The model is driving on the route map.
    Active,
    /// It drives without one: no route is set.
    Waiting,
    /// Guidance is running, but no map of it reaches the model.
    NoMap,
}

/// A slow render or a short gap in the tiles must not blink the badge.
const HOLD: f64 = 2.0;

/// What is known while a navigation model drives.
struct Inputs<'a> {
    map: output::Availability,
    /// mapsd's `reason`; `None` when it has stopped writing one.
    reason: Option<&'a str>,
    /// The navigation app is guiding to a destination.
    guided: bool,
}

#[derive(Debug, Default)]
pub struct Tracker {
    mapped: Option<f64>,
}

impl Tracker {
    pub const fn new() -> Self {
        Self { mapped: None }
    }

    /// `now` is the monotonic clock in seconds; `external` says whether an
    /// eGPU or Jetlink model drives: one can be connected while the internal
    /// model still does. `None` hides the badge.
    pub fn read(
        &mut self,
        now: f64,
        external: impl FnOnce() -> bool,
        guided: bool,
    ) -> Option<State> {
        if !preview::fresh(Path::new(output::DEMAND_PATH)) || !external() {
            self.mapped = None;
            return None;
        }
        let status = Path::new(preview::STATUS_PATH);
        let reason = preview::fresh(status)
            .then(|| preview::reason(status))
            .flatten();
        Some(self.step(
            &Inputs {
                map: output::availability(Path::new(output::PATH), (now * 1e9) as u64),
                reason: reason.as_deref(),
                guided,
            },
            now,
        ))
    }

    fn step(&mut self, inputs: &Inputs<'_>, now: f64) -> State {
        match inputs.map {
            output::Availability::Live => self.mapped = Some(now),
            output::Availability::Withdrawn => self.mapped = None,
            output::Availability::Missing => {}
        }
        if self.mapped.is_some_and(|at| now - at < HOLD) {
            State::Active
        } else if matches!(inputs.reason, Some("route" | "idle")) && !inputs.guided {
            State::Waiting
        } else {
            State::NoMap
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn step(noo: &mut Tracker, now: f64, map: bool, reason: Option<&str>, guided: bool) -> State {
        noo.step(
            &Inputs {
                map: if map {
                    output::Availability::Live
                } else {
                    output::Availability::Missing
                },
                reason,
                guided,
            },
            now,
        )
    }

    #[test]
    fn the_map_reaching_the_model_is_noo_and_a_gap_does_not_blink() {
        let mut noo = Tracker::new();
        assert_eq!(
            step(&mut noo, 10.0, true, Some("ready"), true),
            State::Active
        );
        assert_eq!(
            step(&mut noo, 11.9, false, Some("slow"), true),
            State::Active
        );
        assert_eq!(
            step(&mut noo, 12.1, false, Some("slow"), true),
            State::NoMap
        );
    }

    #[test]
    fn withdrawing_a_stock_turn_ends_the_badge_hold_immediately() {
        let mut tracker = Tracker::new();
        assert_eq!(
            step(&mut tracker, 10., true, Some("ready"), false),
            State::Active
        );
        let cleared = Inputs {
            map: output::Availability::Withdrawn,
            reason: Some("route"),
            guided: false,
        };
        assert_eq!(tracker.step(&cleared, 10.1), State::Waiting);
        assert_eq!(
            step(&mut tracker, 10.2, false, Some("route"), false),
            State::Waiting
        );
        assert_eq!(
            step(&mut tracker, 10.3, true, Some("ready"), false),
            State::Active
        );
    }

    #[test]
    fn without_a_route_it_waits_but_guidance_without_a_map_is_a_fault() {
        let mut noo = Tracker::new();
        assert_eq!(
            step(&mut noo, 1.0, false, Some("route"), false),
            State::Waiting
        );
        // A navigation app that sends no road geometry: carrot guides, no map.
        assert_eq!(
            step(&mut noo, 2.0, false, Some("route"), true),
            State::NoMap
        );
        assert_eq!(
            step(&mut noo, 3.0, false, Some("tiles"), false),
            State::NoMap
        );
        // mapsd stopped.
        assert_eq!(step(&mut noo, 4.0, false, None, false), State::NoMap);
    }
}
