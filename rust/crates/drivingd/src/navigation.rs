//! N16 navigation input for eGPU and Jetlink models: carrot's
//! `map_client.MapInput` `navigation` half. Subscribed only while such a
//! graph is connected: navInstructionCarrot is invalid without a route and
//! must not join modeld's ordinary input checks.
use crate::Error;
use openpilot_cereal::log_capnp::event;
use openpilot_desire::types::{TurnNavigation, TurnStep};
use openpilot_mapsd::output::{route_live, DEMAND_PATH, PATH as MAP_PATH};
use openpilot_messaging::{
    runtime::SubMaster,
    state::{Options as SubscriberOptions, State},
};
use openpilot_modeld::navigation::{Maneuver, NavigationInputTracker, NAVIGATION_LEN};
use openpilot_params::Params;
use std::{path::Path, time::Duration};

/// `NavModelCommand`: 1 (the default, as carrot keeps it) sends the next
/// maneuver, a fresh 0 m arrival held briefly (`NavigationInputTracker`); 2
/// the NOO input v0 (`crate::noo`, only for models trained on it); 0 leaves
/// the command half zero and only the map (mapsd) carries the route.
/// Replays of 117 held-out drives: N16 reads the 47 floats as noise (each
/// command moves the plan 1-3 deg, left and right alike), and nav turns at 4 s
/// went 3.92 -> 3.60 m with desire and 4.11 -> 3.81 m without once zeroed.
const COMMAND_PARAM: &str = "NavModelCommand";

/// The stored `NavModelCommand`: none reads as 1 (carrot always gives the
/// command input), anything but 1 or 2 as 0.
fn command_mode(stored: Option<&[u8]>) -> i64 {
    stored.map_or(1, |value| {
        String::from_utf8_lossy(value)
            .trim()
            .parse()
            .ok()
            .filter(|mode| (1..=2).contains(mode))
            .unwrap_or(0)
    })
}

#[derive(Default)]
pub struct NavigationInput {
    subscriber: Option<SubMaster>,
    demand_at: f64,
    params: Option<Params>,
    mode: i64,
    tracker: NavigationInputTracker,
    /// The map's route when the tracker last ran (carrot: navRoute's id).
    route: Option<u64>,
    /// When the instruction behind the last maneuver command was received.
    received_at: Option<f64>,
}

impl NavigationInput {
    fn read_mode(&mut self) -> i64 {
        if self.params.is_none() {
            self.params = Params::for_runtime().ok();
        }
        let stored = self
            .params
            .as_ref()
            .and_then(|params| params.get(COMMAND_PARAM).ok().flatten());
        command_mode(stored.as_deref())
    }

    /// The `NavModelCommand` last read (0 before the first navigation frame).
    pub fn mode(&self) -> i64 {
        self.mode
    }

    /// When the instruction behind the last maneuver command was received;
    /// None without one.
    pub fn received_at(&self) -> Option<f64> {
        self.received_at
    }
}

impl NavigationInput {
    /// Zeros unless `wanted` and a fresh (< 2 s) valid instruction exists;
    /// with `NavModelCommand` 2 the NOO vector `noo` gives it instead.
    /// `commands`: the graph only knows maneuver commands, as carrot's do.
    pub fn update(
        &mut self,
        wanted: bool,
        speed: f64,
        commands: bool,
        noo: impl FnOnce() -> [f32; NAVIGATION_LEN],
    ) -> Result<[f32; NAVIGATION_LEN], Error> {
        self.received_at = None;
        if !wanted {
            self.subscriber = None;
            self.tracker.reset();
            return Ok([0.; NAVIGATION_LEN]);
        }
        let now = crate::clock::monotonic();
        if now - self.demand_at >= 1. {
            self.demand_at = now;
            let _ = std::fs::write(DEMAND_PATH, b"1");
            self.mode = self.read_mode();
        }
        let mode = if commands { 1 } else { self.mode };
        if mode == 2 {
            self.subscriber = None;
            self.tracker.reset();
            return Ok(noo());
        }
        if mode != 1 {
            self.subscriber = None;
            self.tracker.reset();
            return Ok([0.; NAVIGATION_LEN]);
        }
        let subscriber = match &mut self.subscriber {
            Some(subscriber) => subscriber,
            None => self.subscriber.insert(SubMaster::for_runtime(
                &["navInstructionCarrot"],
                SubscriberOptions::default(),
            )?),
        };
        subscriber.update(Duration::ZERO)?;
        let topic = subscriber.state.topic("navInstructionCarrot")?;
        // The update stamps a message later than the clock read above.
        let now = now.max(topic.receive_time);
        let age = now - topic.receive_time;
        if !topic.seen || !topic.valid || !(0. ..2.).contains(&age) {
            self.tracker.reset();
            return Ok([0.; NAVIGATION_LEN]);
        }
        let event::Which::NavInstructionCarrot(instruction) = topic.event()?.which()? else {
            self.tracker.reset();
            return Ok([0.; NAVIGATION_LEN]);
        };
        let maneuvers = instruction?.get_all_maneuvers()?;
        let mut owned = Vec::with_capacity(maneuvers.len() as usize);
        for maneuver in maneuvers.iter() {
            owned.push((
                maneuver.get_distance(),
                maneuver.get_type()?.to_str().unwrap_or("").to_owned(),
                maneuver.get_modifier()?.to_str().unwrap_or("").to_owned(),
            ));
        }
        // Wide turns hold 0 m longer while the model has a fresh map.
        let map = route_live(Path::new(MAP_PATH), (now * 1e9) as u64);
        let (route, map_valid) = map.map_or((None, false), |(id, live)| (Some(id), live));
        let maneuvers: Vec<Maneuver> = owned
            .iter()
            .map(|(distance, kind, modifier)| Maneuver {
                distance: *distance,
                kind,
                modifier,
            })
            .collect();
        let traveled = speed.max(0.) * age;
        self.received_at = Some(now - age);
        Ok(self.track(route, &maneuvers, traveled, now, speed, map_valid))
    }

    /// carrot map_client: a replaced route never inherits a held 0 m turn.
    fn track(
        &mut self,
        route: Option<u64>,
        maneuvers: &[Maneuver<'_>],
        traveled: f64,
        now: f64,
        speed: f64,
        map_valid: bool,
    ) -> [f32; NAVIGATION_LEN] {
        if route != self.route {
            self.tracker.reset();
            self.route = route;
        }
        self.tracker
            .update(maneuvers, traveled, now, speed, map_valid)
    }
}

/// carrot modeld.py `turn_navigation`: what `TurnSequence` follows. Subscribed only for
/// Springbock NOO v8.
#[derive(Default)]
pub struct TurnGuidance {
    subscriber: Option<SubMaster>,
}

impl TurnGuidance {
    /// `map`: the route whose map this frame's model had.
    pub fn update(&mut self, wanted: bool, map: Option<u64>) -> Option<TurnNavigation> {
        if !wanted {
            self.subscriber = None;
            return None;
        }
        if self.subscriber.is_none() {
            self.subscriber = SubMaster::for_runtime(
                &["navRoute", "navInstructionCarrot"],
                SubscriberOptions::default(),
            )
            .ok();
        }
        let subscriber = self.subscriber.as_mut()?;
        if subscriber.update(Duration::ZERO).is_err() {
            self.subscriber = None;
            return None;
        }
        turns(&subscriber.state, crate::clock::monotonic(), map).unwrap_or(None)
    }
}

fn turns(state: &State, now: f64, map: Option<u64>) -> Result<Option<TurnNavigation>, Error> {
    let (route, instruction) = (
        state.topic("navRoute")?,
        state.topic("navInstructionCarrot")?,
    );
    if !(route.seen && route.valid && (0. ..3.).contains(&(now - route.receive_time)))
        || !(instruction.seen
            && instruction.valid
            && (0. ..0.35).contains(&(now - instruction.receive_time)))
    {
        return Ok(None);
    }
    let (event::NavRoute(route), event::NavInstructionCarrot(instruction)) =
        (route.event()?.which()?, instruction.event()?.which()?)
    else {
        return Ok(None);
    };
    let route = route?;
    if route.get_coordinates()?.len() < 2 {
        return Ok(None);
    }
    let route = route.get_carrot_route_id();
    let mut steps = Vec::new();
    // The sequence looks at the current maneuver and the one after it.
    for maneuver in instruction?.get_all_maneuvers()?.iter().take(2) {
        steps.push(TurnStep {
            side: match (
                maneuver.get_type()?.to_str(),
                maneuver.get_modifier()?.to_str(),
            ) {
                (Ok("turn"), Ok("left")) => 1,
                (Ok("turn"), Ok("right")) => 2,
                _ => 0,
            },
            distance: f64::from(maneuver.get_distance()),
        });
    }
    Ok(Some(TurnNavigation {
        route,
        steps,
        map_valid: map == Some(route),
        driver: false,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    // test_tesla_turn_journey.py test_modeld_passes_validated_pose_and_hold_permission...
    #[test]
    fn the_turns_need_a_current_route_and_instruction() {
        let names = ["navRoute", "navInstructionCarrot"];
        let state = |points: u32, valid: bool| {
            let mut state = State::new(&names, SubscriberOptions::default()).unwrap();
            let mut message = capnp::message::Builder::new_default();
            let mut event = message.init_root::<event::Builder<'_>>();
            event.set_valid(true);
            let mut route = event.init_nav_route();
            route.set_carrot_route_id(12);
            route.init_coordinates(points);
            let route = capnp::serialize::write_message_to_words(&message);
            let mut message = capnp::message::Builder::new_default();
            let mut event = message.init_root::<event::Builder<'_>>();
            event.set_valid(valid);
            let mut list = event.init_nav_instruction_carrot().init_all_maneuvers(3);
            for (i, (kind, modifier)) in [("turn", "left"), ("fork", "right"), ("turn", "right")]
                .into_iter()
                .enumerate()
            {
                let mut maneuver = list.reborrow().get(i as u32);
                maneuver.set_type(kind);
                maneuver.set_modifier(modifier);
                maneuver.set_distance(20. + i as f32);
            }
            let instruction = capnp::serialize::write_message_to_words(&message);
            state.update(10., &[route, instruction]).unwrap();
            state
        };
        let good = state(2, true);
        let found = turns(&good, 10.1, Some(12)).unwrap().unwrap();
        assert_eq!((found.route, found.map_valid), (12, true));
        let steps: Vec<_> = found.steps.iter().map(|s| (s.side, s.distance)).collect();
        assert_eq!(steps, [(1, 20.), (0, 21.)]);
        for map in [None, Some(11)] {
            assert!(!turns(&good, 10.1, map).unwrap().unwrap().map_valid);
        }
        assert!(turns(&good, 10.4, Some(12)).unwrap().is_none());
        assert!(turns(&state(1, true), 10.1, None).unwrap().is_none());
        assert!(turns(&state(2, false), 10.1, None).unwrap().is_none());
    }

    #[test]
    fn a_missing_command_mode_reads_as_one_and_others_as_zero() {
        assert_eq!(command_mode(None), 1);
        assert_eq!(command_mode(Some(b"0")), 0);
        assert_eq!(command_mode(Some(b"1")), 1);
        assert_eq!(command_mode(Some(b" 2\n")), 2);
        assert_eq!(command_mode(Some(b"3")), 0);
    }

    #[test]
    fn an_instruction_received_after_the_clock_was_read_still_counts() {
        let names = ["navInstructionCarrot"];
        let mut subscriber = SubMaster::detached(&names, SubscriberOptions::default()).unwrap();
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder<'_>>();
        event.set_valid(true);
        let instruction = event.init_nav_instruction_carrot();
        let mut maneuver = instruction.init_all_maneuvers(1).get(0);
        maneuver.set_distance(80.);
        maneuver.set_type("turn");
        maneuver.set_modifier("right");
        let bytes = capnp::serialize::write_message_to_words(&message);
        let received = crate::clock::monotonic() + 0.5;
        subscriber.state.update(received, &[bytes]).unwrap();
        let mut input = NavigationInput {
            subscriber: Some(subscriber),
            demand_at: f64::INFINITY,
            mode: 1,
            ..NavigationInput::default()
        };
        let command = input.update(true, 15., false, || unreachable!()).unwrap();
        assert_ne!(command, [0.; NAVIGATION_LEN]);
    }

    /// carrot test_inputs.py test_route_replacement_cannot_inherit_previous_zero_turn
    #[test]
    fn a_replaced_route_cannot_inherit_the_previous_zero_turn() {
        let right = |distance| {
            [Maneuver {
                distance,
                kind: "turn",
                modifier: "right",
            }]
        };
        for (next, held) in [(Some(123), 1.), (Some(456), 0.), (None, 0.)] {
            let mut input = NavigationInput::default();
            let countdown = input.track(Some(123), &right(3.), 0.08, 10., 8., false);
            assert_eq!(countdown[10], 1.);
            let arrival = input.track(next, &right(0.), 0.08, 10., 8., false);
            assert_eq!(arrival[10], held, "{next:?}");
        }
    }
}
