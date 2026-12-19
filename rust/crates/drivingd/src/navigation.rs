//! N16 navigation input for eGPU and Jetlink models: carrot's
//! `map_client.MapInput` `navigation` half. Subscribed only while such a
//! graph is connected: navInstructionCarrot is invalid without a route and
//! must not join modeld's ordinary input checks.
use crate::Error;
use openpilot_cereal::log_capnp::event;
use openpilot_mapsd::output::{route_live, DEMAND_PATH, PATH as MAP_PATH};
use openpilot_messaging::{runtime::SubMaster, state::Options as SubscriberOptions};
use openpilot_modeld::navigation::{Maneuver, NavigationInputTracker, NAVIGATION_LEN};
use openpilot_params::Params;
use std::{path::Path, time::Duration};

/// `NavModelCommand`: 1 sends the next maneuver as carrot always does, a
/// fresh 0 m arrival held briefly (`NavigationInputTracker`); 2 the NOO input
/// v0 (`crate::noo`, only for models trained on it); 0 (md's default, from the
/// N16 replay evaluation) leaves the command half zero and only the map
/// (mapsd) carries the route.
/// Replays of 117 held-out drives: N16 reads the 47 floats as noise (each
/// command moves the plan 1-3 deg, left and right alike), and nav turns at 4 s
/// went 3.92 -> 3.60 m with desire and 4.11 -> 3.81 m without once zeroed.
const COMMAND_PARAM: &str = "NavModelCommand";

#[derive(Default)]
pub struct NavigationInput {
    subscriber: Option<SubMaster>,
    demand_at: f64,
    params: Option<Params>,
    mode: i64,
    tracker: NavigationInputTracker,
    /// The map's route when the tracker last ran (carrot: navRoute's id).
    route: Option<u64>,
}

impl NavigationInput {
    fn read_mode(&mut self) -> i64 {
        if self.params.is_none() {
            self.params = Params::for_runtime().ok();
        }
        self.params
            .as_ref()
            .and_then(|params| params.get(COMMAND_PARAM).ok().flatten())
            .map_or(1, |value| {
                String::from_utf8_lossy(&value)
                    .trim()
                    .parse()
                    .ok()
                    .filter(|mode| (1..=2).contains(mode))
                    .unwrap_or(0)
            })
    }

    /// The `NavModelCommand` last read (0 before the first navigation frame).
    pub fn mode(&self) -> i64 {
        self.mode
    }
}

impl NavigationInput {
    /// Zeros unless `wanted` and a fresh (< 2 s) valid instruction exists;
    /// with `NavModelCommand` 2 the NOO vector `noo` gives it instead.
    pub fn update(
        &mut self,
        wanted: bool,
        speed: f64,
        noo: impl FnOnce() -> [f32; NAVIGATION_LEN],
    ) -> Result<[f32; NAVIGATION_LEN], Error> {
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
        if self.mode == 2 {
            self.subscriber = None;
            self.tracker.reset();
            return Ok(noo());
        }
        if self.mode != 1 {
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
        // carrot map_client: a replaced route never inherits a held 0 m turn,
        // and wide turns hold 0 m longer while the model has a fresh map.
        let map = route_live(Path::new(MAP_PATH), (now * 1e9) as u64);
        let (route, map_valid) = map.map_or((None, false), |(id, live)| (Some(id), live));
        if route != self.route {
            self.tracker.reset();
            self.route = route;
        }
        let maneuvers: Vec<Maneuver> = owned
            .iter()
            .map(|(distance, kind, modifier)| Maneuver {
                distance: *distance,
                kind,
                modifier,
            })
            .collect();
        Ok(self
            .tracker
            .update(&maneuvers, speed.max(0.) * age, now, speed, map_valid))
    }
}
