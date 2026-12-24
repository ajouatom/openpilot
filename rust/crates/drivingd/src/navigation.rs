//! N16 navigation input for eGPU and Jetlink models: carrot's
//! `map_client.MapInput` `navigation` half. Subscribed only while such a
//! graph is connected: navInstructionCarrot is invalid without a route and
//! must not join modeld's ordinary input checks.
use crate::Error;
use openpilot_cereal::log_capnp::{event, nav_instruction};
use openpilot_mapsd::output::{
    changed_image, route_live, DEMAND_PATH, MAP_BYTES, PATH as MAP_PATH,
};
use openpilot_messaging::{
    runtime::SubMaster,
    state::{Options as SubscriberOptions, Topic},
};
use openpilot_modeld::navigation::{
    odin_log_input, Maneuver, NavigationInputTracker, NAVIGATION_LEN,
};
use openpilot_params::Params;
use std::{path::Path, time::Duration};

/// A 47-value input alone says nothing about its encoding. Use the graph's
/// contract when known. Keep the stored setting for other graphs and USB.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CommandSource {
    #[default]
    Disabled,
    Configured,
    N16,
    NooV8,
    Kr47,
}

/// Replays of 117 held-out drives: N16 reads the 47 floats as noise (each
/// command moves the plan 1-3 deg, left and right alike), and nav turns at 4 s
/// went 3.92 -> 3.60 m with desire and 4.11 -> 3.81 m without once zeroed.
const COMMAND_PARAM: &str = "NavModelCommand";
const INSTRUCTION: &str = "navInstructionCarrot";

struct Instruction<'a> {
    data: nav_instruction::Reader<'a>,
    now: f64,
    age: f64,
}

fn arrival_modifier(data: nav_instruction::Reader<'_>) -> Result<Option<&str>, Error> {
    if data.get_maneuver_distance() == 0. && data.get_maneuver_type()?.to_str() == Ok("turn") {
        return Ok(data.get_maneuver_modifier()?.to_str().ok());
    }
    Ok(None)
}

fn read_instruction(slot: &mut Option<SubMaster>) -> Result<Option<Instruction<'_>>, Error> {
    let subscriber = match slot {
        Some(subscriber) => subscriber,
        None => slot.insert(SubMaster::for_runtime(
            &[INSTRUCTION],
            SubscriberOptions::default(),
        )?),
    };
    fresh_instruction(|| {
        subscriber.update(Duration::ZERO)?;
        Ok(subscriber.state.topic(INSTRUCTION)?)
    })
}

fn fresh_instruction<'a>(
    poll: impl FnOnce() -> Result<&'a Topic, Error>,
) -> Result<Option<Instruction<'a>>, Error> {
    let topic = poll()?;
    // SubMaster stamps newly received messages during update. Sampling earlier
    // gives every new instruction a negative age and resets the turn tracker.
    let now = crate::clock::monotonic();
    let age = now - topic.receive_time;
    if !topic.seen || !topic.valid || !(0. ..2.).contains(&age) {
        return Ok(None);
    }
    let event::Which::NavInstructionCarrot(data) = topic.event()?.which()? else {
        return Ok(None);
    };
    Ok(Some(Instruction {
        data: data?,
        now,
        age,
    }))
}

#[derive(Default)]
pub struct NavigationInput {
    subscriber: Option<SubMaster>,
    demand_at: f64,
    params: Option<Params>,
    mode: i64,
    source: CommandSource,
    tracker: NavigationInputTracker,
    /// The map's route when the tracker last ran (carrot: navRoute's id),
    /// and whether the model's map showed it.
    route: Option<u64>,
    map: bool,
}

impl NavigationInput {
    fn read_mode(&mut self) -> i64 {
        if self.params.is_none() {
            self.params = Params::for_runtime().ok();
        }
        self.params
            .as_ref()
            .and_then(|params| params.get(COMMAND_PARAM).ok().flatten())
            .map_or(0, |value| {
                String::from_utf8_lossy(&value)
                    .trim()
                    .parse()
                    .ok()
                    .filter(|mode| (1..=2).contains(mode))
                    .unwrap_or(0)
            })
    }

    /// What `update` just returned, with the route it belongs to.
    pub fn route(&self, command: &[f32; NAVIGATION_LEN]) -> openpilot_parallax::noo::Route {
        let id = self.route.unwrap_or_default();
        openpilot_parallax::noo::Route::read(command, id, self.map)
    }

    /// Effective encoding for this frame, including automatic selections.
    pub fn mode(&self) -> i64 {
        self.mode
    }

    fn update_mode(&mut self, source: CommandSource, refresh: bool) {
        let switched = self.source != source;
        if switched {
            self.tracker.reset();
            self.route = None;
            self.subscriber = None;
            self.source = source;
        }
        if switched || refresh {
            self.mode = match source {
                CommandSource::Disabled | CommandSource::N16 => 0,
                CommandSource::NooV8 => 1,
                CommandSource::Kr47 => 2,
                CommandSource::Configured => self.read_mode(),
            };
        }
    }

    /// Select the input before sampling navigation or writing the 5 Hz log.
    /// The command can change on any frame, including during the 1 s poll period.
    pub fn select(&mut self, source: CommandSource) {
        self.map = false;
        let now = crate::clock::monotonic();
        let refresh = source != CommandSource::Disabled && now - self.demand_at >= 1.;
        if refresh {
            self.demand_at = now;
            let _ = std::fs::write(DEMAND_PATH, b"1");
        }
        self.update_mode(source, refresh);
    }

    /// Build the selected command. KR47 adds accepted history after this step.
    pub fn update(
        &mut self,
        speed: f64,
        noo: impl FnOnce() -> [f32; NAVIGATION_LEN],
    ) -> Result<[f32; NAVIGATION_LEN], Error> {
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
        let instruction = read_instruction(&mut self.subscriber)?;
        // Use one map snapshot for the command, local readout and Jetson.
        // A live map can still be sent when there is no turn instruction.
        let map = route_live(
            Path::new(MAP_PATH),
            (crate::clock::monotonic() * 1e9) as u64,
        );
        let (route, live) = map.map_or((None, false), |(id, live)| (Some(id), live));
        self.map = live;
        if route != self.route {
            self.tracker.reset();
            self.route = route;
        }
        let Some(Instruction { data, now, age }) = instruction else {
            self.tracker.reset();
            return Ok([0.; NAVIGATION_LEN]);
        };
        let maneuvers = data.get_all_maneuvers()?;
        let mut owned = Vec::with_capacity(maneuvers.len() as usize);
        for maneuver in maneuvers.iter() {
            owned.push((
                maneuver.get_distance(),
                maneuver.get_type()?.to_str().unwrap_or("").to_owned(),
                maneuver.get_modifier()?.to_str().unwrap_or("").to_owned(),
            ));
        }
        let maneuvers: Vec<Maneuver> = owned
            .iter()
            .map(|(distance, kind, modifier)| Maneuver {
                distance: *distance,
                kind,
                modifier,
            })
            .collect();
        Ok(self.tracker.update_with_arrival(
            &maneuvers,
            arrival_modifier(data)?,
            speed.max(0.) * age,
            now,
            speed,
            self.map,
        ))
    }
}

/// K-model Nav's route: mapsd's map and the next maneuver, for the internal
/// model only (carrot-wip 683732e11). Without a fresh map or instruction both
/// are zeros, never the last ones. `NavModelCommand` is N16's and not read.
pub struct RouteInput {
    subscriber: Option<SubMaster>,
    demand_at: f64,
    map: Vec<u8>,
    render: Option<u64>,
    /// The map has not been written to the model yet.
    changed: bool,
    pub command: [f32; NAVIGATION_LEN],
}

impl Default for RouteInput {
    fn default() -> Self {
        Self {
            subscriber: None,
            demand_at: 0.,
            map: vec![0; MAP_BYTES],
            render: Some(0),
            changed: true,
            command: [0.; NAVIGATION_LEN],
        }
    }
}

impl RouteInput {
    /// `wanted`: the internal model drives, so mapsd should draw for it.
    pub fn update(&mut self, wanted: bool) {
        if !wanted {
            self.subscriber = None;
            self.clear();
            return;
        }
        let now = crate::clock::monotonic();
        if now - self.demand_at >= 1. {
            self.demand_at = now;
            let _ = std::fs::write(DEMAND_PATH, b"1");
        }
        let Ok(Some((command, now))) = self.instruction() else {
            self.clear();
            return;
        };
        if let Some(map) = changed_image(&mut self.render, (now * 1e9) as u64) {
            self.map = map;
            self.changed = true;
        }
        self.command = if self.live() {
            command
        } else {
            [0.; NAVIGATION_LEN]
        };
    }

    /// A route map reaches the model (`changed_image` leaves stamp 0 for none).
    #[must_use]
    pub fn live(&self) -> bool {
        self.render != Some(0)
    }

    /// The map when the model does not have it yet.
    pub fn take_map(&mut self) -> Option<&[u8]> {
        std::mem::take(&mut self.changed).then_some(&self.map[..])
    }

    /// The model's buffers were cleared: hand the map over again.
    pub fn resend(&mut self) {
        self.changed = true;
    }

    fn clear(&mut self) {
        if self.live() {
            self.map.fill(0);
            self.changed = true;
        }
        self.render = Some(0);
        self.command = [0.; NAVIGATION_LEN];
    }

    fn instruction(&mut self) -> Result<Option<([f32; NAVIGATION_LEN], f64)>, Error> {
        let Some(Instruction { data, now, .. }) = read_instruction(&mut self.subscriber)? else {
            return Ok(None);
        };
        let command = odin_log_input(
            data.get_maneuver_type()?.to_str().unwrap_or(""),
            data.get_maneuver_modifier()?.to_str().unwrap_or(""),
            data.get_maneuver_distance(),
        );
        Ok(Some((command, now)))
    }
}

#[cfg(test)]
mod tests {
    use super::{
        event, fresh_instruction, CommandSource, Error, RouteInput, SubscriberOptions, INSTRUCTION,
        NAVIGATION_LEN,
    };
    use openpilot_messaging::state::State;

    #[test]
    fn a_turn_received_during_each_poll_is_fresh_on_that_frame() -> Result<(), Error> {
        let mut state = State::new(&[INSTRUCTION], SubscriberOptions::default())?;
        for distance in [30., 15., 0.] {
            let mut msg = capnp::message::Builder::new_default();
            let mut root = msg.init_root::<event::Builder>();
            root.set_valid(true);
            let mut nav = root.init_nav_instruction_carrot();
            nav.set_maneuver_type("turn");
            nav.set_maneuver_modifier("left");
            nav.set_maneuver_distance(distance);
            let bytes = capnp::serialize::write_message_to_words(&msg);
            let turn = fresh_instruction(|| {
                state.update_with_clock(&[bytes], crate::clock::monotonic)?;
                Ok(state.topic(INSTRUCTION)?)
            })?
            .expect("newly received turn");
            assert_eq!(turn.data.get_maneuver_distance(), distance);
            assert_eq!(
                super::arrival_modifier(turn.data)?,
                (distance == 0.).then_some("left")
            );
        }
        Ok(())
    }

    #[test]
    fn automatic_encodings_switch_immediately_and_keep_the_saved_mode() {
        use CommandSource::*;
        let root = tempfile::tempdir().unwrap();
        let params = super::Params::open(root.path(), "d").unwrap();
        let mut input = super::NavigationInput {
            params: Some(params),
            ..Default::default()
        };
        for stored in [0, 1, 2] {
            input
                .params
                .as_ref()
                .unwrap()
                .put(super::COMMAND_PARAM, stored.to_string().as_bytes())
                .unwrap();
            for (source, expected) in [
                (Kr47, 2),
                (NooV8, 1),
                (N16, 0),
                (Configured, stored),
                (Kr47, 2),
                (Disabled, 0),
                (Configured, stored),
            ] {
                for refresh in [false, true] {
                    input.update_mode(source, refresh);
                    assert_eq!(input.mode(), expected);
                }
            }
        }
    }

    #[test]
    fn kr47_uses_the_current_noo_input_then_n16_clears_it() -> Result<(), Error> {
        let mut input = super::NavigationInput::default();
        let mut v = [0.; NAVIGATION_LEN];
        v[17] = 1.;
        v[45] = 1.;
        v[46] = 1.;
        input.update_mode(CommandSource::Kr47, false);
        assert_eq!(input.update(8., || v)?, v);
        input.update_mode(CommandSource::N16, false);
        assert_eq!(input.update(8., || unreachable!())?, [0.; NAVIGATION_LEN]);
        Ok(())
    }

    #[test]
    fn a_live_map_can_have_no_turn_and_is_not_reused_when_disabled() -> Result<(), Error> {
        let mut input = super::NavigationInput {
            route: Some(42),
            map: true,
            ..Default::default()
        };
        let route = input.route(&[0.; NAVIGATION_LEN]);
        assert!(route.map && route.id == 42 && route.active().is_none());
        input.select(CommandSource::Disabled);
        let command = input.update(5., || unreachable!())?;
        assert!(!input.route(&command).map);
        Ok(())
    }

    #[test]
    fn stale_future_and_invalid_instructions_are_still_rejected() -> Result<(), Error> {
        for (offset, valid) in [(-2., true), (10., true), (0., false)] {
            let mut state = State::new(&[INSTRUCTION], SubscriberOptions::default())?;
            let mut msg = capnp::message::Builder::new_default();
            let mut root = msg.init_root::<event::Builder>();
            root.set_valid(valid);
            root.init_nav_instruction_carrot();
            let bytes = capnp::serialize::write_message_to_words(&msg);
            state.update(crate::clock::monotonic() + offset, &[bytes])?;
            assert!(fresh_instruction(|| Ok(state.topic(INSTRUCTION)?))?.is_none());
        }
        Ok(())
    }

    #[test]
    fn a_lost_route_blanks_the_map_once_and_a_reset_hands_it_over_again() {
        let mut route = RouteInput::default();
        assert!(!route.live());
        assert!(route
            .take_map()
            .is_some_and(|map| map.iter().all(|&v| v == 0)));
        assert!(route.take_map().is_none());
        // As after a fresh render.
        (route.render, route.command[15]) = (Some(7), 1.);
        route.map.fill(255);
        assert!(route.live());
        route.clear();
        assert!(!route.live());
        assert_eq!(route.command, [0.; NAVIGATION_LEN]);
        assert!(route
            .take_map()
            .is_some_and(|map| map.iter().all(|&v| v == 0)));
        route.clear();
        assert!(route.take_map().is_none());
        route.resend();
        assert!(route.take_map().is_some());
    }
}
