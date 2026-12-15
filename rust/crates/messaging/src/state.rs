use crate::{
    frequency::{self, FrequencyTracker},
    services::{self, Service},
};
use capnp::{
    dynamic_value,
    message::{self, ReaderOptions},
    serialize::{self, OwnedSegments},
};
use openpilot_cereal::log_capnp::event;
use serde::{Deserialize, Serialize};
use std::{
    collections::{HashMap, HashSet},
    io::Cursor,
};

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("invalid subscription configuration: {0}")]
    Configuration(&'static str),
    #[error("unknown service: {0}")]
    UnknownService(String),
    #[error("invalid cereal event: {0}")]
    Cereal(#[from] capnp::Error),
    #[error("invalid schema service name: {0}")]
    Utf8(#[from] std::str::Utf8Error),
    #[error(transparent)]
    Frequency(#[from] frequency::Error),
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Poll {
    #[default]
    All,
    One(String),
    Many(Vec<String>),
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct Options {
    pub poll: Poll,
    pub frequency: Option<f64>,
    pub ignore_alive: Vec<String>,
    pub ignore_frequency: Vec<String>,
    pub ignore_valid: Vec<String>,
    pub simulation: bool,
}

#[derive(Serialize)]
pub struct Topic {
    pub service: &'static Service,
    pub seen: bool,
    pub updated: bool,
    pub receive_time: f64,
    pub receive_frame: i64,
    pub log_mono_time: u64,
    pub alive: bool,
    pub frequency_ok: bool,
    pub valid: bool,
    pub tracker: FrequencyTracker,
    pub polled: bool,
    #[serde(skip)]
    message: message::Reader<OwnedSegments>,
    #[serde(skip)]
    raw: Vec<u8>,
    #[serde(skip)]
    ignore_alive: bool,
    #[serde(skip)]
    ignore_frequency: bool,
    #[serde(skip)]
    ignore_valid: bool,
}

impl Topic {
    pub fn ignores_alive(&self) -> bool {
        self.ignore_alive
    }

    pub fn ignores_valid(&self) -> bool {
        self.ignore_valid
    }

    pub fn ignores_frequency(&self) -> bool {
        self.ignore_frequency || self.ignore_alive
    }

    pub fn event(&self) -> Result<event::Reader<'_>, Error> {
        Ok(self.message.get_root()?)
    }

    pub fn raw_bytes(&self) -> &[u8] {
        &self.raw
    }

    pub fn data(&self) -> Result<dynamic_value::Reader<'_>, Error> {
        let dynamic_value::Reader::Struct(event) = self.event()?.into() else {
            return Err(Error::Configuration("Event schema must be a struct"));
        };
        Ok(event.get_named(self.service.name)?)
    }

    /// On-demand topics stay alive between messages, even if the publisher exits.
    pub fn fresh(&self, now: f64, max_age: f64) -> bool {
        self.seen
            && self.alive
            && self.valid
            && (0. ..=max_age).contains(&(now - self.receive_time))
    }

    pub fn checks_frequency(&self) -> bool {
        self.service.frequency > 0.99 && !self.ignore_frequency && !self.ignore_alive
    }
}

/// One service of a mirrored remote SubMaster (see [`State::mirror`]).
pub struct Mirror<'a> {
    pub name: &'a str,
    /// Serialized Event, only when it changed since the last mirror.
    pub event: Option<&'a [u8]>,
    pub valid: bool,
    pub alive: bool,
    pub receive_time: f64,
    pub log_mono_time: u64,
}

pub struct State {
    frame: i64,
    pub update_frequency: f64,
    topics: Vec<Topic>,
    pending: Vec<(message::Reader<OwnedSegments>, Vec<u8>)>,
    indices: HashMap<&'static str, usize>,
    simulation: bool,
    ignore_alive: Vec<String>,
    ignore_frequency: Vec<String>,
    ignore_valid: Vec<String>,
}

impl State {
    pub fn new(names: &[&str], options: Options) -> Result<Self, Error> {
        if names.is_empty() {
            return Err(Error::Configuration("at least one service is required"));
        }
        let unique: HashSet<_> = names.iter().copied().collect();
        if unique.len() != names.len() {
            return Err(Error::Configuration("duplicate service"));
        }
        if options.frequency.is_some() && !matches!(options.poll, Poll::All) {
            return Err(Error::Configuration(
                "frequency cannot override explicit poll services",
            ));
        }
        let services: Vec<_> = names
            .iter()
            .map(|name| {
                services::lookup(name).ok_or_else(|| Error::UnknownService((*name).to_owned()))
            })
            .collect::<Result<_, _>>()?;
        let polled: HashSet<&str> = match &options.poll {
            Poll::All => unique.clone(),
            Poll::One(name) => [name.as_str()].into(),
            Poll::Many(names) => names.iter().map(String::as_str).collect(),
        };
        if polled.is_empty() || !polled.is_subset(&unique) {
            return Err(Error::Configuration(
                "poll services must be subscribed and nonempty",
            ));
        }
        let multiple = matches!(options.poll, Poll::Many(_)) && polled.len() > 1;
        let max_poll = services
            .iter()
            .filter(|service| polled.contains(service.name))
            .map(|service| service.frequency)
            .fold(0.0, f64::max);
        let update_frequency = match options.frequency {
            Some(frequency) => frequency,
            None if matches!(options.poll, Poll::Many(_)) => services
                .iter()
                .filter(|service| polled.contains(service.name))
                .map(|service| service.frequency)
                .sum(),
            None => max_poll,
        };
        let mut topics = Vec::with_capacity(services.len());
        let mut indices = HashMap::with_capacity(services.len());
        for service in services {
            let on_demand = service.frequency <= 1e-5;
            let is_polled = polled.contains(service.name);
            indices.insert(service.name, topics.len());
            topics.push(Topic {
                service,
                seen: false,
                updated: false,
                receive_time: 0.0,
                receive_frame: 0,
                log_mono_time: 0,
                alive: on_demand,
                frequency_ok: on_demand,
                valid: on_demand,
                tracker: FrequencyTracker::new(
                    service.frequency,
                    update_frequency,
                    !matches!(options.poll, Poll::All) && is_polled,
                    (multiple && !is_polled).then_some(max_poll),
                    service.frequency_range,
                )?,
                polled: is_polled,
                message: default_message(service.name)?,
                raw: Vec::new(),
                ignore_alive: options.ignore_alive.iter().any(|name| name == service.name),
                ignore_frequency: options
                    .ignore_frequency
                    .iter()
                    .any(|name| name == service.name),
                ignore_valid: options.ignore_valid.iter().any(|name| name == service.name),
            });
        }
        Ok(Self {
            frame: -1,
            update_frequency,
            topics,
            pending: Vec::with_capacity(names.len()),
            indices,
            simulation: options.simulation,
            ignore_alive: options.ignore_alive,
            ignore_frequency: options.ignore_frequency,
            ignore_valid: options.ignore_valid,
        })
    }

    pub fn append_ignore_alive_valid(&mut self, name: &str) -> Result<(), Error> {
        let index = *self
            .indices
            .get(name)
            .ok_or_else(|| Error::UnknownService(name.to_owned()))?;
        self.topics[index].ignore_alive = true;
        self.topics[index].ignore_valid = true;
        self.ignore_alive.push(name.to_owned());
        self.ignore_valid.push(name.to_owned());
        Ok(())
    }

    /// SelfdriveD supplies one Python list as all three ignore arguments. Appending
    /// through alive and valid aliases adds two entries to each shared list.
    pub fn append_shared_ignore_alive_valid(&mut self, name: &str) -> Result<(), Error> {
        let index = *self
            .indices
            .get(name)
            .ok_or_else(|| Error::UnknownService(name.to_owned()))?;
        self.topics[index].ignore_alive = true;
        self.topics[index].ignore_valid = true;
        self.topics[index].ignore_frequency = true;
        for names in [
            &mut self.ignore_alive,
            &mut self.ignore_valid,
            &mut self.ignore_frequency,
        ] {
            names.extend([name.to_owned(), name.to_owned()]);
        }
        Ok(())
    }

    pub fn ignore_alive(&self) -> &[String] {
        &self.ignore_alive
    }
    pub fn ignore_frequency(&self) -> &[String] {
        &self.ignore_frequency
    }
    pub fn ignore_valid(&self) -> &[String] {
        &self.ignore_valid
    }

    pub fn frame(&self) -> i64 {
        self.frame
    }
    pub fn topics(&self) -> &[Topic] {
        &self.topics
    }

    pub fn topic(&self, name: &str) -> Result<&Topic, Error> {
        self.indices
            .get(name)
            .map(|&index| &self.topics[index])
            .ok_or_else(|| Error::UnknownService(name.to_owned()))
    }

    pub fn update(&mut self, now: f64, messages: &[Vec<u8>]) -> Result<(), Error> {
        self.update_with_clock(messages, || now)
    }

    pub fn update_with_clock(
        &mut self,
        messages: &[Vec<u8>],
        clock: impl FnOnce() -> f64,
    ) -> Result<(), Error> {
        self.update_slices(messages.iter().map(Vec::as_slice), clock)
    }

    pub(crate) fn update_slices<'a>(
        &mut self,
        messages: impl Iterator<Item = &'a [u8]>,
        clock: impl FnOnce() -> f64,
    ) -> Result<(), Error> {
        // Decode the entire batch before sampling the clock. Keep only the
        // vector capacity between frames, including after a short packet.
        for bytes in messages {
            let reader = read_message(bytes).inspect_err(|_| self.pending.clear())?;
            let keep_raw = matches!(
                reader
                    .get_root::<event::Reader<'_>>()
                    .ok()
                    .and_then(|event| event.which().ok()),
                Some(event::CcncMap(_) | event::CcncVision(_) | event::LiveTracks(_))
            );
            let raw = if keep_raw { bytes.to_vec() } else { Vec::new() };
            self.pending.push((reader, raw));
        }
        let messages = self.pending.drain(..);
        let now = clock();
        self.frame = self.frame.saturating_add(1);
        for topic in &mut self.topics {
            topic.updated = false;
        }
        for (message, raw) in messages {
            let event: event::Reader<'_> = message.get_root()?;
            let dynamic_value::Reader::Struct(dynamic) = event.into() else {
                return Err(Error::Configuration("Event schema must be a struct"));
            };
            let field = dynamic
                .which()?
                .ok_or(Error::Configuration("missing Event service"))?;
            let name = field.get_proto().get_name()?.to_str()?;
            let index = *self
                .indices
                .get(name)
                .ok_or_else(|| Error::UnknownService(name.to_owned()))?;
            let topic = &mut self.topics[index];
            topic.seen = true;
            topic.updated = true;
            topic.tracker.record(now);
            topic.receive_time = now;
            topic.receive_frame = self.frame;
            topic.log_mono_time = event.get_log_mono_time();
            topic.valid = event.get_valid();
            topic.message = message;
            topic.raw = raw;
        }
        for topic in &mut self.topics {
            if topic.service.frequency > 1e-5 {
                topic.alive = now - topic.receive_time < 10.0 / topic.service.frequency
                    || (topic.seen && self.simulation);
                topic.frequency_ok = topic.tracker.valid()? || self.simulation;
            }
        }
        Ok(())
    }

    /// Apply a SubMaster that runs on another device (the Jetlink HUD
    /// snapshot): its alive/valid verdicts and receive times are kept as sent,
    /// already shifted into this process's monotonic clock. A service without
    /// `event` keeps its last message and is not marked updated.
    pub fn mirror(&mut self, entries: &[Mirror<'_>]) -> Result<(), Error> {
        let mut messages = Vec::with_capacity(entries.len());
        for entry in entries {
            let index = *self
                .indices
                .get(entry.name)
                .ok_or_else(|| Error::UnknownService(entry.name.to_owned()))?;
            let message = match entry.event {
                Some(bytes) => {
                    let message = read_message(bytes)?;
                    let event: event::Reader<'_> = message.get_root()?;
                    let dynamic_value::Reader::Struct(dynamic) = event.into() else {
                        return Err(Error::Configuration("Event schema must be a struct"));
                    };
                    let field = dynamic
                        .which()?
                        .ok_or(Error::Configuration("missing Event service"))?;
                    if field.get_proto().get_name()?.to_str()? != entry.name {
                        return Err(Error::Configuration("mirrored service identity mismatch"));
                    }
                    Some(message)
                }
                None => None,
            };
            messages.push((index, message));
        }
        self.frame = self.frame.saturating_add(1);
        for topic in &mut self.topics {
            topic.updated = false;
        }
        for (entry, (index, message)) in entries.iter().zip(messages) {
            let topic = &mut self.topics[index];
            if let Some(message) = message {
                topic.seen = true;
                topic.updated = true;
                topic.receive_frame = self.frame;
                topic.message = message;
            }
            topic.receive_time = entry.receive_time;
            topic.log_mono_time = entry.log_mono_time;
            topic.valid = entry.valid;
            topic.alive = entry.alive;
            topic.frequency_ok = entry.alive;
        }
        Ok(())
    }

    /// Every service down: the remote snapshot stopped arriving.
    pub fn mirror_lost(&mut self) {
        for topic in &mut self.topics {
            topic.updated = false;
            topic.alive = false;
            topic.valid = false;
            topic.frequency_ok = false;
        }
    }

    fn all_matching(
        &self,
        names: &[&str],
        predicate: impl Fn(&Topic) -> bool,
    ) -> Result<bool, Error> {
        if names.is_empty() {
            return Ok(self.topics.iter().all(predicate));
        }
        for name in names {
            if !predicate(self.topic(name)?) {
                return Ok(false);
            }
        }
        Ok(true)
    }

    pub fn all_alive(&self, names: &[&str]) -> Result<bool, Error> {
        self.all_matching(names, |topic| topic.ignore_alive || topic.alive)
    }
    pub fn all_frequency_ok(&self, names: &[&str]) -> Result<bool, Error> {
        self.all_matching(names, |topic| {
            !topic.checks_frequency() || topic.frequency_ok
        })
    }
    pub fn all_valid(&self, names: &[&str]) -> Result<bool, Error> {
        self.all_matching(names, |topic| topic.ignore_valid || topic.valid)
    }
    pub fn all_checks(&self, names: &[&str]) -> Result<bool, Error> {
        Ok(self.all_alive(names)? && self.all_frequency_ok(names)? && self.all_valid(names)?)
    }
}

fn read_message(bytes: &[u8]) -> Result<message::Reader<OwnedSegments>, Error> {
    let reader = serialize::read_message(
        Cursor::new(bytes),
        ReaderOptions {
            traversal_limit_in_words: Some(bytes.len() / 8),
            nesting_limit: 64,
        },
    )?;
    // Bound segment allocation by received bytes, then preserve unlimited repeated source reads.
    let reader = message::Reader::new(
        reader.into_segments(),
        ReaderOptions {
            traversal_limit_in_words: None,
            nesting_limit: 64,
        },
    );
    reader.get_root::<event::Reader<'_>>()?;
    Ok(reader)
}

fn default_message(name: &str) -> Result<message::Reader<OwnedSegments>, Error> {
    let mut message = message::Builder::new_default();
    let mut root: event::Builder<'_> = message.init_root();
    root.set_valid(false);
    let dynamic_value::Builder::Struct(mut dynamic) = root.into() else {
        return Err(Error::Configuration("Event schema must be a struct"));
    };
    if dynamic.reborrow().init_named(name).is_err() {
        dynamic.initn_named(name, 0)?;
    }
    read_message(&serialize::write_message_to_words(&message))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn car(stamp: u64) -> Vec<u8> {
        let mut message = message::Builder::new_default();
        let mut root = message.init_root::<event::Builder>();
        root.set_valid(true);
        root.set_log_mono_time(stamp);
        let _ = root.init_car_state();
        serialize::write_message_to_words(&message)
    }

    #[test]
    fn update_slices_keeps_the_original_bytes_for_hud_topics() -> Result<(), Error> {
        let mut state = State::new(
            &["ccncMap", "ccncVision", "liveTracks", "nooAux", "carState"],
            Options::default(),
        )?;
        let mut message = message::Builder::new_default();
        let mut root = message.init_root::<event::Builder>();
        root.set_valid(true);
        let _ = root.init_live_tracks();
        let tracks = serialize::write_message_to_words(&message);
        let mut map = message::Builder::new_default();
        map.init_root::<event::Builder>().init_ccnc_map();
        let map = serialize::write_message_to_words(&map);
        let mut vision = message::Builder::new_default();
        vision.init_root::<event::Builder>().init_ccnc_vision();
        let vision = serialize::write_message_to_words(&vision);
        let mut noo = message::Builder::new_default();
        noo.init_root::<event::Builder>().init_noo_aux();
        let noo = serialize::write_message_to_words(&noo);
        let car = car(10);
        let packets = [&map[..], &vision[..], &tracks[..], &noo[..], &car[..]];
        state.update_slices(packets.into_iter(), || 1.)?;
        assert_eq!(state.topic("ccncMap")?.raw_bytes(), map);
        assert_eq!(state.topic("ccncVision")?.raw_bytes(), vision);
        assert_eq!(state.topic("liveTracks")?.raw_bytes(), tracks);
        assert!(state.topic("nooAux")?.raw_bytes().is_empty());
        assert!(state.topic("carState")?.raw_bytes().is_empty());
        Ok(())
    }

    #[test]
    fn partial_batch_is_discarded_before_reusing_the_reader_list() -> Result<(), Error> {
        let mut state = State::new(&["carState", "radarState"], Options::default())?;
        state.update(1., &[car(10)])?;
        let storage = state.pending.as_ptr();
        assert!(state
            .update_with_clock(&[car(20), Vec::new()], || panic!("incomplete batch"))
            .is_err());
        assert_eq!(state.frame(), 0);
        assert_eq!(state.topic("carState")?.log_mono_time, 10);
        assert!(state.pending.is_empty());
        state.update(1.01, &[])?;
        assert!(!state.topic("carState")?.updated);
        let next = car(30);
        state.update_slices(std::iter::once(next.as_slice()), || 1.02)?;
        let topic = state.topic("carState")?;
        assert!(topic.updated && topic.valid);
        assert_eq!(topic.log_mono_time, 30);
        assert_eq!(topic.receive_time, 1.02);
        assert_eq!(state.pending.as_ptr(), storage);
        assert!(state.pending.is_empty());
        Ok(())
    }
}
