use crate::{
    services,
    state::{self, Options, State},
};
use openpilot_msgq::{MultiSubscriber, Publisher, Subscription};
use std::{
    collections::HashMap,
    thread,
    time::{Duration, Instant},
};

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error(transparent)]
    State(#[from] state::Error),
    #[error(transparent)]
    Transport(#[from] openpilot_msgq::Error),
}

pub struct SubMaster {
    pub state: State,
    /// `None`: fed through [`State::mirror`], no local transport.
    subscriptions: Option<MultiSubscriber>,
    ready_indices: Vec<usize>,
    packets: Vec<Vec<u8>>,
}

// Packet storage belongs to a subscription, independent of poll order.
// receive_one_into clears empty queues. Unpolled slots may still hold old data.
fn received<'a>(ready: &'a [usize], packets: &'a [Vec<u8>]) -> impl Iterator<Item = &'a [u8]> {
    ready
        .iter()
        .map(move |&index| packets[index].as_slice())
        .filter(|bytes| !bytes.is_empty())
}

impl SubMaster {
    pub fn for_runtime(names: &[&str], mut options: Options) -> Result<Self, Error> {
        let value = match std::env::var("SIMULATION") {
            Ok(value) => value,
            Err(std::env::VarError::NotPresent) => "0".to_owned(),
            Err(std::env::VarError::NotUnicode(_)) => {
                return Err(state::Error::Configuration("invalid SIMULATION value").into())
            }
        };
        options.simulation = value
            .trim()
            .parse::<i64>()
            .map_err(|_| state::Error::Configuration("SIMULATION must be an integer"))?
            != 0;
        Self::open(names, options, false)
    }

    pub fn isolated(names: &[&str], options: Options) -> Result<Self, Error> {
        Self::open(names, options, true)
    }

    /// State only, for services mirrored from another device.
    pub fn detached(names: &[&str], options: Options) -> Result<Self, Error> {
        Ok(Self {
            state: State::new(names, options)?,
            subscriptions: None,
            ready_indices: Vec::new(),
            packets: Vec::new(),
        })
    }

    fn open(names: &[&str], options: Options, isolated: bool) -> Result<Self, Error> {
        let state = State::new(names, options)?;
        let specifications: Vec<_> = state
            .topics()
            .iter()
            .map(|topic| Subscription {
                endpoint: topic.service.name,
                capacity: topic.service.queue_size,
                polled: topic.polled,
            })
            .collect();
        let subscriptions = if isolated {
            MultiSubscriber::new(&specifications)?
        } else {
            MultiSubscriber::for_runtime(&specifications)?
        };
        Ok(Self {
            state,
            subscriptions: Some(subscriptions),
            ready_indices: Vec::with_capacity(names.len()),
            packets: vec![Vec::new(); names.len()],
        })
    }

    /// Read just one startup service without polling the others or advancing frame state.
    pub fn receive_initial(&mut self, name: &str) -> Result<Option<Vec<u8>>, Error> {
        let index = self
            .state
            .topics()
            .iter()
            .position(|topic| topic.service.name == name)
            .ok_or_else(|| state::Error::UnknownService(name.to_owned()))?;
        let subscriptions = self
            .subscriptions
            .as_mut()
            .ok_or(state::Error::Configuration(
                "detached subscriber has no queue",
            ))?;
        Ok(subscriptions.receive_one(index)?)
    }

    pub fn update(&mut self, timeout: Duration) -> Result<(), Error> {
        let Some(subscriptions) = &mut self.subscriptions else {
            return Ok(());
        };
        subscriptions.poll_ready_into(timeout, &mut self.ready_indices)?;
        for &index in &self.ready_indices {
            subscriptions.receive_one_into(index, &mut self.packets[index])?;
        }
        let messages = received(&self.ready_indices, &self.packets);
        Ok(self.state.update_slices(messages, || {
            let now = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
            now.tv_sec as f64 + now.tv_nsec as f64 / 1e9
        })?)
    }
}

pub struct PubMaster {
    publishers: HashMap<&'static str, Publisher>,
}

impl PubMaster {
    pub fn for_runtime(names: &[&str]) -> Result<Self, Error> {
        Self::open(names, false)
    }
    pub fn isolated(names: &[&str]) -> Result<Self, Error> {
        Self::open(names, true)
    }

    fn open(names: &[&str], isolated: bool) -> Result<Self, Error> {
        let mut publishers = HashMap::with_capacity(names.len());
        for name in names {
            let service = services::lookup(name)
                .ok_or_else(|| state::Error::UnknownService((*name).to_owned()))?;
            if publishers.contains_key(service.name) {
                return Err(state::Error::Configuration("duplicate publisher").into());
            }
            let publisher = if isolated {
                Publisher::with_capacity(name, service.queue_size)?
            } else {
                Publisher::for_runtime(name, service.queue_size)?
            };
            publishers.insert(service.name, publisher);
        }
        Ok(Self { publishers })
    }

    pub fn send(&mut self, name: &str, bytes: &[u8]) -> Result<(), Error> {
        Ok(self.publisher(name)?.send(bytes)?)
    }

    pub fn all_readers_updated(&mut self, name: &str) -> Result<bool, Error> {
        Ok(self.publisher(name)?.readers_caught_up())
    }

    pub fn wait_for_readers(
        &mut self,
        name: &str,
        timeout: Duration,
        interval: Duration,
    ) -> Result<bool, Error> {
        let started = Instant::now();
        while !self.all_readers_updated(name)? {
            if started.elapsed() > timeout {
                return Ok(false);
            }
            thread::sleep(interval);
        }
        Ok(true)
    }

    fn publisher(&mut self, name: &str) -> Result<&mut Publisher, Error> {
        self.publishers
            .get_mut(name)
            .ok_or_else(|| state::Error::UnknownService(name.to_owned()).into())
    }
}

#[cfg(test)]
mod tests {
    use super::received;

    #[test]
    fn only_nonempty_packets_in_poll_order_reach_the_decoder() {
        let mut packets = [vec![1], vec![2], vec![3], Vec::new()];
        let first: Vec<_> = received(&[2, 3, 0], &packets).collect();
        assert_eq!(first, [packets[2].as_slice(), packets[0].as_slice()]);
        packets[2].clear();
        assert_eq!(received(&[2, 0], &packets).count(), 1);
        assert_eq!(received(&[], &packets).count(), 0);
        packets[2].push(4);
        assert_eq!(received(&[2], &packets).next(), Some(&[4][..]));
    }

    #[test]
    fn startup_read_only_consumes_the_requested_queue() {
        use super::{PubMaster, SubMaster};
        use openpilot_cereal::log_capnp::event;
        if std::env::var_os("MSGQ_STARTUP_TEST").is_none() {
            let dir = tempfile::Builder::new()
                .prefix("msgq_rust-probe-startup-")
                .tempdir_in("/dev/shm")
                .unwrap();
            let name = dir.path().file_name().unwrap().to_str().unwrap();
            let result = std::process::Command::new(std::env::current_exe().unwrap())
                .args([
                    "--exact",
                    "runtime::tests::startup_read_only_consumes_the_requested_queue",
                ])
                .env("OPENPILOT_PREFIX", name.strip_prefix("msgq_").unwrap())
                .env("MSGQ_STARTUP_TEST", "1")
                .status()
                .unwrap();
            assert!(result.success());
            return;
        }
        let names = ["selfdriveState", "pandaStates"];
        let mut publisher = PubMaster::isolated(&names).unwrap();
        let mut sub = SubMaster::isolated(&names, Default::default()).unwrap();
        let mut message = capnp::message::Builder::new_default();
        message.init_root::<event::Builder>().init_selfdrive_state();
        publisher
            .send(
                names[0],
                &capnp::serialize::write_message_to_words(&message),
            )
            .unwrap();
        publisher.send(names[1], b"panda").unwrap();
        let before = sub.state.frame();
        assert!(sub.receive_initial("absent").is_err());
        assert_eq!(sub.receive_initial(names[1]).unwrap().unwrap(), b"panda");
        assert!(sub.receive_initial(names[1]).unwrap().is_none());
        assert_eq!(sub.state.frame(), before);
        sub.update(std::time::Duration::ZERO).unwrap();
        assert!(sub.state.topic(names[0]).unwrap().updated);
        assert!(!sub.state.topic(names[1]).unwrap().updated);
    }
}
