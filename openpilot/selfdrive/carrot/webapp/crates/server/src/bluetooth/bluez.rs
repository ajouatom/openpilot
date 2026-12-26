//! BlueZ system-bus operations. Long-running work has its own connection,
//! so losing the HTTP client cannot strand a discovery session or agent.
use super::{Failure, RadioState};
use carrot_protocol::bluetooth::{PairPrompt, RemoteDevice};
use std::time::Duration;
use tokio::sync::{Mutex, oneshot};
use tokio::task::JoinHandle;
use tokio::time::{sleep, timeout};
use zbus::{Connection, connection::Builder};

mod agent;
mod bus;
use agent::Agent;
use bus::Bus;

struct Job {
    owner: String,
    stop: oneshot::Sender<()>,
    task: JoinHandle<Result<(), Failure>>,
}

impl Job {
    async fn stop(self) {
        let _ = self.stop.send(());
        let _ = self.task.await;
    }
}

struct Pair {
    address: String,
    agent: Agent,
    job: Job,
}

#[derive(Default)]
struct Live {
    scan: Option<Job>,
    pair: Option<Pair>,
    failed: Option<String>,
}

impl Live {
    fn clear_failed(&mut self, address: &str) {
        self.failed.take_if(|mac| mac.eq_ignore_ascii_case(address));
    }

    async fn refresh(&mut self, owner: &str) {
        if self
            .scan
            .as_ref()
            .is_some_and(|job| job.task.is_finished() || job.owner != owner)
        {
            self.scan = None;
        }
        if let Some(pair) = self.pair.as_ref() {
            if pair.job.owner != owner {
                // Dropping the stop sender wakes the old task's cleanup.
                self.failed = self.pair.take().map(|pair| pair.address);
            } else if pair.job.task.is_finished() {
                let pair = self.pair.take().unwrap();
                if !matches!(pair.job.task.await, Ok(Ok(()))) {
                    self.failed = Some(pair.address);
                }
            }
        }
    }
}

pub(super) struct Bluez {
    live: Mutex<Live>,
    reader: Mutex<Option<Connection>>,
    #[cfg(test)]
    isolated: Option<String>,
}

impl Bluez {
    pub(super) fn new() -> Self {
        Self {
            live: Mutex::default(),
            reader: Mutex::default(),
            #[cfg(test)]
            isolated: None,
        }
    }

    #[cfg(test)]
    pub(super) fn isolated(bus: String) -> Self {
        Self {
            isolated: Some(bus),
            ..Self::new()
        }
    }

    async fn connect(&self) -> zbus::Result<Connection> {
        #[cfg(test)]
        if let Some(bus) = &self.isolated {
            return Builder::address(bus.as_str())?.build().await;
        }
        Builder::system()?.build().await
    }

    async fn bus(&self, read_only: bool) -> Result<Bus, Failure> {
        timeout(Duration::from_secs(5), async {
            let connection = if read_only {
                let mut reader = self.reader.lock().await;
                if reader.as_ref().is_none_or(Connection::is_closed) {
                    *reader = Some(self.connect().await.map_err(|_| Failure::Unavailable)?);
                }
                reader.as_ref().unwrap().clone()
            } else {
                self.connect().await.map_err(|_| Failure::Unavailable)?
            };
            Bus::open(connection).await
        })
        .await
        .map_err(|_| Failure::Unavailable)?
    }

    pub(super) async fn snapshot(&self) -> Result<RadioState, Failure> {
        let mut live = self.live.lock().await;
        let bus = self.bus(true).await?;
        live.refresh(bus.owner.as_str()).await;
        let mut state = bus::radio(&bus.objects().await?);
        if let Some(pair) = &live.pair {
            state.pairing = Some(pair.address.clone());
            state.prompt = pair.agent.prompt().await;
        }
        state.failed.clone_from(&live.failed);
        Ok(state)
    }

    pub(super) async fn scan(&self) -> Result<(), Failure> {
        let mut live = self.live.lock().await;
        let bus = self.bus(false).await?;
        live.refresh(bus.owner.as_str()).await;
        if live.scan.is_some() {
            return Ok(());
        }
        let path = bus::adapter(&bus.objects().await?)?;
        bus.discovery(&path, true).await?;
        let owner = bus.owner.to_string();
        let (stop, cancel) = oneshot::channel();
        let task = tokio::spawn(async move {
            tokio::select! {
                _ = sleep(Duration::from_secs(30)) => {}
                _ = cancel => {}
                _ = bus.connection.closed() => return Err(Failure::Unavailable),
            }
            bus.discovery(&path, false).await
        });
        live.scan = Some(Job { owner, stop, task });
        Ok(())
    }

    pub(super) async fn action(&self, address: &str, action: &str) -> Result<(), Failure> {
        let mut live = self.live.lock().await;
        if action == "cancel" {
            if live.pair.as_ref().is_none_or(|p| {
                !p.address.eq_ignore_ascii_case(address) || p.job.task.is_finished()
            }) {
                return Err(Failure::Conflict);
            }
            live.pair.take().unwrap().job.stop().await;
            return Ok(());
        }
        if !matches!(action, "pair" | "connect" | "disconnect" | "forget") {
            return Err(Failure::Invalid);
        }
        let bus = self.bus(false).await?;
        live.refresh(bus.owner.as_str()).await;
        if live
            .pair
            .as_ref()
            .is_some_and(|p| action == "pair" || p.address.eq_ignore_ascii_case(address))
        {
            return Err(Failure::Conflict);
        }
        let objects = bus.objects().await?;
        let path = match bus::locate(&objects, address) {
            Err(Failure::Missing) if action == "forget" => {
                // Without a powered adapter, a missing entry does not mean a forgotten device.
                bus::adapter(&objects)?;
                live.clear_failed(address);
                return Ok(());
            }
            path => path?,
        };
        if action == "pair" {
            live.pair = Some(start_pair(bus, path, address.to_ascii_uppercase()).await?);
            live.failed = None;
        } else {
            // An absent device answers only after a timeout. Status must not wait for it.
            drop(live);
            bus.action(&path, action).await?;
            let mut live = self.live.lock().await;
            live.clear_failed(address);
        }
        Ok(())
    }

    pub(super) async fn answer(&self, id: &str, value: &str) -> Result<(), Failure> {
        let live = self.live.lock().await;
        let pair = live.pair.as_ref().ok_or(Failure::Conflict)?;
        pair.agent.answer(id, value).await
    }

    pub(super) async fn close(&self) {
        let mut live = self.live.lock().await;
        let jobs = std::mem::take(&mut *live);
        tokio::join!(
            async {
                if let Some(scan) = jobs.scan {
                    scan.stop().await;
                }
            },
            async {
                if let Some(pair) = jobs.pair {
                    pair.job.stop().await;
                }
            }
        );
        self.reader.lock().await.take();
    }
}

async fn start_pair(bus: Bus, path: String, address: String) -> Result<Pair, Failure> {
    let owner = bus.owner.to_string();
    let agent = Agent::new(&owner, &path);
    bus.connection
        .object_server()
        .at(bus::AGENT, agent.clone())
        .await
        .map_err(|_| Failure::Unavailable)?;
    bus.register().await?;
    let (stop, mut cancel) = oneshot::channel();
    let session = agent.clone();
    let task = tokio::spawn(async move {
        // CancelPairing is meaningful only while our own Pair is pending.
        // A completed or rejected Pair must not cancel another client's work.
        let paired = tokio::select! {
            biased;
            _ = &mut cancel => {
                session.close().await;
                bus.cancel(&path).await;
                Err(Failure::Conflict)
            }
            result = bus.pair(&path) => result,
        };
        let result = match paired {
            Ok(()) => tokio::select! {
                biased;
                _ = cancel => Err(Failure::Conflict),
                result = bus.trust_and_connect(&path) => result,
            },
            Err(error) => Err(error),
        };
        session.close().await;
        bus.unregister().await;
        let _ = bus.connection.close().await;
        result
    });
    Ok(Pair {
        address,
        agent,
        job: Job { owner, stop, task },
    })
}
