//! Optional, host-owned background work. Routers and status reads never start it.
use super::{AutomaticUpdates, SettingsSource};
use crate::{telemetry::Telemetry, update::Updates};
use std::{fs::File, io, path::Path, sync::Arc, time::Duration};
use tokio::{
    sync::watch,
    task::{self, JoinHandle, JoinSet},
    time::{Instant, sleep, sleep_until},
};

type Stop = watch::Receiver<bool>;
const REFRESH: Duration = Duration::from_secs(30);
/// About two minutes for the network, the names and the clock to come up.
const PUSH_TRIES: u32 = 20;
const PUSH_PAUSE: Duration = Duration::from_secs(5);

pub struct Maintenance {
    pub(super) source: SettingsSource,
    pub(super) telemetry: Telemetry,
    pub(super) automatic: Option<AutomaticUpdates>,
    pub(super) popular_startup: bool,
}

#[must_use = "dropping the handle requests shutdown"]
pub struct Running {
    stop: watch::Sender<bool>,
    done: JoinHandle<io::Result<()>>,
}

impl Running {
    /// Keep the lease until even in-flight blocking operations have returned.
    pub async fn shutdown(self) -> io::Result<()> {
        self.stop.send_replace(true);
        self.done.await.map_err(io::Error::other)?
    }
}

fn stopped(stop: &Stop) -> bool {
    *stop.borrow() || stop.has_changed().is_err()
}

async fn periodic<F, Fut>(mut stop: Stop, delay: Duration, mut tick: F)
where
    F: FnMut() -> Fut,
    Fut: Future<Output = bool>,
{
    while !stopped(&stop) {
        if tick().await {
            return;
        }
        // Delay from completion. A slow network never queues catch-up ticks.
        tokio::select! {
            biased;
            _ = stop.changed() => return,
            _ = sleep(delay) => {}
        }
    }
}

impl Maintenance {
    /// Use a stable, dedicated path separate from the checkout and state locks.
    pub fn start(self, path: &Path) -> io::Result<Running> {
        let lease = File::options()
            .write(true)
            .create(true)
            .truncate(false)
            .open(path)?;
        carrot_platform::lock_exclusive(&lease, Duration::ZERO).map_err(io::Error::from)?;
        let (stop, signal) = watch::channel(false);
        let mut tasks = JoinSet::new();
        #[cfg(target_os = "linux")]
        let terminal = self.source.terminal.clone();
        self.schedule(&mut tasks, signal.clone());
        let done = task::spawn(async move {
            let mut signal = signal;
            if !stopped(&signal) {
                let _ = signal.changed().await;
            }
            #[cfg(target_os = "linux")]
            let mut result = match terminal {
                Some(host) => host.shutdown().await,
                None => Ok(()),
            };
            #[cfg(not(target_os = "linux"))]
            let mut result = Ok(());
            while let Some(joined) = tasks.join_next().await {
                if let Err(error) = joined {
                    result = Err(io::Error::other(error));
                }
            }
            drop(lease);
            result
        });
        Ok(Running { stop, done })
    }

    fn schedule(self, tasks: &mut JoinSet<()>, stop: Stop) {
        let source = Arc::new(self.source);
        if let Some(heartbeat) = source.heartbeat.clone() {
            let source = source.clone();
            let signal = stop.clone();
            tasks.spawn(periodic(stop.clone(), REFRESH, move || {
                let (source, heartbeat, signal) =
                    (source.clone(), heartbeat.clone(), signal.clone());
                async move {
                    task::spawn_blocking(move || {
                        if let Ok(params) = source.params() {
                            // Reuse the system page's 15s cache. Never scan nearby networks.
                            let ip = source
                                .network
                                .as_ref()
                                .and_then(|n| n.address().ok().flatten());
                            if !stopped(&signal) {
                                heartbeat.tick(&params, ip);
                            }
                        }
                    })
                    .await
                    .expect("heartbeat worker");
                    false
                }
            }));
        }
        if let Some(recovery) = source.recovery.clone() {
            let source = source.clone();
            let mut left = PUSH_TRIES;
            tasks.spawn(periodic(stop.clone(), PUSH_PAUSE, move || {
                left -= 1;
                let (source, recovery) = (source.clone(), recovery.clone());
                async move {
                    task::spawn_blocking(move || {
                        source.params().is_ok_and(|p| recovery.push.started(&p))
                    })
                    .await
                    .expect("recovery notice worker")
                        || left == 0
                }
            }));
        }
        if let Some(models) = source.models.clone().filter(|_| source.write_models) {
            let source = source.clone();
            let signal = stop.clone();
            tasks.spawn(periodic(stop.clone(), REFRESH, move || {
                let (source, models, signal) = (source.clone(), models.clone(), signal.clone());
                async move {
                    task::spawn_blocking(move || {
                        if !stopped(&signal)
                            && let Ok(params) = source.params()
                        {
                            let _ = models.reconcile_retired(&params);
                        }
                    })
                    .await
                    .expect("model maintenance worker");
                    false
                }
            }));
        }
        if let Some(service) = source.popular.clone().filter(|_| self.popular_startup) {
            let source = source.clone();
            let signal = stop.clone();
            let mut attempts = 0;
            tasks.spawn(periodic(stop.clone(), Duration::from_secs(15), move || {
                attempts += 1;
                let last = attempts >= 5;
                let (source, mut signal, service) =
                    (source.clone(), signal.clone(), service.clone());
                async move {
                    let mut service = tokio::select! {
                        biased;
                        _ = signal.changed() => return true,
                        guard = service.lock_owned() => guard,
                    };
                    let finished = task::spawn_blocking(move || {
                        stopped(&signal) || source.params().is_ok_and(|p| service.startup(&p))
                    })
                    .await
                    .expect("popular settings worker");
                    finished || last
                }
            }));
        }
        #[cfg(target_os = "linux")]
        if let Some(bluetooth) = source.bluetooth.clone() {
            let signal = stop.clone();
            tasks.spawn(async move { bluetooth.monitor(signal).await });
        }
        if let Some(updates) = source.updates.clone().filter(Updates::can_check) {
            tasks.spawn(update_loop(
                updates,
                self.automatic,
                self.telemetry,
                source,
                stop,
            ));
        }
    }
}

async fn update_loop(
    updates: Updates,
    mut automatic: Option<AutomaticUpdates>,
    telemetry: Telemetry,
    source: Arc<SettingsSource>,
    mut stop: Stop,
) {
    let ready = {
        let (stop, telemetry) = (stop.clone(), telemetry.clone());
        Arc::new(move || !stopped(&stop) && telemetry.manager_ready())
    };
    let sample = Arc::new(move || {
        if !telemetry.manager_ready() {
            return None;
        }
        telemetry.reboot_signals()
    });
    let power = source
        .power
        .clone()
        .map(|power| Arc::new(move || power.request_automatic(&source.params()?)));
    let mut next = Instant::now() + Duration::from_secs(8);
    while !stopped(&stop) {
        tokio::select! {
            biased;
            _ = stop.changed() => return,
            _ = sleep_until(next) => {
                let _ = updates.poll(automatic.as_mut(), ready.clone()).await;
                next = Instant::now() + Duration::from_secs(60);
            }
            _ = sleep(Duration::from_millis(100)), if automatic.as_ref().is_some_and(AutomaticUpdates::pending) => {
                if let Some(auto) = automatic.as_mut() {
                    if let Some(request) = &power {
                        let _ = auto.observe_reboot(std::time::Instant::now(), sample.clone(), request.clone(), stop.clone()).await;
                    } else {
                        auto.disarm();
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests;
