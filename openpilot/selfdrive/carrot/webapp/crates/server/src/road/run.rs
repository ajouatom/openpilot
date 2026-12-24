//! Keeps the encoder and the collector going exactly as long as they are needed.
use super::{Camera, RoadHub, SILENCE};
use carrot_platform::Params;
use carrot_protocol::drive::RoadVideoStatus;
use cereal_bridge::{MAX_FRAME_BYTES, RoadHeader};
use rustix::process::{Pid, Signal, kill_process};
use std::{
    io,
    process::Stdio,
    sync::{Arc, Mutex},
    time::Duration,
};
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    net::{UnixListener, UnixStream},
    process::{Child, Command},
    sync::watch,
    time::{Instant, sleep, timeout},
};

/// Settings and ignition are plain files, read only while somebody watches.
const CHECK: Duration = Duration::from_secs(1);
/// A phone that reconnects finds the video still running.
pub(super) const LINGER: Duration = Duration::from_secs(5);
const FIRST_DELAY: Duration = Duration::from_secs(1);
const LAST_DELAY: Duration = Duration::from_secs(30);
const LAST_STUCK: Duration = Duration::from_secs(60);
const STOP: Duration = Duration::from_millis(500);
const MAX_CONFIG: usize = 64 * 1024;

#[derive(Clone, Copy, Default, PartialEq)]
struct Plan {
    /// Read the queues.
    watch: bool,
    /// Have an encoder. Carrot Vision's stays for the rest of the drive.
    encode: bool,
}

/// Only blocking workers hold this. A write in flight cannot be cancelled, so the
/// last one waits for it here and turns the encoder off again.
struct Switch {
    camera: Camera,
    params: Params,
    /// The car was seen on. From there on the driving software's own state counts.
    ignition: bool,
    /// This process asked for the driver camera. The device's screen can, too.
    mine: bool,
    closed: bool,
}

impl Switch {
    fn check(&mut self, watched: bool, ignition: bool) -> Option<RoadVideoStatus> {
        let blocked = if self.camera == Camera::Cabin {
            let parked = self.params.obd_onroad() == Ok(false);
            self.ignition = watched && parked && (self.ignition || ignition);
            (self.ignition || !parked).then_some(RoadVideoStatus::Onroad)
        } else if !self.params.road_enabled() {
            Some(RoadVideoStatus::Disabled)
        } else if !self.params.obd_onroad().unwrap_or(false) {
            Some(RoadVideoStatus::Offroad)
        } else {
            None
        };
        if !self.closed {
            // Failed writes are repeated by the next check.
            self.set(watched && blocked.is_none());
        }
        blocked
    }

    fn set(&mut self, active: bool) {
        match self.camera {
            Camera::Road => {
                let _ = self.params.set_road_active(active);
            }
            Camera::Cabin if active || self.mine => {
                self.mine |= active;
                if self.params.set_driver_view(active).is_ok() {
                    self.mine = active;
                }
            }
            Camera::Cabin => (),
        }
    }
}

impl RoadHub {
    /// `encoder` starts Carrot Vision's encoder. Without one, only the queues that
    /// somebody else publishes are read. Signal true or drop the last sender, then
    /// await the runner to release both.
    pub fn supervised(
        listener: UnixListener,
        params: Params,
        encoder: Option<Command>,
        stop: watch::Receiver<bool>,
    ) -> (Self, impl Future<Output = io::Result<()>>) {
        Self::run(Camera::Road, listener, params, encoder, stop)
    }

    /// The driver camera, only while the car is off. The collector has to run
    /// while `wanted` is true.
    pub fn cabin(
        listener: UnixListener,
        params: Params,
        encoder: Option<Command>,
        stop: watch::Receiver<bool>,
    ) -> (Self, impl Future<Output = io::Result<()>>) {
        Self::run(Camera::Cabin, listener, params, encoder, stop)
    }

    pub(super) fn run(
        camera: Camera,
        listener: UnixListener,
        params: Params,
        encoder: Option<Command>,
        mut stop: watch::Receiver<bool>,
    ) -> (Self, impl Future<Output = io::Result<()>>) {
        let hub = Self::new(camera);
        let service = hub.clone();
        let run = async move {
            let switch = Arc::new(Mutex::new(Switch {
                camera,
                params,
                ignition: false,
                // A web that died here left the camera on, and the car cannot
                // drive with it. Turn it off before anything else.
                mine: true,
                closed: false,
            }));
            if camera == Camera::Cabin {
                let switch = switch.clone();
                let off = move || switch.lock().expect("road switch").set(false);
                let _ = tokio::task::spawn_blocking(off).await;
            }
            let plan = watch::Sender::new(Plan::default());
            let encoder = keep(&service, encoder, plan.subscribe());
            tokio::pin!(encoder);
            tokio::select! {
                biased;
                _ = stop.wait_for(|stop| *stop) => (),
                () = decide(&service, &switch, &plan) => (),
                () = relay(&service, listener, plan.subscribe()) => (),
                () = &mut encoder => (),
            }
            plan.send_replace(Plan::default());
            drop(plan);
            let _ = timeout(STOP + STOP / 5, encoder).await;
            service.update(|state| {
                state.online = false;
                false
            });
            tokio::task::spawn_blocking(move || {
                let mut switch = switch.lock().expect("road switch");
                switch.closed = true;
                switch.set(false);
            })
            .await?;
            Ok(())
        };
        (hub, run)
    }
}

async fn decide(hub: &RoadHub, switch: &Arc<Mutex<Switch>>, plan: &watch::Sender<Plan>) {
    let mut viewers = hub.0.viewers.subscribe();
    let mut left = None;
    loop {
        if *viewers.borrow_and_update() > 0 {
            left = Some(Instant::now());
        }
        let watched = left.is_some_and(|at| at.elapsed() < LINGER);
        let switch = switch.clone();
        let ignition = std::mem::take(&mut hub.state().ignition);
        let check = move || {
            let mut switch = switch.lock().expect("road switch");
            switch.check(watched, ignition)
        };
        let blocked = tokio::task::spawn_blocking(check)
            .await
            .unwrap_or(Some(RoadVideoStatus::NoCamera));
        let before = *plan.borrow();
        let next = Plan {
            watch: watched && blocked.is_none(),
            encode: blocked.is_none() && (watched || before.encode && hub.0.camera == Camera::Road),
        };
        hub.update(|state| {
            if next.watch != before.watch {
                state.since = next.watch.then(Instant::now);
            }
            let changed = state.blocked != blocked;
            state.blocked = blocked;
            changed
        });
        if next != before {
            plan.send_replace(next);
            hub.0.wanted.send_replace(next.watch);
        }
        let pause = async {
            if watched || next.encode {
                sleep(CHECK).await;
            } else {
                // Nothing runs and nobody watches.
                std::future::pending().await
            }
        };
        tokio::select! {
            changed = viewers.changed() => if changed.is_err() { return },
            () = pause => (),
        }
    }
}

/// Accepts a new collector after each restart.
async fn relay(hub: &RoadHub, listener: UnixListener, plan: watch::Receiver<Plan>) {
    loop {
        let stream = match listener.accept().await {
            Ok((stream, _)) => stream,
            Err(error) => {
                eprintln!("cannot accept the road collector: {error}");
                sleep(FIRST_DELAY).await;
                continue;
            }
        };
        hub.update(|state| {
            state.online = true;
            false
        });
        if let Err(error) = collect(hub, stream, plan.clone()).await {
            eprintln!("road collector disconnected: {error}");
        }
        hub.update(|state| {
            state.online = false;
            state.window.interrupt();
            false
        });
    }
}

async fn collect(
    hub: &RoadHub,
    stream: UnixStream,
    mut plan: watch::Receiver<Plan>,
) -> io::Result<()> {
    let (mut read, mut write) = stream.into_split();
    let demand = async {
        let mut current = 0;
        loop {
            let wanted = plan.borrow_and_update().watch;
            let next = match wanted {
                false => 0,
                true if hub.vision_silent(SILENCE) => 2,
                true => 1,
            };
            if next != current {
                write.write_u8(next).await?;
                current = next;
            }
            tokio::select! {
                changed = plan.changed() => if changed.is_err() { return Ok(()) },
                () = sleep(Duration::from_millis(250)), if wanted => (),
            }
        }
    };
    let pictures = async {
        let mut metadata = Vec::new();
        let mut payload = Vec::new();
        loop {
            let len = read.read_u32().await? as usize;
            let size = read.read_u32().await? as usize;
            if (len, size) == (0, 0) && hub.0.camera == Camera::Cabin {
                hub.state().ignition = true;
                continue;
            }
            if len > MAX_CONFIG || size > MAX_FRAME_BYTES {
                return Err(io::ErrorKind::InvalidData.into());
            }
            metadata.resize(len, 0);
            payload.resize(size, 0);
            read.read_exact(&mut metadata).await?;
            read.read_exact(&mut payload).await?;
            let (header, config) =
                RoadHeader::split(&metadata).ok_or(io::ErrorKind::InvalidData)?;
            hub.update(|state| state.window.receive(header, config, &payload));
        }
    };
    tokio::select! {
        result = demand => result,
        result = pictures => result,
    }
}

/// The encoder may crash or hang. It is started again for as long as somebody
/// could watch, and never runs with the ignition off.
async fn keep(hub: &RoadHub, encoder: Option<Command>, mut plan: watch::Receiver<Plan>) {
    let Some(mut command) = encoder else {
        while plan.changed().await.is_ok() {}
        return;
    };
    command
        .stdin(Stdio::null())
        // A signal to the web's group must not end the encoder first.
        .process_group(0)
        .kill_on_drop(true);
    let mut delay = FIRST_DELAY;
    let normal = hub.0.camera.stuck();
    let mut patience = normal;
    loop {
        if plan.wait_for(|plan| plan.encode).await.is_err() {
            return;
        }
        let started = Instant::now();
        match command.spawn() {
            Ok(mut child) => {
                let stuck = async {
                    let mut limit = patience;
                    loop {
                        sleep(CHECK).await;
                        if !hub.vision_silent(normal) {
                            limit = normal;
                        } else if hub.online()
                            && hub.vision_silent(limit)
                            && started.elapsed() >= limit
                        {
                            return limit;
                        }
                    }
                };
                tokio::select! {
                    status = child.wait() => match status {
                        Ok(status) => eprintln!("road encoder exited: {status}"),
                        Err(error) => eprintln!("road encoder is lost: {error}"),
                    },
                    () = async { let _ = plan.wait_for(|plan| !plan.encode).await; } => {
                        terminate(&mut child).await;
                        (delay, patience) = (FIRST_DELAY, normal);
                        continue;
                    }
                    limit = stuck => {
                        eprintln!("road encoder sends no pictures, starting it again");
                        terminate(&mut child).await;
                        patience = (limit * 2).min(LAST_STUCK);
                    }
                }
            }
            Err(error) => eprintln!("road encoder did not start: {error}"),
        }
        if started.elapsed() > 2 * LAST_STUCK {
            (delay, patience) = (FIRST_DELAY, normal);
        }
        sleep(delay).await;
        delay = (delay * 2).min(LAST_DELAY);
    }
}

async fn terminate(child: &mut Child) {
    // This child has not been reaped, so the PID is still its own.
    if let Some(pid) = child.id().and_then(|id| Pid::from_raw(id as i32)) {
        let _ = kill_process(pid, Signal::TERM);
    }
    if timeout(STOP, child.wait()).await.is_err() {
        let _ = child.kill().await;
    }
}
