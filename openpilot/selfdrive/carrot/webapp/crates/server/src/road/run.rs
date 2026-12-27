//! Keeps the device program running exactly as long as somebody watches.
use super::{Camera, Orders, RoadHub, Source, State, rate::Rate};
use carrot_platform::Params;
use carrot_protocol::drive::RoadVideoStatus;
use rustix::process::{Pid, Signal, kill_process};
use std::{
    io,
    process::Stdio,
    sync::{Arc, Mutex},
    time::Duration,
};
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt, BufReader},
    net::UnixListener,
    process::{Child, Command},
    sync::{Notify, watch},
    time::{Instant, sleep, timeout},
};
use wire::packet::{LONGEST, Order, Packet};

/// Settings and ignition are plain files, read only while somebody watches.
const CHECK: Duration = Duration::from_secs(1);
const ADAPT: Duration = Duration::from_millis(500);
/// The program always has something to say.
const QUIET: Duration = Duration::from_secs(5);
/// Three missed reports of the ignition. The car must not wait for a camera.
const IGNITION: Duration = Duration::from_secs(3);
const FIRST_DELAY: Duration = Duration::from_secs(1);
const LAST_DELAY: Duration = Duration::from_secs(30);
/// A program that ran this long starts again without a long pause.
const CALM: Duration = Duration::from_secs(60);
/// Long enough to give the encoder chip back.
const STOP: Duration = Duration::from_millis(1500);

/// Only blocking workers hold this. A write in flight cannot be cancelled, so the
/// last one waits for it here and lets go of the camera again.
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
    /// `ignition` is what the program says, and None while it says nothing.
    fn check(&mut self, watched: bool, ignition: Option<bool>) -> Option<RoadVideoStatus> {
        if self.camera == Camera::Road {
            return if !self.params.road_enabled() {
                Some(RoadVideoStatus::Disabled)
            } else if !self.params.obd_onroad().unwrap_or(false) {
                Some(RoadVideoStatus::Offroad)
            } else {
                None
            };
        }
        let parked = self.params.obd_onroad() == Ok(false);
        self.ignition = watched && parked && (self.ignition || ignition == Some(true));
        let blocked = (self.ignition || !parked).then_some(RoadVideoStatus::Onroad);
        if !self.closed {
            // Failed writes are repeated by the next check.
            self.set(watched && blocked.is_none() && ignition == Some(false));
        }
        blocked
    }

    fn set(&mut self, active: bool) {
        if self.camera == Camera::Cabin && (active || self.mine) {
            self.mine |= active;
            if self.params.set_driver_view(active).is_ok() {
                self.mine = active;
            }
        }
    }
}

impl State {
    /// What the program says about the ignition, as long as it is still there.
    fn told_ignition(&self) -> Option<bool> {
        let (on, at) = self.ignition?;
        (on || at.elapsed() < IGNITION).then_some(on)
    }
}

impl RoadHub {
    /// The road camera. Signal true or drop the last sender, then await the runner
    /// to stop the program.
    pub fn road(
        source: Source,
        params: Params,
        stop: watch::Receiver<bool>,
    ) -> io::Result<(Self, impl Future<Output = io::Result<()>>)> {
        Self::run(Camera::Road, source, params, stop)
    }

    /// The driver camera, only while the car is off.
    pub fn cabin(
        source: Source,
        params: Params,
        stop: watch::Receiver<bool>,
    ) -> io::Result<(Self, impl Future<Output = io::Result<()>>)> {
        Self::run(Camera::Cabin, source, params, stop)
    }

    pub(super) fn run(
        camera: Camera,
        source: Source,
        params: Params,
        mut stop: watch::Receiver<bool>,
    ) -> io::Result<(Self, impl Future<Output = io::Result<()>>)> {
        let listener = UnixListener::bind(&source.socket)?;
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
            let release = |closed| {
                let switch = switch.clone();
                tokio::task::spawn_blocking(move || {
                    let mut switch = switch.lock().expect("road switch");
                    switch.closed = closed;
                    switch.set(false);
                })
            };
            let _ = release(false).await;
            let wanted = watch::Sender::new(false);
            // The ignition cannot wait for the next check.
            let nudge = Notify::new();
            let program = keep(&service, &source, &listener, wanted.subscribe(), &nudge);
            tokio::pin!(program);
            tokio::select! {
                biased;
                _ = stop.wait_for(|stop| *stop) => (),
                () = decide(&service, &switch, &wanted, &nudge) => (),
                () = adapt(&service, wanted.subscribe()) => (),
                () = &mut program => (),
            }
            release(true).await?;
            drop(wanted);
            let _ = timeout(STOP + STOP / 5, program).await;
            Ok(())
        };
        Ok((hub, run))
    }
}

async fn decide(
    hub: &RoadHub,
    switch: &Arc<Mutex<Switch>>,
    wanted: &watch::Sender<bool>,
    nudge: &Notify,
) {
    let mut viewers = hub.0.viewers.subscribe();
    let mut left = None;
    loop {
        if *viewers.borrow_and_update() > 0 {
            left = Some(Instant::now());
        }
        let watched = left.is_some_and(|at| at.elapsed() < hub.0.camera.linger());
        let ignition = {
            let mut state = hub.state();
            let told = state.told_ignition();
            // An ignition that is on is handed over once. The switch keeps it.
            state.ignition = state.ignition.filter(|(on, _)| !on);
            told
        };
        let switch = switch.clone();
        let check = move || {
            let mut switch = switch.lock().expect("road switch");
            switch.check(watched, ignition)
        };
        let blocked = tokio::task::spawn_blocking(check)
            .await
            .unwrap_or(Some(RoadVideoStatus::NoCamera));
        let run = watched && blocked.is_none();
        hub.update(|state| {
            if run != *wanted.borrow() {
                state.since = run.then(Instant::now);
                state.rate = Rate::default();
            }
            let changed = state.blocked != blocked;
            state.blocked = blocked;
            changed
        });
        wanted.send_if_modified(|wanted| std::mem::replace(wanted, run) != run);
        let pause = async {
            if watched {
                sleep(CHECK).await;
            } else {
                // Nothing runs and nobody watches.
                std::future::pending().await
            }
        };
        tokio::select! {
            changed = viewers.changed() => if changed.is_err() { return },
            () = nudge.notified() => (),
            () = pause => (),
        }
    }
}

/// Fits the data rate to the links of the browsers.
async fn adapt(hub: &RoadHub, mut wanted: watch::Receiver<bool>) {
    while wanted.wait_for(|wanted| *wanted).await.is_ok() {
        sleep(ADAPT).await;
        let bits = {
            let mut state = hub.state();
            let worst = state.worst_link();
            state.rate.step(Instant::now(), worst);
            state.rate.bits()
        };
        hub.0.orders.send_if_modified(|orders| {
            let changed = orders.bitrate != bits;
            orders.bitrate = bits;
            changed
        });
    }
}

/// The program may be missing, crash or hang. It is started again for as long as
/// somebody watches.
async fn keep(
    hub: &RoadHub,
    source: &Source,
    listener: &UnixListener,
    mut wanted: watch::Receiver<bool>,
    nudge: &Notify,
) {
    let mut command = Command::new(&source.program);
    command
        .arg("--socket")
        .arg(&source.socket)
        .args(["--camera", hub.0.camera.name()])
        .stdin(Stdio::null())
        // A signal to the web's group must not end the program first. It ends with its
        // connection, and a sudden kill would keep the encoder chip busy.
        .process_group(0);
    let mut delay = FIRST_DELAY;
    while wanted.wait_for(|wanted| *wanted).await.is_ok() {
        // A program that is gone may have left a connection behind.
        while let Ok(Ok(_)) = timeout(Duration::ZERO, listener.accept()).await {}
        let started = Instant::now();
        let mut unwanted = false;
        match command.spawn() {
            Ok(mut child) => {
                tokio::select! {
                    status = child.wait() => match status {
                        Ok(status) => eprintln!("carrot-vision exited: {status}"),
                        Err(error) => eprintln!("carrot-vision is lost: {error}"),
                    },
                    result = serve(hub, listener, nudge) => {
                        if let Err(error) = result {
                            eprintln!("carrot-vision is started again: {error}");
                        }
                    }
                    _ = wanted.wait_for(|wanted| !*wanted) => unwanted = true,
                }
                terminate(&mut child).await;
                hub.update(|state| {
                    state.window.interrupt();
                    state.device = None;
                    // Nobody watches the ignition now, so the camera has to go.
                    state.ignition = state.ignition.filter(|(on, _)| *on);
                    true
                });
                nudge.notify_one();
            }
            Err(error) => eprintln!("carrot-vision did not start: {error}"),
        }
        if unwanted {
            delay = FIRST_DELAY;
            continue;
        }
        if started.elapsed() >= CALM {
            delay = FIRST_DELAY;
        }
        tokio::select! {
            () = sleep(delay) => delay = (delay * 2).min(LAST_DELAY),
            _ = wanted.wait_for(|wanted| !*wanted) => delay = FIRST_DELAY,
        }
    }
}

/// One connection of the program, until it ends or says nothing.
async fn serve(hub: &RoadHub, listener: &UnixListener, nudge: &Notify) -> io::Result<()> {
    let (stream, _) = timeout(QUIET, listener.accept()).await??;
    let (read, write) = stream.into_split();
    let packets = async {
        let mut read = BufReader::with_capacity(64 * 1024, read);
        let mut bytes = Vec::new();
        loop {
            timeout(QUIET, async {
                let len = read.read_u32_le().await? as usize;
                if len > LONGEST {
                    return Err(io::ErrorKind::InvalidData.into());
                }
                bytes.resize(len, 0);
                read.read_exact(&mut bytes).await.map(|_| ())
            })
            .await??;
            let packet = Packet::read(&bytes).map_err(|_| io::ErrorKind::InvalidData)?;
            hub.receive(packet, nudge);
        }
    };
    tokio::select! {
        result = packets => result,
        result = order(hub.0.orders.subscribe(), write) => result,
    }
}

impl RoadHub {
    fn receive(&self, packet: Packet<'_>, nudge: &Notify) {
        self.update(|state| {
            match packet {
                Packet::Format {
                    width,
                    height,
                    config,
                } => state.window.configure(config, width, height),
                Packet::Picture { shot, values, unit } => {
                    if !state.window.picture(shot, values, unit) {
                        self.order_key(state);
                    }
                }
                Packet::Values { shot, values } => state.window.values(shot, values),
                Packet::State(device) => state.device = Some(device),
                Packet::Ignition(on) => {
                    let known = state.told_ignition();
                    state.ignition = Some((on, Instant::now()));
                    if known != Some(on) {
                        nudge.notify_one();
                    }
                }
            }
            true
        });
    }
}

async fn order(
    mut orders: watch::Receiver<Orders>,
    mut write: tokio::net::unix::OwnedWriteHalf,
) -> io::Result<()> {
    // The first picture of a connection is a key picture anyway.
    let mut told = Orders {
        bitrate: 0,
        ..*orders.borrow()
    };
    loop {
        let next = *orders.borrow_and_update();
        if next.bitrate != told.bitrate {
            write
                .write_all(&Order::Bitrate(next.bitrate).write())
                .await?;
        }
        if next.keys != told.keys {
            write.write_all(&Order::KeyFrame.write()).await?;
        }
        told = next;
        if orders.changed().await.is_err() {
            return Ok(());
        }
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
