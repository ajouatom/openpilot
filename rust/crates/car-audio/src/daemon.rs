//! The link to the car: radio, endpoint, connection and stream.
//!
//! One car only, the one picked on the Carrot Web page (CarAudioAddress), by address. The endpoint stays registered while
//! the daemon runs, so the car may also connect by itself. The stream is held only while there is something to hear:
//! released, the car can play the phone again.
use crate::{
    a2dp::{choose, due, Due, Format, Packets, CAPABILITIES},
    Error,
};
use dbus::{
    arg::{prop_cast, PropMap, RefArg, Variant},
    Message,
};
use openpilot_bluetooth::bluez::Bluez;
use openpilot_logging::{
    log_site,
    producer::Logger,
    record::{Level, Record},
};
use openpilot_messaging::runtime::SubMaster;
use openpilot_obdd::{
    link::{classic_radio, radio_is_on},
    obdd::BACKOFF_S,
};
use openpilot_params::Params;
use openpilot_soundd::engine::{self, Car, Choice, Voice};
use serde_json::json;
use std::{
    convert::Infallible,
    future::Future,
    io::{ErrorKind, Write},
    os::{fd::OwnedFd, unix::net::UnixStream},
    path::PathBuf,
    sync::{atomic::AtomicBool, Arc, Mutex},
    time::{Duration, Instant},
};

const ENDPOINT: &str = "/org/carrot/CarAudio";
const DEVICE: &str = "org.bluez.Device1";
const MEDIA: &str = "org.bluez.Media1";
const TRANSPORT: &str = "org.bluez.MediaTransport1";
const PROPERTIES: &str = "org.freedesktop.DBus.Properties";
/// A2DP source (the comma) and sink (the car).
const SOURCE: &str = "0000110a-0000-1000-8000-00805f9b34fb";
const SINK: &str = "0000110b-0000-1000-8000-00805f9b34fb";
/// The kernel counts about 1.3 kB a packet and doubles this: some 0.2 s may wait in it when the link is slow. The usual
/// 200 kB would let the sound fall seconds behind the car.
const QUEUE: usize = 8192;
/// The dongle's daemon may be this long into looking for the dongle when it is asked for the radio.
const RADIO_WAIT: Duration = Duration::from_secs(20);

/// Everything but the radio: the car, the page's choice, the voice and the status file.
pub struct World {
    pub params: Params,
    /// carState as it is now (`car_now`).
    pub car: Box<dyn FnMut() -> Car>,
    /// The Bluetooth daemon's folder; Carrot Web reads `car_audio.json` in it.
    pub runtime: PathBuf,
    pub log: Option<Logger>,
    pub voice: Voice,
    choice: Choice,
    /// The car picked now.
    picked: String,
    /// The car this link is for.
    address: String,
    name: String,
    state: &'static str,
    error: String,
    sent: u64,
    dropped: u64,
    settings_due: Instant,
    status_due: Instant,
}

impl World {
    pub fn new(params: Params, car: Box<dyn FnMut() -> Car>, runtime: PathBuf) -> Self {
        Self {
            params,
            car,
            runtime,
            log: None,
            voice: Voice::new(engine::CAR),
            choice: Choice::default(),
            picked: String::new(),
            address: String::new(),
            name: String::new(),
            state: "connecting",
            error: String::new(),
            sent: 0,
            dropped: 0,
            settings_due: Instant::now(),
            status_due: Instant::now(),
        }
    }

    /// Follows the car and the page. Called every few milliseconds, whatever else is going on.
    fn look(&mut self) {
        let now = Instant::now();
        if now >= self.settings_due {
            self.settings_due = now + Duration::from_millis(100);
            self.choice = Choice::read(&self.params);
            let picked = self.params.get("CarAudioAddress").ok().flatten();
            let picked = String::from_utf8_lossy(&picked.unwrap_or_default()).into_owned();
            self.picked = picked.trim().to_uppercase();
        }
        let car = (self.car)();
        if self.voice.update(self.choice, car) {
            engine::end_preview(&self.params);
        }
        if now >= self.status_due {
            self.report();
        }
    }

    fn report(&mut self) {
        self.status_due = Instant::now() + Duration::from_secs(1);
        let status = json!({"time": monotonic(), "address": self.address, "name": self.name, "state": self.state,
            "error": self.error, "sent": self.sent, "dropped": self.dropped});
        if let Err(error) =
            openpilot_bluetooth::atomic_json(&self.runtime.join("car_audio.json"), &status)
        {
            eprintln!("car_audio status: {error}");
        }
    }

    fn become_(&mut self, state: &'static str) {
        if self.state != state {
            self.state = state;
            self.note(Level::Info, format!("car_audio {state}"));
            self.report();
        }
    }

    /// Why there is no sound. A listen request ends with it: the page then shows the reason.
    fn fail(&mut self, state: &'static str, error: &Error) {
        self.error = error.to_string();
        self.note(Level::Warning, format!("car_audio {}", self.error));
        self.voice.give_up();
        self.state = state;
        self.report();
    }

    fn note(&mut self, level: Level, text: String) {
        println!("{text}");
        if let Some(log) = &mut self.log {
            let _ = log.emit(log_site!(), Record::text(level, text));
        }
    }

    /// Looks around while a call to BlueZ runs.
    async fn during<T>(&mut self, call: impl Future<Output = T>) -> T {
        tokio::pin!(call);
        loop {
            tokio::select! {
                answer = &mut call => return answer,
                () = tokio::time::sleep(Duration::from_millis(20)) => self.look(),
            }
        }
    }
}

/// carState as it is now. The clock is read after the messages: against an earlier reading a message that has just come
/// in is from the future, which `Topic::fresh` refuses. carState comes at 100 Hz, so at every look one had just come in,
/// and the engine was never heard in the car (12-22). The listen button needs no carState and was.
pub fn car_now(messages: &mut SubMaster) -> Car {
    // A failed read leaves the last state to grow stale: the voice then ends by itself.
    let _ = messages.update(Duration::ZERO);
    let now = monotonic();
    let topic = messages.state.topic("carState");
    topic.map_or_else(|_| Car::default(), |topic| engine::car(topic, now))
}

fn monotonic() -> f64 {
    let now = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
    now.tv_sec as f64 + now.tv_nsec as f64 / 1e9
}

/// What bluetoothd told our endpoint.
#[derive(Default)]
struct Endpoint {
    /// BlueZ's path of the picked car: nobody else may play through us.
    device: String,
    transport: Option<(String, Format)>,
    /// What the car takes, when none of it is ours.
    refused: Option<String>,
    /// bluetoothd is going away.
    gone: bool,
}

impl Endpoint {
    fn answer(&mut self, message: &Message) -> Option<Message> {
        if message.interface().as_deref() != Some("org.bluez.MediaEndpoint1") {
            return None;
        }
        let reply = message.method_return();
        match &*message.member()? {
            "SelectConfiguration" => {
                let offered: Vec<u8> = message.read1().ok()?;
                let picked = choose(&offered);
                self.refused = picked.is_none().then(|| format!("{offered:02x?}"));
                Some(reply.append1(picked?.to_vec()))
            }
            "SetConfiguration" => {
                let (transport, properties): (dbus::Path<'_>, PropMap) = message.read2().ok()?;
                let device = properties.get("Device")?.0.as_str()?;
                let agreed = prop_cast::<Vec<u8>>(&properties, "Configuration")?;
                let format = Format::parse(agreed)?;
                if device != self.device {
                    return None;
                }
                self.transport = Some((transport.to_string(), format));
                Some(reply)
            }
            "ClearConfiguration" => {
                self.transport = None;
                Some(reply)
            }
            "Release" => {
                (self.transport, self.gone) = (None, true);
                Some(reply)
            }
            _ => None,
        }
    }
}

type Shared = Arc<Mutex<Endpoint>>;

fn look_at<T>(endpoint: &Shared, look: impl FnOnce(&Endpoint) -> T) -> Result<T, Error> {
    endpoint
        .lock()
        .map(|endpoint| look(&endpoint))
        .map_err(|_| Error::Gone)
}

/// The picked car as BlueZ knows it, and its adapter.
struct Found {
    adapter: String,
    device: String,
    name: String,
}

async fn find(bluez: &mut Bluez, address: &str) -> Result<Found, Error> {
    let objects = bluez.managed_objects().await?;
    let text = |props: &PropMap, key: &str| Some(props.get(key)?.0.as_str()?.to_owned());
    let car = objects.iter().find_map(|(path, interfaces)| {
        let props = interfaces.get(DEVICE)?;
        let ours = text(props, "Address")?.eq_ignore_ascii_case(address);
        ours.then_some((path, props))
    });
    let (device, props) = car.ok_or(Error::Unpaired)?;
    let paired = props.get("Paired").and_then(|paired| paired.0.as_i64());
    if paired != Some(1) {
        return Err(Error::Unpaired);
    }
    let adapter = device.rsplit_once('/').map_or("", |(parent, _)| parent);
    let media = |(path, interfaces): &(String, _)| {
        let interfaces: &std::collections::HashMap<String, PropMap> = interfaces;
        path == adapter && interfaces.contains_key(MEDIA)
    };
    if !objects.iter().any(media) {
        return Err(Error::Radio("no org.bluez.Media1".into()));
    }
    Ok(Found {
        adapter: adapter.to_owned(),
        device: device.clone(),
        name: text(props, "Alias")
            .or_else(|| text(props, "Name"))
            .unwrap_or_default(),
    })
}

/// Returns once the car has stopped the stream. BlueZ cannot take our socket back, and the car ignores what still comes.
async fn stopped(bluez: &mut Bluez, transport: &str, watch: Duration) -> Error {
    loop {
        tokio::time::sleep(watch).await;
        let state = (TRANSPORT, "State");
        let state: Result<(Variant<Box<dyn RefArg>>,), _> =
            bluez.call(transport, PROPERTIES, "Get", 5, state).await;
        match state {
            Ok((state,)) if state.0.as_str() == Some("active") => {}
            Ok(_) => return Error::Paused,
            Err(_) => return Error::Lost,
        }
    }
}

/// Waits for the next try: 5, 10, 20, 40, 60 s like obdd.
struct Backoff {
    steps: [f64; 5],
    failures: usize,
    next: Instant,
}

impl Backoff {
    fn new(steps: [f64; 5]) -> Self {
        Self {
            steps,
            failures: 0,
            next: Instant::now(),
        }
    }
    fn failed(&mut self) {
        let wait = self.steps[self.failures.min(self.steps.len() - 1)];
        self.next = Instant::now() + Duration::from_secs_f64(wait);
        self.failures += 1;
    }
    fn over(&self) -> bool {
        Instant::now() >= self.next
    }
}

pub struct Daemon {
    pub world: World,
    /// D-Bus address; None is the system bus.
    pub bus: Option<String>,
    pub sudo: PathBuf,
    pub backoff: [f64; 5],
    /// How often bluetoothd is asked whether all is as it was.
    pub watch: Duration,
}

impl Daemon {
    pub fn new(world: World) -> Self {
        Self {
            world,
            bus: None,
            sudo: "sudo".into(),
            backoff: BACKOFF_S,
            watch: Duration::from_secs(1),
        }
    }

    /// Until the manager ends the process.
    pub async fn run(mut self) {
        let mut wait = Backoff::new(self.backoff);
        loop {
            self.world.look();
            if !wait.over() && self.world.picked == self.world.address {
                tokio::time::sleep(Duration::from_millis(20)).await;
                continue;
            }
            let address = self.world.picked.clone();
            if address != self.world.address {
                (self.world.address, self.world.name) = (address.clone(), String::new());
                self.world.error.clear();
                wait = Backoff::new(self.backoff);
            }
            self.world.become_("connecting");
            let Err(error) = self.link(&address).await;
            if self.world.picked == address {
                self.world.fail("waiting", &error);
                if matches!(error, Error::Off | Error::Gone) {
                    wait.failures = 0; // not the car's doing: look again soon
                }
                wait.failed();
            }
        }
    }

    /// From the radio to the sound, until BlueZ is gone or another car is picked.
    async fn link(&mut self, address: &str) -> Result<Infallible, Error> {
        let sudo = self.sudo.clone();
        let radio = move || {
            let stop = AtomicBool::new(false);
            let on = radio_is_on(&sudo, &stop)?;
            if on {
                classic_radio(&sudo, RADIO_WAIT, &stop)?;
            }
            Ok::<_, openpilot_obdd::elm327::Error>(on)
        };
        let radio = tokio::task::spawn_blocking(radio);
        match self.world.during(radio).await {
            Ok(Ok(true)) => {}
            Ok(Ok(false)) => return Err(Error::Off),
            Ok(Err(error)) => return Err(Error::Radio(error.to_string())),
            Err(error) => return Err(Error::Radio(error.to_string())),
        }
        let mut bluez = Bluez::new(self.bus.clone());
        let found = self.world.during(find(&mut bluez, address)).await?;
        self.world.name.clone_from(&found.name);
        let endpoint = Shared::default();
        if let Ok(mut endpoint) = endpoint.lock() {
            endpoint.device.clone_from(&found.device);
        }
        let bluetoothd = self.world.during(bluez.owner()).await?;
        self.register(&mut bluez, &found.adapter, &endpoint).await?;

        let mut wait = Backoff::new(self.backoff);
        let mut linked = false;
        let mut watch = Instant::now() + self.watch;
        loop {
            self.world.look();
            if self.world.picked != address || look_at(&endpoint, |endpoint| endpoint.gone)? {
                return Err(Error::Gone);
            }
            if Instant::now() >= watch {
                let now = self.world.during(bluez.owner()).await;
                if now.ok().as_ref() != Some(&bluetoothd) {
                    return Err(Error::Gone);
                }
                watch = Instant::now() + self.watch;
            }
            match look_at(&endpoint, |endpoint| endpoint.transport.clone())? {
                Some((transport, format)) => {
                    if !linked {
                        (linked, wait) = (true, Backoff::new(self.backoff));
                        self.world.error.clear();
                        self.world.become_("connected");
                    }
                    if self.world.voice.active() && wait.over() {
                        match self.play(&mut bluez, &endpoint, &transport, format).await {
                            Ok(()) => wait.failures = 0,
                            Err(error) => {
                                self.world.fail("connected", &error);
                                wait.failed();
                            }
                        }
                    }
                }
                None if linked => {
                    linked = false;
                    self.world.fail("waiting", &Error::Lost);
                    wait.failed();
                }
                None if wait.over() => {
                    self.world.become_("connecting");
                    if let Err(error) = self.connect(&mut bluez, &endpoint, &found.device).await {
                        self.world.fail("waiting", &error);
                        wait.failed();
                    }
                }
                None => {}
            }
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
    }

    async fn register(
        &mut self,
        bluez: &mut Bluez,
        adapter: &str,
        endpoint: &Shared,
    ) -> Result<(), Error> {
        let answers = Arc::clone(endpoint);
        let answer = move |message: &Message| answers.lock().ok()?.answer(message);
        self.world.during(bluez.serve(ENDPOINT, answer)).await?;
        let property = |value: Box<dyn RefArg>| Variant(value);
        let properties = PropMap::from([
            ("UUID".to_owned(), property(Box::new(SOURCE.to_owned()))),
            ("Codec".to_owned(), property(Box::new(0_u8))), // SBC
            (
                "Capabilities".to_owned(),
                property(Box::new(CAPABILITIES.to_vec())),
            ),
        ]);
        let path = dbus::Path::new(ENDPOINT).map_err(Error::Radio)?;
        let call = bluez.call::<_, ()>(adapter, MEDIA, "RegisterEndpoint", 10, (path, properties));
        Ok(self.world.during(call).await?)
    }

    async fn connect(
        &mut self,
        bluez: &mut Bluez,
        endpoint: &Shared,
        device: &str,
    ) -> Result<(), Error> {
        if let Ok(mut endpoint) = endpoint.lock() {
            endpoint.refused = None; // of an earlier try
        }
        let call = bluez.call::<_, ()>(device, DEVICE, "ConnectProfile", 25, (SINK,));
        let answer = self.world.during(call).await;
        // BlueZ hands us the stream before it answers.
        if look_at(endpoint, |endpoint| endpoint.transport.is_some())? {
            return Ok(());
        }
        if let Some(offered) = look_at(endpoint, |endpoint| endpoint.refused.clone())? {
            return Err(Error::Format(offered));
        }
        answer?;
        // Connected without a stream: let go, so that the next try starts clean.
        let call = bluez.call::<_, ()>(device, DEVICE, "DisconnectProfile", 10, (SINK,));
        let _ = self.world.during(call).await;
        Err(Error::Refused("no stream".into()))
    }

    /// Holds the stream while there is something to hear.
    async fn play(
        &mut self,
        bluez: &mut Bluez,
        endpoint: &Shared,
        transport: &str,
        format: Format,
    ) -> Result<(), Error> {
        let call = bluez.call(transport, TRANSPORT, "Acquire", 10, ());
        let (socket, _, mtu): (OwnedFd, u16, u16) = self.world.during(call).await?;
        self.world.error.clear();
        self.world.become_("playing");
        let watch = self.watch;
        let played = tokio::select! {
            played = self.stream(UnixStream::from(socket), endpoint, format, mtu) => played,
            error = stopped(bluez, transport, watch) => Err(error),
        };
        let call = bluez.call::<_, ()>(transport, TRANSPORT, "Release", 5, ());
        let _ = self.world.during(call).await; // a lost transport has nothing to release
        self.world.become_("connected");
        played
    }

    async fn stream(
        &mut self,
        mut socket: UnixStream,
        endpoint: &Shared,
        format: Format,
        mtu: u16,
    ) -> Result<(), Error> {
        // A full link must cost a packet, not the time of everything after it.
        socket.set_nonblocking(true)?;
        let _ = rustix::net::sockopt::set_socket_send_buffer_size(&socket, QUEUE);
        let mut packets = Packets::new(format, usize::from(mtu))
            .ok_or_else(|| Error::Format(format!("MTU {mtu}")))?;
        let mut pcm = vec![0.; packets.samples()];
        let (began, mut sent) = (Instant::now(), 0_u64);
        while self.world.voice.active() && self.world.picked == self.world.address {
            if look_at(endpoint, |endpoint| endpoint.transport.is_none())? {
                return Err(Error::Lost);
            }
            loop {
                let clock = began.elapsed().as_micros() as u64 * 48 / 1000;
                match due(sent, clock) {
                    Due::Wait => break,
                    Due::Skip(frames) => {
                        packets.skip(frames);
                        sent += (frames * crate::sbc::SAMPLES) as u64;
                        self.world.dropped += frames as u64;
                    }
                    Due::Send => {
                        pcm.fill(0.);
                        self.world.voice.mix(&mut pcm, false, 1.);
                        sent += pcm.len() as u64;
                        let frames = packets.frames() as u64;
                        match socket.write(packets.pack(&pcm)) {
                            Ok(_) => self.world.sent += frames,
                            Err(error) if error.kind() == ErrorKind::WouldBlock => {
                                self.world.dropped += frames;
                            }
                            Err(_) => return Err(Error::Lost),
                        }
                    }
                }
            }
            tokio::time::sleep(Duration::from_millis(5)).await;
            self.world.look();
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::log_capnp::event;
    use openpilot_messaging::{runtime::PubMaster, state::Options};

    /// In a process of its own: the queue has carState's real name.
    #[test]
    fn a_car_state_that_has_just_come_in_is_heard() {
        if std::env::var_os("CAR_AUDIO_TEST").is_none() {
            let name = "daemon::tests::a_car_state_that_has_just_come_in_is_heard";
            let folder = tempfile::Builder::new()
                .prefix("msgq_rust-probe-car-audio-")
                .tempdir_in("/dev/shm")
                .unwrap();
            let prefix = folder.path().file_name().unwrap().to_str().unwrap();
            let status = std::process::Command::new(std::env::current_exe().unwrap())
                .args(["--exact", name])
                .env("OPENPILOT_PREFIX", prefix.strip_prefix("msgq_").unwrap())
                .env("CAR_AUDIO_TEST", "1")
                .status();
            assert!(status.unwrap().success());
            return;
        }
        let mut card = PubMaster::isolated(&["carState"]).unwrap();
        let mut messages = SubMaster::isolated(&["carState"], Options::default()).unwrap();
        assert_eq!(car_now(&mut messages), Car::default(), "none yet");
        for gear in [3, 4, 5, 0, 1] {
            let mut message = capnp::message::Builder::new_default();
            let mut event = message.init_root::<event::Builder<'_>>();
            event.set_valid(true);
            event.set_log_mono_time((monotonic() * 1e9) as u64);
            let mut car = event.init_car_state();
            car.set_virtual_gear(gear);
            car.set_virtual_rpm(3100.);
            card.send(
                "carState",
                &capnp::serialize::write_message_to_words(&message),
            )
            .unwrap();
            // Read in the same call that receives it, as in every look of the daemon.
            assert_eq!(car_now(&mut messages).drive.gear, gear);
        }
        // Card is gone: the engine stops.
        std::thread::sleep(Duration::from_millis(600));
        assert_eq!(car_now(&mut messages), Car::default());
    }
}
