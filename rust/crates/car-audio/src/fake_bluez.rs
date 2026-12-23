//! The daemon against a bluetoothd made of a private D-Bus and a socket pair: everything but the radio and a real car.
//! Needs `dbus-daemon`; without it the tests say so and pass.
use crate::{
    daemon::{Daemon, World},
    sbc::tests::Decoder,
};
use dbus::{
    arg::{PropMap, RefArg, Variant},
    channel::Channel,
    Message, MessageType,
};
use openpilot_engine_sound::Drive;
use openpilot_params::Params;
use openpilot_soundd::engine::Car;
use std::{
    collections::HashMap,
    io::{BufRead, BufReader},
    os::{fd::OwnedFd, unix::net::UnixDatagram},
    path::Path,
    process::{Child, Command, Stdio},
    sync::{
        atomic::{AtomicU8, Ordering},
        mpsc, Arc,
    },
    time::{Duration, Instant},
};

const MAC: &str = "AA:BB:CC:DD:EE:01";
const DEVICE: &str = "/org/bluez/hci0/dev_AA_BB_CC_DD_EE_01";
const STREAM: &str = "/org/bluez/hci0/dev_AA_BB_CC_DD_EE_01/fd0";
const USUAL: [u8; 4] = [0xFF, 0xFF, 2, 53];

enum Order {
    /// The car goes away.
    HangUp,
    /// The car is switched off: it answers no more.
    Off,
    /// The driver takes the radio: the stream is suspended, the socket stays.
    Suspend,
    /// bluetoothd ends without a word.
    Quit,
    /// Another device wants to play through our endpoint: is it let in?
    Stranger(mpsc::Sender<bool>),
}

struct Bluetoothd {
    channel: Channel,
    /// Connections that fail first.
    fail: u32,
    offers: [u8; 4],
    endpoint: Option<(String, String)>,
    speaker: Option<UnixDatagram>,
    active: bool,
    calls: mpsc::Sender<String>,
    packets: mpsc::Sender<(Instant, Vec<u8>)>,
}

impl Bluetoothd {
    fn endpoint_call(&self, method: &str) -> Message {
        let (owner, path) = self.endpoint.clone().unwrap();
        Message::new_method_call(owner, path, "org.bluez.MediaEndpoint1", method).unwrap()
    }

    fn ask(&self, message: Message) -> Result<Message, dbus::Error> {
        let wait = Duration::from_secs(2);
        self.channel.send_with_reply_and_block(message, wait)
    }

    fn configure(&self, device: &str, agreed: Vec<u8>) -> bool {
        let value = |value: Box<dyn RefArg>| Variant(value);
        let device = dbus::Path::new(device.to_owned()).unwrap();
        let properties = PropMap::from([
            ("Device".to_owned(), value(Box::new(device))),
            ("Configuration".to_owned(), value(Box::new(agreed))),
            ("State".to_owned(), value(Box::new("idle".to_owned()))),
        ]);
        let stream = dbus::Path::new(STREAM).unwrap();
        let call = self.endpoint_call("SetConfiguration");
        self.ask(call.append2(stream, properties)).is_ok()
    }

    fn objects(&self) -> HashMap<dbus::Path<'static>, HashMap<String, PropMap>> {
        let value = |value: Box<dyn RefArg>| Variant(value);
        let device = PropMap::from([
            ("Address".to_owned(), value(Box::new(MAC.to_owned()))),
            ("Alias".to_owned(), value(Box::new("IONIQ 5".to_owned()))),
            ("Paired".to_owned(), value(Box::new(true))),
        ]);
        let interfaces = |names: &[&str]| {
            let names = names
                .iter()
                .map(|name| ((*name).to_owned(), PropMap::new()));
            names.collect::<HashMap<_, _>>()
        };
        HashMap::from([
            (
                "/org/bluez/hci0".into(),
                interfaces(&["org.bluez.Adapter1", "org.bluez.Media1"]),
            ),
            (
                DEVICE.into(),
                HashMap::from([("org.bluez.Device1".to_owned(), device)]),
            ),
        ])
    }

    fn answer(&mut self, message: &Message) -> Option<Message> {
        if message.msg_type() != MessageType::MethodCall {
            return None; // NameAcquired
        }
        let failed = |why: &str| {
            let why = std::ffi::CString::new(why).unwrap();
            Some(message.error(&"org.bluez.Error.Failed".into(), &why))
        };
        let method = message.member()?.to_string();
        if !["GetManagedObjects", "Get"].contains(&method.as_str()) {
            self.calls.send(method.clone()).ok()?;
        }
        let reply = message.method_return();
        match method.as_str() {
            "GetManagedObjects" => Some(reply.append1(self.objects())),
            "RegisterEndpoint" => {
                let (path, properties): (dbus::Path<'_>, PropMap) = message.read2().unwrap();
                assert_eq!(message.path()?.to_string(), "/org/bluez/hci0");
                let text = |key: &str| properties[key].0.as_str().unwrap().to_owned();
                assert_eq!(text("UUID"), "0000110a-0000-1000-8000-00805f9b34fb");
                assert_eq!(properties["Codec"].0.as_u64(), Some(0));
                let ours: Vec<u64> = properties["Capabilities"]
                    .0
                    .as_iter()?
                    .filter_map(|b| b.as_u64())
                    .collect();
                assert_eq!(ours, [0x19, 0x15, 2, 29]);
                self.endpoint = Some((message.sender()?.to_string(), path.to_string()));
                Some(reply)
            }
            "ConnectProfile" => {
                assert_eq!(message.path()?.to_string(), DEVICE);
                let uuid: String = message.read1().unwrap();
                assert_eq!(uuid, "0000110b-0000-1000-8000-00805f9b34fb");
                if self.fail > 0 {
                    self.fail -= 1;
                    return failed("br-connection-page-timeout");
                }
                let select = self.endpoint_call("SelectConfiguration");
                match self.ask(select.append1(self.offers.to_vec())) {
                    Ok(agreed) => {
                        assert!(self.configure(DEVICE, agreed.read1().unwrap()));
                        Some(reply)
                    }
                    Err(_) => failed("br-connection-unknown"),
                }
            }
            "Acquire" => {
                let (ours, car) = UnixDatagram::pair().unwrap();
                car.set_nonblocking(true).unwrap();
                (self.speaker, self.active) = (Some(car), true);
                Some(reply.append3(OwnedFd::from(ours), 672_u16, 672_u16))
            }
            "Release" => {
                (self.speaker, self.active) = (None, false);
                Some(reply)
            }
            "Get" => {
                let (interface, name): (String, String) = message.read2().unwrap();
                assert_eq!(
                    (interface.as_str(), name.as_str()),
                    ("org.bluez.MediaTransport1", "State")
                );
                let state = if self.active { "active" } else { "idle" };
                Some(reply.append1(Variant(state.to_owned())))
            }
            _ => Some(reply),
        }
    }

    fn run(mut self, orders: &mpsc::Receiver<Order>) {
        let mut buffer = [0; 2048];
        loop {
            match orders.try_recv() {
                Ok(Order::HangUp) => {
                    self.speaker = None;
                    let stream = dbus::Path::new(STREAM).unwrap();
                    let call = self.endpoint_call("ClearConfiguration");
                    self.ask(call.append1(stream)).unwrap();
                }
                Ok(Order::Off) => self.fail = u32::MAX,
                Ok(Order::Suspend) => self.active = false,
                Ok(Order::Quit) => {
                    let quit = Message::new_method_call(
                        "org.freedesktop.DBus",
                        "/org/freedesktop/DBus",
                        "org.freedesktop.DBus",
                        "ReleaseName",
                    );
                    self.ask(quit.unwrap().append1("org.bluez")).unwrap();
                }
                Ok(Order::Stranger(answer)) => {
                    let other = "/org/bluez/hci0/dev_00_00_00_00_00_02";
                    answer
                        .send(self.configure(other, vec![0x18, 0x15, 2, 29]))
                        .unwrap();
                }
                Err(mpsc::TryRecvError::Empty) => {}
                Err(mpsc::TryRecvError::Disconnected) => return,
            }
            while let Some(length) = self
                .speaker
                .as_ref()
                .and_then(|car| car.recv(&mut buffer).ok())
            {
                let packet = buffer[..length].to_vec();
                let _ = self.packets.send((Instant::now(), packet));
            }
            let wait = Duration::from_millis(1);
            if let Ok(Some(message)) = self.channel.blocking_pop_message(wait) {
                if let Some(reply) = self.answer(&message) {
                    self.channel.send(reply).unwrap();
                }
            }
        }
    }
}

struct Bench {
    bus: Child,
    root: tempfile::TempDir,
    params: Params,
    gear: Arc<AtomicU8>,
    calls: mpsc::Receiver<String>,
    packets: mpsc::Receiver<(Instant, Vec<u8>)>,
    orders: Option<mpsc::Sender<Order>>,
    stop: Option<tokio::sync::oneshot::Sender<()>>,
    threads: Vec<std::thread::JoinHandle<()>>,
}

impl Bench {
    /// None without a `dbus-daemon` on this machine.
    fn new(fail: u32, offers: [u8; 4], settings: &[(&str, &str)]) -> Option<Self> {
        Self::with_radio("true", fail, offers, settings)
    }

    /// `radio`: the program that stands in for sudo, "true" or "false".
    fn with_radio(
        radio: &'static str,
        fail: u32,
        offers: [u8; 4],
        settings: &[(&str, &str)],
    ) -> Option<Self> {
        let Ok(mut bus) = Command::new("dbus-daemon")
            .args(["--session", "--nofork", "--print-address=1"])
            .stdout(Stdio::piped())
            .spawn()
        else {
            println!("skipped: no dbus-daemon");
            return None;
        };
        let mut address = String::new();
        let line = BufReader::new(bus.stdout.take().unwrap()).read_line(&mut address);
        assert!(line.unwrap() > 0);
        let address = address.trim().to_owned();

        let mut channel = Channel::open_private(&address).unwrap();
        channel.register().unwrap();
        let name = Message::new_method_call(
            "org.freedesktop.DBus",
            "/org/freedesktop/DBus",
            "org.freedesktop.DBus",
            "RequestName",
        );
        let name = name.unwrap().append2("org.bluez", 4_u32);
        let owned = channel.send_with_reply_and_block(name, Duration::from_secs(2));
        assert_eq!(owned.unwrap().read1::<u32>().unwrap(), 1);

        let root = tempfile::tempdir().unwrap();
        let params = Params::open(&root.path().join("params"), "d").unwrap();
        for (key, value) in [("CarAudioAddress", MAC), ("VirtualShiftOutput", "1")]
            .iter()
            .chain(settings)
        {
            params.put(key, value.as_bytes()).unwrap();
        }
        let (calls_in, calls) = mpsc::channel();
        let (packets_in, packets) = mpsc::channel();
        let (orders, orders_out) = mpsc::channel();
        let gear = Arc::new(AtomicU8::new(0));
        let (stop, stopped) = tokio::sync::oneshot::channel();
        let bluetoothd = std::thread::spawn(move || {
            Bluetoothd {
                channel,
                fail,
                offers,
                endpoint: None,
                speaker: None,
                active: false,
                calls: calls_in,
                packets: packets_in,
            }
            .run(&orders_out);
        });
        let (store, folder, shifts) = (params.clone(), root.path().to_owned(), Arc::clone(&gear));
        let daemon = std::thread::spawn(move || {
            let car = move || Car {
                drive: Drive {
                    rpm: 4200.,
                    load: 0.8,
                    gear: shifts.load(Ordering::Relaxed),
                    range: 2,
                    free: false,
                },
                moving: false,
            };
            let mut daemon = Daemon::new(World::new(store, Box::new(car), folder));
            daemon.bus = Some(address);
            daemon.sudo = radio.into();
            daemon.backoff = [0.15; 5];
            daemon.watch = Duration::from_millis(50);
            let runtime = tokio::runtime::Builder::new_current_thread()
                .enable_all()
                .build()
                .unwrap();
            runtime.block_on(async {
                tokio::select! {
                    _ = daemon.run() => {}
                    _ = stopped => {}
                }
            });
        });
        Some(Self {
            bus,
            root,
            params,
            gear,
            calls,
            packets,
            orders: Some(orders),
            stop: Some(stop),
            threads: vec![daemon, bluetoothd],
        })
    }

    fn shift(&self, gear: u8) {
        self.gear.store(gear, Ordering::Relaxed);
    }

    fn call(&self) -> String {
        self.calls.recv_timeout(Duration::from_secs(5)).unwrap()
    }

    fn status(&self) -> serde_json::Value {
        let path: &Path = self.root.path();
        std::fs::read(path.join("car_audio.json"))
            .ok()
            .and_then(|bytes| serde_json::from_slice(&bytes).ok())
            .unwrap_or_default()
    }

    /// The status once it says so.
    fn wait(&self, state: &str, error: &str) -> serde_json::Value {
        let end = Instant::now() + Duration::from_secs(5);
        loop {
            let status = self.status();
            if status["state"] == state && status["error"] == error {
                return status;
            }
            assert!(Instant::now() < end, "{state} {error}: {status}");
            std::thread::sleep(Duration::from_millis(2));
        }
    }
}

impl Drop for Bench {
    fn drop(&mut self) {
        drop((self.stop.take(), self.orders.take()));
        for thread in self.threads.drain(..) {
            let joined = thread.join();
            assert!(joined.is_ok() || std::thread::panicking());
        }
        let _ = self.bus.kill();
        let _ = self.bus.wait();
    }
}

fn number(bytes: &[u8]) -> u32 {
    bytes.iter().fold(0, |n, byte| n << 8 | u32::from(*byte))
}

#[test]
fn the_car_hears_the_engine_while_a_gear_is_in_and_gets_its_stream_back() {
    let Some(bench) = Bench::new(1, USUAL, &[("VirtualShiftSound", "3")]) else {
        return;
    };
    assert_eq!(
        [bench.call(), bench.call()],
        ["RegisterEndpoint", "ConnectProfile"]
    );
    bench.wait("waiting", "silent br-connection-page-timeout"); // the car is off
    assert_eq!(bench.call(), "ConnectProfile");
    let status = bench.wait("connected", "");
    assert_eq!(
        (&status["address"], &status["name"]),
        (&MAC.into(), &"IONIQ 5".into())
    );
    std::thread::sleep(Duration::from_millis(150));
    assert!(bench.packets.try_recv().is_err()); // the phone may play: nothing is held

    bench.shift(3);
    assert_eq!(bench.call(), "Acquire");
    bench.wait("playing", "");
    std::thread::sleep(Duration::from_millis(1200));
    bench.shift(0);
    assert_eq!(bench.call(), "Release");
    bench.wait("connected", "");

    let packets: Vec<_> = bench.packets.try_iter().collect();
    let (began, first) = &packets[0];
    let (mut car, mut heard) = (Decoder::default(), Vec::new());
    for (turn, (at, packet)) in packets.iter().enumerate() {
        assert_eq!(
            (packet.len(), packet[0], packet[1], packet[12]),
            (13 + 7 * 66, 0x80, 96, 7)
        );
        assert_eq!(number(&packet[2..4]) as usize, turn);
        let ahead = (number(&packet[4..8]) - number(&first[4..8])) as f64 / 48.;
        let ahead = ahead - (*at - *began).as_secs_f64() * 1000.;
        // The first ones leave together to be ahead; a busy machine may be late, never early.
        assert!(
            (-60. ..85.).contains(&ahead),
            "packet {turn}: {ahead:.0} ms"
        );
        let mut rest = &packet[13..];
        while !rest.is_empty() {
            let (pcm, length) = car.frame(rest);
            heard.extend(pcm.into_iter().flatten());
            rest = &rest[length..];
        }
    }
    let loud = |from: f64, to: f64| {
        let part = &heard[(from * 48e3) as usize..(to * 48e3) as usize];
        (part.iter().map(|x| x * x).sum::<f64>() / part.len() as f64).sqrt()
    };
    assert!(loud(0.4, 1.1) > 0.1, "{}", loud(0.4, 1.1));
    let end = heard.len() as f64 / 48e3;
    assert!(
        loud(end - 0.05, end) < 0.01,
        "cut off: {}",
        loud(end - 0.05, end)
    );
    let status = bench.status();
    assert!(status["sent"].as_u64().unwrap() as usize >= heard.len() / 128 - 7);
}

#[test]
fn a_lost_car_is_connected_again_and_nobody_else_gets_in() {
    let Some(bench) = Bench::new(0, USUAL, &[("VirtualShiftSound", "1")]) else {
        return;
    };
    bench.shift(2);
    let calls = [bench.call(), bench.call(), bench.call()];
    assert_eq!(calls, ["RegisterEndpoint", "ConnectProfile", "Acquire"]);
    bench.wait("playing", "");
    let orders = bench.orders.as_ref().unwrap();
    let (answer, let_in) = mpsc::channel();
    orders.send(Order::Stranger(answer)).unwrap();
    assert!(!let_in.recv_timeout(Duration::from_secs(5)).unwrap());
    orders.send(Order::HangUp).unwrap();
    assert_eq!(bench.call(), "Release");
    bench.wait("waiting", "lost");
    assert_eq!([bench.call(), bench.call()], ["ConnectProfile", "Acquire"]);
    bench.wait("playing", "");
}

#[test]
fn listening_ends_with_the_reason_when_the_car_cannot_play() {
    // 44.1 kHz only: against the A2DP specification, but then the page has to say so.
    let Some(bench) = Bench::new(0, [0x2F, 0xFF, 2, 53], &[("EngineSoundPreview", "2")]) else {
        return;
    };
    bench.wait("waiting", "format [2f, ff, 02, 35]");
    let end = Instant::now() + Duration::from_secs(5);
    while bench.params.get("EngineSoundPreview").unwrap().as_deref() != Some(b"0") {
        assert!(Instant::now() < end, "still asked");
        std::thread::sleep(Duration::from_millis(5));
    }
    assert!(bench.calls.try_iter().all(|call| call != "Acquire"));
    bench.orders.as_ref().unwrap().send(Order::Off).unwrap();
    bench.wait("waiting", "silent br-connection-page-timeout"); // the reason of now, not of before
}

#[test]
fn a_car_that_takes_another_source_is_left_alone_for_a_while() {
    let Some(bench) = Bench::new(0, USUAL, &[("VirtualShiftSound", "1")]) else {
        return;
    };
    bench.shift(2);
    bench.wait("playing", "");
    bench.orders.as_ref().unwrap().send(Order::Suspend).unwrap();
    bench.wait("connected", "paused");
    bench.wait("playing", ""); // asked again after the wait
    let calls: Vec<_> = bench.calls.try_iter().collect();
    let expected = [
        "RegisterEndpoint",
        "ConnectProfile",
        "Acquire",
        "Release",
        "Acquire",
    ];
    assert_eq!(calls, expected);
}

#[test]
fn a_bluetoothd_that_ends_and_a_radio_that_is_off_are_told_apart() {
    let Some(bench) = Bench::new(0, USUAL, &[]) else {
        return;
    };
    bench.wait("connected", "");
    bench.orders.as_ref().unwrap().send(Order::Quit).unwrap();
    bench.wait("waiting", "gone");
    drop(bench);
    let off = Bench::with_radio("false", 0, USUAL, &[("EngineSoundPreview", "1")]).unwrap();
    off.wait("waiting", "off");
    assert!(off.calls.try_iter().next().is_none()); // the user's switch stays as it is
}

#[test]
fn another_pick_leaves_the_old_car() {
    let Some(bench) = Bench::new(0, USUAL, &[]) else {
        return;
    };
    bench.wait("connected", "");
    let other = "00:11:22:33:44:55";
    bench
        .params
        .put("CarAudioAddress", other.as_bytes())
        .unwrap();
    let status = bench.wait("waiting", "unpaired"); // BlueZ does not know it
    assert_eq!(
        (&status["address"], &status["name"]),
        (&other.into(), &"".into())
    );
}
