//! The dongle link on the device (obd/elm327.py BleLink): BlueZ over D-Bus through openpilot-bluetooth.
//!
//! Proven on the car 12-08 with an infocar180 by the Python original: LE GATT service FFF0, write FFF2 as
//! write-without-response ('command'), replies on notify FFF1 through an AcquireNotify socket (MTU 23).
//! Classic (PIN) dongles (user 12-10): a dongle paired on the Carrot Web Bluetooth page with its PIN that offers
//! SPP gets an RFCOMM stream instead (`open_classic`); same cmd()/close(), so Elm and obdd do not change. Not tried
//! on a car yet, like the original.
use crate::elm327::{Error, Link};
use dbus::arg::{AppendAll, PropMap, ReadAll, RefArg, Variant};
use openpilot_bluetooth::bluez::{self, Bluez};
use rustix::event::{poll, PollFd, PollFlags, Timespec};
use std::{
    collections::HashMap,
    future::Future,
    os::fd::OwnedFd,
    path::Path,
    process::{Command, Stdio},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    time::{Duration, Instant},
};

const WRITE_UUID: &str = "0000fff2-0000-1000-8000-00805f9b34fb";
const NOTIFY_UUID: &str = "0000fff1-0000-1000-8000-00805f9b34fb";
/// Serial Port Profile: classic ELM327 clones.
const SPP_UUID: &str = "00001101-0000-1000-8000-00805f9b34fb";
const DEVICE: &str = "org.bluez.Device1";
const ADAPTER: &str = "org.bluez.Adapter1";
const GATT: &str = "org.bluez.GattCharacteristic1";
const PROPERTIES: &str = "org.freedesktop.DBus.Properties";
const ENABLED: &str = "/data/bluetooth/ENABLED";
/// Same switch as the Carrot Web Bluetooth page (operation 'radio').
const RADIO_ON: [&[&str]; 3] = [
    &["mkdir", "-p", "/data/bluetooth"],
    &["touch", ENABLED],
    &["systemctl", "start", "carrot-bluetooth-radio"],
];
/// `btmgmt` steps: the controller takes the change only while it is off.
const BREDR_ON: [(&str, &str); 3] = [("power", "off"), ("bredr", "on"), ("power", "on")];
const RADIO_OFF: [&[&str]; 3] = [
    &["rm", "-f", ENABLED],
    &["systemctl", "stop", "carrot-bluetooth-radio"],
    &["systemctl", "stop", "bluetooth"],
];
const DISCOVER_S: f64 = 15.0;

/// Every BlueZ object: its path and its properties by interface.
pub type Objects = Vec<(String, HashMap<String, PropMap>)>;

/// What one `sudo -n` command gave.
pub struct Output {
    pub code: i32,
    pub stdout: String,
    pub stderr: String,
}

/// Runs `sudo -n args` for at most the given seconds; the flag, when given, aborts the wait once it is set.
pub type Sudo = Box<dyn FnMut(&[&str], f64, Option<&AtomicBool>) -> Result<Output, Error>>;

/// The same for a `BleLink` runner and the plain `sudo`.
type Run<'a> = &'a mut dyn FnMut(&[&str], f64, Option<&AtomicBool>) -> Result<Output, Error>;

/// Opens the RFCOMM stream of the classic dongle with this MAC; the flag aborts the channel lookup.
pub type Rfcomm = Box<dyn FnMut(&str, &AtomicBool) -> Result<OwnedFd, Error>>;

fn sudo(args: &[&str], timeout: f64, stop: Option<&AtomicBool>) -> Result<Output, Error> {
    elevated(Path::new("sudo"), args, timeout, stop)
}

fn elevated(
    program: &Path,
    args: &[&str],
    timeout: f64,
    stop: Option<&AtomicBool>,
) -> Result<Output, Error> {
    let mut command = Command::new(program);
    command.arg("-n").args(args);
    run(command, &format!("sudo {}", args.join(" ")), timeout, stop)
}

fn run(
    mut command: Command,
    name: &str,
    timeout: f64,
    stop: Option<&AtomicBool>,
) -> Result<Output, Error> {
    let failed = |error: std::io::Error| Error::Link(format!("{name}: {error}"));
    // stdin is a pipe held open until the exit, never /dev/null: btmgmt (BlueZ 5.72) cannot poll /dev/null and
    // then never runs its command, so `btmgmt info` sat until the timeout on every connect (C4, 12-14). The
    // Python original let the child inherit the manager's terminal.
    // shortcut: the output is read after the exit, so a command that prints more than a pipe holds (64 KiB)
    // would time out; none of ours prints more than a few lines.
    let mut child = command
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(failed)?;
    let end = Instant::now() + Duration::from_secs_f64(timeout);
    while child.try_wait().map_err(failed)?.is_none() {
        let stopped = stop.is_some_and(|stop| stop.load(Ordering::Relaxed));
        if stopped || Instant::now() >= end {
            let _ = child.kill();
            let _ = child.wait();
            return Err(if stopped {
                Error::Stopped
            } else {
                Error::Link(format!("{name} timed out after {timeout} seconds"))
            });
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    let output = child.wait_with_output().map_err(failed)?;
    Ok(Output {
        code: output.status.code().unwrap_or(-1),
        stdout: String::from_utf8_lossy(&output.stdout).into_owned(),
        stderr: String::from_utf8_lossy(&output.stderr).into_owned(),
    })
}

fn start_radio(run: Run<'_>, stop: &AtomicBool) -> Result<(), Error> {
    for command in RADIO_ON {
        // idempotent; also restarts the radio service if it died
        let done = run(command, 20.0, Some(stop))?;
        if done.code != 0 {
            let why: String = done.stderr.trim().chars().take(60).collect();
            return Err(Error::Link(format!("radio: {why}")));
        }
    }
    Ok(())
}

/// The controller's settings in `btmgmt info` output; empty when it reports none.
fn current_settings(info: &str) -> Vec<&str> {
    let current = info.lines().find(|line| line.contains("current settings"));
    current
        .and_then(|line| line.split_once(':'))
        .map(|(_, settings)| settings.split_whitespace().collect())
        .unwrap_or_default()
}

/// Whether the user has the radio on: the switch of the Bluetooth page.
pub fn radio_is_on(sudo: &Path, stop: &AtomicBool) -> Result<bool, Error> {
    Ok(elevated(sudo, &["test", "-f", ENABLED], 10.0, Some(stop))?.code == 0)
}

/// The radio on with BR/EDR, for what talks to a car (car_audio, the web page's search). A resting obdd gives BR/EDR
/// back itself (rest.rs), so that is waited for; an obdd that was killed cannot, so after `patience` it is switched on
/// from here, which drops every link of the radio. `sudo` is the program that runs the commands.
pub fn classic_radio(sudo: &Path, patience: Duration, stop: &AtomicBool) -> Result<(), Error> {
    let run: Run<'_> = &mut |args, timeout, stop| elevated(sudo, args, timeout, stop);
    start_radio(run, stop)?;
    classic_on(run, patience, stop)
}

fn classic_on(run: Run<'_>, patience: Duration, stop: &AtomicBool) -> Result<(), Error> {
    let end = Instant::now() + patience;
    loop {
        let info = run(&["btmgmt", "--index", "0", "info"], 10.0, Some(stop))?.stdout;
        let settings = current_settings(&info);
        let ready = ["powered", "br/edr"].iter().all(|on| settings.contains(on));
        if settings.is_empty() || ready {
            return Ok(());
        }
        if Instant::now() >= end {
            break;
        }
        std::thread::sleep(Duration::from_millis(500));
    }
    for (what, value) in BREDR_ON {
        run(&["btmgmt", "--index", "0", what, value], 3.0, None)?;
    }
    Ok(())
}

/// The RFCOMM channel of the dongle's SPP record in `sdptool search` output; 1, the channel ELM327 clones use,
/// when it names none.
fn spp_channel(output: &str) -> u8 {
    // re.search(r'Channel:\s*(\d+)')
    let numbers = output.split("Channel:").skip(1).map(|rest| {
        let digits = rest.trim_start();
        let end = digits
            .find(|c: char| !c.is_ascii_digit())
            .unwrap_or(digits.len());
        &digits[..end]
    });
    numbers
        .filter(|digits| !digits.is_empty())
        .find_map(|digits| digits.parse().ok())
        .unwrap_or(1)
}

/// `spp_channel` (sdptool, on the device since AGNOS), then the RFCOMM connect with the original's 15 s timeout.
fn rfcomm(mac: &str, stop: &AtomicBool) -> Result<OwnedFd, Error> {
    let mut lookup = Command::new("sdptool");
    lookup.args(["search", "--bdaddr", mac, "SP"]);
    let channel = match run(lookup, "sdptool", 10.0, Some(stop)) {
        Ok(output) => spp_channel(&output.stdout),
        Err(Error::Stopped) => return Err(Error::Stopped),
        Err(_) => 1,
    };
    let connected =
        openpilot_bluetooth::rfcomm_kernel::connect(mac, channel, Duration::from_secs(15));
    connected.map_err(|error| Error::Link(error.to_string()))
}

/// The whole line on a classic dongle's stream (`sock.sendall`).
fn send_all(fd: &OwnedFd, mut data: &[u8]) -> Result<(), Error> {
    while !data.is_empty() {
        match rustix::io::write(fd, data) {
            Ok(0) => return Err(Error::Link("dongle disconnected".into())),
            Ok(size) => data = &data[size..],
            Err(rustix::io::Errno::INTR) => {}
            Err(error) => return Err(Error::Link(format!("dongle socket: {error}"))),
        }
    }
    Ok(())
}

fn text(props: &PropMap, key: &str) -> Option<String> {
    props.get(key)?.0.as_str().map(str::to_owned)
}

fn flag(props: &PropMap, key: &str) -> bool {
    props
        .get(key)
        .and_then(|value| value.0.as_i64())
        .is_some_and(|value| value != 0)
}

fn address(props: &PropMap) -> String {
    text(props, "Address").unwrap_or_default().to_uppercase()
}

/// The picked dongle's device object. A discovered (not cached) entry carries RSSI; a connected one is ours from a
/// previous run.
fn find(objects: &Objects, mac: &str, connected: bool) -> Option<String> {
    objects.iter().find_map(|(path, interfaces)| {
        let props = interfaces.get(DEVICE)?;
        let ours = address(props) == mac && (!connected || flag(props, "Connected"));
        (ours && (connected || props.contains_key("RSSI"))).then(|| path.clone())
    })
}

/// Whether the picked dongle is a classic (PIN) one: paired on the Carrot Web Bluetooth page and offering SPP.
///
/// Why paired + SPP and nothing looser: the BLE dongle proven 12-08 is dual mode and its BR/EDR bearer failed
/// (br-connection-profile-unavailable), so any other dongle stays on the LE path. A BLE GATT dongle is never
/// paired (no pairing needed) and discovery forgets its cached entry, so it cannot land here by accident.
fn classic(objects: &Objects, mac: &str) -> Result<bool, Error> {
    let mut devices = objects
        .iter()
        .filter_map(|(_, interfaces)| interfaces.get(DEVICE));
    let Some(props) = devices.find(|props| address(props) == mac) else {
        return Ok(false);
    };
    if !flag(props, "Paired") {
        return Ok(false);
    }
    let uuids = props.get("UUIDs").and_then(|value| value.0.as_iter());
    let spp = uuids.is_some_and(|mut uuids| uuids.any(|uuid| uuid.as_str() == Some(SPP_UUID)));
    if !spp {
        // BlueZ shows Paired before its SDP browse fills UUIDs. Never fall to the BLE path here: it would
        // power-cycle the radio and RemoveDevice the bond just made. The next retry looks again.
        return Err(Error::Link(format!(
            "{mac} paired, no serial port service (SPP) yet"
        )));
    }
    Ok(true)
}

/// The device's characteristic with this UUID (the last one listed, as a Python dict keeps it).
fn characteristic(objects: &Objects, dev: &str, uuid: &str) -> Option<String> {
    let under = format!("{dev}/");
    let mut found = objects
        .iter()
        .rev()
        .filter(|(path, _)| path.starts_with(&under));
    found
        .find(|(_, interfaces)| {
            interfaces
                .get(GATT)
                .and_then(|props| text(props, "UUID"))
                .as_deref()
                == Some(uuid)
        })
        .map(|(path, _)| path.clone())
}

enum Failure {
    Bus(bluez::Error),
    Stopped,
}

impl From<Failure> for Error {
    fn from(failure: Failure) -> Self {
        match failure {
            Failure::Stopped => Self::Stopped,
            Failure::Bus(error) => {
                let why = error.to_string();
                // a D-Bus call that ran out of time has no text of its own
                Self::Link(if why.is_empty() {
                    "TimeoutError".into()
                } else {
                    why
                })
            }
        }
    }
}

/// Drive one BlueZ call on our runtime; the flag, when given, abandons it once the process is told to stop.
fn drive<T>(
    runtime: &tokio::runtime::Runtime,
    stop: Option<&AtomicBool>,
    call: impl Future<Output = Result<T, bluez::Error>>,
) -> Result<T, Failure> {
    runtime.block_on(async {
        let stopped = async {
            while !stop.is_some_and(|stop| stop.load(Ordering::Relaxed)) {
                tokio::time::sleep(Duration::from_millis(50)).await;
            }
        };
        tokio::select! {
            result = call => result.map_err(Failure::Bus),
            () = stopped => Err(Failure::Stopped),
        }
    })
}

/// Whether the socket has something to read within `wait`. Polls in short slices so a stop is seen at once.
fn readable(fd: &OwnedFd, stop: &AtomicBool, wait: Duration) -> Result<bool, Error> {
    let end = Instant::now() + wait;
    loop {
        if stop.load(Ordering::Relaxed) {
            return Err(Error::Stopped);
        }
        let left = end.saturating_duration_since(Instant::now());
        let slice = Timespec {
            tv_sec: 0,
            tv_nsec: left.min(Duration::from_millis(100)).subsec_nanos().into(),
        };
        match poll(&mut [PollFd::new(fd, PollFlags::IN)], Some(&slice)) {
            Ok(ready) if ready > 0 => return Ok(true),
            Ok(_) | Err(rustix::io::Errno::INTR) => {}
            Err(error) => return Err(Error::Link(format!("dongle socket: {error}"))),
        }
        if left.is_zero() {
            return Ok(false);
        }
    }
}

/// One notification; None when nothing is there after all, Err when the dongle is gone.
fn receive(fd: &OwnedFd) -> Result<Option<Vec<u8>>, Error> {
    let mut buffer = [0_u8; 1024];
    match rustix::io::read(fd, &mut buffer[..]) {
        Ok(0) => Err(Error::Link("dongle disconnected".into())),
        Ok(size) => Ok(Some(buffer[..size].to_vec())),
        Err(rustix::io::Errno::INTR | rustix::io::Errno::AGAIN) => Ok(None),
        Err(error) => Err(Error::Link(format!("dongle socket: {error}"))),
    }
}

/// One process-long link object: open()/close() per connection, restore() once when the feature stops.
pub struct BleLink {
    /// ObdBleAddress: the dongle the user picked on the Carrot Web Bluetooth page, by MAC, never by name (ELM327
    /// clones advertise many names). Re-read on every open() and while connected (repicked()).
    target: Box<dyn FnMut() -> String>,
    runner: Sudo,
    rfcomm: Rfcomm,
    stop: Arc<AtomicBool>,
    runtime: tokio::runtime::Runtime,
    mac: String,
    /// The dongle's Alias, kept after a close like the original's.
    name: String,
    bluez: Option<Bluez>,
    dev: Option<String>,
    write: Option<String>,
    fd: Option<OwnedFd>,
    /// `fd` is a classic dongle's RFCOMM stream, written directly; otherwise the BLE notify socket.
    classic: bool,
    radio_changed: bool,
    /// Set while BR/EDR is off because of us.
    bredr_index: Option<String>,
}

impl BleLink {
    /// `stop` is set by SIGINT/SIGTERM: every wait in open() and cmd() gives up at once.
    pub fn new(target: Box<dyn FnMut() -> String>, stop: Arc<AtomicBool>) -> std::io::Result<Self> {
        Self::with_sudo(target, stop, Box::new(sudo))
    }

    fn with_sudo(
        target: Box<dyn FnMut() -> String>,
        stop: Arc<AtomicBool>,
        sudo: Sudo,
    ) -> std::io::Result<Self> {
        Ok(Self {
            target,
            runner: sudo,
            rfcomm: Box::new(rfcomm),
            stop,
            runtime: tokio::runtime::Builder::new_current_thread()
                .enable_all()
                .build()?,
            mac: String::new(),
            name: String::new(),
            bluez: None,
            dev: None,
            write: None,
            fd: None,
            classic: false,
            radio_changed: false,
            bredr_index: None,
        })
    }

    /// A command during open(): a stop aborts it.
    fn sudo(&mut self, args: &[&str], timeout: f64) -> Result<Output, Error> {
        (self.runner)(args, timeout, Some(&*self.stop))
    }

    fn try_call<A: AppendAll, R: ReadAll>(
        &mut self,
        path: &str,
        interface: &str,
        method: &str,
        seconds: u64,
        args: A,
    ) -> Result<R, Failure> {
        let bluez = self.bluez.get_or_insert_with(|| Bluez::new(None));
        let call = bluez.call(path, interface, method, seconds, args);
        drive(&self.runtime, Some(&*self.stop), call)
    }

    fn call<A: AppendAll, R: ReadAll>(
        &mut self,
        path: &str,
        interface: &str,
        method: &str,
        seconds: u64,
        args: A,
    ) -> Result<R, Error> {
        Ok(self.try_call(path, interface, method, seconds, args)?)
    }

    fn objects(&mut self) -> Result<Objects, Error> {
        let bluez = self.bluez.get_or_insert_with(|| Bluez::new(None));
        Ok(drive(
            &self.runtime,
            Some(&*self.stop),
            bluez.managed_objects(),
        )?)
    }

    fn device_text(&mut self, dev: &str, name: &str) -> Result<String, Error> {
        let (value,): (Variant<Box<dyn RefArg>>,) =
            self.call(dev, PROPERTIES, "Get", 10, (DEVICE, name))?;
        value
            .0
            .as_str()
            .map(str::to_owned)
            .ok_or_else(|| Error::Link(format!("{name} is not text")))
    }

    fn device_flag(&mut self, dev: &str, name: &str) -> Result<bool, Error> {
        let (value,): (Variant<Box<dyn RefArg>>,) =
            self.call(dev, PROPERTIES, "Get", 10, (DEVICE, name))?;
        Ok(value.0.as_i64().is_some_and(|value| value != 0))
    }

    fn pause(&self, seconds: f64) -> Result<(), Error> {
        let end = Instant::now() + Duration::from_secs_f64(seconds);
        while Instant::now() < end {
            if self.stop.load(Ordering::Relaxed) {
                return Err(Error::Stopped);
            }
            std::thread::sleep(Duration::from_millis(25));
        }
        Ok(())
    }

    fn adapter(&mut self) -> Result<String, Error> {
        // the radio service attaches the controller a moment after it starts
        let end = Instant::now() + Duration::from_secs(10);
        loop {
            let objects = self.objects()?;
            let adapters = objects
                .iter()
                .filter(|(_, interfaces)| interfaces.contains_key(ADAPTER));
            if let Some(first) = adapters.map(|(path, _)| path).min() {
                return Ok(first.clone());
            }
            if Instant::now() > end {
                return Err(Error::Link("no Bluetooth adapter".into()));
            }
            self.pause(0.5)?;
        }
    }

    fn bredr_back(&mut self) -> Result<(), Error> {
        if let Some(index) = self.bredr_index.clone() {
            for (what, value) in BREDR_ON {
                (self.runner)(&["btmgmt", "--index", &index, what, value], 3.0, None)?;
            }
            self.bredr_index = None;
        }
        Ok(())
    }

    /// The dongle is dual mode and BlueZ 5.72 tried BR/EDR first, failing with br-connection-profile-unavailable
    /// (car, 12-08). With BR/EDR off the controller can only connect over LE. Classic (BR/EDR) devices cannot
    /// connect while it is off, so restore() turns it back on when the feature stops. power off/on is needed to
    /// change it and drops other links.
    fn le_only(&mut self, adapter: &str) -> Result<(), Error> {
        let index = adapter.rsplit("hci").next().unwrap_or_default().to_owned();
        let info = self
            .sudo(&["btmgmt", "--index", &index, "info"], 10.0)?
            .stdout;
        let settings = current_settings(&info);
        let bredr = settings.contains(&"br/edr");
        if bredr {
            self.sudo(&["btmgmt", "--index", &index, "power", "off"], 10.0)?;
            self.sudo(&["btmgmt", "--index", &index, "bredr", "off"], 10.0)?;
            self.bredr_index = Some(index.clone());
        }
        if bredr || !settings.contains(&"powered") {
            self.sudo(&["btmgmt", "--index", &index, "power", "on"], 10.0)?;
        }
        Ok(())
    }

    fn discover(
        &mut self,
        adapter: &str,
        status: &mut dyn FnMut(&'static str),
    ) -> Result<String, Error> {
        status("searching");
        // a cached entry keeps the BR/EDR bearer that failed: forget it first
        for (path, interfaces) in self.objects()? {
            let stale = |props: &PropMap| address(props) == self.mac && !flag(props, "Paired");
            if interfaces.get(DEVICE).is_some_and(stale) {
                let path = dbus::Path::new(path).map_err(Error::Link)?;
                match self.try_call::<_, ()>(adapter, ADAPTER, "RemoveDevice", 10, (path,)) {
                    Ok(()) | Err(Failure::Bus(bluez::Error::Remote { .. })) => {}
                    Err(failure) => return Err(failure.into()),
                }
            }
        }
        let mut filter = PropMap::new();
        filter.insert(
            "Transport".into(),
            Variant(Box::new("le".to_owned()) as Box<dyn RefArg>),
        );
        self.call::<_, ()>(adapter, ADAPTER, "SetDiscoveryFilter", 10, (filter,))?;
        self.call::<_, ()>(adapter, ADAPTER, "StartDiscovery", 10, ())?;
        let found = self.scan(status);
        if let Some(bluez) = self.bluez.as_mut() {
            let _ = drive(
                &self.runtime,
                None,
                bluez.call::<_, ()>(adapter, ADAPTER, "StopDiscovery", 10, ()),
            );
        }
        found
    }

    fn scan(&mut self, status: &mut dyn FnMut(&'static str)) -> Result<String, Error> {
        let end = Instant::now() + Duration::from_secs_f64(DISCOVER_S);
        while Instant::now() < end {
            if let Some(found) = find(&self.objects()?, &self.mac, false) {
                return Ok(found);
            }
            status("searching");
            self.pause(0.25)?;
        }
        let mac = &self.mac;
        Err(Error::Link(format!(
            "{mac} not advertising (BLE). PIN dongle: OBD off, pair it with its PIN, OBD on"
        )))
    }

    /// A classic (PIN) dongle: an RFCOMM stream to its serial port, paired on the Carrot Web Bluetooth page.
    fn open_classic(
        &mut self,
        objects: &Objects,
        status: &mut dyn FnMut(&'static str),
    ) -> Result<(), Error> {
        // an earlier BLE try may have switched BR/EDR off; RFCOMM needs it
        self.bredr_back()?;
        let mut devices = objects
            .iter()
            .filter_map(|(_, interfaces)| interfaces.get(DEVICE));
        let props = devices.find(|props| address(props) == self.mac);
        self.name = props
            .and_then(|props| text(props, "Alias"))
            .unwrap_or_default();
        status("connecting");
        let mac = self.mac.clone();
        self.fd = Some((self.rfcomm)(&mac, &self.stop)?);
        self.classic = true;
        Ok(())
    }

    /// Undo only the global changes this process made: BR/EDR off, and the radio if it was off before.
    fn undo(&mut self) -> Result<(), Error> {
        self.bredr_back()?;
        if self.radio_changed {
            for command in RADIO_OFF {
                (self.runner)(command, 5.0, None)?;
            }
            self.radio_changed = false;
        }
        Ok(())
    }
}

impl BleLink {
    fn picked(&mut self) -> String {
        (self.target)().trim().to_uppercase()
    }
}

impl Link for BleLink {
    /// Radio on, LE-only adapter, find the picked dongle, connect, acquire notify.
    fn open(&mut self, status: &mut dyn FnMut(&'static str)) -> Result<(), Error> {
        self.mac = self.picked();
        if self.mac.is_empty() {
            // nothing picked yet: leave the radio alone, but hand back BR/EDR an earlier BLE pick switched off
            // (Delete, then pair a PIN dongle on the same drive: its scan and pairing need BR/EDR)
            self.bredr_back()?;
            return Err(Error::Link("no dongle selected".into()));
        }
        status("radio");
        self.radio_changed |= self.sudo(&["test", "-f", ENABLED], 10.0)?.code != 0;
        start_radio(&mut self.runner, &self.stop)?;
        let adapter = self.adapter()?;
        let objects = self.objects()?;
        if classic(&objects, &self.mac)? {
            return self.open_classic(&objects, status);
        }
        self.le_only(&adapter)?;
        let dev = match find(&self.objects()?, &self.mac, true) {
            Some(dev) => dev,
            None => self.discover(&adapter, status)?,
        };
        self.dev = Some(dev.clone());
        if let Ok(name) = self.device_text(&dev, "Alias") {
            self.name = name;
        }
        status("connecting");
        if !self.device_flag(&dev, "Connected")? {
            self.call::<_, ()>(&dev, DEVICE, "Connect", 20, ())?;
        }
        let end = Instant::now() + Duration::from_secs(10);
        while !self.device_flag(&dev, "ServicesResolved")? {
            if Instant::now() > end {
                return Err(Error::Link("GATT services not resolved".into()));
            }
            self.pause(0.1)?;
        }
        let objects = self.objects()?;
        let (Some(write), Some(notify)) = (
            characteristic(&objects, &dev, WRITE_UUID),
            characteristic(&objects, &dev, NOTIFY_UUID),
        ) else {
            return Err(Error::Link("not an FFF0 ELM327".into()));
        };
        self.write = Some(write);
        let (fd, _mtu): (OwnedFd, u16) =
            self.call(&notify, GATT, "AcquireNotify", 10, (PropMap::new(),))?;
        self.fd = Some(fd);
        Ok(())
    }

    fn cmd(&mut self, text: &str, wait: f64) -> Result<String, Error> {
        let Some(fd) = self.fd.as_ref() else {
            return Err(Error::Link("dongle not connected".into()));
        };
        // drop a late reply to an earlier command
        while readable(fd, &self.stop, Duration::ZERO)? {
            receive(fd)?;
        }
        let line = format!("{text}\r").into_bytes();
        if self.classic {
            send_all(fd, &line)?;
        } else {
            let Some(write) = self.write.clone() else {
                return Err(Error::Link("dongle not connected".into()));
            };
            let mut options = PropMap::new();
            options.insert(
                "type".into(),
                Variant(Box::new("command".to_owned()) as Box<dyn RefArg>),
            );
            self.call::<_, ()>(&write, GATT, "WriteValue", 3, (line, options))?;
        }
        let Some(fd) = self.fd.as_ref() else {
            return Err(Error::Link("dongle not connected".into()));
        };
        let mut reply = Vec::new();
        let end = Instant::now() + Duration::from_secs_f64(wait);
        // '>' is the ELM327 prompt: reply complete
        while !reply.contains(&b'>') {
            let left = end.saturating_duration_since(Instant::now());
            if left.is_zero() || !readable(fd, &self.stop, left)? {
                break;
            }
            reply.extend(receive(fd)?.unwrap_or_default());
        }
        let reply = String::from_utf8_lossy(&reply)
            .replace('\r', " ")
            .replace('>', "");
        Ok(reply.trim().to_owned())
    }

    fn close(&mut self) {
        self.fd = None; // closes the notify socket or the RFCOMM stream
        self.write = None;
        self.classic = false;
        let dev = self.dev.take();
        if let Some(mut bluez) = self.bluez.take() {
            if let Some(dev) = dev {
                // 3 s, best effort; not abandoned on a stop: this is what lets the phone app connect again
                let _ = drive(
                    &self.runtime,
                    None,
                    bluez.call::<_, ()>(&dev, DEVICE, "Disconnect", 3, ()),
                );
            }
            let _ = drive(&self.runtime, None, bluez.close());
        }
    }

    fn restore(&mut self) {
        if let Err(error) = self.undo() {
            eprintln!("obdd: restore failed: {error}");
        }
    }

    fn repicked(&mut self) -> bool {
        self.picked() != self.mac
    }

    /// Alias, and the MAC from the device path (dev_AA_BB_.. -> AA:BB:..) while connected over BLE.
    fn dongle(&self) -> (String, String) {
        let mac = self.dev.as_deref().map_or_else(String::new, |dev| {
            dev.rsplit("dev_")
                .next()
                .unwrap_or_default()
                .replace('_', ":")
        });
        (self.name.clone(), mac)
    }
}

impl Drop for BleLink {
    /// Last resort (a panic unwinding): never end with the dongle held or BR/EDR left off.
    fn drop(&mut self) {
        self.close();
        self.restore();
    }
}

#[cfg(test)]
mod tests {
    //! BleLink pieces that need no BlueZ: obd/tests/test_obdd.py (test_ble_link_*, the classic-dongle gate).
    use super::*;
    use std::{cell::RefCell, rc::Rc};

    type Calls = Rc<RefCell<Vec<Vec<String>>>>;

    /// A link whose sudo only records; `settings` is what `btmgmt info` reports.
    fn fake(target: &'static str, settings: &Rc<RefCell<&'static str>>) -> (BleLink, Calls) {
        let calls = Calls::default();
        let (seen, settings) = (Rc::clone(&calls), Rc::clone(settings));
        let sudo: Sudo = Box::new(move |args, _timeout, _stop| {
            seen.borrow_mut()
                .push(args.iter().map(|arg| (*arg).to_owned()).collect());
            let info = format!(
                "hci0:\tPrimary controller\n\tcurrent settings: {}\n",
                settings.borrow()
            );
            Ok(Output {
                code: 0,
                stdout: if args.last() == Some(&"info") {
                    info
                } else {
                    String::new()
                },
                stderr: String::new(),
            })
        });
        let stop = Arc::new(AtomicBool::new(false));
        let link = BleLink::with_sudo(Box::new(move || target.to_owned()), stop, sudo).unwrap();
        (link, calls)
    }

    fn btmgmt(what: &str, value: &str) -> Vec<String> {
        ["btmgmt", "--index", "0", what, value]
            .map(String::from)
            .to_vec()
    }

    fn word(value: &str) -> Box<dyn RefArg> {
        Box::new(value.to_owned())
    }

    fn yes(value: bool) -> Box<dyn RefArg> {
        Box::new(value)
    }

    fn rssi(value: i16) -> Box<dyn RefArg> {
        Box::new(value)
    }

    fn device(
        path: &str,
        props: Vec<(&str, Box<dyn RefArg>)>,
    ) -> (String, HashMap<String, PropMap>) {
        let props: PropMap = props
            .into_iter()
            .map(|(key, value)| (key.to_owned(), Variant(value)))
            .collect();
        (path.to_owned(), HashMap::from([(DEVICE.to_owned(), props)]))
    }

    fn set(object: &mut (String, HashMap<String, PropMap>), key: &str, value: Box<dyn RefArg>) {
        let props = object.1.get_mut(DEVICE).unwrap();
        props.insert(key.to_owned(), Variant(value));
    }

    #[test]
    fn a_command_gets_a_pipe_for_stdin() {
        // on /dev/null btmgmt never ran its command: `btmgmt info` timed out on every connect (C4, 12-14)
        let mut command = Command::new("sh");
        command.args(["-c", "test -p /dev/stdin && echo pipe"]);
        let output = run(command, "sh", 5.0, None).unwrap();
        assert_eq!((output.code, output.stdout.as_str()), (0, "pipe\n"));
    }

    #[test]
    fn a_command_that_hangs_is_killed_and_named() {
        let mut command = Command::new("sleep");
        command.arg("5");
        let failed = run(command, "sudo btmgmt --index 0 info", 0.05, None);
        let named = "sudo btmgmt --index 0 info timed out after 0.05 seconds";
        assert_eq!(failed.err(), Some(Error::Link(named.into())));
    }

    #[test]
    fn turns_bredr_off_once_and_restores_only_that() {
        let settings = Rc::new(RefCell::new("powered bondable ssp br/edr le secure-conn"));
        let (mut link, calls) = fake("", &settings);
        link.le_only("/org/bluez/hci0").unwrap();
        let off = [
            btmgmt("power", "off"),
            btmgmt("bredr", "off"),
            btmgmt("power", "on"),
        ];
        assert_eq!(calls.borrow()[1..], off);
        *settings.borrow_mut() = "powered le secure-conn";
        calls.borrow_mut().clear();
        link.le_only("/org/bluez/hci0").unwrap(); // reconnect: already LE only, nothing to change
        assert_eq!(
            *calls.borrow(),
            [["btmgmt", "--index", "0", "info"]
                .map(String::from)
                .to_vec()]
        );
        link.restore();
        // radio was already on: left alone
        let back = [
            btmgmt("power", "off"),
            btmgmt("bredr", "on"),
            btmgmt("power", "on"),
        ];
        assert_eq!(calls.borrow()[1..], back);
        link.restore();
        assert_eq!(calls.borrow().len(), 4); // once
    }

    #[test]
    fn a_car_gets_bredr_back_from_obdd_or_after_a_while_from_here() {
        type Seen = Vec<Vec<String>>;
        /// What `btmgmt` was asked while its `info` said these settings in turn (the last one stays).
        fn asked(answers: &[&str], patience: u64) -> Seen {
            let (mut seen, mut turn) = (Seen::new(), 0);
            let mut run = |args: &[&str], _: f64, _: Option<&AtomicBool>| {
                seen.push(args.iter().map(|arg| (*arg).to_owned()).collect());
                let settings = answers[turn.min(answers.len() - 1)];
                turn += 1;
                Ok(Output {
                    code: 0,
                    stdout: settings.to_owned(),
                    stderr: String::new(),
                })
            };
            let stop = AtomicBool::new(false);
            classic_on(&mut run, Duration::from_millis(patience), &stop).unwrap();
            seen
        }
        let info = ["btmgmt", "--index", "0", "info"]
            .map(String::from)
            .to_vec();
        let (on, off) = (
            "hci0:\n\tcurrent settings: powered br/edr le\n",
            "hci0:\n\tcurrent settings: powered le\n",
        );
        assert_eq!(asked(&[on], 0), std::slice::from_ref(&info)); // the usual case: nothing to change
        assert_eq!(asked(&[""], 60_000), std::slice::from_ref(&info)); // no controller: BlueZ will say so
        let half = "hci0:\n\tcurrent settings: br/edr le\n"; // before obdd's last "power on"
        let thrice = [info.clone(), info.clone(), info.clone()];
        assert_eq!(asked(&[off, half, on], 60_000), thrice);
        let back = [
            info,
            btmgmt("power", "off"),
            btmgmt("bredr", "on"),
            btmgmt("power", "on"),
        ];
        assert_eq!(asked(&[off], 0), back); // obdd is gone
    }

    #[test]
    fn finds_only_the_picked_dongle() {
        // The user picks the dongle on the Carrot Web Bluetooth page (ObdBleAddress); names are never matched.
        let mut objects = vec![
            device(
                "/org/bluez/hci0/dev_AA",
                vec![
                    ("Address", word("AA:AA:AA:AA:AA:AA")),
                    ("Name", word("infocar180")),
                    ("RSSI", rssi(-40)),
                ],
            ),
            // cached, not seen in this scan
            device(
                "/org/bluez/hci0/dev_BB",
                vec![
                    ("Address", word("bb:bb:bb:bb:bb:bb")),
                    ("Alias", word("OBDII")),
                ],
            ),
            device(
                "/org/bluez/hci0/dev_CC",
                vec![
                    ("Address", word("CC:CC:CC:CC:CC:CC")),
                    ("Name", word("vLinker")),
                    ("RSSI", rssi(-70)),
                ],
            ),
        ];
        let mac = "BB:BB:BB:BB:BB:BB";
        // same-name AA and other CC are ignored
        assert_eq!(
            (find(&objects, mac, false), find(&objects, mac, true)),
            (None, None)
        );
        set(&mut objects[1], "RSSI", rssi(-60));
        assert_eq!(
            find(&objects, mac, false).as_deref(),
            Some("/org/bluez/hci0/dev_BB")
        );
        assert_eq!(find(&objects, mac, true), None);
        set(&mut objects[1], "Connected", yes(true));
        assert_eq!(
            find(&objects, mac, true).as_deref(),
            Some("/org/bluez/hci0/dev_BB")
        );
    }

    #[test]
    fn without_a_picked_dongle_leaves_the_radio_alone() {
        let (mut link, calls) = fake(" ", &Rc::new(RefCell::new("")));
        let mut states = Vec::new();
        let opened = link.open(&mut |state| states.push(state));
        assert_eq!(opened, Err(Error::Link("no dongle selected".into())));
        assert!(calls.borrow().is_empty() && states.is_empty());
    }

    #[test]
    fn a_changed_or_cleared_pick_is_seen_while_connected() {
        let pick = Rc::new(RefCell::new("AA:BB:CC:DD:EE:FF".to_owned()));
        let (mut link, _) = fake("", &Rc::new(RefCell::new("")));
        link.mac = "AA:BB:CC:DD:EE:FF".into(); // connected
        let target = Rc::clone(&pick);
        link.target = Box::new(move || target.borrow().clone());
        assert!(!link.repicked());
        *pick.borrow_mut() = " aa:bb:cc:dd:ee:ff\n".into(); // the same dongle, written by hand
        assert!(!link.repicked());
        for other in ["", "11:22:33:44:55:66"] {
            *pick.borrow_mut() = other.into(); // "Not used" or Delete; another dongle
            assert!(link.repicked());
        }
    }

    #[test]
    fn no_pick_hands_back_bredr_an_earlier_ble_pick_switched_off() {
        // Delete the BLE dongle, then pair a PIN dongle on the same drive: scan and pairing need BR/EDR again
        let (mut link, calls) = fake("", &Rc::new(RefCell::new("")));
        link.bredr_index = Some("0".into());
        assert_eq!(
            link.open(&mut |_| {}),
            Err(Error::Link("no dongle selected".into()))
        );
        let back = [
            btmgmt("power", "off"),
            btmgmt("bredr", "on"),
            btmgmt("power", "on"),
        ];
        assert_eq!(*calls.borrow(), back);
        assert!(link.bredr_index.is_none());
    }

    #[test]
    fn only_a_paired_dongle_is_taken_for_a_classic_one() {
        let mac = "11:99:17:42:C7:0D";
        let path = "/org/bluez/hci0/dev_11";
        let spp = || Box::new(vec![SPP_UUID.to_owned()]) as Box<dyn RefArg>;
        // seen in a scan only (BLE dongles are never paired)
        let seen = vec![device(path, vec![("Address", word(mac))])];
        assert_eq!(classic(&seen, mac), Ok(false));
        assert_eq!(classic(&Vec::new(), mac), Ok(false));
        // classic but not paired yet: pair with its PIN first
        let unpaired = vec![device(
            path,
            vec![
                ("Address", word(mac)),
                ("Paired", yes(false)),
                ("UUIDs", spp()),
            ],
        )];
        assert_eq!(classic(&unpaired, mac), Ok(false));
        // BlueZ shows Paired before SDP fills UUIDs: the BLE path would power-cycle and RemoveDevice the bond
        let none = Box::new(Vec::<String>::new()) as Box<dyn RefArg>;
        let browsing = vec![device(
            path,
            vec![
                ("Address", word(mac)),
                ("Paired", yes(true)),
                ("UUIDs", none),
            ],
        )];
        let refused = classic(&browsing, mac).unwrap_err().to_string();
        assert!(refused.contains("no serial port service"), "{refused}");
        let paired = vec![device(
            path,
            vec![
                ("Address", word(mac)),
                ("Paired", yes(true)),
                ("UUIDs", spp()),
            ],
        )];
        assert_eq!(classic(&paired, mac), Ok(true));
    }

    #[test]
    fn classic_pin_dongle_connects_over_rfcomm_and_talks_elm() {
        use std::io::{Read, Write};
        let mac = "11:99:17:42:C7:0D";
        let (mut link, calls) = fake(mac, &Rc::new(RefCell::new("")));
        link.mac = mac.into();
        link.bredr_index = Some("0".into()); // an earlier BLE try switched BR/EDR off: RFCOMM needs it back
        let (ours, mut peer) = std::os::unix::net::UnixStream::pair().unwrap();
        let mut ours = Some(OwnedFd::from(ours));
        let asked = Rc::new(RefCell::new(Vec::new()));
        let seen = Rc::clone(&asked);
        link.rfcomm = Box::new(move |mac, _stop| {
            seen.borrow_mut().push(mac.to_owned());
            ours.take()
                .ok_or_else(|| Error::Link("one stream only".into()))
        });
        let spp = Box::new(vec![SPP_UUID.to_owned()]) as Box<dyn RefArg>;
        let props = vec![
            ("Address", word(mac)),
            ("Paired", yes(true)),
            ("UUIDs", spp),
            ("Alias", word("OBDII")),
        ];
        let objects = vec![device("/org/bluez/hci0/dev_11", props)];
        assert_eq!(classic(&objects, mac), Ok(true));
        let mut states = Vec::new();
        link.open_classic(&objects, &mut |state| states.push(state))
            .unwrap();
        assert!(states == ["connecting"] && link.name == "OBDII" && *asked.borrow() == [mac]);
        let back = [
            btmgmt("power", "off"),
            btmgmt("bredr", "on"),
            btmgmt("power", "on"),
        ];
        assert_eq!(*calls.borrow(), back);
        assert!(link.bredr_index.is_none());
        let answer = std::thread::spawn(move || {
            let mut line = [0_u8; 64];
            let size = peer.read(&mut line).unwrap();
            peer.write_all(b"OK\r\r>").unwrap();
            (line[..size].to_vec(), peer)
        });
        assert_eq!(link.cmd("ATE0", 2.0).unwrap(), "OK");
        let (line, _peer) = answer.join().unwrap();
        assert_eq!(line, b"ATE0\r");
        assert_eq!(link.dongle(), ("OBDII".to_owned(), String::new())); // no BLE device path
        link.close();
        assert!(link.fd.is_none() && !link.classic && link.dev.is_none());
    }

    #[test]
    fn spp_channel_from_sdptool() {
        let found = "Searching for SP on 11:99:17:42:C7:0D ...\nService Name: SPP Dev\n  Protocol Descriptor List:\n    \"RFCOMM\" (0x0003)\n      Channel: 2\n";
        assert_eq!(spp_channel(found), 2);
        assert_eq!(spp_channel("Channel: x\nChannel:\t7"), 7);
        assert_eq!(
            spp_channel("Failed to connect to SDP server on 11:99:17:42:C7:0D: Host is down"),
            1
        );
        assert_eq!(spp_channel("Channel:"), 1);
    }

    #[test]
    fn characteristics_are_the_devices_own() {
        let gatt = |path: &str, uuid: &str| {
            let props: PropMap = [("UUID".to_owned(), Variant(word(uuid)))].into();
            (path.to_owned(), HashMap::from([(GATT.to_owned(), props)]))
        };
        let dev = "/org/bluez/hci0/dev_BB";
        let objects = vec![
            gatt("/org/bluez/hci0/dev_AA/service0001/char0002", WRITE_UUID),
            gatt("/org/bluez/hci0/dev_BB/service0010/char0011", NOTIFY_UUID),
            gatt("/org/bluez/hci0/dev_BB/service0010/char0013", WRITE_UUID),
            gatt("/org/bluez/hci0/dev_BBB/service0001/char0002", WRITE_UUID),
        ];
        let found = |uuid| characteristic(&objects, dev, uuid);
        assert_eq!(
            found(WRITE_UUID).as_deref(),
            Some("/org/bluez/hci0/dev_BB/service0010/char0013")
        );
        assert_eq!(
            found(NOTIFY_UUID).as_deref(),
            Some("/org/bluez/hci0/dev_BB/service0010/char0011")
        );
        assert_eq!(
            characteristic(&objects, "/org/bluez/hci0/dev_CC", WRITE_UUID),
            None
        );
    }
}
