//! obdd state machine (obd/obdd.py Obdd): connect, poll on a schedule, publish obdData about once per second.
//!
//! Display and logging only. Every link error is caught and retried with backoff, so a missing or busy dongle only
//! shows up as obdData.state. The dongle takes one BLE central at a time: it is released whenever the feature stops
//! (param off, process stop) so the phone app can connect again.
use crate::{
    decode::{decode_all, tires, Key, Values, ENGINE_ECU, PID_BASE, TIRES},
    diag::{self, CLEAR},
    diag_decode::hex,
    elm327::{Elm, Error, Link},
    queue::{self, Stats, EXTRA_PER_CYCLE},
};
use serde_json::{json, Value};
use std::{collections::BTreeMap, path::PathBuf};

/// (period s, ecu, did); 0 = every cycle (~1 s).
type Entry = (f64, u16, u16);

/// Hyundai/Kia EV: the owner's Ioniq 5 PE set, used as is for every EV. Order keeps same-ECU requests together (an
/// ELM header switch costs two commands) and puts TPMS first so the tire display fills within the first cycle.
pub const SCHEDULE: [Entry; 13] = [
    (10.0, 0x7A0, 0xC00B), // TPMS pressure/temperature
    (10.0, 0x7B3, 0x0100), // FATC indoor/outdoor temperature
    (0.0, 0x7E3, 0xE001),  // MCU: DC link, torque, temperature
    (0.0, 0x7E4, 0x0101),  // BMS: SOC, pack V/A, temperatures, cell extremes, rpm
    (10.0, 0x7E4, 0x0105), // BMS: SOH, display SOC, power limits, remaining energy
    (60.0, 0x7E4, 0x0102), // 192 cell voltages (decode::CELL_DIDS)
    (60.0, 0x7E4, 0x0103),
    (60.0, 0x7E4, 0x0104),
    (60.0, 0x7E4, 0x010A),
    (60.0, 0x7E4, 0x010B),
    (60.0, 0x7E4, 0x010C),
    (60.0, 0x7E4, 0x0135), // 32 module deterioration values, slow-changing (decode::DET_DIDS)
    (60.0, 0x7E4, 0x0136),
];
/// Every other Hyundai/Kia (ICE, HEV, PHEV): no BMS/MCU set, so SAE J1979 Mode 01 from the engine ECU (pseudo-DID
/// PID_BASE | pid) plus the same TPMS/FATC reads. About 2 PIDs per cycle at the dongle's ~1.9 queries/s.
pub const SCHEDULE_ICE: [Entry; 9] = [
    (10.0, 0x7A0, 0xC00B),
    (10.0, 0x7B3, 0x0100),
    (0.0, ENGINE_ECU, PID_BASE | 0x0C),  // rpm
    (5.0, ENGINE_ECU, PID_BASE | 0x04),  // load
    (5.0, ENGINE_ECU, PID_BASE | 0x05),  // coolant
    (10.0, ENGINE_ECU, PID_BASE | 0x0F), // intake air
    (10.0, ENGINE_ECU, PID_BASE | 0x2F), // fuel level
    (10.0, ENGINE_ECU, PID_BASE | 0x42), // control module voltage
    (10.0, ENGINE_ECU, PID_BASE | 0x46), // ambient air
];
pub const CYCLE_S: f64 = 1.0;
pub const PUBLISH_S: f64 = 1.0;
/// Connected but nothing decodable for this long -> reconnect.
pub const NO_REPLY_S: f64 = 30.0;
pub const BACKOFF_S: [f64; 5] = [5.0, 10.0, 20.0, 40.0, 60.0];

/// Read set by car.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Profile {
    Ev,
    Ice,
}

impl Profile {
    pub fn name(self) -> &'static str {
        match self {
            Self::Ev => "ev",
            Self::Ice => "ice",
        }
    }

    fn schedule(self) -> &'static [Entry] {
        match self {
            Self::Ev => &SCHEDULE,
            Self::Ice => &SCHEDULE_ICE,
        }
    }
}

/// Keys never collide across profiles (shared TPMS/FATC keys have the same period), so one table serves both.
fn period(key: Key) -> f64 {
    let known = SCHEDULE.iter().chain(&SCHEDULE_ICE);
    known
        .rev()
        .find(|(_, ecu, did)| (*ecu, *did) == key)
        .map_or(0.0, |entry| entry.0)
}

/// A value missing three of its own periods is dropped (NaN), not shown stale.
pub fn stale_after(period: f64) -> f64 {
    3.0 * period.max(1.0) + 10.0
}

/// One response payload, logged raw so old logs can be re-decoded when an offset is corrected.
#[derive(Clone, Debug, PartialEq)]
pub struct Raw {
    pub ecu: u16,
    pub did: u16,
    pub data: Vec<u8>,
    /// Monotonic ns when the response arrived.
    pub mono_time: u64,
}

/// One obdData message.
#[derive(Clone, Debug, PartialEq)]
pub struct Snapshot {
    pub values: Values,
    /// off | waiting (car not identified yet) | radio | searching | connecting | polling | error:<why>
    pub state: String,
    pub connected: bool,
    /// "ev" | "ice"; "" before the first connect.
    pub profile: &'static str,
    /// Monotonic ns of the last good 7A0 22C00B.
    pub tires_mono_time: u64,
    /// Every response received since the previous message.
    pub raw: Vec<Raw>,
}

/// The world outside the state machine: params, clock and the cereal socket on the device, fakes in tests.
pub trait Host {
    /// ObdBleDongle, and no rest (rest.rs). The manager stops us too when the param is off.
    fn enabled(&mut self) -> bool;
    /// Monotonic seconds.
    fn clock(&mut self) -> f64;
    fn sleep(&mut self, seconds: f64);
    /// Which read set the car needs; None until card has written CarParams.
    fn profile(&mut self) -> Option<Profile>;
    fn send(&mut self, snapshot: &Snapshot);
    /// carState says P and standstill (diag.is_parked): the only state a web DTC clear is sent in.
    fn parked(&mut self) -> bool {
        false
    }
}

/// Everything but the link, so the link can report its progress while it is being opened.
pub struct Core<H: Host> {
    pub host: H,
    pub elm: Option<Elm>,
    pub state: String,
    pub kind: Option<Profile>,
    schedule: &'static [Entry],
    /// (ecu, did) -> (payload, mono s)
    latest: BTreeMap<Key, (Vec<u8>, f64)>,
    raw: Vec<Raw>,
    due: BTreeMap<Key, f64>,
    tires_mono: u64,
    pub failures: usize,
    pub next_try: f64,
    last_ok: f64,
    next_pub: f64,
    /// The Carrot Web OBD tool's file queue (queue.rs); None: no web tool.
    pub qdir: Option<PathBuf>,
    /// Watched-tab DIDs -> when they were last asked for.
    extra_t: BTreeMap<Key, f64>,
    /// Requests sent, and the (count, mono s) the rate is measured from.
    nq: u64,
    q_mark: (u64, f64),
    qps: f64,
    last_error: String,
    /// The link's (name, MAC) for the web tool.
    dongle: (String, String),
}

impl<H: Host> Core<H> {
    fn set_state(&mut self, state: &str) {
        self.state = state.to_owned();
        self.publish(false);
    }

    fn snapshot(&mut self, now: f64) -> Snapshot {
        let fresh = self
            .latest
            .iter()
            .filter(|(key, (_, at))| now - at <= stale_after(period(**key)))
            .map(|(key, (payload, _))| (*key, payload.as_slice()))
            .collect();
        Snapshot {
            values: decode_all(&fresh),
            state: self.state.clone(),
            connected: self.elm.is_some(),
            profile: self.kind.map_or("", Profile::name),
            tires_mono_time: self.tires_mono,
            raw: std::mem::take(&mut self.raw),
        }
    }

    fn publish(&mut self, force: bool) {
        let now = self.host.clock();
        if force || now >= self.next_pub {
            // Keep a 1 s phase although we can only publish between ELM commands; after a long block wait half
            // a period.
            self.next_pub = (self.next_pub + PUBLISH_S).max(now + PUBLISH_S / 2.0);
            let snapshot = self.snapshot(now);
            self.host.send(&snapshot);
            if let Some(dir) = self.qdir.clone() {
                let live = self.live(&snapshot, now);
                if let Err(error) = queue::write(&dir, "live.json", &live) {
                    eprintln!("obdd: live.json failed: {error}");
                }
            }
        }
    }

    fn live(&mut self, snapshot: &Snapshot, now: f64) -> Value {
        let (n0, t0) = self.q_mark;
        if now - t0 >= 5.0 {
            self.qps = (self.nq - n0) as f64 / (now - t0);
            self.q_mark = (self.nq, now);
        }
        let stats = Stats {
            qps: self.qps,
            last_error: &self.last_error,
            dongle: &self.dongle,
        };
        queue::live(snapshot, &self.latest, now, &stats)
    }
}

pub struct Obdd<L: Link, H: Host> {
    pub link: L,
    pub core: Core<H>,
}

impl<L: Link, H: Host> Obdd<L, H> {
    pub fn new(link: L, mut host: H) -> Self {
        let started = host.clock();
        let core = Core {
            host,
            elm: None,
            state: "off".into(),
            kind: None,
            schedule: &SCHEDULE,
            latest: BTreeMap::new(),
            raw: Vec::new(),
            due: BTreeMap::new(),
            tires_mono: 0,
            failures: 0,
            next_try: 0.0,
            last_ok: 0.0,
            next_pub: f64::NEG_INFINITY,
            qdir: None,
            extra_t: BTreeMap::new(),
            nq: 0,
            q_mark: (0, started),
            qps: 0.0,
            last_error: String::new(),
            dongle: (String::new(), String::new()),
        };
        Self { link, core }
    }

    fn release(&mut self) {
        self.core.elm = None;
        self.link.close();
        self.core.dongle = self.link.dongle();
    }

    /// Release the dongle, back off, publish why.
    pub fn fail(&mut self, error: &Error) {
        if *error == Error::Stopped {
            return; // the caller is shutting down: it releases the dongle and nothing more is published
        }
        self.release();
        let core = &mut self.core;
        core.next_try = core.host.clock() + BACKOFF_S[core.failures.min(BACKOFF_S.len() - 1)];
        core.failures += 1;
        let why: String = error.to_string().chars().take(80).collect();
        core.state = format!("error:{why}");
        core.last_error = why;
        eprintln!("obdd: {}", core.state);
        core.publish(true);
    }

    pub fn step(&mut self) {
        if !self.core.host.enabled() {
            if self.core.state != "off" {
                self.shutdown();
                self.core.state = "off".into();
            }
            // answer web requests with "not connected" instead of letting them time out
            let _not_connected = self.serve();
            self.core.publish(false);
            self.core.host.sleep(1.0);
            return;
        }
        let now = self.core.host.clock();
        if self.core.elm.is_some() {
            if self.link.repicked() {
                // "Not used" or another dongle on the web page: let this one go at once, the phone app can have it.
                // The next step opens the new pick, or reports that there is none.
                self.release();
                self.core.failures = 0;
            } else if let Err(error) = self.poll() {
                self.fail(&error);
            }
            return;
        }
        if now < self.core.next_try {
            // answer web requests with "not connected" instead of letting them time out
            let _not_connected = self.serve();
            let core = &mut self.core;
            core.publish(false);
            core.host.sleep((core.next_try - now).min(1.0));
            return;
        }
        let (link, core) = (&mut self.link, &mut self.core);
        let Some(kind) = core.host.profile() else {
            // CarParams not written yet (card writes it as the drive starts): re-check in 1 s, radio untouched
            // and the BLE backoff not spent (failures counts link errors only).
            core.next_try = now + 1.0;
            if core.state != "waiting" {
                core.set_state("waiting");
            }
            return;
        };
        let opened = match link.open(&mut |state| core.set_state(state)) {
            Ok(()) => Elm::init(link),
            Err(error) => Err(error),
        };
        core.dongle = link.dongle();
        match opened {
            Ok(elm) => {
                core.kind = Some(kind);
                core.schedule = kind.schedule();
                core.elm = Some(elm);
                core.last_ok = core.host.clock(); // failures reset on the first reply, not on connect
                core.due.clear();
                core.set_state("polling");
            }
            Err(error) => self.fail(&error),
        }
    }

    fn poll(&mut self) -> Result<(), Error> {
        let start = self.core.host.clock();
        for &(period, ecu, did) in self.core.schedule {
            let now = self.core.host.clock();
            if now < self.core.due.get(&(ecu, did)).copied().unwrap_or(0.0) {
                continue;
            }
            if self.link.repicked() {
                return Ok(()); // step() lets the dongle go
            }
            self.core.due.insert((ecu, did), now + period);
            self.read(ecu, did)?;
            self.serve()?;
        }
        // the open ECU-data tab's DIDs, oldest first
        let mut watched = self
            .core
            .qdir
            .as_deref()
            .map(queue::watched)
            .unwrap_or_default();
        let asked = |key: &Key| self.core.extra_t.get(key).copied().unwrap_or(0.0);
        watched.sort_by(|a, b| asked(a).total_cmp(&asked(b)));
        for (ecu, did) in watched.into_iter().take(EXTRA_PER_CYCLE) {
            let now = self.core.host.clock();
            self.core.extra_t.insert((ecu, did), now);
            self.read(ecu, did)?;
        }
        self.serve()?;
        if self.core.host.clock() - self.core.last_ok > NO_REPLY_S {
            return Err(Error::Link("no ECU reply".into()));
        }
        let rest = CYCLE_S - (self.core.host.clock() - start);
        if rest > 0.0 {
            self.core.host.sleep(rest);
        }
        Ok(())
    }

    fn read(&mut self, ecu: u16, did: u16) -> Result<(), Error> {
        let (link, core) = (&mut self.link, &mut self.core);
        let Some(elm) = core.elm.as_mut() else {
            return Err(Error::Link("not connected".into()));
        };
        let data = match did.checked_sub(PID_BASE) {
            Some(pid) if ecu == ENGINE_ECU && pid <= 0xFF => elm.read_pid(link, ecu, pid, 2.0)?,
            _ => elm.read(link, ecu, &format!("22{did:04X}"), 2.0)?,
        };
        core.nq += 1;
        let now = core.host.clock();
        if !data.is_empty() {
            let mono_time = (now * 1e9) as u64;
            if (ecu, did) == TIRES && !tires(&data).is_empty() {
                core.tires_mono = mono_time;
            }
            core.raw.push(Raw {
                ecu,
                did,
                data: data.clone(),
                mono_time,
            });
            core.latest.insert((ecu, did), (data, now));
            core.last_ok = now;
            core.failures = 0;
        }
        core.publish(false);
        Ok(())
    }

    /// Answer one Carrot Web request (obd/obdd.py serve). A malformed or refused request becomes its result; a
    /// link error is written as the result too and then ends the poll, so obdd reconnects.
    fn serve(&mut self) -> Result<(), Error> {
        let Some(dir) = self.core.qdir.clone() else {
            return Ok(());
        };
        let Some(name) = queue::oldest(&dir) else {
            return Ok(());
        };
        let path = dir.join(&name);
        let id = &name[4..name.len() - 5];
        let request = std::fs::read_to_string(&path).map_err(|error| error.to_string());
        let _ = std::fs::remove_file(&path);
        let request = request.and_then(|text| {
            serde_json::from_str::<Value>(&text).map_err(|error| error.to_string())
        });
        let mut failure = None;
        let fields = match request {
            Err(error) => json!({"error": error}),
            Ok(_) if self.core.elm.is_none() => {
                json!({"error": format!("동글 연결 안 됨 ({})", self.core.state)})
            }
            Ok(request) => {
                let asked = queue::fields(&request)
                    .map_err(Error::Refused)
                    .and_then(|(ecu, req)| self.ask(ecu, &req));
                match asked {
                    Ok(fields) => fields,
                    Err(error) => {
                        let why = error.to_string();
                        if !matches!(error, Error::Refused(_)) {
                            failure = Some(error);
                        }
                        json!({"error": why})
                    }
                }
            }
        };
        let mut result = json!({"id": id, "ok": false});
        if let (Some(result), Value::Object(fields)) = (result.as_object_mut(), fields) {
            result.extend(fields);
        }
        if let Err(error) = queue::write(&dir, &format!("res_{id}.json"), &result) {
            eprintln!("obdd: result write failed: {error}");
        }
        failure.map_or(Ok(()), Err)
    }

    /// One web request on the link: ok, the raw reply, and the payload hex or why the ECU refused.
    fn ask(&mut self, ecu: u16, req: &str) -> Result<Value, Error> {
        let (link, core) = (&mut self.link, &mut self.core);
        let parked = req == CLEAR && core.host.parked();
        let Some(elm) = core.elm.as_mut() else {
            return Err(Error::Link("not connected".into()));
        };
        let mut raw = elm.request(link, ecu, req, 2.5, parked)?;
        core.nq += 1;
        let mut parsed = diag::parse(&raw, req);
        if req != CLEAR && parsed.as_ref().is_err_and(|why| why.starts_with("거부 78")) {
            // response pending: ask a read again, never a clear
            raw = elm.request(link, ecu, req, 5.0, false)?;
            core.nq += 1;
            parsed = diag::parse(&raw, req);
        }
        Ok(match parsed {
            Ok(data) => json!({"ok": true, "raw": raw, "hex": hex(&data)}),
            Err(why) => json!({"ok": false, "raw": raw, "error": why}),
        })
    }

    /// Release the dongle and undo what the link changed on the radio.
    pub fn shutdown(&mut self) {
        self.release();
        self.link.restore();
    }
}

#[cfg(test)]
mod tests {
    //! Scheduler / state machine with a fake ELM327 link and a fake clock: obd/tests/test_obdd.py.
    use super::*;
    use crate::{
        decode::{CELL_DIDS, DET_DIDS},
        fake::{ice_replies, FakeLink},
        fixtures::{r0924, Replies},
    };
    use std::{
        cell::Cell,
        collections::BTreeSet,
        path::{Path, PathBuf},
        rc::Rc,
    };

    struct FakeHost {
        clock: Rc<Cell<f64>>,
        on: bool,
        kind: Option<Profile>,
        out: Vec<Snapshot>,
        parked: bool,
    }

    impl Host for FakeHost {
        fn enabled(&mut self) -> bool {
            self.on
        }
        fn clock(&mut self) -> f64 {
            self.clock.get()
        }
        fn sleep(&mut self, seconds: f64) {
            self.clock.set(self.clock.get() + seconds);
        }
        fn profile(&mut self) -> Option<Profile> {
            self.kind
        }
        fn send(&mut self, snapshot: &Snapshot) {
            self.out.push(snapshot.clone());
        }
        fn parked(&mut self) -> bool {
            self.parked
        }
    }

    type Daemon = Obdd<FakeLink, FakeHost>;

    fn make(replies: Replies, kind: Option<Profile>) -> Daemon {
        let link = FakeLink::new(replies);
        let host = FakeHost {
            clock: Rc::clone(&link.clock),
            on: true,
            kind,
            out: Vec::new(),
            parked: false,
        };
        Obdd::new(link, host)
    }

    fn make_ice(kind: Option<Profile>) -> Daemon {
        make(r0924().into_iter().chain(ice_replies()).collect(), kind)
    }

    fn now(d: &Daemon) -> f64 {
        d.link.clock.get()
    }

    fn run_until(d: &mut Daemon, t: f64) {
        while now(d) < t {
            d.step();
        }
    }

    fn run_to_retry(d: &mut Daemon) {
        let t = d.core.next_try;
        run_until(d, t);
    }

    /// Requests that reached the car (everything but the AT commands to the dongle).
    fn requests(d: &Daemon) -> Vec<&str> {
        let sent = d.link.sent.iter().map(String::as_str);
        sent.filter(|c| !c.starts_with("AT")).collect()
    }

    fn count(d: &Daemon, req: &str) -> usize {
        requests(d).iter().filter(|c| ***c == *req).count()
    }

    fn is_did_read(req: &str) -> bool {
        req.len() == 6 && req.starts_with("22") && req.bytes().all(|b| b.is_ascii_hexdigit())
    }

    fn states(d: &Daemon) -> BTreeSet<&str> {
        d.core.host.out.iter().map(|s| s.state.as_str()).collect()
    }

    fn last(d: &Daemon) -> &Snapshot {
        d.core.host.out.last().expect("published")
    }

    const TIRES_0924: [(f64, f64); 4] = [(34.8, 32.0), (34.6, 32.0), (38.6, 29.0), (38.2, 29.0)];

    #[test]
    fn schedule_lists_the_cell_and_deterioration_dids() {
        let tail: Vec<u16> = SCHEDULE[5..].iter().map(|entry| entry.2).collect();
        let want: Vec<u16> = CELL_DIDS.iter().chain(&DET_DIDS).copied().collect();
        assert_eq!(tail, want);
        assert!(SCHEDULE[5..]
            .iter()
            .all(|entry| (entry.0, entry.1) == (60.0, 0x7E4)));
        assert_eq!(
            (
                period(TIRES),
                period((0x7E0, 0xF404)),
                period((0x7D1, 0x0100))
            ),
            (10.0, 5.0, 0.0)
        );
        assert_eq!(
            (stale_after(0.0), stale_after(10.0), stale_after(60.0)),
            (13.0, 40.0, 190.0)
        );
    }

    #[test]
    fn schedule_rates_and_read_only_requests() {
        let mut d = make(r0924(), Some(Profile::Ev));
        run_until(&mut d, 1000.0 + 130.0);
        let reqs = requests(&d);
        assert!(!reqs.is_empty() && reqs.iter().all(|c| is_did_read(c))); // only UDS 0x22 reaches the car
        assert!(count(&d, "22E001") == count(&d, "220101") && count(&d, "220101") >= 60); // every cycle (~1 s)
        let slow = count(&d, "22C00B"); // every 10 s
        assert!(
            (12..=14).contains(&slow) && slow == count(&d, "220100") && slow == count(&d, "220105")
        );
        for req in ["220102", "220103", "220104", "22010A", "22010B", "22010C"] {
            assert_eq!(count(&d, req), 3, "{req}");
        }
        // due from the previous request, checked once per cycle
        let sent = d.link.sent.iter().zip(&d.link.times);
        let times: Vec<f64> = sent
            .filter(|(c, _)| *c == "220102")
            .map(|(_, t)| *t)
            .collect();
        assert!(times
            .windows(2)
            .all(|w| (60.0..62.0).contains(&(w[1] - w[0]))));
        // the ELM header is only rewritten when the ECU changes
        let headers: Vec<&String> = d
            .link
            .sent
            .iter()
            .filter(|c| c.starts_with("ATSH"))
            .collect();
        assert!(headers.windows(2).all(|w| w[0] != w[1]));
        assert_eq!(d.link.sent.iter().filter(|c| *c == "ATZ").count(), 1);
        assert_eq!(d.core.state, "polling");
    }

    #[test]
    fn publishes_about_once_per_second_and_clears_raw() {
        let mut d = make(r0924(), Some(Profile::Ev));
        run_until(&mut d, 1000.0 + 30.0);
        let out = &d.core.host.out;
        assert!((27..=32).contains(&out.len()), "{}", out.len());
        let first_tires = out.iter().find(|s| !s.values.tires.is_empty()).unwrap();
        assert_eq!(first_tires.values.tires, TIRES_0924);
        assert!(first_tires.tires_mono_time > 0);
        let raws: Vec<&Raw> = out.iter().flat_map(|s| &s.raw).collect();
        let unique: BTreeSet<_> = raws.iter().map(|r| (r.ecu, r.did, r.mono_time)).collect();
        assert_eq!(raws.len(), unique.len()); // each response is logged exactly once
        let keys: BTreeSet<Key> = raws.iter().map(|r| (r.ecu, r.did)).collect();
        assert!([(0x7A0, 0xC00B), (0x7E3, 0xE001), (0x7E4, 0x0101)]
            .iter()
            .all(|key| keys.contains(key)));
        assert!(last(&d).connected && (last(&d).values.numbers["soh"] - 97.8).abs() < 1e-6);
        assert_eq!(last(&d).profile, "ev");
    }

    #[test]
    fn backoff_then_connect_then_link_loss() {
        let mut d = make(r0924(), Some(Profile::Ev));
        d.link.fail_open = 2;
        d.step();
        assert_eq!(d.core.state, "error:AA:BB:CC:DD:EE:FF not advertising");
        assert_eq!(d.core.next_try, now(&d) + 5.0);
        assert!(states(&d).contains("radio") && states(&d).contains("searching"));
        run_to_retry(&mut d);
        d.step();
        assert_eq!(d.core.next_try, now(&d) + 10.0); // backoff grows while nothing answers
        run_to_retry(&mut d);
        d.step();
        assert!(d.core.state == "polling" && d.link.opened == 3);
        d.step();
        d.link.dead = true;
        d.step();
        assert_eq!(d.core.state, "error:dongle disconnected");
        assert!(d.core.elm.is_none() && d.link.closed == 3 && !last(&d).connected);
        assert_eq!(d.core.next_try, now(&d) + 5.0); // replies came in, so the backoff starts over
    }

    #[test]
    fn connected_but_silent_ecus_reconnect() {
        let mut d = make(Vec::new(), Some(Profile::Ev));
        run_until(&mut d, 1000.0 + 40.0);
        assert!(states(&d).contains("error:no ECU reply"));
        assert!(d.link.closed == 1 && d.link.opened == 2);
    }

    #[test]
    fn stale_values_drop_to_unknown() {
        let mut d = make(r0924(), Some(Profile::Ev));
        run_until(&mut d, 1000.0 + 5.0);
        assert!(!last(&d).values.tires.is_empty());
        d.link.replies.remove(&(0x7A0, "22C00B".to_owned()));
        run_until(&mut d, 1000.0 + 60.0);
        assert!(last(&d).values.tires.is_empty());
        assert!(last(&d).tires_mono_time > 0); // last good read time is kept
    }

    #[test]
    fn a_dongle_no_longer_picked_is_let_go_at_once() {
        for fail_open in [0, 1] {
            // 0: another dongle was picked. 1: "Not used", so open() finds nothing picked.
            let mut d = make(r0924(), Some(Profile::Ev));
            run_until(&mut d, 1000.0 + 3.0);
            let sent = d.link.sent.len();
            assert!(sent > 0 && d.link.closed == 0);
            d.link.repicked = true;
            d.link.fail_open = fail_open;
            let at = now(&d);
            d.step();
            assert!(d.link.closed == 1 && d.core.elm.is_none() && d.link.sent.len() == sent);
            assert_eq!(now(&d), at);
            d.step();
            assert!(d.link.opened == 2 && !d.link.repicked);
            if fail_open == 0 {
                assert_eq!(d.core.state, "polling"); // no backoff in between
            } else {
                assert!(d.core.state.starts_with("error:") && !last(&d).connected);
                assert!(now(&d) < d.core.next_try && d.link.sent.len() == sent);
            }
        }
    }

    #[test]
    fn a_pick_changed_during_a_pass_stops_the_pass() {
        let mut d = make(r0924(), Some(Profile::Ev));
        d.step(); // connected
        let sent = d.link.sent.len();
        d.link.repicked = true;
        assert_eq!(d.poll(), Ok(()));
        assert_eq!(d.link.sent.len(), sent); // nothing more is asked
    }

    #[test]
    fn param_off_releases_dongle_and_restores() {
        let mut d = make(r0924(), Some(Profile::Ev));
        run_until(&mut d, 1000.0 + 3.0);
        d.core.host.on = false;
        d.step();
        assert!(d.core.state == "off" && d.core.elm.is_none());
        assert!(d.link.closed == 1 && d.link.restored == 1);
        d.step();
        assert_eq!(d.link.restored, 1); // once
        assert!(last(&d).state == "off" && !last(&d).connected); // published within a second
    }

    #[test]
    fn after_a_rest_it_connects_again_by_itself() {
        // The car speaker or the car search takes the radio for a while (rest.rs), then the same drive goes on.
        let mut d = make(r0924(), Some(Profile::Ev));
        run_until(&mut d, 1000.0 + 3.0);
        assert_eq!((d.link.opened, d.core.state.as_str()), (1, "polling"));
        d.core.host.on = false;
        let rest = now(&d) + 30.0;
        run_until(&mut d, rest);
        assert_eq!((d.link.opened, d.link.closed, d.link.restored), (1, 1, 1));
        d.core.host.on = true;
        d.step(); // at once: a rest is not a link error, no backoff
        assert!(d.core.state == "polling" && d.core.elm.is_some() && d.link.opened == 2);
        let resumed = now(&d) + 3.0;
        run_until(&mut d, resumed);
        assert!(last(&d).connected && !last(&d).values.numbers.is_empty());
    }

    #[test]
    fn off_from_the_start_touches_nothing() {
        let mut d = make(r0924(), Some(Profile::Ev));
        d.core.host.on = false;
        run_until(&mut d, 1000.0 + 5.0);
        assert!(d.link.sent.is_empty());
        assert_eq!((d.link.opened, d.link.closed, d.link.restored), (0, 0, 0));
        assert_eq!(states(&d), BTreeSet::from(["off"]));
    }

    // --- non-EV Hyundai/Kia: EVs keep the Ioniq 5 PE set; every other car reads Mode 01 from the engine ---

    #[test]
    fn ice_profile_reads_only_mode01_from_the_engine_plus_tpms_and_fatc() {
        let mut d = make_ice(Some(Profile::Ice));
        run_until(&mut d, 1000.0 + 40.0);
        let reqs: BTreeSet<&str> = requests(&d).into_iter().collect();
        let want = [
            "22C00B", "220100", "010C", "0104", "0105", "010F", "012F", "0142", "0146",
        ];
        assert_eq!(reqs, BTreeSet::from(want)); // no BMS/MCU reads
        let snap = last(&d);
        assert!(snap.profile == "ice" && snap.state == "polling");
        let numbers = &snap.values.numbers;
        assert_eq!(numbers["engineRpm"], f64::from(0x0C80) / 4.0);
        assert_eq!(
            (numbers["coolantTemp"], numbers["fuelLevel"]),
            (f64::from(0x7B - 40), 100.0)
        );
        assert!(
            (numbers["controlModuleVoltage"] - 15.0).abs() < 1e-9
                && numbers["ambientAirTemp"] == 10.0
        );
        assert!(!snap.values.tires.is_empty() && !numbers.contains_key("socBms"));
        // Mode 01 replies are logged raw as pseudo-DID F4xx
        assert!(d
            .core
            .host
            .out
            .iter()
            .flat_map(|s| &s.raw)
            .any(|r| r.did == 0xF40C));
    }

    #[test]
    fn ev_profile_is_unchanged_and_never_sends_mode01() {
        let mut d = make_ice(Some(Profile::Ev));
        run_until(&mut d, 1000.0 + 40.0);
        let reqs = requests(&d);
        assert!(!reqs.is_empty() && reqs.iter().all(|c| is_did_read(c)));
        assert!(last(&d).profile == "ev" && !last(&d).values.numbers.contains_key("engineRpm"));
    }

    // --- Carrot Web OBD tool, the file queue: obd/tests/test_diag.py ---

    const DTC_REPLY: &str = "00B 0:5902FFC10100 1:2FD18A0108AAAA";

    /// A daemon that serves the web queue in its own scratch folder.
    fn queue(name: &str, replies: Replies) -> (Daemon, PathBuf) {
        let dir = std::env::temp_dir().join(format!("obdd-queue-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let mut d = make(replies, Some(Profile::Ev));
        d.core.qdir = Some(dir.clone());
        (d, dir)
    }

    fn read(path: &Path) -> Option<serde_json::Value> {
        serde_json::from_str(&std::fs::read_to_string(path).ok()?).ok()
    }

    fn ask(
        d: &mut Daemon,
        dir: &Path,
        id: &str,
        request: (u16, &str),
        steps: usize,
    ) -> serde_json::Value {
        let body = serde_json::json!({"ecu": request.0, "req": request.1});
        std::fs::write(dir.join(format!("req_{id}.json")), body.to_string()).unwrap();
        for _ in 0..steps {
            d.step();
            if let Some(result) = read(&dir.join(format!("res_{id}.json"))) {
                return result;
            }
        }
        panic!("no result for {id}");
    }

    #[test]
    fn queue_round_trip_and_clear_gate() {
        let replies = [("1902FF", DTC_REPLY), (CLEAR, "54"), ("220101", "NO DATA")];
        let replies = replies.map(|(req, reply)| ((0x7E4, req.to_owned()), reply.to_owned()));
        let (mut d, dir) = queue("round-trip", replies.to_vec());
        let res = ask(&mut d, &dir, "01", (0x7E4, "1902FF"), 3);
        assert!(res["ok"] == true && res["hex"].as_str().unwrap().starts_with("FFC10100"));
        assert!(!dir.join("req_01.json").exists());
        let res = ask(&mut d, &dir, "02", (0x7E4, CLEAR), 3);
        // obdd re-checks park itself
        assert!(res["ok"] == false && res["error"].as_str().unwrap().contains("P단"));
        assert_eq!(count(&d, CLEAR), 0);
        let res = ask(&mut d, &dir, "03", (0x7E4, "2E0101AA"), 3);
        assert!(res["ok"] == false && count(&d, "2E0101AA") == 0);
        d.core.host.parked = true;
        let res = ask(&mut d, &dir, "04", (0x7E4, CLEAR), 3);
        assert!(res["ok"] == true && count(&d, CLEAR) == 1);
        let live = read(&dir.join("live.json")).unwrap();
        assert!(
            live["state"] == "polling" && live.get("time").is_some() && live.get("raw").is_none()
        );
        std::fs::remove_dir_all(&dir).ok();
    }

    /// obd/obdd.py serve: 7F xx 78 (response pending) asks a read once more, and never re-sends a clear.
    #[test]
    fn response_pending_asks_a_read_again_but_never_a_clear() {
        let mut d = make(r0924(), Some(Profile::Ev));
        d.step(); // connect
        d.link.queued = ["7F1978".to_owned(), DTC_REPLY.to_owned()].into();
        let res = d.ask(0x7E4, "1902FF").unwrap();
        assert!(res["ok"] == true && res["hex"].as_str().unwrap().starts_with("FFC10100"));
        assert_eq!(count(&d, "1902FF"), 2);
        d.core.host.parked = true;
        d.link.queued = ["7F1478".to_owned()].into();
        let res = d.ask(0x7E4, CLEAR).unwrap();
        assert!(res["ok"] == false && res["error"].as_str().unwrap().starts_with("거부 78"));
        assert_eq!(count(&d, CLEAR), 1);
    }

    #[test]
    fn not_connected_answers_instead_of_timing_out() {
        let (mut d, dir) = queue("offline", r0924());
        d.link.fail_open = 1;
        d.step(); // open fails -> backoff
        let res = ask(&mut d, &dir, "01", (0x7E4, "1902FF"), 1);
        assert!(res["ok"] == false && res["error"].as_str().unwrap().contains("연결 안 됨"));
        let live = read(&dir.join("live.json")).unwrap();
        assert_eq!(live["lastError"], "AA:BB:CC:DD:EE:FF not advertising");
        let bad = ask(&mut d, &dir, "02", (0x7E4, "x"), 1);
        assert!(bad["ok"] == false && bad.get("raw").is_none());
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn watch_polls_only_that_ecu_and_expires() {
        let (mut d, dir) = queue("watch", r0924());
        std::fs::write(dir.join("watch.json"), r#"{"ecu": 2001}"#).unwrap(); // 0x7D1
        for _ in 0..5 {
            d.step();
        }
        let sent = |req: &str| d.link.sent.iter().any(|c| c == req);
        assert!(sent("ATSH7D1") && sent("220100") && sent("220104"));
        let live = read(&dir.join("live.json")).unwrap();
        assert!(live["dids"].get("7E4:0101").is_some() && live["mac"] == "");
        std::fs::remove_file(dir.join("watch.json")).unwrap();
        let n = d.link.sent.len();
        for _ in 0..5 {
            d.step();
        }
        assert!(!d.link.sent[n..].iter().any(|c| c == "ATSH7D1"));
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn unknown_car_waits_without_touching_the_radio_or_the_backoff() {
        let mut d = make_ice(None);
        run_until(&mut d, 1000.0 + 8.0); // card writes CarParams a few seconds into the drive
        assert!(d.core.state == "waiting" && d.link.opened == 0);
        assert!(d.core.elm.is_none() && d.core.failures == 0);
        assert!(d.core.next_try - now(&d) <= 1.0); // re-checked every second
        assert_eq!(last(&d).profile, "");
        d.core.host.kind = Some(Profile::Ice);
        run_to_retry(&mut d);
        d.step();
        assert!(d.link.opened == 1 && d.core.state == "polling");
        assert_eq!(d.core.kind, Some(Profile::Ice));
    }
}
