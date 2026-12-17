//! Strict original artifact identity and frame/sequence guard around the v2 peer.
//! Wire peer ported from third_party/jetlink/client.py (MIT, Copyright (c) 2026 Zeph Leggett).
use crate::{
    contract::{self, Identity},
    fault::FrameTrace,
    owner::Backend,
    rpc,
    wire::{self, Header},
    Deadline, Error,
};
use serde_json::{json, Value};
use std::{
    fs::File,
    io::Read,
    time::{Duration, Instant},
};
mod aux_schedule;
mod boot;
mod front;
mod ls2;
mod model_cache;
mod upload;

pub struct Message {
    pub header: Header,
    pub payload: Vec<u8>,
}
pub trait Transport: Send + 'static {
    fn version(&self) -> wire::Version {
        wire::Version::V2
    }
    fn gadget(&self) -> bool {
        true
    }
    fn send(&mut self, bytes: &[u8], deadline: Deadline) -> Result<(), Error>;
    /// One framed message. FunctionFS submits all three slices in one writev.
    fn send_parts(&mut self, parts: [&[u8]; 3], deadline: Deadline) -> Result<(), Error> {
        self.send(&parts.concat(), deadline)
    }
    #[doc(hidden)]
    fn send_primary(
        &mut self,
        parts: [&[u8]; 3],
        deadline: Deadline,
        _trace: &mut FrameTrace,
    ) -> Result<(), Error> {
        if parts[1].is_empty() && parts[2].is_empty() {
            self.send(parts[0], deadline)
        } else {
            self.send_parts(parts, deadline)
        }
    }
    fn receive(&mut self, deadline: Deadline) -> Result<Message, Error>;
    #[doc(hidden)]
    fn receive_traced(
        &mut self,
        deadline: Deadline,
        _trace: Option<&mut FrameTrace>,
    ) -> Result<Message, Error> {
        self.receive(deadline)
    }
    #[doc(hidden)]
    fn partial_receive(&self) -> Option<(Option<u16>, usize, Option<u32>)> {
        None
    }
    fn close(&mut self);
}
impl<T: Transport + ?Sized> Transport for Box<T> {
    fn version(&self) -> wire::Version {
        (**self).version()
    }
    fn gadget(&self) -> bool {
        (**self).gadget()
    }
    fn send(&mut self, bytes: &[u8], deadline: Deadline) -> Result<(), Error> {
        (**self).send(bytes, deadline)
    }
    fn send_parts(&mut self, parts: [&[u8]; 3], deadline: Deadline) -> Result<(), Error> {
        (**self).send_parts(parts, deadline)
    }
    fn send_primary(
        &mut self,
        parts: [&[u8]; 3],
        deadline: Deadline,
        trace: &mut FrameTrace,
    ) -> Result<(), Error> {
        (**self).send_primary(parts, deadline, trace)
    }
    fn receive(&mut self, deadline: Deadline) -> Result<Message, Error> {
        (**self).receive(deadline)
    }
    fn receive_traced(
        &mut self,
        deadline: Deadline,
        trace: Option<&mut FrameTrace>,
    ) -> Result<Message, Error> {
        (**self).receive_traced(deadline, trace)
    }
    fn partial_receive(&self) -> Option<(Option<u16>, usize, Option<u32>)> {
        (**self).partial_receive()
    }
    fn close(&mut self) {
        (**self).close();
    }
}
type HelloCheck = Box<dyn Fn(&Value) -> Result<(), Error> + Send>;
/// INFER_REQ flag: a uint8 256x256 route map follows the packed floats
/// (the modified Jetlink app; the server keeps it until the next one).
pub const NAV_MAP_FLAG: u32 = 1 << 3;
const WANT_HIDDEN_FLAG: u32 = 1 << 2;
const MAX_RETAINED_INFER_TX: usize = 1 << 20;

enum OrinEngine {
    Ready(Value),
    Unavailable(&'static str),
}

pub struct Client<T: Transport> {
    transport: T,
    infer_tx: Vec<u8>,
    sequence: u32,
    last_frame: Option<u32>,
    ready: bool,
    dead: bool,
    session: Option<crate::session_contract::SessionContract>,
    app: Option<AppSelection>,
    telemetry_at: u64,
    /// rendered_ns of the last route map sent to a navigation graph; Some(0)
    /// after a blank one; None when the server's copy is unknown (new
    /// session or a reset), so the next frame sends the current map.
    map_sent: Option<u64>,
    idle_at: u64,
    hello_timeout: Duration,
    hello_check: Option<HelloCheck>,
    source_sof: u64,
    phase: crate::phase::Publisher,
    jetson_peer: bool,
    wifi: Option<crate::wifi::Publisher>,
    /// carrot's Jetson HUD (`crate::hud`), when the peer accepts display data.
    hud: Option<crate::hud::Hud>,
    app_request_pending: bool,
    client_nonce: Option<String>,
    /// Carrot's auxiliary vision (`crate::aux`): set when this link may carry it.
    aux: Option<std::sync::Arc<crate::aux::Hub>>,
    /// The App said `carrot_aux_v1` and the session is up: the hub is live.
    aux_live: bool,
    aux_compact: bool,
    aux_schedule: aux_schedule::Schedule,
    front: Option<front::Session>,
    /// When `after_reply` last looked for a pick made in P (ns).
    pick_checked_at: u64,
    pub status: std::sync::Arc<std::sync::Mutex<Value>>,
    pub hello_complete: std::sync::Arc<std::sync::atomic::AtomicBool>,
}
struct AppSelection {
    cache: std::path::PathBuf,
    connected: std::sync::Arc<dyn Fn() -> bool + Send + Sync>,
    /// Parked: `IsOffroad and not IsOnroad`, as carrot's daemon reads it.
    parked: std::sync::Arc<dyn Fn() -> bool + Send + Sync>,
    /// Our engine request was given back to the App and must be made again
    /// before the next modeld session.
    released: bool,
    /// `at` of the comma's pick named in the last hello; a new pick made
    /// while parked reconnects so the App hears it.
    pick_at: Option<f64>,
    /// The saved preference, even if this connection had to use a fallback.
    orin_key: Option<String>,
    /// The first eligible USB HELLO arrived before the car was parked.
    ls2_pending: bool,
    /// An explicit retry clears the failure without changing the saved key.
    ls2_retry: bool,
    /// Keep the parked guard through a build, restoration and warmup.
    parked_setup: bool,
}

impl AppSelection {
    fn parked(&self) -> bool {
        (self.parked)() || crate::park::in_park()
    }

    fn orin_changed(&self) -> bool {
        self.ls2_pending
            || (self.ls2_retry
                && matches!(
                    crate::jetson_pick::ls2_warmup_blocked(&self.cache),
                    Ok(false)
                ))
            || self.orin_key.as_ref().is_some_and(|saved| {
                crate::jetson_pick::read(&self.cache).is_ok_and(|current| &current != saved)
            })
    }
}
/// `at` of the pick named in the last hello of this process, as f64 bits;
/// 0 for none. In P (`crate::park`) only a pick not named yet rejoins, so
/// shifting into P does not drop the link every time.
static NAMED_PICK_AT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
fn named_pick_at() -> Option<f64> {
    let bits = NAMED_PICK_AT.load(std::sync::atomic::Ordering::Acquire);
    (bits != 0).then(|| f64::from_bits(bits))
}
impl<T: Transport> Client<T> {
    /// The hidden_state range a protocol-3 stateful session leaves out of
    /// replies. carrot's client asked for the whole vector (WANT_HIDDEN)
    /// though nothing on the comma reads a stateful graph's hidden state.
    fn omitted_hidden(&self) -> Option<[usize; 2]> {
        let contract = self.session_contract();
        (contract.version == wire::Version::V3
            && contract.spec.stateful()
            && contract.spec.sha256 != crate::jetson_pick::T6W5_SHA
            && contract.spec.sha256 != crate::jetson_pick::LS2_SHA
            && contract.spec.sha256 != crate::jetson_pick::SPRINGBOK_SHA)
            .then(|| contract.spec.range("hidden_state").ok())
            .flatten()
    }

    /// HELLO: our identity, and on protocol 3 the model picked on the comma.
    fn hello_payload(
        &mut self,
        nonce: &str,
    ) -> Result<(Vec<u8>, Option<crate::app_pick::AppPick>), Error> {
        let mut hello = json!({"client":{"name":"jetlinkd-rs","nonce":nonce}});
        let pick = self
            .app
            .as_ref()
            // Only while parked: a link that drops and rejoins on the road
            // keeps the model the App runs; the pick goes at the next park.
            // In P, stopped and disengaged counts (crate::park): in cars whose
            // comma turns off with the ignition there is no other park.
            .filter(|app| {
                self.transport.version() == wire::Version::V3
                    && ((app.parked)() || crate::park::in_park())
            })
            .and_then(|app| crate::app_pick::current(&app.cache));
        if let Some(pick) = &pick {
            // Inside `client`: the App reads the pick from the hello's client.
            hello["client"]["pick"] = pick.hello(crate::now_ns() as f64 / 1e9);
            NAMED_PICK_AT.store(pick.at.to_bits(), std::sync::atomic::Ordering::Release);
        }
        if let Some(app) = &mut self.app {
            app.pick_at = pick.as_ref().map(|pick| pick.at);
        }
        Ok((serde_json::to_vec(&hello)?, pick))
    }

    pub fn new(transport: T) -> Self {
        Self {
            transport,
            infer_tx: Vec::new(),
            sequence: 0,
            last_frame: None,
            ready: false,
            dead: false,
            session: None,
            app: None,
            telemetry_at: 0,
            map_sent: None,
            idle_at: 0,
            hello_timeout: Duration::from_secs(5),
            hello_check: None,
            source_sof: 0,
            phase: crate::phase::Publisher::device(),
            jetson_peer: false,
            wifi: None,
            hud: None,
            app_request_pending: false,
            client_nonce: None,
            aux: None,
            aux_live: false,
            aux_compact: false,
            aux_schedule: aux_schedule::Schedule::default(),
            front: None,
            pick_checked_at: 0,
            status: std::sync::Arc::new(std::sync::Mutex::new(json!({}))),
            hello_complete: std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false)),
        }
    }
    pub fn app(transport: T, cache: std::path::PathBuf) -> Self {
        let mut client = Self::new(transport);
        client.app = Some(AppSelection {
            cache,
            connected: std::sync::Arc::new(|| true),
            parked: std::sync::Arc::new(crate::park::offroad),
            released: false,
            pick_at: None,
            orin_key: None,
            ls2_pending: false,
            ls2_retry: false,
            parked_setup: false,
        });
        client
    }
    fn report(&self, state: &str, stage: &str, peer: Option<&Value>, telemetry: Option<&Value>) {
        if let Ok(mut value) = self.status.lock() {
            value["state"] = json!(state);
            if let Some(sha256) = self
                .session
                .as_ref()
                .map(|session| session.spec.sha256.as_str())
                .or_else(|| self.app.is_none().then_some(contract::SHA256))
            {
                value["sha256"] = json!(sha256);
                value["model"] = json!(crate::status::model_name(sha256));
            }
            value["preparation"] = json!({"stage":stage});
            if let Some(peer) = peer {
                let cached =
                    self.transport.gadget() && crate::jetson_pick::ls2_cached_on_peer(peer);
                value["orin_ls2_cached"] = json!(cached);
                value["orin_ls2_error"] = Value::Null;
                value["orin_ls2_stage"] = json!(cached.then_some("cached"));
                if self.transport.gadget()
                    && peer["carrot_host"] == "jetson"
                    && crate::jetson_pick::health_error(peer)
                {
                    value["orin_ls2_stage"] = json!("failed");
                    value["orin_ls2_error"] = json!("orin_engine_unavailable");
                }
                value["orin_ls2_health_hold"] = json!(
                    !cached
                        && self.transport.gadget()
                        && crate::jetson_pick::ls2_listed_on_peer(peer)
                );
                value["orin_springbok_error"] = Value::Null;
                value["orin_springbok_cached"] = json!(
                    self.transport.gadget() && crate::jetson_pick::springbok_cached_on_peer(peer)
                );
                value["orin_t6w5_error"] = Value::Null;
                value["orin_t6w5_cached"] =
                    json!(self.transport.gadget() && crate::jetson_pick::t6w5_cached_on_peer(peer));
                let mut identity = serde_json::Map::new();
                for key in ["protocol", "carrot_host", "backend", "device"] {
                    if let Some(item) = peer.get(key) {
                        identity.insert(
                            key.into(),
                            if let Some(text) = item.as_str() {
                                json!(text.chars().take(200).collect::<String>())
                            } else if item.is_number() || item.is_null() {
                                item.clone()
                            } else {
                                Value::Null
                            },
                        );
                    }
                }
                value["peer"] = Value::Object(identity);
            }
            if let Some(telemetry) = telemetry {
                // Bounded display snapshot; no executable model context is copied.
                let health = &telemetry["carrot_health"];
                let mut compact = serde_json::Map::new();
                for key in ["age_s", "temp_c", "severity", "reason"] {
                    if let Some(item) = health.get(key) {
                        compact.insert(
                            key.into(),
                            if let Some(text) = item.as_str() {
                                json!(text.chars().take(240).collect::<String>())
                            } else if item.is_number() || item.is_null() || item.is_boolean() {
                                item.clone()
                            } else {
                                Value::Null
                            },
                        );
                    }
                }
                if let Some(addresses) = health["addresses"].as_array() {
                    compact.insert("addresses".into(), Value::Array(addresses.iter().take(8).filter_map(|entry| entry["address"].as_str()).map(|address| json!({"address":address.chars().take(80).collect::<String>()})).collect()));
                }
                value["telemetry"] = json!({"carrot_health":compact});
                value["telemetry_updated"] = json!(crate::now_ns() as f64 / 1e9);
                ls2::release_health_hold(&mut value);
            }
        }
    }
    pub fn idle(&mut self) -> Result<(), Error> {
        let result = self.idle_inner();
        if result.is_err() {
            self.close();
        }
        result
    }
    fn idle_inner(&mut self) -> Result<(), Error> {
        if let Some(message) = self.aux_schedule.deferred.take() {
            self.deliver_aux(&message);
        }
        self.provision_wifi(false)?;
        if self.ready {
            self.publish_hud(Deadline::after(Duration::from_secs(1))?)?;
        }
        if !self.ready || self.app.is_none() || crate::now_ns() < self.idle_at {
            return Ok(());
        }
        // Carrot's daemon gives its engine request back only while parked, so
        // the App's "Use Model" does not compete with it there. While driving
        // the request must stay: without it the phone answers NOT_READY to the
        // first real frame, which made the link drop and reconnect in a loop.
        if self.app.as_ref().is_some_and(|app| (app.parked)()) {
            if let Some(app) = &self.app {
                if app.orin_changed() {
                    return Err(Error::Contract("parked Orin model preparation requested"));
                }
                let picked = crate::app_pick::current(&app.cache).map(|pick| pick.at);
                if self.transport.version() == wire::Version::V3
                    && picked.is_some()
                    && picked != app.pick_at
                {
                    // Rejoin: the next hello carries the new pick.
                    return Err(Error::Contract("model picked on the comma"));
                }
            }
            self.release_app_request()?;
        } else if self.picked_in_park() {
            return Err(Error::Contract("model picked on the comma"));
        }
        self.idle_at = crate::now_ns().saturating_add(2_000_000_000);
        let deadline = Deadline::after(Duration::from_millis(500))?;
        let sequence = self.send(12, b"{}", deadline)?;
        let state: Value = serde_json::from_slice(&self.expect(13, sequence, deadline)?.payload)?;
        if !state.is_object() {
            return Err(Error::Contract("idle state object"));
        }
        self.observe_hud(&state);
        crate::selection::check_loaded(&self.session_contract().spec, &state)?;
        self.report("ready", "ready", None, Some(&state));
        // Rejoin only on a fresh idle sample for the current fallback.
        if self.ls2_resumable()
            && self
                .app
                .as_ref()
                .is_some_and(|app| crate::jetson_pick::claim_ls2_rejoin(&app.cache))
        {
            return Err(Error::Contract("parked Orin model preparation requested"));
        }
        Ok(())
    }
    /// A pick made on the comma that the App has not heard, while in P,
    /// stopped and disengaged (`crate::park`): the link rejoins so the next
    /// hello carries it. Only a pick not named before counts.
    fn picked_in_park(&self) -> bool {
        let Some(app) = &self.app else {
            return false;
        };
        if !crate::park::in_park() {
            return false;
        }
        if app.orin_changed() {
            return true;
        }
        if self.transport.version() != wire::Version::V3 {
            return false;
        }
        let picked = crate::app_pick::current(&app.cache).map(|pick| pick.at);
        picked.is_some() && picked != app.pick_at && picked != named_pick_at()
    }
    /// Lets this link carry carrot's auxiliary vision when the App offers it.
    pub fn set_aux(&mut self, hub: std::sync::Arc<crate::aux::Hub>) {
        self.aux = Some(hub);
    }
    /// One auxiliary message when the primary reply left enough time in the
    /// camera period. Never place a second CCNC inference on the wire while
    /// its predecessor can still be executing or sending its result.
    fn pump_aux(&mut self, until: Option<Deadline>, trace: &mut FrameTrace) -> Result<(), Error> {
        if !self.aux_live {
            return Ok(());
        }
        if self.aux_schedule.suspend(crate::now_ns()) {
            trace.stage("aux_ack_timeout");
            trace.aux_ack_timeout = true;
            if let Some(hub) = &self.aux {
                hub.set_live(false);
            }
        }
        let may_send = self.aux_schedule.admit(until, crate::now_ns());
        let Some(until) = aux_schedule::Schedule::permits(until) else {
            return Ok(());
        };
        if let Some(message) = self.aux_schedule.deferred.take() {
            trace.stage("aux_deliver");
            let started = Instant::now();
            self.deliver_aux(&message);
            trace.aux_dispatch_us += started.elapsed().as_micros() as u64;
            if aux_schedule::Schedule::permits(Some(until)).is_none() {
                return Ok(());
            }
        }
        if !may_send || self.aux_schedule.in_flight().is_some() {
            return Ok(());
        }
        let Some(hub) = self.aux.as_ref() else {
            return Ok(());
        };
        let jetson_usb = self.jetson_peer && self.transport.gadget();
        if jetson_usb && self.aux_schedule.hold_for_bulk(until, crate::now_ns()) {
            trace.stage("aux_slot_held");
            return Ok(());
        }
        let bulk = self
            .aux_schedule
            .write_fits(until, crate::aux::CHUNK + 256, jetson_usb);
        let Some((kind, payload)) = hub.next_for_slot(bulk) else {
            return Ok(());
        };
        if let Some(reply) = self
            .front
            .as_mut()
            .and_then(|front| front.local_reply(kind, &payload))
        {
            hub.deliver(crate::aux::MSG_STATE, &reply);
            return Ok(());
        }
        // Preprocessing may have used the slot. Preserve upload ordering,
        // but fail a stale camera job locally instead of clogging the wire.
        trace.aux_tx = Some((kind, payload.len()));
        let frame = if self
            .aux_schedule
            .write_fits(until, payload.len(), jetson_usb)
        {
            let sequence = self
                .sequence
                .checked_add(1)
                .ok_or(Error::Contract("sequence exhausted"))?;
            let bytes = wire::frame_version(
                kind,
                sequence,
                &payload,
                self.transport.gadget(),
                self.transport.version(),
            )?;
            // A context switch or allocating the USB frame can exhaust either
            // time budget. Do not consume a sequence number while deferring.
            (hub.may_transmit(kind, &payload)
                && self.aux_schedule.write_fits(until, bytes.len(), jetson_usb))
            .then_some((sequence, bytes))
        } else {
            None
        };
        let Some((sequence, bytes)) = frame else {
            if let Some(id) = aux_schedule::id(kind, crate::aux::MSG_REQ, &payload) {
                let response =
                    crate::aux::encode(&json!({"id":id,"ok":false,"error":"primary_busy"}), &[])?;
                hub.deliver(crate::aux::MSG_RESP, &response);
            } else {
                hub.defer_upload(kind, &payload);
            }
            trace.stage("aux_deferred");
            trace.aux_deferred = true;
            return Ok(());
        };
        trace.stage("aux_usb_send");
        let started = Instant::now();
        // A timed-out framed write may be partial. The owner must close the
        // session to resynchronize the stream before its next primary frame.
        // The camera slot is an admission test, not the FunctionFS write
        // watchdog. Once started, keep the transport's original allowance:
        // aborting a partial write also disconnects the primary USB link.
        self.sequence = sequence;
        let result = self
            .transport
            .send(&bytes, Deadline::after(Duration::from_millis(250))?);
        let elapsed = started.elapsed();
        trace.aux_last_tx_us = Some(elapsed.as_micros() as u64);
        trace.stage("aux_usb_send_end");
        result?;
        self.aux_schedule
            .sent(crate::now_ns(), until, payload.len(), elapsed);
        self.aux_schedule.issued(kind, &payload, crate::now_ns());
        Ok(())
    }
    fn deliver_aux(&mut self, message: &Message) -> bool {
        if !crate::aux::is_aux(message.header.kind) {
            return false;
        }
        if message.header.kind == crate::aux::MSG_STATE
            && self
                .front
                .as_ref()
                .is_some_and(|front| !front.accepts_state(&message.payload))
        {
            return true;
        }
        if let Some(hub) = &self.aux {
            hub.deliver(message.header.kind, &message.payload);
            if self.aux_schedule.received(message) {
                hub.set_peer(true, self.aux_compact, self.jetson_peer);
            }
        }
        true
    }
    pub fn set_connected_check(
        &mut self,
        connected: std::sync::Arc<dyn Fn() -> bool + Send + Sync>,
    ) {
        if let Some(app) = &mut self.app {
            app.connected = connected;
        }
    }
    fn require_setup(&self) -> Result<(), Error> {
        let app = self
            .app
            .as_ref()
            .ok_or(Error::Contract("App setup missing"))?;
        if !(app.connected)() {
            return Err(Error::Closed);
        }
        if app.parked_setup && !app.parked() {
            return Err(Error::Contract("park until the Jetson model is prepared"));
        }
        Ok(())
    }
    fn receive_setup(&mut self, deadline: Deadline) -> Result<Message, Error> {
        loop {
            deadline.remaining()?;
            self.require_setup()?;
            self.provision_wifi(false)?;
            let poll = Deadline(
                deadline
                    .0
                    .min(crate::now_ns().saturating_add(1_000_000_000)),
            );
            match self.transport.receive(poll) {
                Err(Error::Deadline) => continue,
                Ok(message) if self.deliver_aux(&message) => continue,
                result => return result,
            }
        }
    }
    fn release_app_request(&mut self) -> Result<(), Error> {
        if !self.app_request_pending {
            return Ok(());
        }
        self.require_setup()?;
        let deadline = Deadline::after(Duration::from_secs(2))?;
        let nonce = self.client_nonce.clone().unwrap_or_default();
        let payload = self.hello_payload(&nonce)?.0;
        let sequence = self.send(1, &payload, deadline)?;
        let hello: Value =
            serde_json::from_slice(&self.expect_setup(2, sequence, deadline)?.payload)?;
        if hello["protocol"].as_u64() != Some(self.transport.version() as u64) {
            return Err(Error::Contract("fresh App HELLO protocol"));
        }
        crate::selection::check_loaded(&self.session_contract().spec, &hello)?;
        self.app_request_pending = false;
        if let Some(app) = &mut self.app {
            app.released = true;
        }
        Ok(())
    }
    /// Before a modeld session: ask for the engine again if it was given back
    /// while parked (daemon.py `if not requested: ... ensure_engine`). Runs
    /// outside every frame deadline.
    pub fn session_start(&mut self) -> Result<(), Error> {
        if !self.ready || !self.app.as_ref().is_some_and(|app| app.released) {
            return Ok(());
        }
        let result = self.request_engine_again();
        if result.is_err() {
            self.close();
        }
        result
    }
    fn request_engine_again(&mut self) -> Result<(), Error> {
        let spec = self.session_contract().spec.clone();
        let deadline = Deadline::after(Duration::from_millis(500))?;
        let sequence = self.send(12, b"{}", deadline)?;
        let state: Value = serde_json::from_slice(&self.expect(13, sequence, deadline)?.payload)?;
        crate::selection::check_loaded(&spec, &state)?;
        let deadline = Deadline::after(Duration::from_secs(30))?;
        let sequence = self.send(
            3,
            &serde_json::to_vec(
                &json!({"sha256":spec.sha256,"nbytes":spec.nbytes,"frame_skip":spec.frame_skip}),
            )?,
            deadline,
        )?;
        let mut state: Value =
            serde_json::from_slice(&self.expect_setup(4, sequence, deadline)?.payload)?;
        loop {
            match state["state"].as_str() {
                Some("ready") => break,
                Some("failed" | "need_upload") => {
                    return Err(Error::Contract("App engine unavailable"))
                }
                _ => {}
            }
            let message = self.receive_setup(deadline)?;
            if message.header.kind == 14 {
                return Err(Error::Contract("App engine error"));
            }
            if message.header.kind == 4 {
                let candidate: Value = serde_json::from_slice(&message.payload)?;
                if candidate["sha256"].is_null() || candidate["sha256"] == spec.sha256 {
                    state = candidate;
                }
            }
        }
        let session = crate::session_contract::SessionContract::parse(
            state["spec"].clone(),
            self.transport.version(),
        )?;
        if session.spec != spec {
            return Err(Error::Contract(
                "model contract changed before local inference",
            ));
        }
        self.app_request_pending = true;
        if let Some(app) = &mut self.app {
            app.released = false;
        }
        Ok(())
    }
    /// carrot's daemon starts its display publisher once the runtime server
    /// greeted us; a display failure never affects the model link.
    fn start_hud(&mut self, hello: &Value) {
        self.hud = None;
        if let Some(policy) = crate::hud::policy(hello) {
            match crate::hud::Hud::spawn(policy) {
                Ok(hud) => self.hud = Some(hud),
                Err(error) => eprintln!("jetlink HUD unavailable: {error}"),
            }
        }
    }
    fn observe_hud(&mut self, state: &Value) {
        if let Some(hud) = &mut self.hud {
            hud.observe(state);
        }
    }
    /// `daemon.publish_hud`: the newest unsent snapshot, then at most one
    /// small media fragment. No decoding or waiting happens on this thread.
    fn publish_hud(&mut self, deadline: Deadline) -> Result<(), Error> {
        let Some(hud) = &mut self.hud else {
            return Ok(());
        };
        let (packet, media) = (hud.packet(), hud.media_packet());
        if let Some(packet) = packet {
            self.send(crate::hud::MESSAGE, &packet, deadline)?;
        }
        if let Some(media) = media {
            self.send(crate::hud::navi::MESSAGE, &media, deadline)?;
        }
        Ok(())
    }
    /// `hud_navi.send_ready_during_inference`: one extra fragment early in
    /// the GPU window, never after its reply could be waiting.
    fn early_media(
        &mut self,
        sent_at: std::time::Instant,
        deadline: Deadline,
    ) -> Result<(), Error> {
        if sent_at.elapsed() >= Duration::from_millis(4) {
            return Ok(());
        }
        if let Some(media) = self.hud.as_mut().and_then(crate::hud::Hud::media_packet) {
            self.send(crate::hud::navi::MESSAGE, &media, deadline)?;
        }
        Ok(())
    }
    /// After modeld has its reply: the snapshot for a peer without navigation
    /// media, else `send_ready_after_reply`'s bounded tail (2 ms admission).
    fn hud_after_reply(&mut self) -> Result<(), Error> {
        let Some(policy) = self.hud.as_ref().map(|hud| hud.policy) else {
            return Ok(());
        };
        let deadline = Deadline::after(Duration::from_secs(1))?;
        if !policy.navi {
            return self.publish_hud(deadline);
        }
        let Some(limit) = policy.tail else {
            return Ok(());
        };
        let started = std::time::Instant::now();
        let mut sent = 0;
        for _ in 0..limit {
            if started.elapsed() >= Duration::from_millis(2) {
                break;
            }
            let Some(media) = self.hud.as_mut().and_then(crate::hud::Hud::media_packet) else {
                break;
            };
            self.send(crate::hud::navi::MESSAGE, &media, deadline)?;
            sent += 1;
        }
        if let Some(hud) = &mut self.hud {
            let stats = &mut hud.tail_stats;
            stats.calls += 1;
            stats.fragments += sent;
            stats.max_ms = stats.max_ms.max(started.elapsed().as_secs_f64() * 1000.);
        }
        Ok(())
    }
    fn provision_wifi(&mut self, initial: bool) -> Result<(), Error> {
        if let Some(wifi) = &self.wifi {
            if let Some(payload) = wifi.latest(initial)? {
                self.send(
                    crate::wifi::MESSAGE,
                    &payload,
                    Deadline::after(Duration::from_secs(1))?,
                )?;
            }
        }
        Ok(())
    }
    pub fn set_source_sof(&mut self, source_sof: u64) {
        self.source_sof = source_sof;
    }
    pub fn set_hello_check(
        &mut self,
        check: impl Fn(&Value) -> Result<(), Error> + Send + 'static,
    ) {
        self.hello_check = Some(Box::new(check));
    }
    pub fn set_hello_timeout(&mut self, timeout: Duration) -> Result<(), Error> {
        if timeout.is_zero() || timeout > Duration::from_secs(5) {
            return Err(Error::Contract(
                "HELLO timeout must be positive and bounded",
            ));
        }
        self.hello_timeout = timeout;
        Ok(())
    }
    fn send(&mut self, kind: u16, payload: &[u8], deadline: Deadline) -> Result<u32, Error> {
        let sequence = self.next_sequence()?;
        let bytes = wire::frame_version(
            kind,
            sequence,
            payload,
            self.transport.gadget(),
            self.transport.version(),
        )?;
        self.transport.send(&bytes, deadline)?;
        Ok(sequence)
    }
    fn next_sequence(&mut self) -> Result<u32, Error> {
        self.sequence = self
            .sequence
            .checked_add(1)
            .ok_or(Error::Contract("sequence exhausted"))?;
        Ok(self.sequence)
    }
    #[allow(clippy::too_many_arguments)]
    fn send_inference(
        &mut self,
        payload_len: usize,
        frame: u32,
        flags: u32,
        warped: &[u8],
        deadline: Deadline,
        trace: &mut FrameTrace,
        append: impl FnOnce(&mut Vec<u8>),
    ) -> Result<u32, Error> {
        let sequence = self.next_sequence()?;
        let gadget = self.transport.gadget();
        let (header, pad) =
            wire::frame_layout(8, sequence, payload_len, gadget, self.transport.version())?;
        // Borrow the camera plane for the synchronous USB write. Only the
        // prefix, controls, optional map, navigation and padding need staging.
        let direct = self.jetson_peer && gadget;
        let staged = wire::HEADER_SIZE + payload_len - if direct { warped.len() } else { 0 };
        let bytes = &mut self.infer_tx;
        bytes.clear();
        bytes.reserve_exact(staged + pad);
        bytes.extend_from_slice(&header);
        bytes.extend(frame.to_le_bytes());
        bytes.extend(flags.to_le_bytes());
        let prefix = bytes.len();
        if !direct {
            bytes.extend_from_slice(warped);
        }
        append(bytes);
        if bytes.len() != staged {
            return Err(Error::Contract("wire payload length"));
        }
        bytes.resize(staged + pad, 0);
        let sent = if gadget {
            trace.wire_seq = Some(sequence);
            let parts = if direct {
                [&bytes[..prefix], warped, &bytes[prefix..]]
            } else {
                [bytes.as_slice(), &[], &[]]
            };
            self.transport.send_primary(parts, deadline, trace)
        } else {
            self.transport.send(bytes, deadline)
        };
        if self.infer_tx.capacity() > MAX_RETAINED_INFER_TX {
            self.infer_tx = Vec::new();
        }
        sent?;
        Ok(sequence)
    }
    fn expect(&mut self, kind: u16, sequence: u32, deadline: Deadline) -> Result<Message, Error> {
        self.expect_traced(kind, sequence, deadline, None)
    }
    fn expect_traced(
        &mut self,
        kind: u16,
        sequence: u32,
        deadline: Deadline,
        mut trace: Option<&mut FrameTrace>,
    ) -> Result<Message, Error> {
        loop {
            deadline.remaining()?;
            let message = match self
                .transport
                .receive_traced(deadline, trace.as_deref_mut())
            {
                Ok(message) => message,
                Err(error) => {
                    if let Some(trace) = trace.as_deref_mut() {
                        trace.partial_receive = self.transport.partial_receive();
                    }
                    return Err(error);
                }
            };
            if message.header.kind == kind && message.header.sequence == sequence {
                return Ok(message);
            }
            if crate::aux::is_aux(message.header.kind) {
                if let Some(trace) = trace.as_deref_mut() {
                    trace.aux_received(message.payload.len());
                    const INLINE_AUX_BYTES: usize = 16 * 1024;
                    if message.header.kind == crate::aux::MSG_RESP
                        && message.payload.len() > INLINE_AUX_BYTES
                    {
                        // Hand back the driving response before decoding or
                        // expanding the CCNC result's tensor on this thread.
                        if self.aux_schedule.deferred.is_none()
                            && self.aux_schedule.matches(&message)
                        {
                            self.aux_schedule.deferred = Some(message);
                        }
                        continue;
                    }
                    let started = Instant::now();
                    self.deliver_aux(&message);
                    trace.aux_dispatch_us += started.elapsed().as_micros() as u64;
                } else {
                    self.deliver_aux(&message);
                }
                continue;
            }
            if message.header.kind == 13 {
                let state: Value = serde_json::from_slice(&message.payload)?;
                self.observe_hud(&state);
                if let Some(session) = &self.session {
                    crate::selection::check_loaded(&session.spec, &state)?;
                }
            }
            if message.header.kind == 14 {
                return Err(Error::Contract("peer error"));
            }
            // Progress, engine notifications, and replies abandoned by an earlier call do not acquire this request's identity.
        }
    }
    fn expect_setup(
        &mut self,
        kind: u16,
        sequence: u32,
        deadline: Deadline,
    ) -> Result<Message, Error> {
        loop {
            let message = self.receive_setup(deadline)?;
            if message.header.kind == kind && message.header.sequence == sequence {
                return Ok(message);
            }
            if message.header.kind == 14 {
                return Err(Error::Contract("preparation peer error"));
            }
        }
    }
    fn connect_inner(&mut self) -> Result<Identity, Error> {
        if self.app.is_some() {
            return self.connect_app();
        }
        self.connect_legacy()
    }
    /// Ask the Orin cache to load the prepared engine, without an upload or
    /// a host-selected contract. The caller can keep the previous choice if
    /// the host rejects the engine or serves an incompatible sidecar.
    fn prepare_orin(
        &mut self,
        pick: &crate::app_pick::AppPick,
        deadline: Deadline,
    ) -> Result<OrinEngine, Error> {
        let request = json!({"sha256":pick.spec.sha256,"nbytes":pick.spec.nbytes,
            "frame_skip":pick.spec.frame_skip});
        let write_until = if pick.spec.sha256 == crate::jetson_pick::LS2_SHA
            || self.app.as_ref().is_some_and(|app| app.parked_setup)
        {
            Deadline(deadline.0.min(Deadline::after(Duration::from_secs(2))?.0))
        } else {
            deadline
        };
        let request = serde_json::to_vec(&request)?;
        // A timed-out write can be partial. Close the link instead of
        // appending a fallback to an incomplete frame.
        let mut seq = self.send(3, &request, write_until)?;
        let mut waits = ls2::MEMORY_WAITS.iter();
        let mut waiting_for_retry_reply = false;
        loop {
            let message = match self.receive_setup(deadline) {
                Err(Error::Deadline) => return Ok(OrinEngine::Unavailable("orin_engine_timeout")),
                result => result?,
            };
            if message.header.kind == 14 {
                return Ok(OrinEngine::Unavailable("orin_engine_error"));
            }
            // The worker can repeat the previous attempt's failure on
            // sequence zero. Wait for the retry's own reply first.
            if message.header.kind != 4
                || (message.header.sequence != seq
                    && (waiting_for_retry_reply || message.header.sequence != 0))
            {
                continue;
            }
            let Ok(state) = serde_json::from_slice::<Value>(&message.payload) else {
                return Ok(OrinEngine::Unavailable("orin_engine_error"));
            };
            if state["sha256"] == pick.spec.sha256 {
                match state["state"].as_str() {
                    Some("ready") => return Self::verified_orin(state, &pick.spec),
                    Some("loading" | "building") => waiting_for_retry_reply = false,
                    Some("failed") if ls2::memory_failure(&state) => {
                        // The host frees the previous engine's memory late.
                        // Asking for another model at once only fails again.
                        let Some(wait) = waits.next() else {
                            return Ok(OrinEngine::Unavailable("orin_engine_unavailable"));
                        };
                        if !self.wait_for_memory(*wait, deadline)? {
                            return Ok(OrinEngine::Unavailable("orin_engine_unavailable"));
                        }
                        if pick.spec.sha256 == crate::jetson_pick::LS2_SHA {
                            // An engine failure can put the host into error
                            // after HELLO. Never reload LS2 on that old health.
                            let until = Deadline(
                                deadline.0.min(Deadline::after(Duration::from_secs(2))?.0),
                            );
                            let check = self.send(12, b"{}", until)?;
                            let health: Value = serde_json::from_slice(
                                &self.expect_setup(13, check, until)?.payload,
                            )?;
                            if !ls2::healthy(&health) {
                                return Ok(OrinEngine::Unavailable("orin_engine_unavailable"));
                            }
                        }
                        self.require_setup()?;
                        deadline.remaining()?;
                        let until =
                            Deadline(deadline.0.min(Deadline::after(Duration::from_secs(2))?.0));
                        seq = self.send(3, &request, until)?;
                        waiting_for_retry_reply = true;
                    }
                    _ => return Ok(OrinEngine::Unavailable("orin_engine_unavailable")),
                }
            } else if message.header.sequence == seq {
                let reason = if state["state"] == "ready" {
                    "orin_engine_rejected"
                } else {
                    "orin_engine_error"
                };
                return Ok(OrinEngine::Unavailable(reason));
            }
        }
    }
    fn verified_orin(
        mut state: Value,
        expected: &crate::model_spec::ModelSpec,
    ) -> Result<OrinEngine, Error> {
        if state["state"] != "ready"
            || state["sha256"] != expected.sha256
            || !crate::model_spec::ModelSpec::parse(&serde_json::to_vec(&state["spec"])?)
                .is_ok_and(|spec| crate::jetson_pick::same_contract(&spec, expected))
        {
            return Ok(OrinEngine::Unavailable("orin_engine_rejected"));
        }
        state["spec"] = serde_json::to_value(expected)?;
        Ok(OrinEngine::Ready(state))
    }
    fn connect_app(&mut self) -> Result<Identity, Error> {
        if self.dead {
            return Err(Error::Closed);
        }
        let deadline = Deadline::after(self.hello_timeout)?;
        let mut nonce = [0; 4];
        File::open("/dev/urandom")?.read_exact(&mut nonce)?;
        let nonce: String = nonce.iter().map(|v| format!("{v:02x}")).collect();
        self.client_nonce = Some(nonce.clone());
        let (payload, pick) = self.hello_payload(&nonce)?;
        let seq = self.send(1, &payload, deadline)?;
        let mut hello: Value = serde_json::from_slice(&self.expect(2, seq, deadline)?.payload)?;
        if hello["protocol"].as_u64() != Some(self.transport.version() as u64) {
            return Err(Error::Contract(
                "HELLO selected protocol differs from transport",
            ));
        }
        self.report("loading", "hello", Some(&hello), None);
        self.jetson_peer = hello["carrot_host"] == "jetson";
        self.hello_complete
            .store(true, std::sync::atomic::Ordering::Release);
        if let Some(check) = &self.hello_check {
            check(&hello)?;
        }
        if hello["carrot_wifi_v1"] == true {
            self.wifi = Some(crate::wifi::Publisher::spawn()?);
            self.provision_wifi(true)?;
        }
        self.boot_update(&hello)?;
        self.start_hud(&hello);
        let aux_offered = hello[crate::aux::CAPABILITY] == true;
        let aux_compact = hello[crate::aux::CAPABILITY_V2] == true;
        let path = if self.transport.gadget() {
            "usb"
        } else {
            "tcp"
        };
        let follows_app = crate::peer::classify(&hello, path).is_some()
            && self.transport.version() == wire::Version::V3;
        if self.transport.version() == wire::Version::V3
            && !follows_app
            && hello.get("loaded").is_none()
        {
            return Err(Error::Contract(
                "select and prepare a driving model in the App",
            ));
        }
        // The App answers with the newer of its pick and ours; when that is
        // ours, ask for it whatever the App has loaded (hot swap), else
        // follow the App's own choice.
        let mut orin_ready = None;
        let mut springbok_setup = false;
        let mut ls2_setup = false;
        let mut guarded_fallback = false;
        let restore_until = if path == "usb" && !follows_app {
            self.ls2_restore_deadline(&hello)?
        } else {
            None
        };
        let orin = if path == "usb"
            && hello["carrot_host"] == "jetson"
            && hello["backend"] == "trt"
            && crate::physical::legacy_usb_peer(&hello)
        {
            let app = self
                .app
                .as_mut()
                .ok_or(Error::Contract("missing Orin selection"))?;
            let parked = app.parked();
            app.orin_key = Some(crate::jetson_pick::read(&app.cache)?);
            // Reject an unreadable prior approval before switching engines.
            crate::selection::approved(&app.cache)?;
            let mut installed = if restore_until.is_some() {
                self.require_upload()?;
                None
            } else {
                self.ensure_ls2(&mut hello, parked)?
            };
            let app = self.app.as_mut().ok_or(Error::Closed)?;
            let choices = crate::jetson_pick::choices(&app.cache, &hello, parked)?;
            guarded_fallback = choices.springbok_requested
                || choices.ls2_requested
                || app.parked_setup
                || hello["loaded"] == crate::jetson_pick::LS2_SHA;
            app.parked_setup |= parked && choices.ls2_requested;
            app.ls2_retry = choices.ls2_warmup_failed;
            if choices.ls2_warmup_failed {
                self.ls2_failed("orin_warmup_failed");
            }
            if choices.warmup_failed {
                if let Ok(mut status) = self.status.lock() {
                    status["orin_springbok_error"] = json!("orin_warmup_failed");
                }
            }
            let mut chosen = choices.fallback;
            for candidate in [choices.ls2, choices.springbok, choices.t6w5]
                .into_iter()
                .flatten()
            {
                let app = self.app.as_ref().ok_or(Error::Closed)?;
                if parked && !app.parked() {
                    return Err(Error::Contract("park before preparing the Orin model"));
                }
                let ls2 = candidate.spec.sha256 == crate::jetson_pick::LS2_SHA;
                if ls2 {
                    self.ls2_stage("building");
                }
                let engine = if let Some(state) = installed.take().filter(|_| ls2) {
                    OrinEngine::Ready(state)
                } else {
                    // EngineHost._serve_pending starts this exact request once
                    // the outstanding build frees the GPU. Do not replace it
                    // with another choice at the normal 60-second load limit.
                    let deadline =
                        restore_until.unwrap_or(Deadline::after(Duration::from_secs(60))?);
                    self.prepare_orin(&candidate, deadline)?
                };
                match engine {
                    OrinEngine::Ready(state) => {
                        let app = self.app.as_ref().ok_or(Error::Closed)?;
                        if parked && !app.parked() {
                            return Err(Error::Contract("park until the Orin model is ready"));
                        }
                        ls2_setup = parked && ls2;
                        springbok_setup =
                            parked && candidate.spec.sha256 == crate::jetson_pick::SPRINGBOK_SHA;
                        orin_ready = Some(state);
                        hello["loaded"] = json!(candidate.spec.sha256);
                        chosen = Some(candidate);
                        break;
                    }
                    OrinEngine::Unavailable("orin_engine_timeout") if restore_until.is_some() => {
                        return Err(Error::Deadline);
                    }
                    OrinEngine::Unavailable(reason) => {
                        let field = if candidate.spec.sha256 == crate::jetson_pick::SPRINGBOK_SHA {
                            "orin_springbok_error"
                        } else {
                            "orin_t6w5_error"
                        };
                        if ls2 {
                            self.ls2_failed(reason);
                        } else if let Ok(mut status) = self.status.lock() {
                            status[field] = json!(reason);
                        }
                        let app = self.app.as_ref().ok_or(Error::Closed)?;
                        guarded_fallback |= app.parked_setup;
                        if guarded_fallback && (!parked || !app.parked()) {
                            return Err(Error::Contract(reason));
                        }
                        // ENGINE_REQ may have changed the host's loaded model.
                        hello["loaded"] = Value::Null;
                    }
                }
            }
            chosen
        } else {
            None
        };
        if let Some(model) = &orin {
            if self.transport.version() == wire::Version::V2
                && (hello["stateful_v2"] != true
                    || (model.spec.navigation() && hello["carrot_nav_u8_v1"] != true))
            {
                return Err(Error::Contract("Orin host lacks v2 model support"));
            }
            let app = self.app.as_ref().ok_or(Error::Closed)?;
            if hello["loaded"] != model.spec.sha256 && !(app.parked)() && !crate::park::in_park() {
                return Err(Error::Contract("park before preparing the Orin model"));
            }
        }
        let ours = orin
            .as_ref()
            .or_else(|| pick.as_ref().filter(|pick| follows_app && pick.won(&hello)));
        if follows_app && ours.is_none() {
            let until = Deadline::after(Duration::from_secs(300))?;
            while hello["loaded"].is_null() {
                self.report("loading", "app-selection", None, None);
                until.remaining()?;
                self.require_setup()?;
                let deadline = Deadline::after(Duration::from_secs(2))?;
                let seq = self.send(12, b"{}", deadline)?;
                let state: Value =
                    serde_json::from_slice(&self.expect(13, seq, deadline)?.payload)?;
                let loaded = state
                    .get("loaded")
                    .ok_or(Error::Contract("App loaded state missing"))?
                    .clone();
                hello["loaded"] = loaded;
                if hello["loaded"].is_null() {
                    std::thread::sleep(Duration::from_secs(1));
                }
            }
        }
        let app = self
            .app
            .as_ref()
            .ok_or(Error::Contract("App selection missing"))?;
        crate::selection::approved(&app.cache)?;
        let fallback =
            crate::model_spec::ModelSpec::parse(crate::model_spec::LEGACY_JSON.as_bytes())?;
        let selected = if let Some(pick) = &ours {
            pick.spec.sha256.clone()
        } else if follows_app {
            hello["loaded"]
                .as_str()
                .ok_or(Error::Contract("App loaded model identity"))?
                .to_owned()
        } else {
            fallback.sha256.clone()
        };
        if !valid_sha(&selected) {
            return Err(Error::Contract("App loaded model identity"));
        }
        if selected == crate::jetson_pick::LS2_SHA && orin_ready.is_none() {
            return Err(Error::Contract("LS2 requires a verified Orin USB engine"));
        }
        if selected == crate::jetson_pick::SPRINGBOK_SHA && orin_ready.is_none() {
            return Err(Error::Contract(
                "Springbok requires a verified Orin USB engine",
            ));
        }
        if selected == crate::jetson_pick::T6W5_SHA && orin_ready.is_none() {
            return Err(Error::Contract(
                "N16 KR T6w5 requires a verified Orin USB engine",
            ));
        }
        let preloaded = hello["loaded"] == selected;
        if !preloaded {
            self.require_setup()?;
        }
        if follows_app && ours.is_none() {
            let deadline = Deadline::after(Duration::from_secs(2))?;
            let sequence = self.send(12, b"{}", deadline)?;
            let current: Value =
                serde_json::from_slice(&self.expect_setup(13, sequence, deadline)?.payload)?;
            if current.get("loaded") != Some(&json!(selected)) {
                return Err(Error::Contract("App engine changed before approval"));
            }
        }
        let bytes = if let Some(pick) = &ours {
            pick.spec.nbytes
        } else if selected == fallback.sha256 {
            fallback.nbytes
        } else {
            0
        };
        let mut state: Value = if let Some(state) = orin_ready {
            state
        } else {
            // The default Cinque fallback has no Orin pick of its own. Before
            // requesting any new engine, recheck park after the first attempt.
            if guarded_fallback && !preloaded {
                let app = self.app.as_ref().ok_or(Error::Closed)?;
                if !(app.parked)() && !crate::park::in_park() {
                    return Err(Error::Contract("park before preparing the Orin model"));
                }
            }
            let deadline = restore_until.unwrap_or(Deadline::after(Duration::from_secs(60))?);
            let write_until = if restore_until.is_some() {
                Deadline(deadline.0.min(Deadline::after(Duration::from_secs(2))?.0))
            } else {
                deadline
            };
            let seq = self.send(
                3,
                &serde_json::to_vec(&json!({"sha256":selected,"nbytes":bytes,"frame_skip":4}))?,
                write_until,
            )?;
            serde_json::from_slice(&self.expect_setup(4, seq, deadline)?.payload)?
        };
        let uploading = state["state"] == "need_upload";
        if uploading {
            if let Some(pick) = &ours {
                if orin.is_some() && pick.spec.sha256 == crate::jetson_pick::KR_V8_SHA {
                    return Err(Error::Contract(
                        "N16 KR v8 requires its prepared engine in the Jetson cache",
                    ));
                }
                state = match self.upload_picked_model(pick) {
                    // A cable pulled mid-way is not the pick's fault.
                    Err(Error::Closed) => return Err(Error::Closed),
                    Err(error) => {
                        if let (None, Some(app)) = (&orin, &self.app) {
                            crate::app_pick::failed(&app.cache, pick);
                        }
                        return Err(error);
                    }
                    Ok(state) => state,
                };
            } else if !follows_app {
                state = self.prepare_legacy_model(&fallback)?;
            }
        }
        let deadline = restore_until.unwrap_or(Deadline::after(Duration::from_secs(900))?);
        loop {
            if self.jetson_peer && (uploading || (guarded_fallback && !preloaded)) {
                self.require_upload()?;
            }
            match state["state"].as_str() {
                Some("ready") => break,
                Some("failed" | "need_upload") => {
                    if let (None, Some(pick), Some(app)) = (&orin, &ours, &self.app) {
                        crate::app_pick::failed(&app.cache, pick);
                    }
                    return Err(Error::Contract("App engine unavailable"));
                }
                _ => {}
            }
            self.require_setup()?;
            let message = self.receive_setup(deadline)?;
            if message.header.kind == 14 {
                return Err(Error::Contract("App engine error"));
            }
            if message.header.kind == 4 {
                let candidate: Value = serde_json::from_slice(&message.payload)?;
                if candidate["sha256"].is_null() || candidate["sha256"] == selected {
                    state = candidate;
                }
            }
        }
        self.report("loading", "engine", None, Some(&state));
        let session = crate::session_contract::SessionContract::parse(
            state["spec"].clone(),
            self.transport.version(),
        )?;
        if self.transport.version() == wire::Version::V2
            && crate::jetson_pick::supports_v2(&session.spec)
            && orin.is_none()
        {
            return Err(Error::Contract(
                "v2 stateful graph requires an Orin model selection",
            ));
        }
        if session.spec.sha256 != selected || bytes != 0 && session.spec.nbytes != bytes {
            return Err(Error::Contract("App engine identity/extent changed"));
        }
        if let Some(model) = &orin {
            if !crate::jetson_pick::same_contract(&session.spec, &model.spec) {
                return Err(Error::Contract("Orin model contract mismatch"));
            }
        }
        if selected == fallback.sha256 && session.spec != fallback {
            return Err(Error::Contract("source Cinque v2 model contract changed"));
        }
        if let Some(until) = restore_until {
            let held = crate::jetson_pick::health_error(&hello)
                && crate::jetson_pick::ls2_listed_on_peer(&hello);
            self.refresh_ls2_cache(&payload, &session.spec, until, held)?;
        }
        if ours.is_some() {
            // Loaded now at our request; the hello still names the old one.
            hello["loaded"] = json!(selected);
        }
        if follows_app {
            crate::selection::check_loaded(&session.spec, &hello)?;
        }
        let app = self
            .app
            .as_ref()
            .ok_or(Error::Contract("App selection missing"))?;
        let parked_warmup = springbok_setup || app.parked_setup;
        if !parked_warmup {
            crate::selection::remember(&app.cache, &session.spec)?;
        }
        let mut identity = Identity::new();
        for key in [
            "device_model",
            "android_api",
            "backend_requested",
            "app_version",
        ] {
            let value = &hello["telemetry"][key];
            let fallback = match key {
                "device_model" => &hello["device"],
                "backend_requested" => &hello["backend"],
                _ => &Value::Null,
            };
            let value = if value.is_null() { fallback } else { value };
            let text = if value.is_null() {
                String::new()
            } else if let Some(text) = value.as_str() {
                text.to_owned()
            } else {
                value.to_string()
            };
            identity.insert(key.into(), text.chars().take(200).collect());
        }
        identity.insert("artifact_sha256".into(), selected);
        identity.insert(
            "runtime_version".into(),
            hello["runtime_version"]
                .as_str()
                .unwrap_or_default()
                .chars()
                .take(200)
                .collect(),
        );
        let packed = vec![0.; session.packed_count()];
        self.session = Some(session);
        if aux_offered && self.aux.is_some() && self.jetson_peer && self.transport.gadget() {
            self.prepare_front()?;
        }
        self.ready = true;
        let warped = vec![0; contract::WARPED_BYTES];
        self.report("loading", "warmup", None, Some(&state));
        // A telemetry reply must not publish ready before parked approval.
        let ls2_active = self.session_contract().spec.sha256 == crate::jetson_pick::LS2_SHA;
        if parked_warmup
            || ls2_active
            || self.session_contract().spec.sha256 == crate::jetson_pick::SPRINGBOK_SHA
        {
            self.telemetry_at = u64::MAX;
        }
        for frame in 0..10 {
            if parked_warmup {
                self.require_upload()?;
            }
            if let Err(error) = self.infer(
                frame,
                &warped,
                &packed,
                Deadline::after(Duration::from_secs(3))?,
                true,
            ) {
                if springbok_setup {
                    let app = self.app.as_ref().ok_or(Error::Closed)?;
                    crate::jetson_pick::springbok_warmup_failed(&app.cache)?;
                }
                if ls2_setup {
                    self.ls2_failed("orin_warmup_failed");
                    let app = self.app.as_ref().ok_or(Error::Closed)?;
                    crate::jetson_pick::ls2_warmup_failed(&app.cache)?;
                }
                return Err(error);
            }
        }
        if parked_warmup {
            self.require_upload()?;
            let app = self.app.as_ref().ok_or(Error::Closed)?;
            // Springbok may itself be the fallback under a saved LS2 pick.
            let current = crate::jetson_pick::read(&app.cache)?;
            if app.orin_key.as_ref() != Some(&current)
                || (ls2_setup && current != crate::jetson_pick::LS2_ID)
                || (springbok_setup
                    && !matches!(
                        current.as_str(),
                        crate::jetson_pick::SPRINGBOK_ID | crate::jetson_pick::LS2_ID
                    ))
            {
                return Err(Error::Contract("Orin selection changed during warmup"));
            }
            crate::selection::remember(&app.cache, &self.session_contract().spec)?;
            self.app.as_mut().ok_or(Error::Closed)?.parked_setup = false;
        }
        if let Some(app) = self.app.as_ref().filter(|app| app.orin_key.is_some()) {
            ls2::finish_restore(&app.cache)?;
        }
        if ls2_active {
            self.ls2_stage("ready");
        }
        // Held until the device is parked; see idle_inner.
        self.app_request_pending = follows_app;
        if aux_offered {
            if let Some(hub) = &self.aux {
                hub.set_peer(true, aux_compact, self.jetson_peer);
                self.aux_live = true;
                self.aux_compact = aux_compact;
            }
        }
        self.last_frame = None;
        self.telemetry_at = 0;
        self.idle_at = crate::now_ns().saturating_add(2_000_000_000);
        self.report("ready", "ready", None, None);
        Ok(identity)
    }
    fn connect_legacy(&mut self) -> Result<Identity, Error> {
        if self.dead {
            return Err(Error::Closed);
        }
        let mut nonce = [0; 4];
        File::open("/dev/urandom")?.read_exact(&mut nonce)?;
        let nonce: String = nonce.iter().map(|v| format!("{v:02x}")).collect();
        self.client_nonce = Some(nonce.clone());
        let deadline = Deadline::after(self.hello_timeout)?;
        let seq = self.send(
            1,
            &serde_json::to_vec(&json!({"client":{"name":"jetlinkd-rs","nonce":nonce}}))?,
            deadline,
        )?;
        let hello: Value = serde_json::from_slice(&self.expect(2, seq, deadline)?.payload)?;
        if hello["protocol"] != 2
            || hello["backend"] != "ort"
            || hello["runtime_version"] != "1.22.0"
            || hello["telemetry"]["artifact_sha256"] != contract::SHA256
            || hello["telemetry"]["source_sha256"] != contract::SHA256
        {
            return Err(Error::Contract("peer runtime/artifact"));
        }
        self.report("loading", "hello", Some(&hello), None);
        self.jetson_peer = hello["carrot_host"] == "jetson";
        self.hello_complete
            .store(true, std::sync::atomic::Ordering::Release);
        if let Some(check) = &self.hello_check {
            check(&hello)?;
        }
        let deadline = Deadline::after(Duration::from_secs(60))?;
        let seq = self.send(
            3,
            &serde_json::to_vec(
                &json!({"sha256":contract::SHA256,"nbytes":766354845,"frame_skip":4}),
            )?,
            deadline,
        )?;
        let mut state: Value = serde_json::from_slice(&self.expect(4, seq, deadline)?.payload)?;
        let deadline = Deadline::after(Duration::from_secs(300))?;
        loop {
            match state["state"].as_str() {
                Some("ready") => break,
                Some("failed" | "need_upload") => {
                    return Err(Error::Contract("peer engine unavailable"))
                }
                _ => {}
            }
            let message = self.transport.receive(deadline)?;
            match message.header.kind {
                4 => {
                    let candidate: Value = serde_json::from_slice(&message.payload)?;
                    if candidate["sha256"].is_null() || candidate["sha256"] == contract::SHA256 {
                        state = candidate;
                    }
                }
                14 => return Err(Error::Contract("peer engine error")),
                _ => {}
            }
        }
        self.report("ready", "ready", None, Some(&state));
        if state["spec"] != contract::contract()? {
            return Err(Error::Contract("peer model contract"));
        }
        self.ready = true;
        let mut identity = Identity::new();
        for key in [
            "device_model",
            "android_api",
            "backend_requested",
            "app_version",
            "artifact_sha256",
        ] {
            let value = &hello["telemetry"][key];
            let text = if value.is_null() {
                String::new()
            } else if let Some(text) = value.as_str() {
                text.to_owned()
            } else {
                value.to_string()
            };
            identity.insert(key.to_owned(), text.chars().take(200).collect());
        }
        identity.insert("runtime_version".to_owned(), "1.22.0".to_owned());
        Ok(identity)
    }
    fn infer_inner(
        &mut self,
        frame: u32,
        warped: &[u8],
        packed: &[f32],
        deadline: Deadline,
        reset: bool,
        trace: &mut FrameTrace,
    ) -> Result<Vec<f32>, Error> {
        trace.aux_in_flight = self.aux_schedule.in_flight();
        trace.aux_last_tx_us = self.aux_schedule.last_send_us;
        trace.stage("usb_prepare");
        if !self.ready || self.dead {
            return Err(Error::Closed);
        }
        deadline.remaining()?;
        if !reset && self.last_frame.is_some_and(|previous| frame <= previous) {
            return Err(Error::Contract("frame order"));
        }
        self.session_contract().check_input(warped, packed)?;
        if self.sequence >= 0xffff_fffe {
            return Err(Error::Contract("sequence exhausted; reconnect"));
        }
        let want_state = self.app.is_some() && crate::now_ns() >= self.telemetry_at;
        if want_state {
            self.telemetry_at = crate::now_ns().saturating_add(1_000_000_000);
        }
        let v2_map = self.transport.version() == wire::Version::V2
            && self.session_contract().spec.navigation();
        let map = if v2_map {
            // The Jetson v2 codec expects the image on every inference.
            openpilot_mapsd::output::changed_image(&mut None, crate::now_ns())
        } else if self.session_contract().spec.navigation() {
            if reset {
                self.map_sent = None; // RESET_QUEUES clears the server's map
            }
            openpilot_mapsd::output::changed_image(&mut self.map_sent, crate::now_ns())
        } else {
            None
        };
        // Compact stateful graphs omit hidden_state and zero-fill it below.
        // The pinned Orin models use full vectors, including in protocol 3.
        let omitted = self.omitted_hidden();
        let flags = u32::from(reset)
            | if self.transport.version() == wire::Version::V3 && omitted.is_none() {
                WANT_HIDDEN_FLAG
            } else {
                0
            }
            | if want_state { 2 } else { 0 }
            | if map.is_some() { NAV_MAP_FLAG } else { 0 };
        let map_sent = map.is_some();
        let image = map.as_deref().unwrap_or_default();
        // The v2 codec expects compact map pixels before the navigation vector.
        let (controls, navigation) = if v2_map && map_sent {
            packed.split_at(12)
        } else {
            (packed, &packed[..0])
        };
        let size = 8 + warped.len() + std::mem::size_of_val(packed) + image.len();
        trace.stage("usb_send");
        let send_started = Instant::now();
        let seq = self.send_inference(size, frame, flags, warped, deadline, trace, |bytes| {
            for value in controls {
                bytes.extend(value.to_le_bytes());
            }
            bytes.extend_from_slice(image);
            for value in navigation {
                bytes.extend(value.to_le_bytes());
            }
        })?;
        let sent_at = Instant::now();
        let send_time = sent_at.duration_since(send_started);
        self.aux_schedule.primary_send = Some((size, send_time));
        trace.stage("usb_sideband");
        if self.jetson_peer {
            self.phase.sent(self.source_sof);
        }
        if let Some(policy) = self.hud.as_ref().map(|hud| hud.policy) {
            // After a stalled USB write, go straight to the driving reply.
            // Leave snapshots and fragments in their producer queues.
            if policy.navi && self.sideband_allowed(send_time) {
                self.publish_hud(deadline)?;
                if policy.early_media && !map_sent {
                    self.early_media(sent_at, deadline)?;
                }
            }
        }
        trace.stage("usb_receive");
        if let Some(usb) = &mut trace.usb {
            usb.owner_receive_ns = Some(crate::now_ns());
        }
        let response = self.expect_traced(9, seq, deadline, Some(trace))?;
        if let Some(usb) = &mut trace.usb {
            usb.owner_response_ns = Some(crate::now_ns());
        }
        trace.stage("usb_response_validation");
        if response.payload.len() >= 20 {
            trace.peer_us = Some([8, 12, 16].map(|offset| wire::word(&response.payload, offset)));
        }
        let full = self.session_contract().spec.output_count()?;
        let omitted_len = omitted.map_or(0, |[start, stop]| stop - start);
        let end = 20 + (full - omitted_len) * 4;
        if response.payload.len() < 20 {
            return Err(Error::Contract("inference response is missing its header"));
        }
        // Report which check failed, as the source client does: one merged
        // message hid why a phone refused every real frame while driving.
        let (answered, status) = (
            wire::word(&response.payload, 0),
            wire::word(&response.payload, 4),
        );
        if status != 0 {
            let name = match status {
                1 => "NOT_READY",
                2 => "BAD_SHAPE",
                3 => "INFER_FAILED",
                4 => "NOT_FINITE",
                _ => "unknown status",
            };
            return Err(Error::Peer(format!(
                "inference failed: {name} ({status}) for frame {answered}"
            )));
        }
        if answered != frame {
            return Err(Error::Peer(format!(
                "inference response frame {answered}, expected {frame}"
            )));
        }
        if response.payload.len() < end {
            return Err(Error::Peer(format!(
                "inference response is {} bytes, expected {end}",
                response.payload.len()
            )));
        }
        if let Ok(mut status) = self.status.lock() {
            status["timings"] = json!([
                wire::word(&response.payload, 8),
                wire::word(&response.payload, 12),
                wire::word(&response.payload, 16)
            ]);
        }
        if response.payload.len() > end {
            if !want_state {
                return Err(Error::Contract("unexpected inference telemetry"));
            }
            let state: Value = serde_json::from_slice(&response.payload[end..])?;
            if !state.is_object() {
                return Err(Error::Contract("inference telemetry object"));
            }
            self.observe_hud(&state);
            crate::selection::check_loaded(&self.session_contract().spec, &state)?;
            self.report("ready", "ready", None, Some(&state));
        }
        // Decode into the final model layout, including the omitted state span.
        let mut values = rpc::float_values(&response.payload[20..end])?;
        let mut output = Vec::with_capacity(full);
        if let Some([start, stop]) = omitted {
            output.extend(values.by_ref().take(start));
            output.resize(stop, 0.);
        }
        output.extend(values);
        self.session_contract().check_output(&output)?;
        deadline.remaining()?;
        self.last_frame = Some(frame);
        Ok(output)
    }
    fn sideband_allowed(&self, send_time: Duration) -> bool {
        !self.jetson_peer || !self.transport.gadget() || send_time < crate::runtime::WARM_FRAME
    }
}
impl<T: Transport> Backend for Client<T> {
    fn jetson_peer(&self) -> bool {
        self.jetson_peer
    }
    fn after_primary(
        &mut self,
        aux_until: Option<Deadline>,
        trace: &mut FrameTrace,
    ) -> Result<(), Error> {
        self.provision_wifi(false)?;
        if !self.jetson_peer
            || !self.transport.gadget()
            || aux_schedule::Schedule::permits(aux_until).is_some()
        {
            self.hud_after_reply()?;
        }
        // modeld keeps the link busy onroad, so idle() rarely runs there: a
        // pick made in P is looked for here too, once a second.
        let now = crate::now_ns();
        if now >= self.pick_checked_at {
            self.pick_checked_at = now.saturating_add(1_000_000_000);
            if self.picked_in_park() {
                return Err(Error::Contract("model picked on the comma"));
            }
        }
        self.pump_aux(aux_until, trace)
    }
    fn idle(&mut self) -> Result<(), Error> {
        Client::idle(self)
    }
    fn session_start(&mut self, generation: [u8; 16]) -> Result<(), Error> {
        if let Some(hub) = &self.aux {
            hub.primary_started(generation);
        }
        Client::session_start(self)
    }
    fn source_sof(&mut self, source_sof: u64) {
        self.set_source_sof(source_sof);
    }
    fn last_timings(&self) -> Option<[f64; 3]> {
        // The peer reports microseconds; the status file keeps them as sent.
        let status = self.status.lock().ok()?;
        let timings = status.get("timings")?.as_array()?;
        Some([
            timings.first()?.as_f64()? / 1000.0,
            timings.get(1)?.as_f64()? / 1000.0,
            timings.get(2)?.as_f64()? / 1000.0,
        ])
    }
    fn session_contract(&self) -> &crate::session_contract::SessionContract {
        self.session
            .as_ref()
            .unwrap_or_else(|| crate::session_contract::SessionContract::native_default())
    }
    fn connect(&mut self) -> Result<Identity, Error> {
        let result = self.connect_inner();
        if let Err(err) = &result {
            if let Ok(mut status) = self.status.lock() {
                if matches!(
                    status["orin_ls2_stage"].as_str(),
                    Some("downloading" | "uploading" | "building")
                ) {
                    status["orin_ls2_stage"] = json!("failed");
                    status["orin_ls2_error"] = json!(match err {
                        Error::Deadline => "orin_engine_timeout",
                        Error::Contract("park until the Jetson model is prepared") =>
                            "orin_park_required",
                        _ => "orin_engine_error",
                    });
                }
            }
            self.close();
        }
        result
    }
    fn infer(
        &mut self,
        frame: u32,
        warped: &[u8],
        packed: &[f32],
        deadline: Deadline,
        reset: bool,
    ) -> Result<Vec<f32>, Error> {
        let mut trace = FrameTrace::new(frame);
        self.infer_traced(frame, warped, packed, deadline, reset, &mut trace)
    }
    fn infer_traced(
        &mut self,
        frame: u32,
        warped: &[u8],
        packed: &[f32],
        deadline: Deadline,
        reset: bool,
        trace: &mut FrameTrace,
    ) -> Result<Vec<f32>, Error> {
        let result = self.infer_inner(frame, warped, packed, deadline, reset, trace);
        if result.is_err() {
            trace.mark_failed();
            self.close();
        }
        result
    }
    fn dead(&self) -> bool {
        self.dead
    }
    fn close(&mut self) {
        self.aux_schedule = aux_schedule::Schedule::default();
        self.front = None;
        if self.aux_live {
            self.aux_live = false;
            if let Some(hub) = &self.aux {
                hub.set_live(false);
            }
        }
        if !self.dead {
            self.dead = true;
            self.infer_tx = Vec::new();
            self.wifi = None;
            self.hud = None;
            self.transport.close();
        }
    }
}

fn valid_sha(value: &str) -> bool {
    value.len() == 64
        && value
            .bytes()
            .all(|v| v.is_ascii_digit() || (b'a'..=b'f').contains(&v))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;
    mod ls2_checks;
    struct WireFixture {
        replies: VecDeque<Message>,
        sent: usize,
        closed: bool,
    }
    impl Transport for WireFixture {
        fn send(&mut self, _: &[u8], _: Deadline) -> Result<(), Error> {
            self.sent += 1;
            Ok(())
        }
        fn receive(&mut self, _: Deadline) -> Result<Message, Error> {
            self.replies.pop_front().ok_or(Error::Closed)
        }
        fn close(&mut self) {
            self.closed = true;
        }
    }
    fn reply(sequence: u32, frame: u32, status: u32, values: &[f32]) -> Message {
        let mut payload = Vec::new();
        for value in [frame, status, 0, 0, 0] {
            payload.extend(value.to_le_bytes());
        }
        for value in values {
            payload.extend(value.to_le_bytes());
        }
        Message {
            header: Header {
                kind: 9,
                sequence,
                flags: 0,
                length: u32::try_from(payload.len()).unwrap(),
                reserved: 0,
            },
            payload,
        }
    }
    fn client(replies: Vec<Message>) -> Client<WireFixture> {
        let mut client = Client::new(WireFixture {
            replies: replies.into(),
            sent: 0,
            closed: false,
        });
        client.ready = true;
        client
    }
    #[test]
    fn sequence_exhaustion_closes_before_sending() {
        // Given the final safe wire sequence has already been used.
        let mut client = client(vec![]);
        client.sequence = 0xffff_fffe;
        // When a new frame is requested, then no sequence can wrap and reuse an identity.
        assert!(client
            .infer(
                42,
                &vec![0; contract::WARPED_BYTES],
                &[0.0; 12],
                Deadline::after(Duration::from_millis(50)).unwrap(),
                false
            )
            .is_err());
        assert!(client.dead());
        assert_eq!(client.transport.sent, 0);
    }
    #[test]
    fn reset_explicitly_allows_frame_restart_and_stale_sequence_is_discarded() {
        // Given an earlier frame and an unrelated old reply ahead of this result.
        let values = vec![0.25; contract::OUTPUT_FLOATS];
        let mut client = client(vec![reply(99, 42, 0, &values), reply(1, 42, 0, &values)]);
        client.last_frame = Some(100);
        // When a reset is explicit, then only the new request's sequence can supply output.
        assert_eq!(
            client
                .infer(
                    42,
                    &vec![0; contract::WARPED_BYTES],
                    &[0.0; 12],
                    Deadline::after(Duration::from_millis(50)).unwrap(),
                    true
                )
                .unwrap(),
            values
        );
        assert_eq!(client.last_frame, Some(42));
    }
    #[test]
    fn nonfinite_input_is_rejected_before_usb_send() {
        // Given a nonfinite scalar that otherwise has valid dimensions.
        let mut client = client(vec![]);
        let mut packed = [0.0; 12];
        packed[9] = f32::NAN;
        // When inference crosses the wire boundary, then the session dies without transmitting it.
        assert!(client
            .infer(
                42,
                &vec![0; contract::WARPED_BYTES],
                &packed,
                Deadline::after(Duration::from_millis(50)).unwrap(),
                true
            )
            .is_err());
        assert!(client.dead());
        assert_eq!(client.transport.sent, 0);
    }
    #[test]
    fn invalid_outputs_close_without_advancing_last_frame() {
        for (frame, status, count, value) in [
            (41, 0, contract::OUTPUT_FLOATS, 0.0),
            (42, 4, contract::OUTPUT_FLOATS, 0.0),
            (42, 0, 10, 0.0),
            (42, 0, contract::OUTPUT_FLOATS, f32::INFINITY),
        ] {
            // Given a mismatched, failed, truncated, or nonfinite peer response.
            let mut client = client(vec![reply(1, frame, status, &vec![value; count])]);
            // When this frame completes, then none of those responses gains a valid frame identity.
            assert!(client
                .infer(
                    42,
                    &vec![0; contract::WARPED_BYTES],
                    &[0.0; 12],
                    Deadline::after(Duration::from_millis(50)).unwrap(),
                    true
                )
                .is_err());
            assert!(client.dead());
            assert_eq!(client.last_frame, None);
        }
    }
    struct AppWire {
        version: wire::Version,
        replies: VecDeque<Message>,
        sent: Vec<Vec<u8>>,
        closed: bool,
    }
    impl Transport for AppWire {
        fn version(&self) -> wire::Version {
            self.version
        }
        fn send(&mut self, bytes: &[u8], deadline: Deadline) -> Result<(), Error> {
            let kind = Header::decode_version(bytes[..32].try_into().unwrap(), self.version)?.kind;
            if kind == crate::aux::MSG_REQ {
                assert!(deadline.remaining()? > Duration::from_millis(150));
            }
            self.sent.push(bytes.to_vec());
            Ok(())
        }
        fn receive(&mut self, _: Deadline) -> Result<Message, Error> {
            self.replies.pop_front().ok_or(Error::Closed)
        }
        fn close(&mut self) {
            self.closed = true;
        }
    }
    #[test]
    fn v3_preserves_outputs_on_both_sides_of_the_omitted_state() -> Result<(), Error> {
        use crate::session_contract::SessionContract;

        let session = SessionContract::parse(contract::contract()?, wire::Version::V3)?;
        let [start, stop] = session.spec.range("hidden_state")?;
        let count = session.spec.output_count()?;
        let mut values = vec![0.; count - (stop - start)];
        values[start - 1] = -1.25;
        values[start] = 0.5;
        *values.last_mut().unwrap() = 3.25;
        let mut client = Client::new(AppWire {
            version: wire::Version::V3,
            replies: vec![reply(1, 42, 0, &values)].into(),
            sent: Vec::new(),
            closed: false,
        });
        client.session = Some(session);
        client.ready = true;
        let camera = vec![0; contract::WARPED_BYTES];
        let deadline = Deadline::after(Duration::from_secs(1))?;
        let output = client.infer(42, &camera, &[0.; 12], deadline, true)?;
        assert_eq!(output.len(), count);
        assert_eq!(output[..start], values[..start]);
        assert!(output[start..stop].iter().all(|&v| v == 0.));
        assert_eq!(output[stop..], values[start..]);
        let flags = wire::word(&client.transport.sent[0], wire::HEADER_SIZE + 4);
        assert_eq!(flags & 4, 0);
        Ok(())
    }
    fn json_reply(kind: u16, sequence: u32, value: Value) -> Message {
        let payload = serde_json::to_vec(&value).unwrap();
        Message {
            header: Header {
                kind,
                sequence,
                flags: 0,
                length: payload.len() as u32,
                reserved: 0,
            },
            payload,
        }
    }

    fn t6w5_ccnc_client() -> (Client<AppWire>, usize, usize) {
        let spec = crate::jetson_pick::t6w5_spec().unwrap();
        let count = spec.output_count().unwrap();
        let session = crate::session_contract::SessionContract::parse(
            serde_json::to_value(spec).unwrap(),
            wire::Version::V3,
        )
        .unwrap();
        let inputs = session.packed_count();
        let mut client = Client::new(AppWire {
            version: wire::Version::V3,
            replies: VecDeque::new(),
            sent: Vec::new(),
            closed: false,
        });
        client.session = Some(session);
        client.ready = true;
        client.set_aux(std::sync::Arc::new(crate::aux::Hub::default()));
        client.aux_live = true;
        (client, inputs, count)
    }

    fn ccnc_message(kind: u16, seq: u32, job: u64, tensor: &[u8]) -> Message {
        let mut message = json_reply(kind, seq, Value::Null);
        message.payload = crate::aux::encode(&json!({"id":job,"ok":true}), &[tensor]).unwrap();
        message.header.length = message.payload.len() as u32;
        message
    }

    #[test]
    fn jetson_camera_write_matches_the_contiguous_v2_and_v3_wire() -> Result<(), Error> {
        let (mut client, _, _) = t6w5_ccnc_client();
        let camera = vec![137; contract::WARPED_BYTES];
        for version in [wire::Version::V2, wire::Version::V3] {
            client.transport.version = version;
            for n in [48, 48 + 65536 + 12] {
                let tail = vec![91; n];
                for direct in [false, true] {
                    client.jetson_peer = direct;
                    client.sequence = 0;
                    client.send_inference(
                        8 + camera.len() + n,
                        6373,
                        9,
                        &camera,
                        Deadline::after(Duration::from_secs(1))?,
                        &mut FrameTrace::new(6373),
                        |out| out.extend_from_slice(&tail),
                    )?;
                    let staged = client.infer_tx.len();
                    assert_eq!(
                        staged + if direct { camera.len() } else { 0 },
                        client.transport.sent.last().unwrap().len()
                    );
                }
                assert_eq!(client.transport.sent[0], client.transport.sent[1]);
                client.transport.sent.clear();
            }
        }
        assert!(client.sideband_allowed(Duration::from_micros(3195)));
        assert!(!client.sideband_allowed(Duration::from_micros(120809)));
        Ok(())
    }

    #[test]
    fn jetson_tight_slot_keeps_the_tensor_queued_for_the_next_frame() -> Result<(), Error> {
        let (mut client, _, _) = t6w5_ccnc_client();
        client.jetson_peer = true;
        let mut trace = FrameTrace::new(28177);
        let payload = ccnc_message(crate::aux::MSG_REQ, 0, 17, &vec![42; 196608]).payload;
        client
            .aux
            .as_ref()
            .unwrap()
            .queue_test_job(17, payload.clone());
        client.pump_aux(Some(Deadline::after(Duration::from_millis(9))?), &mut trace)?;
        assert!(client.transport.sent.is_empty());
        assert_eq!(client.sequence, 0);
        client.pump_aux(Some(Deadline::after(Duration::from_secs(1))?), &mut trace)?;
        assert_eq!(client.aux_schedule.in_flight(), Some(17));
        assert_eq!(&client.transport.sent[0][32..32 + payload.len()], &payload);
        Ok(())
    }

    #[test]
    fn t6w5_primary_keeps_precedence_over_queued_and_in_flight_ccnc_work() -> Result<(), Error> {
        use crate::aux::{MSG_REQ, MSG_RESP};

        let (mut client, inputs, outputs) = t6w5_ccnc_client();
        assert_eq!(
            client.session_contract().spec.sha256,
            crate::jetson_pick::T6W5_SHA
        );
        let image = vec![0; contract::WARPED_BYTES];
        let controls = vec![0.; inputs];
        let values = vec![0.; outputs];
        let mut trace = FrameTrace::new(12860);
        let deadline = || Deadline::after(Duration::from_millis(50)).map(Some);

        client
            .aux
            .as_ref()
            .unwrap()
            .queue_test_job(17, ccnc_message(MSG_REQ, 0, 17, &[]).payload);
        client
            .transport
            .replies
            .push_back(reply(1, 12860, 0, &values));
        assert_eq!(
            client.infer(12860, &image, &controls, deadline()?.unwrap(), true)?,
            values
        );
        client.after_primary(None, &mut trace)?;
        assert_eq!(
            client.transport.sent.len(),
            1,
            "no auxiliary slot after a late primary"
        );
        client.after_primary(deadline()?, &mut trace)?;
        assert_eq!(client.aux_schedule.in_flight(), Some(17));

        client
            .aux
            .as_ref()
            .unwrap()
            .queue_test_job(18, ccnc_message(MSG_REQ, 0, 18, &[]).payload);
        client.after_primary(deadline()?, &mut trace)?;
        assert_eq!(
            client.transport.sent.len(),
            2,
            "CCNC cannot put a second job on the wire"
        );

        let bulk = vec![0; 32 * 1024];
        client.transport.replies.extend([
            ccnc_message(MSG_RESP, 2, 999, &bulk),
            ccnc_message(MSG_RESP, 2, 17, &bulk),
            reply(3, 12861, 0, &values),
        ]);
        let mut trace = FrameTrace::new(12861);
        let result = client.infer_traced(
            12861,
            &image,
            &controls,
            deadline()?.unwrap(),
            false,
            &mut trace,
        )?;
        assert_eq!(result, values);
        assert_eq!(trace.wire_seq, Some(3));
        assert_eq!(trace.aux_in_flight, Some(17));
        assert_eq!(trace.aux_messages, 2);
        assert!(trace.aux_bytes > 2 * bulk.len());
        assert_eq!(
            trace.aux_dispatch_us, 0,
            "the primary path left bulk CCNC data queued"
        );
        assert!(client.aux_schedule.deferred.is_some());
        client.after_primary(deadline()?, &mut trace)?;
        assert_eq!(client.aux_schedule.in_flight(), Some(18));

        let kinds: Vec<_> = client
            .transport
            .sent
            .iter()
            .map(|bytes| {
                Header::decode_version(bytes[..32].try_into().unwrap(), wire::Version::V3)
                    .unwrap()
                    .kind
            })
            .collect();
        assert_eq!(kinds, [8, MSG_REQ, 8, MSG_REQ]);
        Ok(())
    }

    #[test]
    fn ccnc_replies_never_substitute_for_missing_t6w5_and_close_discards_aux_work(
    ) -> Result<(), Error> {
        use crate::aux::{MSG_REQ, MSG_RESP};

        let (mut client, inputs, _) = t6w5_ccnc_client();
        let mut trace = FrameTrace::new(12861);
        client.aux_schedule.issued(
            MSG_REQ,
            &ccnc_message(MSG_REQ, 0, 17, &[]).payload,
            crate::now_ns(),
        );
        client
            .transport
            .replies
            .push_back(ccnc_message(MSG_RESP, 0, 17, &vec![0; 32 * 1024]));
        let result = client.infer_traced(
            12861,
            &vec![0; contract::WARPED_BYTES],
            &vec![0.; inputs],
            Deadline::after(Duration::from_millis(150))?,
            false,
            &mut trace,
        );
        assert!(matches!(result, Err(Error::Closed)));
        assert!(client.transport.closed);
        assert_eq!(trace.wire_seq, Some(1));
        assert_eq!(trace.aux_messages, 1);
        assert_eq!(trace.aux_in_flight, Some(17));
        assert!(client.aux_schedule.deferred.is_none());
        assert!(client.aux_schedule.in_flight().is_none());
        Ok(())
    }
    fn app_wire(spec: &Value, version: u16) -> AppWire {
        let hello = json!({"protocol":version,"backend":"ort","device":"coreml-Apple M4","runtime_version":"1.22.0","loaded":spec["sha256"],"telemetry":{"device_model":"Mac","android_api":"none","backend_requested":"coreml","app_version":"test"}});
        let mut transport = AppWire {
            version: wire::Version::V3,
            replies: vec![
                json_reply(2, 1, hello.clone()),
                json_reply(13, 2, json!({"loaded":spec["sha256"]})),
                json_reply(
                    4,
                    3,
                    json!({"state":"ready","sha256":spec["sha256"],"spec":spec}),
                ),
            ]
            .into(),
            sent: Vec::new(),
            closed: false,
        };
        let parsed =
            crate::model_spec::ModelSpec::parse(&serde_json::to_vec(spec).unwrap()).unwrap();
        for frame in 0..10 {
            transport.replies.push_back(reply(
                4 + frame,
                frame,
                0,
                &vec![0.; parsed.output_count().unwrap()],
            ));
        }
        transport.replies.push_back(json_reply(2, 14, hello));
        transport
    }
    #[test]
    fn active_v3_app_contract_controls_real_wire_and_owned_ipc() {
        let cache = tempfile::tempdir().unwrap();
        let spec: Value = serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap();
        let count = crate::model_spec::ModelSpec::parse(crate::model_spec::LEGACY_JSON.as_bytes())
            .unwrap()
            .output_count()
            .unwrap();
        let mut transport = app_wire(&spec, 3);
        let mut output = reply(15, 7, 0, &vec![0.; count]);
        output
            .payload
            .extend(serde_json::to_vec(&json!({"loaded":spec["sha256"]})).unwrap());
        output.header.length = output.payload.len() as u32;
        transport.replies.push_back(output);
        let mut client = Client::app(transport, cache.path().to_owned());
        let identity = client.connect().unwrap();
        assert!(!client.jetson_peer());
        client.release_app_request().unwrap();
        assert_eq!(identity["artifact_sha256"], spec["sha256"]);
        assert_eq!(client.session_contract().packed_count(), 12);
        let hellos: Vec<Value> = client
            .transport
            .sent
            .iter()
            .filter_map(|bytes| {
                let header =
                    Header::decode_version(bytes[..32].try_into().unwrap(), wire::Version::V3)
                        .unwrap();
                if header.kind == 1 {
                    Some(serde_json::from_slice(&bytes[32..32 + header.length as usize]).unwrap())
                } else {
                    None
                }
            })
            .collect();
        assert_eq!(hellos.len(), 2);
        assert_eq!(hellos[0]["client"]["nonce"], hellos[1]["client"]["nonce"]);
        let camera = vec![0xab; contract::WARPED_BYTES];
        let mut packed = [0.; 12];
        packed[3] = 1.;
        packed[11] = -0.25;
        let deadline = Deadline::after(Duration::from_millis(50)).unwrap();
        let output = client.infer(7, &camera, &packed, deadline, true).unwrap();
        assert_eq!(output.len(), count);
        let bytes = &client.transport.sent[14];
        let header =
            Header::decode_version(bytes[..32].try_into().unwrap(), wire::Version::V3).unwrap();
        assert_eq!(header.kind, 8);
        assert_eq!(wire::word(bytes, 36), 7);
        assert_eq!(header.length as usize, 8 + contract::WARPED_BYTES + 12 * 4);
        let start = wire::HEADER_SIZE + 8;
        let end = start + camera.len();
        assert_eq!(&bytes[start..end], camera.as_slice());
        for (i, value) in packed.iter().enumerate() {
            assert_eq!(wire::word(bytes, end + i * 4), value.to_bits());
        }
        assert_eq!(
            crate::selection::approved(cache.path())
                .unwrap()
                .unwrap()
                .sha256,
            identity["artifact_sha256"]
        );
    }
    #[test]
    fn dynamic_app_session_crosses_real_owner_proxy_socket() {
        let cache = tempfile::tempdir().unwrap();
        let spec: Value = serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap();
        let parsed =
            crate::model_spec::ModelSpec::parse(crate::model_spec::LEGACY_JSON.as_bytes()).unwrap();
        let mut transport = app_wire(&spec, 3);
        transport.replies.pop_back();
        transport
            .replies
            .push_back(reply(14, 9, 0, &vec![0.; parsed.output_count().unwrap()]));
        let client = Client::app(transport, cache.path().to_owned());
        let directory = tempfile::tempdir().unwrap();
        let path = directory.path().join("owner.sock");
        let mut server = crate::owner::Server::spawn(client, &path).unwrap();
        let until = std::time::Instant::now() + Duration::from_secs(2);
        while !server.ready.load(std::sync::atomic::Ordering::Acquire) {
            assert!(
                std::time::Instant::now() < until,
                "{}",
                server.error.lock().unwrap()
            );
            std::thread::sleep(Duration::from_millis(1));
        }
        let mut proxy = crate::rpc::ProxyClient::connect(&path).unwrap();
        assert_eq!(proxy.session.spec, parsed);
        assert_eq!(proxy.session.version, wire::Version::V3);
        assert_eq!(
            proxy
                .infer(
                    9,
                    &vec![0; contract::WARPED_BYTES],
                    &[0.; 12],
                    Deadline::after(Duration::from_millis(50)).unwrap(),
                    true
                )
                .unwrap()
                .len(),
            parsed.output_count().unwrap()
        );
        proxy.close();
        server.stop(Duration::from_secs(2)).unwrap();
    }
    #[test]
    fn idle_state_updates_fresh_health_and_closes_on_app_unload() {
        let cache = tempfile::tempdir().unwrap();
        let spec: Value = serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap();
        let mut transport = app_wire(&spec, 3);
        transport.replies.push_back(json_reply(13, 15, json!({"loaded":spec["sha256"],"carrot_health":{"age_s":0.,"severity":"ok","temp_c":42.,"addresses":[{"address":"192.168.60.2"}]}})));
        transport
            .replies
            .push_back(json_reply(13, 16, json!({"loaded":null})));
        let mut client = Client::app(transport, cache.path().to_owned());
        client.connect().unwrap();
        client.release_app_request().unwrap();
        client.idle_at = 0;
        client.idle().unwrap();
        let snapshot = client.status.lock().unwrap().clone();
        assert_eq!(snapshot["telemetry"]["carrot_health"]["temp_c"], 42.);
        assert_eq!(snapshot["peer"]["device"], "coreml-Apple M4");
        assert!(snapshot["telemetry_updated"].as_f64().unwrap() > 0.);
        client.idle_at = 0;
        assert!(client.idle().is_err());
        assert!(client.transport.closed);
    }
    #[test]
    fn physical_hello_rejection_closes_before_engine_or_approval() {
        let cache = tempfile::tempdir().unwrap();
        let spec: Value = serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap();
        let mut client = Client::app(app_wire(&spec, 3), cache.path().to_owned());
        client.set_hello_check(|_| Err(Error::Contract("unsupported physical cable")));
        assert!(client.connect().is_err());
        assert!(client.transport.closed);
        assert_eq!(client.transport.sent.len(), 1);
        assert!(client
            .hello_complete
            .load(std::sync::atomic::Ordering::Acquire));
        assert!(crate::selection::approved(cache.path()).unwrap().is_none());
    }
    #[test]
    fn v3_hello_mismatch_closes_before_protocol_can_change() {
        let cache = tempfile::tempdir().unwrap();
        let spec: Value = serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap();
        let mut client = Client::app(app_wire(&spec, 2), cache.path().to_owned());
        assert!(client.connect().is_err());
        assert!(client.transport.closed);
        assert!(!client
            .hello_complete
            .load(std::sync::atomic::Ordering::Acquire));
    }
    #[test]
    fn app_current_pick_is_checked_before_engine_and_known_model_keeps_exact_contract() {
        let cache = tempfile::tempdir().unwrap();
        let spec: Value = serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap();
        let mut transport = app_wire(&spec, 3);
        transport.replies[1] = json_reply(13, 2, json!({"loaded":"b".repeat(64)}));
        let mut client = Client::app(transport, cache.path().to_owned());
        assert!(client.connect().is_err());
        assert_eq!(client.transport.sent.len(), 2);
        assert!(crate::selection::approved(cache.path()).unwrap().is_none());
        let mut changed = spec;
        changed["checkpoint"] = json!("different-checkpoint");
        let mut transport = app_wire(
            &serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap(),
            3,
        );
        transport.replies[2] = json_reply(
            4,
            3,
            json!({"state":"ready","sha256":changed["sha256"],"spec":changed}),
        );
        let mut client = Client::app(transport, cache.path().to_owned());
        assert!(client.connect().is_err());
        assert_eq!(client.transport.sent.len(), 3);
        assert!(crate::selection::approved(cache.path()).unwrap().is_none());
    }
    #[test]
    fn orin_override_requests_the_verified_model_only_while_parked() {
        for parked in [true, false] {
            let cache = tempfile::tempdir().unwrap();
            crate::jetson_pick::save(cache.path(), "n16-kr-v8").unwrap();
            let hello = json!({"protocol":3,"backend":"trt","device":"NVIDIA Orin",
                "carrot_host":"jetson","loaded":null});
            let wire = AppWire {
                version: wire::Version::V3,
                replies: [json_reply(2, 1, hello)].into(),
                sent: vec![],
                closed: false,
            };
            let mut client = Client::app(wire, cache.path().to_owned());
            client.app.as_mut().unwrap().parked = std::sync::Arc::new(move || parked);
            assert!(client.connect().is_err()); // Fixture ends before the engine responds.
            assert_eq!(client.transport.sent.len(), if parked { 2 } else { 1 });
            if parked {
                let packet = &client.transport.sent[1];
                let h = Header::decode_version(packet[..32].try_into().unwrap(), wire::Version::V3)
                    .unwrap();
                let request: Value =
                    serde_json::from_slice(&packet[32..32 + h.length as usize]).unwrap();
                assert_eq!(request["sha256"], crate::jetson_pick::KR_V8_SHA);
                assert_eq!(request["nbytes"], 814591107);
            }
        }
    }
    #[test]
    fn orin_v2_ready_sends_compact_map_before_navigation() {
        let cache = tempfile::tempdir().unwrap();
        crate::jetson_pick::save(cache.path(), "n16-kr-v8").unwrap();
        let spec = crate::jetson_pick::resolve(cache.path())
            .unwrap()
            .unwrap()
            .spec;
        let sha = &spec.sha256;
        let hello = json!({
            "protocol": 2, "backend": "trt", "device": "NVIDIA Orin",
            "carrot_host": "jetson", "loaded": sha, "stateful_v2": true,
            "carrot_nav_u8_v1": true,
        });
        let output = vec![0.; spec.output_count().unwrap()];
        let mut wire = AppWire {
            version: wire::Version::V2,
            replies: [
                json_reply(2, 1, hello),
                json_reply(4, 2, json!({"state":"ready","sha256":sha,"spec":spec})),
            ]
            .into(),
            sent: vec![],
            closed: false,
        };
        for frame in 0..=10 {
            wire.replies.push_back(reply(3 + frame, frame, 0, &output));
        }
        let mut client = Client::app(wire, cache.path().to_owned());
        client.connect().unwrap();
        let mut packed = vec![0.0_f32; client.session_contract().packed_count()];
        packed[11] = 2.0;
        packed[12] = 3.0;
        client
            .infer(
                10,
                &vec![0; contract::WARPED_BYTES],
                &packed,
                Deadline::after(Duration::from_secs(1)).unwrap(),
                true,
            )
            .unwrap();
        let packet = client.transport.sent.last().unwrap();
        let header =
            Header::decode_version(packet[..32].try_into().unwrap(), wire::Version::V2).unwrap();
        let payload = &packet[32..32 + header.length as usize];
        assert_eq!(wire::word(payload, 4) & NAV_MAP_FLAG, NAV_MAP_FLAG);
        let controls = 8 + contract::WARPED_BYTES;
        let image = controls + 12 * 4;
        let navigation = image + openpilot_mapsd::output::MAP_BYTES;
        assert_eq!(payload.len(), navigation + 47 * 4);
        assert_eq!(&payload[image - 4..image], &2.0_f32.to_le_bytes());
        assert_eq!(&payload[navigation..navigation + 4], &3.0_f32.to_le_bytes());
    }
    #[test]
    fn orin_t6w5_requires_the_prepared_contract_and_keeps_v8_as_fallback() {
        use crate::jetson_pick::T6W5_SHA;

        verify_orin_model(false, T6W5_SHA, "orin_t6w5_error");
    }

    #[test]
    fn orin_springbok_requires_the_prepared_contract_and_keeps_v8_as_fallback() {
        verify_orin_model(
            true,
            crate::jetson_pick::SPRINGBOK_SHA,
            "orin_springbok_error",
        );
    }

    fn verify_orin_model(springbok: bool, sha: &str, error_field: &str) {
        use crate::jetson_pick::{self, KR_V8_SHA};
        for (version, failure) in [
            (wire::Version::V2, None),
            (wire::Version::V3, None),
            (wire::Version::V2, Some("orin_engine_rejected")),
            (wire::Version::V2, Some("orin_engine_error")),
        ] {
            let cache = tempfile::tempdir().unwrap();
            jetson_pick::save(cache.path(), "n16-kr-v8").unwrap();
            let incumbent = jetson_pick::resolve(cache.path()).unwrap().unwrap().spec;
            let link = json!({"state":"ready", "transport":"usb","orin_t6w5_cached":true,"orin_springbok_cached":true});
            let candidate = if springbok {
                jetson_pick::save_springbok(cache.path(), &link, true).unwrap();
                jetson_pick::springbok_spec().unwrap()
            } else {
                jetson_pick::save_t6w5(cache.path(), &link).unwrap();
                jetson_pick::t6w5_spec().unwrap()
            };
            let mut ready_spec = candidate.clone();
            if failure == Some("orin_engine_rejected") {
                ready_spec
                    .output_slices
                    .remove(if springbok { "pad" } else { "noo_aux" });
            }
            let hello = json!({"protocol":version as u16, "backend":"trt", "device":"NVIDIA Orin",
                "carrot_host":"jetson", "loaded":KR_V8_SHA, "stateful_v2":true,
                "carrot_nav_u8_v1":(!springbok || failure.is_some()), "cached_models":[KR_V8_SHA,sha,jetson_pick::LS2_SHA],
                "carrot_n16_driving_output_v1":{"count":2066,"full_count":18580}});
            let engine_reply = if failure == Some("orin_engine_error") {
                json_reply(14, 0, json!({"error":"load failed"}))
            } else {
                json_reply(
                    4,
                    0,
                    json!({"state":"ready", "sha256":sha, "spec":ready_spec}),
                )
            };
            let mut replies = VecDeque::from([
                json_reply(2, 1, hello),
                json_reply(4, 2, json!({"state":"building", "sha256":sha})),
                engine_reply,
            ]);
            let (spec, start_seq) = if failure.is_none() {
                (&candidate, 3)
            } else {
                replies.push_back(json_reply(
                    4,
                    3,
                    json!({"state":"ready", "sha256":KR_V8_SHA,
                    "spec":incumbent}),
                ));
                (&incumbent, 4)
            };
            let mut output = vec![0.; spec.output_count().unwrap()];
            *output.last_mut().unwrap() = 0.125;
            for frame in 0..10 {
                replies.push_back(reply(start_seq + frame, frame, 0, &output));
            }
            if failure.is_none() {
                replies.push_back(reply(start_seq + 10, 10, 0, &output));
                replies.push_back(reply(start_seq + 11, 11, 0, &output[..2066]));
            }
            let wire = AppWire {
                version,
                replies,
                sent: vec![],
                closed: false,
            };
            let mut client = Client::app(wire, cache.path().to_owned());
            client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
            client.status.lock().unwrap()[error_field] = json!("orin_engine_timeout");
            let identity = client.connect().unwrap();
            assert!(client.jetson_peer());
            assert_eq!(identity["artifact_sha256"], spec.sha256);
            assert_eq!(client.status.lock().unwrap()[error_field], json!(failure));
            if failure.is_none() {
                let hello_frame = &client.transport.sent[0];
                let size = wire::word(hello_frame, 16) as usize;
                let hello: Value = serde_json::from_slice(
                    &hello_frame[wire::HEADER_SIZE..wire::HEADER_SIZE + size],
                )
                .unwrap();
                assert!(hello["client"]["carrot_n16_driving_output_v1"].is_null());
                let flags = wire::word(&client.transport.sent[2], wire::HEADER_SIZE + 4);
                assert_eq!(flags & (1 << 5), 0);
                if springbok {
                    assert_eq!(flags & NAV_MAP_FLAG, 0);
                    assert_eq!(client.session_contract().packed_count(), 12);
                    assert!(!client.session_contract().spec.navigation());
                }
                assert_eq!(flags & WANT_HIDDEN_FLAG != 0, version == wire::Version::V3);
                let warped = vec![0; contract::WARPED_BYTES];
                let packed = vec![0.; client.session_contract().packed_count()];
                let deadline = Deadline::after(Duration::from_secs(2)).unwrap();
                assert_eq!(
                    client.infer(10, &warped, &packed, deadline, false).unwrap(),
                    output
                );
                assert!(client.infer(11, &warped, &packed, deadline, false).is_err());
            }
        }
    }

    fn springbok_usb(
        cache: &std::path::Path,
        loaded: &str,
        ready: bool,
        frames: u32,
    ) -> Client<AppWire> {
        use crate::jetson_pick::{self, SPRINGBOK_SHA, T6W5_SHA};
        let hello = json!({"protocol":2, "backend":"trt", "device":"Orin-sm87",
             "carrot_host":"jetson","stateful_v2":true, "loaded":loaded,
             "carrot_nav_u8_v1":true,"cached_models":[SPRINGBOK_SHA,T6W5_SHA,jetson_pick::LS2_SHA]});
        let spec = jetson_pick::springbok_spec().unwrap();
        let response = if ready {
            json_reply(
                4,
                2,
                json!({"state":"ready", "sha256":SPRINGBOK_SHA, "spec":spec}),
            )
        } else {
            json_reply(14, 2, json!({"error":"rejected"}))
        };
        let mut replies = VecDeque::from([json_reply(2, 1, hello), response]);
        let output = vec![0.01; spec.output_count().unwrap()];
        for frame in 0..frames {
            replies.push_back(reply(3 + frame, frame, 0, &output));
        }
        let wire = AppWire {
            version: wire::Version::V2,
            replies,
            sent: vec![],
            closed: false,
        };
        Client::app(wire, cache.to_owned())
    }

    #[test]
    fn springbok_requires_complete_parked_warmup_before_road_reconnect() {
        use crate::jetson_pick::{self, SPRINGBOK_SHA, T6W5_SHA};
        let temp = tempfile::tempdir().unwrap();
        let cache = temp.path();
        let link = json!({"state":"ready","transport":"usb","orin_t6w5_cached":true,"orin_springbok_cached":true});
        jetson_pick::save_t6w5(cache, &link).unwrap();
        let t6w5 = jetson_pick::t6w5_spec().unwrap();
        crate::selection::remember(cache, &t6w5).unwrap();
        jetson_pick::save_springbok(cache, &link, true).unwrap();

        let mut cold = springbok_usb(cache, T6W5_SHA, true, 9);
        cold.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
        assert!(cold.connect().is_err());
        assert_ne!(cold.status.lock().unwrap()["state"], "ready");
        assert_eq!(crate::selection::approved(cache).unwrap().unwrap(), t6w5);
        let mut unapproved = springbok_usb(cache, SPRINGBOK_SHA, true, 10);
        unapproved.app.as_mut().unwrap().parked = std::sync::Arc::new(|| false);
        assert!(unapproved.connect().is_err());
        assert_eq!(unapproved.transport.sent.len(), 1, "HELLO only");

        // No ready status existed to change the selection. Recover without
        // requiring the user to edit files or the failed engine to come up.
        let mut recovery = springbok_usb(cache, SPRINGBOK_SHA, false, 0);
        recovery.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
        recovery.transport.replies.pop_back();
        recovery.transport.replies.push_back(json_reply(
            4,
            2,
            json!({"state":"ready","sha256":T6W5_SHA,"spec":t6w5}),
        ));
        let output = vec![0.01; t6w5.output_count().unwrap()];
        for frame in 0..10 {
            recovery
                .transport
                .replies
                .push_back(reply(3 + frame, frame, 0, &output));
        }
        assert_eq!(recovery.connect().unwrap()["artifact_sha256"], T6W5_SHA);
        assert_eq!(recovery.session_contract().packed_count(), 59);
        assert_eq!(
            recovery.status.lock().unwrap()["orin_springbok_error"],
            "orin_warmup_failed"
        );
        jetson_pick::save_t6w5(cache, &link).unwrap();
        jetson_pick::save_springbok(cache, &link, true).unwrap();

        let mut switching = springbok_usb(cache, T6W5_SHA, true, 10);
        let status = std::sync::Arc::clone(&switching.status);
        switching.app.as_mut().unwrap().parked =
            std::sync::Arc::new(move || status.lock().unwrap()["preparation"]["stage"] != "warmup");
        assert!(switching.connect().is_err());
        assert_eq!(crate::selection::approved(cache).unwrap().unwrap(), t6w5);

        for (parked, loaded) in [(true, T6W5_SHA), (false, SPRINGBOK_SHA)] {
            let mut client = springbok_usb(cache, loaded, true, 10);
            client.app.as_mut().unwrap().parked = std::sync::Arc::new(move || parked);
            assert_eq!(client.connect().unwrap()["artifact_sha256"], SPRINGBOK_SHA);
            assert_eq!(client.status.lock().unwrap()["orin_springbok_cached"], true);
            assert_eq!(
                crate::selection::approved(cache).unwrap().unwrap().sha256,
                SPRINGBOK_SHA
            );
        }
        let mut rejected = springbok_usb(cache, SPRINGBOK_SHA, false, 0);
        rejected.app.as_mut().unwrap().parked = std::sync::Arc::new(|| false);
        assert!(rejected.connect().is_err());
        assert_eq!(
            rejected.transport.sent.len(),
            2,
            "no engine switch after a moving rejection"
        );
        assert_eq!(jetson_pick::read(cache).unwrap(), jetson_pick::SPRINGBOK_ID);
    }

    #[test]
    fn springbok_default_rechecks_park_after_rejection_and_only_resumes_approved_cinque() {
        use crate::jetson_pick::{self, SPRINGBOK_SHA};
        use std::sync::{
            atomic::{AtomicUsize, Ordering},
            Arc,
        };
        let cache = tempfile::tempdir().unwrap();
        let link = json!({"state":"ready","transport":"usb","orin_springbok_cached":true});
        jetson_pick::save_springbok(cache.path(), &link, true).unwrap();
        let legacy =
            crate::model_spec::ModelSpec::parse(crate::model_spec::LEGACY_JSON.as_bytes()).unwrap();
        for parked_checks in [2, 3] {
            let mut leaving = springbok_usb(cache.path(), &legacy.sha256, false, 0);
            let calls = AtomicUsize::new(0);
            leaving.app.as_mut().unwrap().parked =
                Arc::new(move || calls.fetch_add(1, Ordering::Relaxed) < parked_checks);
            assert!(leaving.connect().is_err());
            assert_eq!(
                leaving.transport.sent.len(),
                2,
                "no fallback load after shifting out of park"
            );
        }
        let mut unapproved = springbok_usb(cache.path(), &legacy.sha256, false, 0);
        unapproved.app.as_mut().unwrap().parked = Arc::new(|| false);
        assert!(unapproved.connect().is_err());
        assert_eq!(unapproved.transport.sent.len(), 1);
        crate::selection::remember(cache.path(), &legacy).unwrap();
        let mut approved = springbok_usb(cache.path(), &legacy.sha256, false, 0);
        approved.app.as_mut().unwrap().parked = Arc::new(|| false);
        approved.transport.replies.pop_back();
        approved.transport.replies.push_back(json_reply(
            4,
            2,
            json!({"state":"ready","sha256":legacy.sha256,"spec":legacy}),
        ));
        let output = vec![0.01; legacy.output_count().unwrap()];
        for frame in 0..10 {
            approved
                .transport
                .replies
                .push_back(reply(3 + frame, frame, 0, &output));
        }
        assert_eq!(
            approved.connect().unwrap()["artifact_sha256"],
            legacy.sha256
        );
        assert_ne!(legacy.sha256, SPRINGBOK_SHA);
    }

    #[test]
    fn springbok_reject_restores_the_verified_t6w5_before_v8() {
        use crate::jetson_pick::{self, KR_V8_SHA, SPRINGBOK_SHA, T6W5_SHA};
        let cache = tempfile::tempdir().unwrap();
        let link = json!({"state":"ready","transport":"usb","orin_t6w5_cached":true,"orin_springbok_cached":true});
        jetson_pick::save(cache.path(), "n16-kr-v8").unwrap();
        jetson_pick::save_t6w5(cache.path(), &link).unwrap();
        jetson_pick::save_springbok(cache.path(), &link, true).unwrap();
        let hello = json!({"protocol":2,"backend":"trt","device":"NVIDIA Orin",
            "carrot_host":"jetson","loaded":T6W5_SHA,"stateful_v2":true,
            "carrot_nav_u8_v1":true,"cached_models":[SPRINGBOK_SHA,T6W5_SHA,KR_V8_SHA,jetson_pick::LS2_SHA]});
        let spec = jetson_pick::t6w5_spec().unwrap();
        let output = vec![0.01; spec.output_count().unwrap()];
        let mut replies = VecDeque::from([
            json_reply(2, 1, hello),
            json_reply(14, 2, json!({"error":"load failed"})),
            json_reply(4, 3, json!({"state":"ready","sha256":T6W5_SHA,"spec":spec})),
        ]);
        for frame in 0..10 {
            replies.push_back(reply(4 + frame, frame, 0, &output));
        }
        let wire = AppWire {
            version: wire::Version::V2,
            replies,
            sent: vec![],
            closed: false,
        };
        let mut client = Client::app(wire, cache.path().to_owned());
        client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
        let identity = client.connect().unwrap();
        assert_eq!(identity["artifact_sha256"], T6W5_SHA);
        assert_eq!(client.session_contract().packed_count(), 59);
        assert_eq!(
            client.status.lock().unwrap()["orin_springbok_error"],
            "orin_engine_error"
        );
        assert_eq!(
            jetson_pick::resolve(cache.path())
                .unwrap()
                .unwrap()
                .spec
                .sha256,
            KR_V8_SHA
        );
        assert_eq!(
            jetson_pick::read(cache.path()).unwrap(),
            jetson_pick::SPRINGBOK_ID
        );
    }

    #[test]
    fn an_orin_engine_timeout_is_retryable_and_not_a_contract_rejection() {
        use crate::jetson_pick::{self, T6W5_SHA};
        let cache = tempfile::tempdir().unwrap();
        jetson_pick::save_t6w5(
            cache.path(),
            &json!({
                "state":"ready", "transport":"usb", "orin_t6w5_cached":true,
            }),
        )
        .unwrap();
        let hello = json!({"protocol":2, "backend":"trt", "device":"NVIDIA Orin",
            "carrot_host":"jetson", "stateful_v2":true,"carrot_nav_u8_v1":true,"cached_models":[T6W5_SHA]});
        let pick = jetson_pick::choices(cache.path(), &hello, true)
            .unwrap()
            .t6w5
            .unwrap();
        let wire = AppWire {
            version: wire::Version::V2,
            replies: VecDeque::new(),
            sent: vec![],
            closed: false,
        };
        let mut client = Client::app(wire, cache.path().to_owned());
        assert!(matches!(
            client
                .prepare_orin(&pick, Deadline::after(Duration::ZERO).unwrap())
                .unwrap(),
            OrinEngine::Unavailable("orin_engine_timeout")
        ));
    }

    #[test]
    fn an_app_cannot_request_t6w5_as_its_own_model() {
        let cache = tempfile::tempdir().unwrap();
        let spec = serde_json::to_value(crate::jetson_pick::t6w5_spec().unwrap()).unwrap();
        let mut client = Client::app(app_wire(&spec, 3), cache.path().to_owned());
        assert!(client.connect().is_err());
        assert_eq!(client.transport.sent.len(), 1);
    }

    #[test]
    fn an_app_cannot_request_springbok_as_its_own_model() {
        let cache = tempfile::tempdir().unwrap();
        let spec = serde_json::to_value(crate::jetson_pick::springbok_spec().unwrap()).unwrap();
        let mut client = Client::app(app_wire(&spec, 3), cache.path().to_owned());
        assert!(client.connect().is_err());
        assert_eq!(client.transport.sent.len(), 1);
    }

    #[test]
    fn comma_pick_that_wins_is_requested_downloaded_and_uploaded() {
        let cache = tempfile::tempdir().unwrap();
        let data = b"carrot-n16-onnx-fixture";
        let mut spec =
            crate::model_spec::ModelSpec::parse(include_bytes!("../data/n16.json")).unwrap();
        {
            use sha2::Digest;
            spec.sha256 = format!("{:x}", sha2::Sha256::digest(data));
        }
        spec.nbytes = data.len() as u64;
        // A verified copy is cached already, so no network is touched.
        std::fs::write(cache.path().join(format!("{}.onnx", spec.sha256)), data).unwrap();
        let pick = crate::app_pick::AppPick {
            model: "n16".into(),
            name: "N16 Nav".into(),
            url: "https://invalid.example/big_driving_supercombo.onnx".into(),
            at: 1_700_000_000.,
            spec: spec.clone(),
        };
        crate::app_pick::write(cache.path(), &pick).unwrap();
        let legacy: Value = serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap();
        // The App runs Cinque v2 and answers with our pick as the newer one.
        let hello = json!({"protocol":3,"backend":"ort","device":"coreml-Apple M4","runtime_version":"1.22.0","loaded":legacy["sha256"],"pick":{"sha256":spec.sha256,"by":"comma"},"telemetry":{"device_model":"Mac","android_api":"none","backend_requested":"coreml","app_version":"test"}});
        let wire_spec = serde_json::to_value(&spec).unwrap();
        let mut replies: VecDeque<Message> = vec![
            json_reply(2, 1, hello),
            json_reply(4, 2, json!({"state":"need_upload","sha256":spec.sha256})),
            json_reply(
                4,
                3,
                json!({"state":"need_upload","sha256":spec.sha256,"chunk":8}),
            ),
            // chunks go out as 4, 5, 6 with no answer; UPLOAD_DONE is 7
            json_reply(
                4,
                7,
                json!({"state":"ready","sha256":spec.sha256,"spec":wire_spec}),
            ),
        ]
        .into();
        let mut count = spec.output_count().unwrap();
        if spec.stateful() {
            let [start, end] = spec.range("hidden_state").unwrap();
            count -= end - start;
        }
        for frame in 0..10 {
            replies.push_back(reply(8 + frame, frame, 0, &vec![0.; count]));
        }
        let mut client = Client::app(
            AppWire {
                version: wire::Version::V3,
                replies,
                sent: Vec::new(),
                closed: false,
            },
            cache.path().to_owned(),
        );
        client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
        let identity = client.connect().unwrap();
        assert_eq!(identity["artifact_sha256"], spec.sha256);
        let sent: Vec<(Header, Vec<u8>)> = client
            .transport
            .sent
            .iter()
            .map(|bytes| {
                let header =
                    Header::decode_version(bytes[..32].try_into().unwrap(), wire::Version::V3)
                        .unwrap();
                let length = header.length as usize;
                (header, bytes[32..32 + length].to_vec())
            })
            .collect();
        let first: Value = serde_json::from_slice(&sent[0].1).unwrap();
        assert_eq!(first["client"]["pick"]["ref"], "n16");
        assert_eq!(first["client"]["pick"]["sha256"], spec.sha256);
        let request: Value = serde_json::from_slice(&sent[1].1).unwrap();
        assert_eq!(sent[1].0.kind, 3);
        assert_eq!(request["sha256"], spec.sha256);
        assert_eq!(request["nbytes"], spec.nbytes);
        let uploaded: Vec<u8> = sent
            .iter()
            .filter(|(header, _)| header.kind == 5)
            .flat_map(|(_, payload)| payload[8..].to_vec())
            .collect();
        assert_eq!(uploaded, data);
        // The App keeps its own copy now.
        assert!(!cache.path().join(format!("{}.onnx", spec.sha256)).exists());
        assert_eq!(
            crate::selection::approved(cache.path())
                .unwrap()
                .unwrap()
                .sha256,
            spec.sha256
        );
    }
    #[test]
    fn app_request_release_checks_fresh_loaded_identity() {
        let cache = tempfile::tempdir().unwrap();
        let spec: Value = serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap();
        let parsed =
            crate::model_spec::ModelSpec::parse(crate::model_spec::LEGACY_JSON.as_bytes()).unwrap();
        crate::selection::remember(cache.path(), &parsed).unwrap();
        let mut transport = app_wire(&spec, 3);
        transport
            .replies
            .push_back(json_reply(13, 15, json!({"loaded":spec["sha256"]})));
        let mut client = Client::app(transport, cache.path().to_owned());
        client.connect().unwrap();
        client.release_app_request().unwrap();
        assert!(!client.app_request_pending);
        assert_eq!(client.transport.sent.len(), 14);
        client.idle().unwrap();
        assert_eq!(client.transport.sent.len(), 14);
        client.idle_at = 0;
        client.idle().unwrap();
        assert!(!client.app_request_pending);
        assert_eq!(client.transport.sent.len(), 15);
        let mut transport = app_wire(&spec, 3);
        transport.replies.pop_back();
        transport.replies.push_back(json_reply(
            2,
            14,
            json!({"protocol":3,"loaded":"b".repeat(64)}),
        ));
        let mut client = Client::app(transport, cache.path().to_owned());
        client.connect().unwrap();
        assert!(client.app_request_pending);
        // Parked: giving the request back finds another model loaded and closes.
        client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
        client.idle_at = 0;
        assert!(client.idle().is_err());
        assert!(client.dead());
        assert_eq!(
            crate::selection::approved(cache.path()).unwrap().unwrap(),
            parsed
        );
    }
    #[test]
    fn engine_request_is_kept_while_driving_and_made_again_after_parking() {
        let cache = tempfile::tempdir().unwrap();
        let spec: Value = serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap();
        let mut transport = app_wire(&spec, 3);
        let release = transport.replies.pop_back().unwrap();
        // Driving idle: only the state poll (sequence 14).
        transport
            .replies
            .push_back(json_reply(13, 14, json!({"loaded":spec["sha256"]})));
        // Parked idle: release HELLO (15), then the state poll (16).
        transport.replies.push_back(json_reply(
            2,
            15,
            serde_json::from_slice(&release.payload).unwrap(),
        ));
        transport
            .replies
            .push_back(json_reply(13, 16, json!({"loaded":spec["sha256"]})));
        // Next modeld session: state poll (17) and the engine request (18).
        transport
            .replies
            .push_back(json_reply(13, 17, json!({"loaded":spec["sha256"]})));
        transport.replies.push_back(json_reply(
            4,
            18,
            json!({"state":"ready","sha256":spec["sha256"],"spec":spec}),
        ));
        let mut client = Client::app(transport, cache.path().to_owned());
        client.connect().unwrap();
        assert!(client.app_request_pending);
        let connected = client.transport.sent.len();

        client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| false);
        client.idle_at = 0;
        client.idle().unwrap();
        assert!(client.app_request_pending);
        assert_eq!(client.transport.sent.len(), connected + 1);
        client.session_start().unwrap();
        assert_eq!(client.transport.sent.len(), connected + 1);

        client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
        client.idle_at = 0;
        client.idle().unwrap();
        assert!(!client.app_request_pending);
        assert_eq!(client.transport.sent.len(), connected + 3);

        client.session_start().unwrap();
        assert!(client.app_request_pending);
        assert_eq!(client.transport.sent.len(), connected + 5);
        client.session_start().unwrap();
        assert_eq!(client.transport.sent.len(), connected + 5);
    }
    #[test]
    fn android_first_connection_waits_for_app_selection_and_engine_preparation() {
        let cache = tempfile::tempdir().unwrap();
        let spec: Value = serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap();
        let mut wire = app_wire(&spec, 3);
        for reply in wire.replies.iter_mut().skip(2) {
            reply.header.sequence += 1;
        }
        let mut hello: Value = serde_json::from_slice(&wire.replies[0].payload).unwrap();
        hello["device"] = json!("htp-SM8550");
        hello["telemetry"]["android_api"] = json!(35);
        *wire.replies.back_mut().unwrap() = json_reply(2, 15, hello.clone());
        hello["loaded"] = Value::Null;
        wire.replies[0] = json_reply(2, 1, hello);
        wire.replies
            .insert(2, json_reply(13, 3, json!({"loaded":spec["sha256"]})));
        wire.replies.insert(
            3,
            json_reply(4, 4, json!({"state":"loading","sha256":spec["sha256"]})),
        );
        let mut client = Client::app(wire, cache.path().to_owned());
        let identity = client.connect().unwrap();
        client.release_app_request().unwrap();
        assert_eq!(identity["artifact_sha256"], spec["sha256"]);
        assert!(!client.app_request_pending);
        assert_eq!(client.transport.sent.len(), 15);
        assert_eq!(
            crate::selection::approved(cache.path()).unwrap().unwrap(),
            client.session_contract().spec
        );
    }
    #[test]
    fn app_model_selection_onroad_validates_and_persists_new_session() {
        let cache = tempfile::tempdir().unwrap();
        let approved =
            crate::model_spec::ModelSpec::parse(crate::model_spec::LEGACY_JSON.as_bytes()).unwrap();
        crate::selection::remember(cache.path(), &approved).unwrap();
        let mut next = serde_json::to_value(&approved).unwrap();
        next["sha256"] = json!("b".repeat(64));
        let mut client = Client::app(app_wire(&next, 3), cache.path().to_owned());
        client.connect().unwrap();
        client.release_app_request().unwrap();
        assert_eq!(client.session_contract().spec.sha256, "b".repeat(64));
        assert_eq!(
            crate::selection::approved(cache.path()).unwrap().unwrap(),
            crate::model_spec::ModelSpec::parse(&serde_json::to_vec(&next).unwrap()).unwrap()
        );
    }
}
