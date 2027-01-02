//! Strict original artifact identity and frame/sequence guard around the v2 peer.
//! Wire peer ported from third_party/jetlink/client.py (MIT, Copyright (c) 2026 Zeph Leggett).
use crate::{
    contract::{self, Identity},
    owner::Backend,
    rpc,
    wire::{self, Header},
    Deadline, Error,
};
use serde_json::{json, Value};
use std::{fs::File, io::Read, time::Duration};
mod boot;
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
    fn receive(&mut self, deadline: Deadline) -> Result<Message, Error>;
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
    fn receive(&mut self, deadline: Deadline) -> Result<Message, Error> {
        (**self).receive(deadline)
    }
    fn close(&mut self) {
        (**self).close();
    }
}
type HelloCheck = Box<dyn Fn(&Value) -> Result<(), Error> + Send>;
/// INFER_REQ flag: a uint8 256x256 route map follows the packed floats
/// (the modified Jetlink app; the server keeps it until the next one).
pub const NAV_MAP_FLAG: u32 = 1 << 3;
pub struct Client<T: Transport> {
    transport: T,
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
    phase_enabled: bool,
    wifi: Option<crate::wifi::Publisher>,
    /// carrot's Jetson HUD (`crate::hud`), when the peer accepts display data.
    hud: Option<crate::hud::Hud>,
    app_request_pending: bool,
    client_nonce: Option<String>,
    /// Carrot's auxiliary vision (`crate::aux`): set when this link may carry it.
    aux: Option<std::sync::Arc<crate::aux::Hub>>,
    /// The App said `carrot_aux_v1` and the session is up: the hub is live.
    aux_live: bool,
    world: Option<crate::worldview::Link>,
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
    /// Active Jetson Orin preference key (`"default"`, `"n16-kr-v8"`, ...) for
    /// this session; changing it while parked triggers a reconnect.
    orin_key: Option<String>,
}
fn parked() -> bool {
    let read = |name: &str| std::fs::read_to_string(format!("/data/params/d/{name}"));
    read("IsOffroad").is_ok_and(|value| value.trim() == "1")
        && !read("IsOnroad").is_ok_and(|value| value.trim() == "1")
}
impl<T: Transport> Client<T> {
    /// The hidden_state range a protocol-3 stateful session leaves out of
    /// replies. carrot's client asked for the whole vector (WANT_HIDDEN)
    /// though nothing on the comma reads a stateful graph's hidden state.
    fn omitted_hidden(&self) -> Option<[usize; 2]> {
        let contract = self.session_contract();
        // Parallax reads the camera features in it.
        (contract.version == wire::Version::V3
            && contract.spec.uses_state_loop()
            && !contract.spec.parallax())
        .then(|| contract.spec.range("hidden_state").ok())
        .flatten()
    }

    /// HELLO: our identity. Never a model: the App runs the one picked in the
    /// App, and the comma's model library is the eGPU's alone. On v2 only, when
    /// the Jetson Orin preference selects a host-Parallax profile, offer its
    /// matching capability so a signed Jetson runtime negotiates the v2 wire.
    fn hello_payload(
        nonce: &str,
        parallax_offer: Option<crate::parallax_wire::Mode>,
    ) -> Result<Vec<u8>, Error> {
        let mut client = serde_json::Map::new();
        client.insert("name".into(), json!("jetlinkd-rs"));
        client.insert("nonce".into(), json!(nonce));
        client.insert(
            crate::worldview::KEY.into(),
            json!(crate::worldview::SCHEMA),
        );
        if let Some(mode) = parallax_offer {
            client.insert(
                mode.capability().into(),
                json!(crate::parallax_wire::SPEC_SHA),
            );
        }
        Ok(serde_json::to_vec(
            &json!({"client": Value::Object(client)}),
        )?)
    }

    pub fn new(transport: T) -> Self {
        Self {
            transport,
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
            phase_enabled: false,
            wifi: None,
            hud: None,
            app_request_pending: false,
            client_nonce: None,
            aux: None,
            aux_live: false,
            world: None,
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
            parked: std::sync::Arc::new(parked),
            released: false,
            orin_key: None,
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
                    compact.insert(
                        "addresses".into(),
                        Value::Array(
                            addresses
                                .iter()
                                .take(8)
                                .filter_map(|entry| {
                                    let address = entry["address"].as_str()?;
                                    let mut item = serde_json::Map::new();
                                    item.insert(
                                        "address".into(),
                                        json!(address.chars().take(80).collect::<String>()),
                                    );
                                    if let Some(iface) = entry["interface"].as_str() {
                                        item.insert(
                                            "interface".into(),
                                            json!(iface.chars().take(32).collect::<String>()),
                                        );
                                    }
                                    Some(Value::Object(item))
                                })
                                .collect(),
                        ),
                    );
                }
                let mut tel = serde_json::Map::new();
                tel.insert("carrot_health".into(), Value::Object(compact));
                if let Some(connected) = telemetry["carrot_hud_connected"].as_bool() {
                    tel.insert("carrot_hud_connected".into(), json!(connected));
                }
                value["telemetry"] = Value::Object(tel);
                value["telemetry_updated"] = json!(crate::now_ns() as f64 / 1e9);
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
            if let Some((from, to)) = self.orin_pick_changed() {
                let cache = self.app.as_ref().map(|app| app.cache.as_path());
                crate::diag::log(
                    cache,
                    format!("orin pick changed while parked: {from} -> {to}; reconnecting"),
                );
                return Err(Error::Contract("Orin model picked on the comma"));
            }
            self.release_app_request()?;
        } else if self.picked_in_park() {
            return Err(Error::Contract("Orin model picked on the comma"));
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
        Ok(())
    }
    fn orin_pick_changed(&self) -> Option<(String, String)> {
        let app = self.app.as_ref()?;
        let active = app.orin_key.as_ref()?;
        let current = crate::jetson_pick::read(&app.cache).ok()?;
        (current != *active).then(|| (active.clone(), current))
    }
    /// An Orin model picked on the comma that the Jetson does not run yet, while
    /// in P, stopped and disengaged (`crate::park`): the link rejoins for it.
    fn picked_in_park(&self) -> bool {
        let Some(app) = &self.app else {
            return false;
        };
        if !crate::park::in_park() {
            return false;
        }
        if let Some((from, to)) = self.orin_pick_changed() {
            crate::diag::log(
                Some(&app.cache),
                format!("orin pick changed in P: {from} -> {to}; reconnecting"),
            );
            return true;
        }
        false
    }
    /// Lets this link carry carrot's auxiliary vision when the App offers it.
    pub fn set_aux(&mut self, hub: std::sync::Arc<crate::aux::Hub>) {
        self.aux = Some(hub);
    }
    /// One auxiliary message, right after a driving reply (`crate::aux`).
    fn pump_aux(&mut self) -> Result<(), Error> {
        if !self.aux_live {
            return Ok(());
        }
        let Some(next) = self.aux.as_ref().and_then(|hub| hub.next_outbound()) else {
            return Ok(());
        };
        self.send(
            next.0,
            &next.1,
            Deadline::after(Duration::from_millis(250))?,
        )?;
        Ok(())
    }
    fn deliver_aux(&mut self, message: &Message) -> bool {
        if message.header.kind == wire::WV_RESP {
            if let Some(hub) = &mut self.world {
                hub.deliver(&message.payload);
            }
            return true;
        }
        if !crate::aux::is_aux(message.header.kind) {
            return false;
        }
        if let Some(hub) = &self.aux {
            hub.deliver(message.header.kind, &message.payload);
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
        let payload = Self::hello_payload(&nonce, None)?;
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
                Some(bad @ ("failed" | "need_upload")) => {
                    let detail = state["detail"].as_str().unwrap_or("").trim();
                    if !detail.is_empty() {
                        return Err(Error::Peer(format!(
                            "engine {bad}: {}",
                            crate::diag::sanitize(detail)
                        )));
                    }
                    return Err(Error::Contract("App engine unavailable"));
                }
                _ => {}
            }
            let message = self.receive_setup(deadline)?;
            if message.header.kind == 14 {
                let detail = peer_error_detail(&message.payload);
                return Err(Error::Peer(format!("App engine error: {detail}")));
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
        let cache = self.app.as_ref().map(|app| app.cache.as_path());
        let caps = format!(
            "hud_v1={} hud_usb_v2={} hud_wifi_v1={} navi_v1={} navi_pump_v1={}",
            hello[crate::hud::CAPABILITY] == true,
            hello[crate::hud::USB_CAPABILITY] == true,
            hello[crate::hud::WIFI_CAPABILITY] == true,
            hello[crate::hud::navi::CAPABILITY] == true,
            hello[crate::hud::navi::PUMP_CAPABILITY] == true,
        );
        if let Some(policy) = crate::hud::policy(hello) {
            match crate::hud::Hud::spawn_with_log(policy, cache.map(std::path::Path::to_path_buf)) {
                Ok(hud) => {
                    crate::diag::log(
                        cache,
                        format!(
                            "hud started: navi={} nav_map={} early_media={} tail={:?} ({caps})",
                            policy.navi, policy.nav_map, policy.early_media, policy.tail
                        ),
                    );
                    self.hud = Some(hud);
                }
                Err(error) => {
                    crate::diag::log(cache, format!("hud spawn failed: {error} ({caps})"));
                }
            }
        } else if hello["carrot_host"] == "jetson" || hello[crate::hud::CAPABILITY] == true {
            crate::diag::log(cache, format!("hud disabled by policy ({caps})"));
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
        self.send_with(kind, payload.len(), deadline, |bytes| {
            bytes.extend_from_slice(payload);
        })
    }
    fn send_with(
        &mut self,
        kind: u16,
        payload_len: usize,
        deadline: Deadline,
        append: impl FnOnce(&mut Vec<u8>),
    ) -> Result<u32, Error> {
        self.sequence = self
            .sequence
            .checked_add(1)
            .ok_or(Error::Contract("sequence exhausted"))?;
        let bytes = wire::frame_with(
            kind,
            self.sequence,
            payload_len,
            self.transport.gadget(),
            self.transport.version(),
            append,
        )?;
        self.transport.send(&bytes, deadline)?;
        Ok(self.sequence)
    }
    fn expect(&mut self, kind: u16, sequence: u32, deadline: Deadline) -> Result<Message, Error> {
        loop {
            deadline.remaining()?;
            let message = self.transport.receive(deadline)?;
            if message.header.kind == kind && message.header.sequence == sequence {
                return Ok(message);
            }
            if self.deliver_aux(&message) {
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
                let detail = peer_error_detail(&message.payload);
                let cache = self.app.as_ref().map(|app| app.cache.as_path());
                crate::diag::log(cache, format!("peer ERROR (expect kind={kind}): {detail}"));
                return Err(Error::Peer(format!("peer error: {detail}")));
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
        let mut last_stage = String::new();
        let mut last_bucket = -1;
        loop {
            let message = self.receive_setup(deadline)?;
            if message.header.kind == kind && message.header.sequence == sequence {
                return Ok(message);
            }
            if message.header.kind == 11 {
                self.observe_progress(&message.payload, None, &mut last_stage, &mut last_bucket);
            }
            if message.header.kind == 14 {
                let detail = peer_error_detail(&message.payload);
                let cache = self.app.as_ref().map(|app| app.cache.as_path());
                crate::diag::log(
                    cache,
                    format!("peer preparation ERROR (expect kind={kind}): {detail}"),
                );
                return Err(Error::Peer(format!("preparation peer error: {detail}")));
            }
        }
    }
    fn observe_progress(
        &self,
        payload: &[u8],
        selected: Option<&str>,
        last_stage: &mut String,
        last_bucket: &mut i32,
    ) {
        let Ok(progress) = serde_json::from_slice::<Value>(payload) else {
            return;
        };
        let stage = progress["stage"].as_str().unwrap_or("").trim();
        if stage.is_empty() {
            return;
        }
        let frac = progress["frac"].as_f64().filter(|v| v.is_finite());
        let msg = progress["msg"].as_str().unwrap_or("").trim();
        let label = if msg.is_empty() { stage } else { msg };
        if let Ok(mut value) = self.status.lock() {
            value["state"] = json!("loading");
            if let Some(sha) = selected {
                value["sha256"] = json!(sha);
                value["model"] = json!(crate::status::model_name(sha));
            }
            value["preparation"] = json!({
                "stage": stage.chars().take(40).collect::<String>(),
                "fraction": frac.map(|v| v.clamp(0.0, 1.0)),
                "message": label.chars().take(200).collect::<String>(),
            });
        }
        let bucket = frac.map_or(-1, |v| ((v.clamp(0.0, 1.0) * 100.0) as i32) / 25);
        if stage != last_stage.as_str() || bucket > *last_bucket {
            *last_stage = stage.to_owned();
            *last_bucket = bucket;
            let cache = self.app.as_ref().map(|app| app.cache.as_path());
            let pct = frac.map_or_else(String::new, |v| {
                format!(" {:.0}%", v.clamp(0.0, 1.0) * 100.0)
            });
            let detail = if msg.is_empty() {
                String::new()
            } else {
                format!(" ({msg})")
            };
            crate::diag::log(cache, format!("peer progress: {stage}{pct}{detail}"));
        }
    }
    fn connect_inner(&mut self) -> Result<Identity, Error> {
        if self.app.is_some() {
            return self.connect_app();
        }
        self.connect_legacy()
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
        let parallax_offer = if self.transport.version() == wire::Version::V2 {
            self.app
                .as_ref()
                .and_then(|app| crate::jetson_pick::host_parallax_for_cache(&app.cache))
        } else {
            None
        };
        let payload = Self::hello_payload(&nonce, parallax_offer)?;
        let seq = self.send(1, &payload, deadline)?;
        let mut hello: Value = serde_json::from_slice(&self.expect(2, seq, deadline)?.payload)?;
        if hello["protocol"].as_u64() != Some(self.transport.version() as u64) {
            return Err(Error::Contract(
                "HELLO selected protocol differs from transport",
            ));
        }
        self.report("loading", "hello", Some(&hello), None);
        self.phase_enabled = hello["carrot_host"] == "jetson";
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
        let cache_dir = self.app.as_ref().map(|app| app.cache.clone());
        let loaded_short = hello["loaded"]
            .as_str()
            .map(|sha| sha.chars().take(12).collect::<String>())
            .unwrap_or_else(|| "none".into());
        let commit_short = hello["carrot_source_commit"]
            .as_str()
            .map(|sha| sha.chars().take(12).collect::<String>())
            .unwrap_or_else(|| "none".into());
        crate::diag::log(
            cache_dir.as_deref(),
            format!(
                "hello: path={path} proto=v{} host={} commit={commit_short} backend={} device={} loaded={loaded_short} stateful_v2={} nav_u8={}",
                self.transport.version() as u16,
                hello["carrot_host"].as_str().unwrap_or("none"),
                hello["backend"].as_str().unwrap_or("?"),
                hello["device"].as_str().unwrap_or("?"),
                hello["stateful_v2"] == true,
                hello["carrot_nav_u8_v1"] == true,
            ),
        );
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
        let fallback =
            crate::model_spec::ModelSpec::parse(crate::model_spec::LEGACY_JSON.as_bytes())?;
        // An App runs its own choice; only a Jetson Orin takes ours.
        let is_orin = path == "usb"
            && (hello["carrot_host"] == "jetson" || hello["carrot_host"].is_null())
            && hello["backend"] == "trt"
            && crate::physical::legacy_usb_peer(&hello);
        let mut orin_default_n16 = false;
        let orin = if is_orin {
            let app = self
                .app
                .as_mut()
                .ok_or(Error::Contract("missing Orin selection"))?;
            let key = crate::jetson_pick::read(&app.cache)?;
            let explicit = crate::jetson_pick::resolve_key(&key)?;
            app.orin_key = Some(key);
            if explicit.is_some() {
                explicit
            } else if hello["stateful_v2"] == true
                && hello["carrot_nav_u8_v1"] == true
                && hello["loaded"] != fallback.sha256
            {
                // The pinned Jetson release (`0cb67d46c`) preloads N16 Nav; on
                // `"default"`, follow that N16 Nav engine instead of forcing a
                // legacy Cinque v2 upload onto an updated host.
                orin_default_n16 = true;
                crate::jetson_pick::resolve_key("n16")?
            } else {
                None
            }
        } else {
            if let Some(app) = &mut self.app {
                app.orin_key = None;
            }
            None
        };
        if let Some(model) = &orin {
            let short = &model.spec.sha256[..12];
            if let Some(mode) = model.host_parallax {
                let negotiated = self.transport.version() == wire::Version::V2
                    && parallax_offer == Some(mode)
                    && hello["stateful_v2"] == true
                    && hello[mode.capability()].as_str() == Some(crate::parallax_wire::SPEC_SHA);
                if !negotiated {
                    crate::diag::log_dedup(
                        cache_dir.as_deref(),
                        format!(
                            "orin refused ({}): Jetson Parallax profile mismatch (proto=v{}, stateful_v2={}, cap={}={:?}, commit={commit_short})",
                            model.name,
                            self.transport.version() as u16,
                            hello["stateful_v2"] == true,
                            mode.capability(),
                            hello.get(mode.capability()).and_then(Value::as_str),
                        ),
                    );
                    return Err(Error::Peer(
                        "Jetson Parallax profile mismatch; update and reboot Jetson while parked"
                            .into(),
                    ));
                }
            } else if self.transport.version() == wire::Version::V2
                && (hello["stateful_v2"] != true || hello["carrot_nav_u8_v1"] != true)
            {
                crate::diag::log_dedup(
                    cache_dir.as_deref(),
                    format!(
                        "orin refused ({}): host lacks v2 navigation support (stateful_v2={}, nav_u8={})",
                        model.name,
                        hello["stateful_v2"] == true,
                        hello["carrot_nav_u8_v1"] == true
                    ),
                );
                return Err(Error::Contract("Orin host lacks v2 navigation support"));
            }
            let app = self.app.as_ref().ok_or(Error::Closed)?;
            let preloaded = hello["loaded"] == model.spec.sha256;
            if !orin_default_n16 && !preloaded && !(app.parked)() && !crate::park::in_park() {
                crate::diag::log_dedup(
                    cache_dir.as_deref(),
                    format!(
                        "orin waiting for park: want {} ({short}), host loaded={loaded_short}",
                        model.name
                    ),
                );
                return Err(Error::Contract("park before preparing the Orin model"));
            }
            crate::diag::log(
                cache_dir.as_deref(),
                format!(
                    "orin select: {} ({}, {short}, {} MB) preloaded={preloaded} default_n16={orin_default_n16}",
                    model.name,
                    model.model,
                    model.spec.nbytes >> 20
                ),
            );
        }
        if follows_app {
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
        let selected = if let Some(pick) = &orin {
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
        if let Ok(mut value) = self.status.lock() {
            value["sha256"] = json!(selected);
            value["model"] = json!(crate::status::model_name(&selected));
        }
        let preloaded = hello["loaded"] == selected;
        if !preloaded {
            self.require_setup()?;
        }
        if follows_app {
            let deadline = Deadline::after(Duration::from_secs(2))?;
            let sequence = self.send(12, b"{}", deadline)?;
            let current: Value =
                serde_json::from_slice(&self.expect_setup(13, sequence, deadline)?.payload)?;
            if current.get("loaded") != Some(&json!(selected)) {
                return Err(Error::Contract("App engine changed before approval"));
            }
        }
        let bytes = if let Some(pick) = &orin {
            pick.spec.nbytes
        } else if selected == fallback.sha256 {
            fallback.nbytes
        } else {
            0
        };
        let deadline = Deadline::after(Duration::from_secs(60))?;
        let seq = self.send(
            3,
            &serde_json::to_vec(&json!({"sha256":selected,"nbytes":bytes,"frame_skip":4}))?,
            deadline,
        )?;
        let mut state: Value =
            serde_json::from_slice(&self.expect_setup(4, seq, deadline)?.payload)?;
        crate::diag::log(
            cache_dir.as_deref(),
            format!(
                "engine_req {} ({}): state={} detail={}",
                crate::status::model_name(&selected),
                &selected[..12],
                state["state"].as_str().unwrap_or("?"),
                state["detail"].as_str().unwrap_or(""),
            ),
        );
        if state["state"] == "need_upload" {
            if let Some(pick) = &orin {
                if orin_default_n16
                    && !self.app.as_ref().is_some_and(|app| (app.parked)())
                    && !crate::park::in_park()
                {
                    crate::diag::log_dedup(
                        cache_dir.as_deref(),
                        format!("orin default {} needs upload; waiting for park", pick.name),
                    );
                    return Err(Error::Contract("park before preparing the Orin model"));
                }
                state = match self.upload_picked_model(pick) {
                    // A cable pulled mid-way is not the pick's fault.
                    Err(Error::Closed) => return Err(Error::Closed),
                    Err(error) => {
                        crate::diag::log(
                            cache_dir.as_deref(),
                            format!("upload_picked_model failed for {}: {error}", pick.name),
                        );
                        return Err(error);
                    }
                    Ok(state) => state,
                };
            } else if !follows_app {
                state = self.prepare_legacy_model(&fallback)?;
            }
        }
        let deadline = Deadline::after(Duration::from_secs(900))?;
        let mut progress_stage = String::new();
        let mut progress_bucket = -1;
        loop {
            match state["state"].as_str() {
                Some("ready") => break,
                Some(bad @ ("failed" | "need_upload")) => {
                    let detail = state["detail"].as_str().unwrap_or("").trim();
                    crate::diag::log(
                        cache_dir.as_deref(),
                        format!(
                            "engine {} ({}) state={bad}: {}",
                            crate::status::model_name(&selected),
                            &selected[..12],
                            if detail.is_empty() {
                                "no detail"
                            } else {
                                detail
                            }
                        ),
                    );
                    if !detail.is_empty() {
                        return Err(Error::Peer(format!(
                            "engine {bad}: {}",
                            crate::diag::sanitize(detail)
                        )));
                    }
                    return Err(Error::Contract("App engine unavailable"));
                }
                _ => {}
            }
            self.require_setup()?;
            let message = self.receive_setup(deadline)?;
            if message.header.kind == 11 {
                self.observe_progress(
                    &message.payload,
                    Some(&selected),
                    &mut progress_stage,
                    &mut progress_bucket,
                );
                continue;
            }
            if message.header.kind == 14 {
                let detail = peer_error_detail(&message.payload);
                crate::diag::log(
                    cache_dir.as_deref(),
                    format!("peer ERROR while preparing {}: {detail}", &selected[..12]),
                );
                return Err(Error::Peer(format!("App engine error: {detail}")));
            }
            if message.header.kind == 4 {
                let candidate: Value = serde_json::from_slice(&message.payload)?;
                if candidate["sha256"].is_null() || candidate["sha256"] == selected {
                    crate::diag::log(
                        cache_dir.as_deref(),
                        format!(
                            "engine update {}: state={} detail={}",
                            &selected[..12],
                            candidate["state"].as_str().unwrap_or("?"),
                            candidate["detail"].as_str().unwrap_or(""),
                        ),
                    );
                    state = candidate;
                }
            }
        }
        self.report("loading", "engine", None, Some(&state));
        let host_parallax = orin.as_ref().and_then(|pick| pick.host_parallax);
        let session = crate::session_contract::SessionContract::parse_with_parallax(
            state["spec"].clone(),
            self.transport.version(),
            host_parallax,
        )?;
        if self.transport.version() == wire::Version::V2
            && crate::jetson_pick::supports_v2(&session.spec)
            && orin.is_none()
        {
            return Err(Error::Contract(
                "v2 navigation requires an Orin model selection",
            ));
        }
        if session.spec.sha256 != selected || bytes != 0 && session.spec.nbytes != bytes {
            crate::diag::log(
                cache_dir.as_deref(),
                format!(
                    "engine identity mismatch: got {} ({} B), expected {} ({bytes} B)",
                    &session.spec.sha256[..12.min(session.spec.sha256.len())],
                    session.spec.nbytes,
                    &selected[..12]
                ),
            );
            return Err(Error::Contract("App engine identity/extent changed"));
        }
        if let Some(model) = &orin {
            // Sidecars may encode full Python slices with a third null step.
            if let Some(diff) = orin_contract_mismatch(&session.spec, &model.spec) {
                crate::diag::log(
                    cache_dir.as_deref(),
                    format!("orin graph contract mismatch for {}: {diff}", model.name),
                );
                return Err(Error::Peer(format!(
                    "Orin graph contract mismatch ({diff})"
                )));
            }
        }
        if selected == fallback.sha256 && session.spec != fallback {
            return Err(Error::Contract("source Cinque v2 model contract changed"));
        }
        if orin.is_some() {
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
        crate::selection::remember(&app.cache, &session.spec)?;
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
        let output_count = session.output_count()?;
        let has_noo_aux = session.spec.output_slices.contains_key("noo_aux");
        let is_worldview_unified = session.spec.worldview();
        let ready_sha = session.spec.sha256.clone();
        let packed = session.resting_packed()?;
        let warped = vec![0u8; session.warped_bytes()];
        self.session = Some(session);
        self.ready = true;
        self.report("loading", "warmup", None, Some(&state));
        if let Some(mode) = host_parallax {
            let predictions = self.warm_parallax(mode)?;
            crate::diag::log(
                cache_dir.as_deref(),
                format!(
                    "warm_parallax complete: mode={mode:?} frames=36 predictions={predictions}"
                ),
            );
        } else {
            for frame in 0..10 {
                self.infer_inner(
                    frame,
                    &warped,
                    &packed,
                    Deadline::after(Duration::from_secs(3))?,
                    true,
                )?;
            }
        }
        // Held until the device is parked; see idle_inner.
        self.app_request_pending = follows_app;
        if !is_worldview_unified && self.aux.is_some() && crate::worldview::offered(&hello) {
            self.world = crate::worldview::Link::open().ok();
        }
        if aux_offered {
            if let Some(hub) = &self.aux {
                hub.set_link(true, aux_compact);
                self.aux_live = true;
            }
        }
        self.last_frame = None;
        self.telemetry_at = 0;
        self.idle_at = crate::now_ns().saturating_add(2_000_000_000);
        self.report("ready", "ready", None, None);
        crate::diag::log(
            cache_dir.as_deref(),
            format!(
                "ready: {} ({}) proto=v{} outputs={output_count} noo_aux={has_noo_aux}",
                crate::status::model_name(&ready_sha),
                &ready_sha[..12],
                self.transport.version() as u16
            ),
        );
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
        self.phase_enabled = hello["carrot_host"] == "jetson";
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
    /// Upstream `noo_v8.py::warm_parallax`: exercise V4.2.25 before serving IPC
    /// with 36 contiguous synthetic frames and confirm the reset frame clears it.
    fn warm_parallax(&mut self, mode: crate::parallax_wire::Mode) -> Result<u32, Error> {
        let warped = vec![0u8; self.session_contract().warped_bytes()];
        let mut packed = vec![0.0f32; mode.ipc_packed_floats()];
        let strips = vec![0u8; crate::parallax_wire::SIDE_BYTES];
        packed[8] = 1.0;
        packed[9] = 0.0;
        packed[10] = 0.48;
        packed[11] = 0.375;
        let mut predictions = 0u32;
        for frame in 0u32..36 {
            let sample = crate::parallax_wire::MotionSample {
                mode: 2,
                speed: 6.0,
                curvature: 0.0,
                left_blinker: false,
                right_blinker: false,
                left_blindspot: false,
                right_blindspot: false,
                frame_id: frame,
                eof: 1_000_000_000 + 50_000_000 * u64::from(frame),
            };
            crate::parallax_wire::encode_motion(
                &mut packed[crate::parallax_wire::BASE_SCALARS..],
                &sample,
                Some(&strips),
                None,
            )?;
            let reply = self.infer_inner(
                frame,
                &warped,
                &packed,
                Deadline::after(Duration::from_secs(3))?,
                frame == 0,
            )?;
            if reply[crate::parallax_wire::PREFIX] == 2.0 {
                predictions += 1;
            }
        }
        packed.fill(0.0);
        let cleared = self.infer_inner(
            36,
            &warped,
            &packed,
            Deadline::after(Duration::from_secs(3))?,
            true,
        )?;
        if cleared[crate::parallax_wire::PREFIX..]
            .iter()
            .any(|&value| value != 0.0)
        {
            return Err(Error::Peer(
                "Parallax warmup did not clear its prediction".into(),
            ));
        }
        Ok(predictions)
    }
    fn infer_inner(
        &mut self,
        frame: u32,
        warped: &[u8],
        packed: &[f32],
        deadline: Deadline,
        reset: bool,
    ) -> Result<Vec<f32>, Error> {
        self.infer_with_tokens(
            frame,
            warped,
            packed,
            deadline,
            reset,
            crate::worldview_u1::latest_wvu1,
        )
    }

    fn infer_with_tokens(
        &mut self,
        frame: u32,
        warped: &[u8],
        packed: &[f32],
        deadline: Deadline,
        reset: bool,
        tokens: impl FnOnce(u64) -> Option<[u8; crate::worldview_u1::BLOCK_BYTES]>,
    ) -> Result<Vec<f32>, Error> {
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
        let host_parallax = self.session_contract().host_parallax;
        let (seq, map_sent, omitted) = if let Some(mode) = host_parallax {
            // Upstream parallax_wire v2: never set NAV_MAP_FLAG (8) or WANT_HIDDEN (4).
            let flags = u32::from(reset) | if want_state { 2 } else { 0 };
            let (route_id, live_map) = if mode.is_noo_v8() {
                let route_id = crate::parallax_wire::decode_route_id(packed)?;
                let map = if route_id != 0 {
                    openpilot_mapsd::output::live_image_for_route(route_id, crate::now_ns())
                } else {
                    None
                };
                (route_id, map)
            } else {
                (0, None)
            };
            // Keep expand_noo's invariant: route != 0 iff 65536 map bytes follow.
            let clear_route = route_id != 0 && live_map.is_none();
            let image = live_map.as_deref().unwrap_or_default();
            let map_sent = !image.is_empty();
            let route_start =
                crate::parallax_wire::BASE_SCALARS + crate::parallax_wire::ROUTE_OFFSET;
            let size = 8 + warped.len() + std::mem::size_of_val(packed) + image.len();
            let seq = self.send_with(8, size, deadline, |bytes| {
                bytes.extend(frame.to_le_bytes());
                bytes.extend(flags.to_le_bytes());
                bytes.extend_from_slice(warped);
                if clear_route {
                    for value in &packed[..route_start] {
                        bytes.extend(value.to_le_bytes());
                    }
                    for _ in 0..4 {
                        bytes.extend(0.0f32.to_le_bytes());
                    }
                    for value in &packed[route_start + 4..] {
                        bytes.extend(value.to_le_bytes());
                    }
                } else {
                    for value in packed {
                        bytes.extend(value.to_le_bytes());
                    }
                }
                bytes.extend_from_slice(image);
            })?;
            (seq, map_sent, None)
        } else {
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
            // A stateful graph's hidden_state never feeds back from the comma: ask
            // the server to leave it out (64 KB a frame) and zero-fill it below.
            let omitted = self.omitted_hidden();
            let flags = u32::from(reset)
                | if self.transport.version() == wire::Version::V3 && omitted.is_none() {
                    4
                } else {
                    0
                }
                | if want_state { 2 } else { 0 }
                | if map.is_some() { NAV_MAP_FLAG } else { 0 };
            let map_sent = map.is_some();
            let image = map.as_deref().unwrap_or_default();
            let wv_block = if self.session_contract().spec.worldview() {
                // Fail closed when worldviewd SHM is absent or stale: sending a
                // zeroed WVU1 block feeds wv_ego=0 m/s and collapses model plans.
                Some(
                    tokens(crate::now_ns())
                        .ok_or(Error::Contract("worldviewd tokens missing or stale"))?,
                )
            } else {
                None
            };
            let wv_bytes = wv_block.as_ref().map_or(&[][..], |b| b.as_slice());
            // The v2 codec expects compact map pixels before the navigation vector.
            let (controls, navigation) = if v2_map && map_sent {
                packed.split_at(12)
            } else {
                (packed, &packed[..0])
            };
            let size =
                8 + warped.len() + std::mem::size_of_val(packed) + image.len() + wv_bytes.len();
            let seq = self.send_with(8, size, deadline, |bytes| {
                bytes.extend(frame.to_le_bytes());
                bytes.extend(flags.to_le_bytes());
                bytes.extend_from_slice(warped);
                for value in controls {
                    bytes.extend(value.to_le_bytes());
                }
                bytes.extend_from_slice(image);
                for value in navigation {
                    bytes.extend(value.to_le_bytes());
                }
                bytes.extend_from_slice(wv_bytes);
            })?;
            (seq, map_sent, omitted)
        };
        let sent_at = std::time::Instant::now();
        if self.phase_enabled {
            self.phase.sent(self.source_sof);
        }
        if let Some(policy) = self.hud.as_ref().map(|hud| hud.policy) {
            if policy.navi {
                self.publish_hud(deadline)?;
                if policy.early_media && !map_sent {
                    self.early_media(sent_at, deadline)?;
                }
            }
        }
        let response = self.expect(9, seq, deadline)?;
        let full = self.session_contract().output_count()?;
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
}
impl<T: Transport> Backend for Client<T> {
    fn after_reply(&mut self) -> Result<(), Error> {
        self.provision_wifi(false)?;
        self.hud_after_reply()?;
        // modeld keeps the link busy onroad, so idle() rarely runs there: a
        // pick made in P is looked for here too, once a second.
        let now = crate::now_ns();
        if now >= self.pick_checked_at {
            self.pick_checked_at = now.saturating_add(1_000_000_000);
            if self.picked_in_park() {
                return Err(Error::Contract("Orin model picked on the comma"));
            }
        }
        self.pump_aux()?;
        if let Some(body) = self.world.as_mut().and_then(|h| h.next_request()) {
            let result = Deadline::after(Duration::from_millis(3))
                .and_then(|deadline| self.send(wire::WV_REQ, &body, deadline));
            if result.is_err() {
                self.world = None;
            }
        }
        Ok(())
    }
    fn idle(&mut self) -> Result<(), Error> {
        Client::idle(self)
    }
    fn session_start(&mut self) -> Result<(), Error> {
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
        if result.is_err() {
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
        let result = self.infer_inner(frame, warped, packed, deadline, reset);
        if result.is_err() {
            self.close();
        }
        result
    }
    fn dead(&self) -> bool {
        self.dead
    }
    fn close(&mut self) {
        self.world = None;
        if self.aux_live {
            self.aux_live = false;
            if let Some(hub) = &self.aux {
                hub.set_live(false);
            }
        }
        if !self.dead {
            self.dead = true;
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

fn peer_error_detail(payload: &[u8]) -> String {
    if let Ok(value) = serde_json::from_slice::<Value>(payload) {
        let code = value["error"].as_str().unwrap_or("").trim();
        let detail = value["detail"].as_str().unwrap_or("").trim();
        let combined = match (code.is_empty(), detail.is_empty()) {
            (false, false) => format!("{code}: {detail}"),
            (false, true) => code.to_owned(),
            (true, false) => detail.to_owned(),
            (true, true) => String::new(),
        };
        if !combined.is_empty() {
            return crate::diag::sanitize(&combined);
        }
    }
    let raw = String::from_utf8_lossy(payload);
    let clean = crate::diag::sanitize(&raw);
    if clean.is_empty() {
        format!("empty error ({} bytes)", payload.len())
    } else {
        clean
    }
}

fn orin_contract_mismatch(
    actual: &crate::model_spec::ModelSpec,
    expected: &crate::model_spec::ModelSpec,
) -> Option<String> {
    let mut diffs = Vec::new();
    if actual.input_shapes != expected.input_shapes {
        diffs.push("input_shapes".to_owned());
    }
    if actual.output_shapes != expected.output_shapes {
        diffs.push(format!(
            "output_shapes({:?}!={:?})",
            actual.output_shapes.get("outputs"),
            expected.output_shapes.get("outputs")
        ));
    }
    if actual.checkpoint != expected.checkpoint {
        diffs.push("checkpoint".to_owned());
    }
    if actual.output_slices.len() != expected.output_slices.len()
        || expected
            .output_slices
            .keys()
            .any(|k| actual.range(k).ok() != expected.range(k).ok())
    {
        diffs.push("output_slices".to_owned());
    }
    (!diffs.is_empty()).then(|| diffs.join(", "))
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use std::collections::VecDeque;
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
    fn worldview_response_never_satisfies_or_discards_the_driving_reply() {
        let values = vec![0.25; contract::OUTPUT_FLOATS];
        let mut wv = reply(1, 42, 0, &[]);
        wv.header.kind = wire::WV_RESP;
        let mut client = client(vec![wv, reply(1, 42, 0, &values)]);
        let answer = client
            .infer(
                42,
                &vec![0; contract::WARPED_BYTES],
                &[0.; 12],
                Deadline::after(Duration::from_secs(1)).unwrap(),
                true,
            )
            .unwrap();
        assert_eq!(answer, values);
        assert!(!client.dead());
        assert_eq!(client.transport.sent, 1);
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
        fn send(&mut self, bytes: &[u8], _: Deadline) -> Result<(), Error> {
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
    /// A connected v3 peer for Runtime tests. Use the real frame encoder and
    /// token rejection path without touching a running worldviewd's SHM.
    pub(crate) fn worldview_peer(
        session: crate::session_contract::SessionContract,
        tokens: Option<std::path::PathBuf>,
    ) -> impl Backend {
        use crate::{session_contract::SessionContract, worldview_u1 as u1};
        struct Peer {
            client: Client<AppWire>,
            tokens: Option<std::path::PathBuf>,
        }
        impl Backend for Peer {
            fn connect(&mut self) -> Result<Identity, Error> {
                Ok(Identity::new())
            }
            fn session_contract(&self) -> &SessionContract {
                self.client.session_contract()
            }
            fn infer(
                &mut self,
                frame: u32,
                warped: &[u8],
                packed: &[f32],
                deadline: Deadline,
                reset: bool,
            ) -> Result<Vec<f32>, Error> {
                let tokens = |now| match &self.tokens {
                    Some(path) => u1::read_token_snapshot(path, now, u1::SHM_TTL_NS)
                        .map(|(_, block, _)| block),
                    None => Some(u1::zero_block()),
                };
                let result = self
                    .client
                    .infer_with_tokens(frame, warped, packed, deadline, reset, tokens);
                if result.is_err() {
                    self.client.close();
                    assert!(self.client.transport.sent.is_empty());
                } else {
                    assert_eq!(warped[contract::WARPED_BYTES], 42);
                }
                result
            }
            fn dead(&self) -> bool {
                self.client.dead()
            }
            fn close(&mut self) {
                self.client.close();
            }
        }
        let [start, end] = session.spec.range("hidden_state").unwrap();
        let values = vec![0.; session.output_count().unwrap() - (end - start)];
        let mut client = Client::new(AppWire {
            version: wire::Version::V3,
            replies: vec![reply(1, 1, 0, &values)].into(),
            sent: Vec::new(),
            closed: false,
        });
        client.session = Some(session);
        client.ready = true;
        Peer { client, tokens }
    }

    #[test]
    fn unified_graphs_send_one_complete_request_only_with_fresh_tokens() -> Result<(), Error> {
        use crate::{session_contract::SessionContract, worldview_u1 as u1};
        let block =
            u1::pack_block(&[u1::HALF_ONE; u1::TOKEN_FLOATS], &[true; u1::MASK_COUNT]).unwrap();
        for (spec, _, size) in crate::worldview_contract_tests::SPECS {
            let session = SessionContract::parse(serde_json::from_slice(spec)?, wire::Version::V3)?;
            let [start, end] = session.spec.range("hidden_state")?;
            let mut values = vec![0.; session.output_count()? - (end - start)];
            *values.last_mut().unwrap() = 3.25;
            let mut client = Client::new(AppWire {
                version: wire::Version::V3,
                replies: vec![reply(1, 42, 0, &values)].into(),
                sent: Vec::new(),
                closed: false,
            });
            client.session = Some(session);
            client.ready = true;
            let mut camera = vec![0x7b; size];
            if size == 983_044 {
                camera[393_216..983_040].fill(0x69);
                camera[983_040..].copy_from_slice(&[1, 0, 0, 0]);
            }
            let packed = [0.25; 12];
            let deadline = Deadline::after(Duration::from_secs(2))?;
            assert!(matches!(
                client.infer_with_tokens(42, &camera, &packed, deadline, true, |_| None),
                Err(Error::Contract("worldviewd tokens missing or stale"))
            ));
            assert!(client.transport.sent.is_empty());
            let result =
                client.infer_with_tokens(42, &camera, &packed, deadline, true, |_| Some(block))?;
            assert_eq!(result[20_256], 3.25);
            assert_eq!(client.transport.sent.len(), 1);
            let sent = &client.transport.sent[0];
            let header = Header::decode_version(
                sent[..wire::HEADER_SIZE].try_into().unwrap(),
                wire::Version::V3,
            )?;
            assert_eq!(header.kind, 8);
            assert_eq!(header.length as usize, 8 + size + 48 + 15_386);
            let body = &sent[wire::HEADER_SIZE..][..header.length as usize];
            assert_eq!(wire::word(body, 0), 42);
            assert_eq!(wire::word(body, 4), 1);
            assert_eq!(&body[8..8 + size], camera);
            assert_eq!(rpc::decode_floats(&body[8 + size..8 + size + 48])?, packed);
            assert_eq!(&body[8 + size + 48..], block);
        }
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
    fn an_orin_pick_the_jetson_lacks_is_downloaded_and_uploaded() {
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
        let pick = crate::jetson_pick::Pick {
            model: "n16".into(),
            name: "N16 Nav".into(),
            url: "https://invalid.example/big_driving_supercombo.onnx".into(),
            spec: spec.clone(),
            host_parallax: None,
        };
        let replies = [
            json_reply(
                4,
                1,
                json!({"state":"need_upload","sha256":spec.sha256,"chunk":8}),
            ),
            // chunks go out as 2, 3, 4 with no answer; UPLOAD_DONE is 5
            json_reply(4, 5, json!({"state":"ready","sha256":spec.sha256})),
        ];
        let mut client = Client::app(
            AppWire {
                version: wire::Version::V2,
                replies: replies.into(),
                sent: Vec::new(),
                closed: false,
            },
            cache.path().to_owned(),
        );
        client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
        let state = client.upload_picked_model(&pick).unwrap();
        assert_eq!(state["state"], "ready");
        let uploaded: Vec<u8> = client
            .transport
            .sent
            .iter()
            .filter_map(|bytes| {
                let header =
                    Header::decode_version(bytes[..32].try_into().unwrap(), wire::Version::V2)
                        .unwrap();
                // The USB transport pads transfers after the declared payload.
                (header.kind == 5).then(|| &bytes[40..32 + header.length as usize])
            })
            .flatten()
            .copied()
            .collect();
        assert_eq!(uploaded, data);
        // The Jetson keeps its own copy now.
        assert!(!cache.path().join(format!("{}.onnx", spec.sha256)).exists());
    }
    #[test]
    fn an_app_keeps_its_own_model_whatever_was_picked_on_the_comma() {
        let cache = tempfile::tempdir().unwrap();
        // The file a build that still sent the library's model left behind.
        std::fs::write(cache.path().join("app-pick.json"), b"{\"model\":\"n16\"}").unwrap();
        let spec: Value = serde_json::from_str(crate::model_spec::LEGACY_JSON).unwrap();
        let mut client = Client::app(app_wire(&spec, 3), cache.path().to_owned());
        client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
        let identity = client.connect().unwrap();
        assert_eq!(identity["artifact_sha256"], spec["sha256"]);
        let hello = &client.transport.sent[0];
        let header =
            Header::decode_version(hello[..32].try_into().unwrap(), wire::Version::V3).unwrap();
        let hello: Value = serde_json::from_slice(&hello[32..32 + header.length as usize]).unwrap();
        assert_eq!(hello["client"]["name"], "jetlinkd-rs");
        assert!(hello["client"].get("pick").is_none());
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
    #[test]
    fn orin_v2_ready_supports_v9_and_ls2_nav_v2_a0() {
        for key in ["n16-kr-v9", "ls2-nav-v2-a0"] {
            let cache = tempfile::tempdir().unwrap();
            crate::jetson_pick::save(cache.path(), key).unwrap();
            let spec = crate::jetson_pick::resolve(cache.path())
                .unwrap()
                .unwrap()
                .spec;
            let sha = spec.sha256.clone();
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
            assert_eq!(client.session_contract().spec.sha256, sha);
            assert!(client
                .session_contract()
                .spec
                .output_slices
                .contains_key("noo_aux"));
        }
    }
    #[test]
    fn orin_build_progress_and_peer_failure_detail_are_surfaced_and_logged() {
        let cache = tempfile::tempdir().unwrap();
        crate::jetson_pick::save(cache.path(), "n16-kr-v9").unwrap();
        let pick = crate::jetson_pick::resolve(cache.path()).unwrap().unwrap();
        let sha = pick.spec.sha256.clone();
        let hello = json!({
            "protocol": 2, "backend": "trt", "device": "NVIDIA Orin",
            "carrot_host": "jetson", "loaded": null, "stateful_v2": true,
            "carrot_nav_u8_v1": true,
        });
        let wire = AppWire {
            version: wire::Version::V2,
            replies: [
                json_reply(2, 1, hello),
                json_reply(4, 2, json!({"state":"building","sha256":sha})),
                json_reply(
                    11,
                    0,
                    json!({"stage":"build","frac":0.5,"msg":"building TRT plan"}),
                ),
                json_reply(
                    4,
                    0,
                    json!({"state":"failed","sha256":sha,"detail":"TensorRT OOM during tactic search"}),
                ),
            ]
            .into(),
            sent: vec![],
            closed: false,
        };
        let mut client = Client::app(wire, cache.path().to_owned());
        client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
        let err = client.connect().unwrap_err().to_string();
        assert!(err.contains("TensorRT OOM during tactic search"), "{err}");
        let status = client.status.lock().unwrap().clone();
        assert_eq!(status["sha256"], sha);
        assert_eq!(status["preparation"]["stage"], "build");
        assert_eq!(status["preparation"]["fraction"], 0.5);
        let log_text = std::fs::read_to_string(cache.path().join(crate::diag::LOG_FILE)).unwrap();
        assert!(log_text.contains("peer progress: build 50%"), "{log_text}");
        assert!(
            log_text.contains("TensorRT OOM during tactic search"),
            "{log_text}"
        );
    }
    #[test]
    fn orin_pick_change_while_parked_triggers_reconnect() {
        let cache = tempfile::tempdir().unwrap();
        crate::jetson_pick::save(cache.path(), "n16-kr-v8").unwrap();
        let spec = crate::jetson_pick::resolve(cache.path())
            .unwrap()
            .unwrap()
            .spec;
        let sha = spec.sha256.clone();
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
        for frame in 0..10 {
            wire.replies.push_back(reply(3 + frame, frame, 0, &output));
        }
        let mut client = Client::app(wire, cache.path().to_owned());
        client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| true);
        client.connect().unwrap();
        crate::jetson_pick::save(cache.path(), "ls2-nav-v2-a0").unwrap();
        client.idle_at = 0;
        let err = client.idle().unwrap_err().to_string();
        assert!(err.contains("Orin model picked on the comma"), "{err}");
    }
    #[test]
    fn orin_default_follows_n16_on_v2_nav_jetson_and_keeps_cinque_on_legacy() {
        let cache = tempfile::tempdir().unwrap();
        let n16 = crate::jetson_pick::resolve_key("n16").unwrap().unwrap();
        let sha = n16.spec.sha256.clone();
        let hello = json!({
            "protocol": 2, "backend": "trt", "device": "NVIDIA Orin",
            "carrot_host": "jetson", "carrot_source_commit": "0cb67d46cc4ac448326cc9b272ebfebdc6fde797",
            "loaded": sha, "stateful_v2": true, "carrot_nav_u8_v1": true,
            "carrot_hud_wifi_v1": true, "carrot_hud_v1": false,
        });
        let output = vec![0.; n16.spec.output_count().unwrap()];
        let mut wire = AppWire {
            version: wire::Version::V2,
            replies: [
                json_reply(2, 1, hello),
                json_reply(4, 2, json!({"state":"ready","sha256":sha,"spec":n16.spec})),
            ]
            .into(),
            sent: vec![],
            closed: false,
        };
        for frame in 0..10 {
            wire.replies.push_back(reply(3 + frame, frame, 0, &output));
        }
        let mut client = Client::app(wire, cache.path().to_owned());
        client.app.as_mut().unwrap().parked = std::sync::Arc::new(|| false);
        client.connect().unwrap();
        assert_eq!(client.session_contract().spec.sha256, sha);
        let log_text = std::fs::read_to_string(cache.path().join(crate::diag::LOG_FILE)).unwrap();
        assert!(log_text.contains("commit=0cb67d46cc4a"), "{log_text}");
        assert!(log_text.contains("default_n16=true"), "{log_text}");
        assert!(
            log_text.contains("hud disabled by policy (hud_v1=false"),
            "{log_text}"
        );

        let legacy_cache = tempfile::tempdir().unwrap();
        let legacy =
            crate::model_spec::ModelSpec::parse(crate::model_spec::LEGACY_JSON.as_bytes()).unwrap();
        let legacy_hello = json!({
            "protocol": 2, "backend": "trt", "device": "NVIDIA Orin",
            "carrot_host": "jetson", "loaded": legacy.sha256,
            "stateful_v2": true, "carrot_nav_u8_v1": true,
        });
        let legacy_out = vec![0.; legacy.output_count().unwrap()];
        let mut legacy_wire = AppWire {
            version: wire::Version::V2,
            replies: [
                json_reply(2, 1, legacy_hello),
                json_reply(
                    4,
                    2,
                    json!({"state":"ready","sha256":legacy.sha256,"spec":legacy}),
                ),
            ]
            .into(),
            sent: vec![],
            closed: false,
        };
        for frame in 0..10 {
            legacy_wire
                .replies
                .push_back(reply(3 + frame, frame, 0, &legacy_out));
        }
        let mut legacy_client = Client::app(legacy_wire, legacy_cache.path().to_owned());
        legacy_client.connect().unwrap();
        assert_eq!(legacy_client.session_contract().spec.sha256, legacy.sha256);
    }
    #[test]
    fn report_preserves_hud_connected_and_address_interface() {
        let cache = tempfile::tempdir().unwrap();
        let client = Client::app(
            AppWire {
                version: wire::Version::V2,
                replies: VecDeque::new(),
                sent: vec![],
                closed: false,
            },
            cache.path().to_owned(),
        );
        client.report(
            "ready",
            "ready",
            None,
            Some(&json!({
                "carrot_hud_connected": true,
                "carrot_health": {
                    "age_s": 0.1,
                    "severity": "ok",
                    "temp_c": 45.0,
                    "addresses": [{"interface": "wlan0", "address": "192.168.1.50"}]
                }
            })),
        );
        let snapshot = client.status.lock().unwrap().clone();
        assert_eq!(snapshot["telemetry"]["carrot_hud_connected"], true);
        assert_eq!(
            snapshot["telemetry"]["carrot_health"]["addresses"][0]["interface"],
            "wlan0"
        );
        assert_eq!(
            snapshot["telemetry"]["carrot_health"]["addresses"][0]["address"],
            "192.168.1.50"
        );
    }

    #[test]
    fn springbock_noo_v8_boot_gate_sends_signed_noo_release() {
        let cache = tempfile::tempdir().unwrap();
        crate::jetson_pick::save(cache.path(), "springbock-noo-v8").unwrap();
        let boot_hello = json!({
            "protocol": 2,
            "carrot_host": "jetson",
            "carrot_boot_update_v1": true,
            "engine_state": "none",
            "loaded": null,
        });
        let wire = AppWire {
            version: wire::Version::V2,
            replies: [
                json_reply(2, 1, boot_hello),
                json_reply(13, 3, json!({"carrot_update": {"state": "ready"}})),
            ]
            .into(),
            sent: vec![],
            closed: false,
        };
        let mut client = Client::app(wire, cache.path().to_owned());
        let err = client.connect().unwrap_err();
        assert!(matches!(err, Error::Closed), "{err}");
        // Frame 0: HELLO_REQ offering NOO_CAPABILITY; Frame 1: 0x4003 signed noo-release.json.
        let h0 = wire::Header::decode_version(
            client.transport.sent[0][..32].try_into().unwrap(),
            wire::Version::V2,
        )
        .unwrap();
        assert_eq!(h0.kind, 1);
        let hello_req: Value =
            serde_json::from_slice(&client.transport.sent[0][32..32 + h0.length as usize]).unwrap();
        assert_eq!(
            hello_req["client"][crate::parallax_wire::NOO_CAPABILITY],
            crate::parallax_wire::SPEC_SHA
        );
        let h1 = wire::Header::decode_version(
            client.transport.sent[1][..32].try_into().unwrap(),
            wire::Version::V2,
        )
        .unwrap();
        assert_eq!(h1.kind, 0x4003);
        let manifest: Value =
            serde_json::from_slice(&client.transport.sent[1][32..32 + h1.length as usize]).unwrap();
        assert_eq!(
            manifest["source_commit"],
            "5464db606e7ffb466571506115b85c81d788e53a"
        );
        assert_eq!(manifest["model"]["sha256"], crate::parallax_wire::MODEL_SHA);
    }

    #[test]
    fn springbock_noo_v8_handshake_warmup_ipc_and_mismatch_guard() {
        let cache = tempfile::tempdir().unwrap();
        crate::jetson_pick::save(cache.path(), "springbock-noo-v8").unwrap();
        let pick = crate::jetson_pick::resolve(cache.path()).unwrap().unwrap();
        let sha = pick.spec.sha256.clone();

        // 1. Host lacking the NOO Parallax capability is refused before ENGINE_REQ.
        let old_hello = json!({
            "protocol": 2, "backend": "trt", "device": "NVIDIA Orin",
            "carrot_host": "jetson", "loaded": sha, "stateful_v2": true,
            "carrot_nav_u8_v1": true,
        });
        let mut old_client = Client::app(
            AppWire {
                version: wire::Version::V2,
                replies: [json_reply(2, 1, old_hello)].into(),
                sent: vec![],
                closed: false,
            },
            cache.path().to_owned(),
        );
        let err = old_client.connect().unwrap_err().to_string();
        assert!(err.contains("Parallax profile mismatch"), "{err}");

        // 2. Signed NOO host: negotiates capability, runs 36+1 warm_parallax frames,
        //    and serves compact 2214-float replies over USB + local IPC shared_input.
        let ok_hello = json!({
            "protocol": 2, "backend": "trt", "device": "NVIDIA Orin",
            "carrot_host": "jetson", "loaded": sha, "stateful_v2": true,
            "carrot_nav_u8_v1": true,
            crate::parallax_wire::NOO_CAPABILITY: crate::parallax_wire::SPEC_SHA,
        });
        let mut wire = AppWire {
            version: wire::Version::V2,
            replies: [
                json_reply(2, 1, ok_hello),
                json_reply(4, 2, json!({"state":"ready","sha256":sha,"spec":pick.spec})),
            ]
            .into(),
            sent: vec![],
            closed: false,
        };
        let mut warm_reply = vec![0.01f32; crate::parallax_wire::REPLY];
        warm_reply[crate::parallax_wire::PREFIX] = 2.0;
        for frame in 0u32..36 {
            wire.replies
                .push_back(reply(3 + frame, frame, 0, &warm_reply));
        }
        let mut clear_reply = vec![0.01f32; crate::parallax_wire::REPLY];
        clear_reply[crate::parallax_wire::PREFIX..].fill(0.0);
        wire.replies.push_back(reply(39, 36, 0, &clear_reply));

        // Live frame reply with Parallax action + scene.
        let mut live_reply = vec![0.01f32; crate::parallax_wire::REPLY];
        live_reply[crate::parallax_wire::PREFIX] = 2.0;
        live_reply[crate::parallax_wire::PREFIX + 1] = -0.5;
        live_reply[crate::parallax_wire::PREFIX + 2] = 0.015;
        live_reply[crate::parallax_wire::PREFIX + 3] = 0.0;
        live_reply[crate::parallax_wire::ACTION_END..crate::parallax_wire::ACTION_END + 5]
            .copy_from_slice(&[0.0, 6.75, 18.75, 36.75, 60.75]);
        wire.replies.push_back(reply(40, 100, 0, &live_reply));

        let mut client = Client::app(wire, cache.path().to_owned());
        client.connect().unwrap();
        assert_eq!(
            client.session_contract().host_parallax,
            Some(crate::parallax_wire::Mode::NooV8)
        );
        assert_eq!(
            client.session_contract().packed_count(),
            crate::parallax_wire::Mode::NooV8.ipc_packed_floats()
        );
        assert_eq!(
            client.session_contract().output_count().unwrap(),
            crate::parallax_wire::REPLY
        );
        // 1 HELLO + 1 ENGINE_REQ + 36 warm + 1 reset = 39 wire packets.
        assert_eq!(client.transport.sent.len(), 39);

        // Live inference with route_id=999 (no live map file on disk -> route cleared, 0 map bytes).
        let warped = vec![0u8; contract::WARPED_BYTES];
        let mut packed = vec![0.0f32; crate::parallax_wire::Mode::NooV8.ipc_packed_floats()];
        packed[8] = 1.0;
        let mut cmd = [0.0f32; crate::parallax_wire::COMMAND_FLOATS];
        cmd[10] = 1.0;
        cmd[46] = 0.4;
        crate::parallax_wire::encode_noo(
            &mut packed[crate::parallax_wire::BASE_SCALARS..],
            Some(10.0),
            999,
            &cmd,
        )
        .unwrap();
        let out = client
            .infer(
                100,
                &warped,
                &packed,
                Deadline::after(Duration::from_secs(1)).unwrap(),
                true,
            )
            .unwrap();
        assert_eq!(out.len(), crate::parallax_wire::REPLY);

        // Verify exact USB INFER_REQ framing (no NAV_MAP_FLAG, exact compact size, zeroed route).
        let sent_live = &client.transport.sent[39];
        let hdr =
            wire::Header::decode_version(sent_live[..32].try_into().unwrap(), wire::Version::V2)
                .unwrap();
        assert_eq!(hdr.kind, 8);
        let payload = &sent_live[32..32 + hdr.length as usize];
        let flags = wire::word(payload, 4);
        assert_eq!(
            flags & NAV_MAP_FLAG,
            0,
            "NOO v8 must never set NAV_MAP_FLAG"
        );
        assert_eq!(payload.len(), 8 + contract::WARPED_BYTES + packed.len() * 4);
        let wire_packed = rpc::decode_floats(&payload[8 + contract::WARPED_BYTES..]).unwrap();
        assert_eq!(
            crate::parallax_wire::decode_route_id(&wire_packed).unwrap(),
            0,
            "missing live map must zero route limbs to match expand_noo"
        );

        // Verify local IPC + Adapter::for_session end-to-end with the compact 2214 reply.
        let mut adapter = crate::adapter::Adapter::for_session(client.session_contract()).unwrap();
        let _pred = adapter
            .parse(&out, Deadline::after(Duration::from_secs(1)).unwrap())
            .unwrap();
        let (action, scene) = crate::parallax_wire::parse_reply(&out).unwrap();
        assert_eq!(action.unwrap().actual_mode, 2);
        assert_eq!(scene.unwrap().x, [0.0, 6.75, 18.75, 36.75, 60.75]);
    }
}
