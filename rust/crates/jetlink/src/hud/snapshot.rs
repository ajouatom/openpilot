//! `hud_protocol.SnapshotBuilder` + `hud_publisher.py`: a low-priority worker
//! that builds one read-only display snapshot every 100 ms.
//!
//! Each cereal event travels as its own serialized bytes (base64), exactly what
//! the Jetson renderer's `RemoteSubMaster` decodes; params travel raw.
use super::{
    camera::Camera, eyes::EyeSource, nav_map::NavPreviewPublisher, scheduling::DisplayScheduler,
    Shared,
};
use base64::{engine::general_purpose::STANDARD, Engine};
use openpilot_cereal::{
    car_capnp::car_state,
    custom_capnp::{carrot_man, jetson_carrot_man},
    log_capnp::event,
};
use openpilot_messaging::state::{Options, State};
use openpilot_msgq::{MultiSubscriber, Subscription};
use serde_json::{json, Map, Value};
use std::{
    net::{IpAddr, UdpSocket},
    path::Path,
    sync::{atomic::Ordering, Arc},
    time::{Duration, Instant},
};

pub const SERVICES: [&str; 27] = [
    "carState",
    "carParams",
    "modelV2",
    "radarState",
    "liveTracks",
    "longitudinalPlan",
    "lateralPlan",
    "controlsState",
    "selfdriveState",
    "carControl",
    "carOutput",
    "deviceState",
    "gpsLocationExternal",
    "roadCameraState",
    "cameraOdometry",
    "liveCalibration",
    "livePose",
    "drivingModelData",
    "liveDelay",
    "liveParameters",
    "liveTorqueParameters",
    "navInstruction",
    "navInstructionCarrot",
    "navRoute",
    "carrotMan",
    "carrotNavi",
    "wideRoadCameraState",
];
pub const PARAMS: [&str; 23] = [
    "ClusterHud",
    "ClusterHudDebug",
    "ClusterHudBrightness",
    "ClusterHudOrientation",
    "ClusterHudMirror",
    "ClusterHudTheme",
    "ClusterHudRadarInfo",
    "ClusterHudRadarDisplay",
    "ClusterHudRadarSourceColor",
    "ClusterHudCameraViewMode",
    "ClusterHudPanelLayout",
    "ClusterHudScreenMode",
    "ShowPlotMode",
    "LanguageSetting",
    "IsMetric",
    "ShowDateTime",
    "IsOnroad",
    "CarParams",
    "CalibrationParams",
    "CustomSteerRatio",
    "SteerActuatorDelay",
    "LateralAccelerationFactor",
    "UsbGpuActive",
];
/// Bounded display allocation on both ends.
pub const MAX_SNAPSHOT: usize = 96 * 1024;
const INDICATOR_DISPLAY: &str = "/dev/shm/carrot-indicator-display.json";

/// `encode_snapshot`: optional parts give way, in carrot's order, before the
/// snapshot may exceed its bounded display allocation.
pub fn encode(mut record: Map<String, Value>) -> Result<Vec<u8>, &'static str> {
    if let Some(indicator) = record.get_mut("indicator_display") {
        if indicator["origin"] == "manual_turn" {
            // Older HUD bundles only know the driver-indicator origin.
            indicator["origin"] = json!("manual");
        }
    }
    let size =
        |record: &Map<String, Value>| serde_json::to_vec(record).map_err(|_| "HUD snapshot JSON");
    let mut data = size(&record)?;
    if data.len() > MAX_SNAPSHOT {
        // The optional GPS mark goes before the eyes, the camera or NAV.
        for part in ["events", "alive", "valid", "mono", "received"] {
            if let Some(values) = record.get_mut(part).and_then(Value::as_object_mut) {
                values.remove("gpsLocationExternal");
            }
        }
        data = size(&record)?;
    }
    if data.len() > MAX_SNAPSHOT {
        record.remove("dm_eyes");
        data = size(&record)?;
    }
    if data.len() > MAX_SNAPSHOT {
        // Optional signal metadata must not evict a camera or NAV image.
        record.remove("indicator_display");
        record.remove("signal_display");
        data = size(&record)?;
    }
    if data.len() > MAX_SNAPSHOT {
        record.insert("cameras".into(), json!({}));
        data = size(&record)?;
    }
    if data.len() > MAX_SNAPSHOT {
        record.remove("nav_map_preview");
        data = size(&record)?;
    }
    if data.len() > MAX_SNAPSHOT {
        if let Some(events) = record.get_mut("events").and_then(Value::as_object_mut) {
            events.remove("navRoute");
        }
        data = size(&record)?;
    }
    if data.len() > MAX_SNAPSHOT {
        return Err("HUD snapshot exceeds bounded display allocation");
    }
    Ok(data)
}

fn valid_address(value: &str) -> Option<String> {
    let value = value.trim();
    let (address, scope) = value
        .split_once('%')
        .map_or((value, None), |(address, scope)| (address, Some(scope)));
    if scope.is_some_and(|scope| scope.is_empty() || scope.contains('%')) {
        return None;
    }
    match address.parse::<IpAddr>().ok()? {
        IpAddr::V4(v4)
            if scope.is_none()
                && !v4.is_unspecified()
                && !v4.is_loopback()
                && !v4.is_link_local() =>
        {
            Some(v4.to_string())
        }
        IpAddr::V6(v6)
            if !v6.is_unspecified() && !v6.is_loopback() && !v6.is_unicast_link_local() =>
        {
            Some(scope.map_or_else(|| v6.to_string(), |scope| format!("{v6}%{scope}")))
        }
        _ => None,
    }
}

fn socket_address() -> Option<String> {
    let socket = UdpSocket::bind("0.0.0.0:0").ok()?;
    socket.connect("8.8.8.8:80").ok()?;
    valid_address(&socket.local_addr().ok()?.ip().to_string())
}

fn integer(bytes: Option<Vec<u8>>) -> i64 {
    bytes
        .and_then(|bytes| String::from_utf8(bytes).ok())
        .and_then(|text| text.trim().parse::<f64>().ok())
        .map_or(0, |value| value as i64)
}

/// Our `carrotMan` numbers its fields from @33 on differently from the Jetson's
/// schema (`JetsonCarrotMan`, carrot-wip's layout). Those values move to the
/// Jetson's places; @0 to @32 are the same in both.
fn carrot_man(bytes: &[u8]) -> Result<Vec<u8>, capnp::Error> {
    let message = capnp::serialize::read_message(bytes, capnp::message::ReaderOptions::new())?;
    let mut copy = capnp::message::Builder::new_default();
    copy.set_root(message.get_root::<event::Reader>()?)?;
    let event::CarrotMan(ours) = message.get_root::<event::Reader>()?.which()? else {
        return Ok(capnp::serialize::write_message_to_words(&copy));
    };
    let ours = ours?;
    let mut theirs = capnp::message::Builder::new_default();
    theirs.set_root(ours)?;
    let mut man = theirs.get_root::<jetson_carrot_man::Builder>()?;
    man.set_position_fix_mono_time(ours.get_position_fix_mono_time());
    man.set_position_mono_time(ours.get_position_mono_time());
    man.set_position_source(ours.get_position_source()?);
    man.set_position_heading_valid(ours.get_position_heading_valid());
    man.set_vehicle_navi_curve_current_speed(ours.get_vehicle_navi_curve_current_speed());
    man.set_vehicle_navi_curve_is_ramp(ours.get_vehicle_navi_curve_is_ramp());
    man.set_vehicle_navi_junction_type(ours.get_vehicle_navi_junction_type());
    man.set_vehicle_navi_junction_side(ours.get_vehicle_navi_junction_side());
    man.set_vehicle_navi_junction_distance(ours.get_vehicle_navi_junction_distance());
    man.set_external_route_active(ours.get_external_route_active());
    man.set_vehicle_navi_atc_active(ours.get_vehicle_navi_atc_active());
    man.set_x_spd_posted_kph(ours.get_x_spd_posted_kph());
    // The same bytes, named with our type so the event takes them.
    let moved = theirs.get_root_as_reader::<carrot_man::Reader>()?;
    copy.get_root::<event::Builder>()?.set_carrot_man(moved)?;
    Ok(capnp::serialize::write_message_to_words(&copy))
}

/// Only the C3 fix mark: never the receiver's position or motion.
fn gps_fix(bytes: &[u8]) -> Result<Vec<u8>, capnp::Error> {
    let message = capnp::serialize::read_message(bytes, capnp::message::ReaderOptions::new())?;
    let event = message.get_root::<event::Reader>()?;
    let event::GpsLocationExternal(gps) = event.which()? else {
        return Err(capnp::Error::failed("not gpsLocationExternal".into()));
    };
    let mut copy = capnp::message::Builder::new_default();
    let mut out = copy.init_root::<event::Builder>();
    out.set_log_mono_time(event.get_log_mono_time());
    out.set_valid(event.get_valid());
    out.init_gps_location_external()
        .set_has_fix(gps?.get_has_fix());
    Ok(capnp::serialize::write_message_to_words(&copy))
}

struct Builder {
    subscriber: MultiSubscriber,
    state: State,
    names: Vec<&'static str>,
    cached: Map<String, Value>,
    params: Option<openpilot_params::Params>,
    c4: bool,
    settings: Map<String, Value>,
    next_params: f64,
    release: Option<Value>,
    network: Option<String>,
    next_network: f64,
    label: String,
    next_label: f64,
    camera: Option<Camera>,
    eyes: Option<EyeSource>,
    nav_map: Option<NavPreviewPublisher>,
}
impl Builder {
    fn new(nav_map: bool) -> Result<Self, String> {
        // A service this build does not know is left out, not fatal.
        let names: Vec<&'static str> = SERVICES
            .iter()
            .copied()
            .filter(|name| openpilot_messaging::services::lookup(name).is_some())
            .collect();
        let state = State::new(&names, Options::default()).map_err(|e| e.to_string())?;
        let specifications: Vec<_> = state
            .topics()
            .iter()
            .map(|topic| Subscription {
                endpoint: topic.service.name,
                capacity: topic.service.queue_size,
                polled: topic.polled,
            })
            .collect();
        let subscriber =
            MultiSubscriber::for_runtime(&specifications).map_err(|e| e.to_string())?;
        Ok(Self {
            subscriber,
            state,
            names,
            cached: Map::new(),
            params: openpilot_params::Params::for_runtime().ok(),
            c4: openpilot_hardware_info::for_runtime()
                .get_device_type()
                .is_ok_and(|name| name == "mici"),
            settings: Map::new(),
            next_params: 0.,
            release: crate::jetson_model::selected_release(&crate::jetson_model::library()),
            network: None,
            next_network: 0.,
            label: String::new(),
            next_label: 0.,
            camera: None,
            eyes: None,
            nav_map: nav_map.then(NavPreviewPublisher::default),
        })
    }

    fn param(&self, key: &str) -> Option<Vec<u8>> {
        self.params.as_ref()?.get(key).ok().flatten()
    }

    /// Previews only while a panel can show them: a fresh host panel or the
    /// car's own USB panel, and onroad or in HUD debug.
    fn camera_previews(&mut self, shared: &Arc<Shared>) -> Value {
        let enabled = (shared.host_display() || integer(self.param("ClusterHud")) == 1)
            && (self.param("IsOnroad").is_some_and(|v| v == b"1")
                || integer(self.param("ClusterHudDebug")) >= 1);
        if enabled && self.camera.is_none() {
            match Camera::spawn(shared) {
                Ok(camera) => self.camera = Some(camera),
                Err(error) => eprintln!("jetlink camera previews unavailable: {error}"),
            }
        } else if !enabled {
            self.camera = None;
        }
        self.camera
            .as_ref()
            .map_or_else(|| json!({}), Camera::latest)
    }

    fn in_drive(&self) -> bool {
        self.state.topic("carState").is_ok_and(|topic| {
            topic.alive
                && topic.valid
                && topic.event().is_ok_and(|event| {
                    matches!(event.which(), Ok(event::Which::CarState(Ok(car)))
                        if car.get_gear_shifter() == Ok(car_state::GearShifter::Drive))
                })
        })
    }

    fn packet(&mut self, shared: &Arc<Shared>) -> Result<Vec<u8>, String> {
        let now = super::monotonic();
        let messages = self
            .subscriber
            .receive(Duration::ZERO)
            .map_err(|e| e.to_string())?;
        let mut raw = Vec::with_capacity(messages.len());
        for message in messages {
            if let Some(name) = self.names.get(message.index) {
                let sent = match *name {
                    "carrotMan" => carrot_man(&message.bytes).map(|bytes| STANDARD.encode(bytes)),
                    "gpsLocationExternal" => {
                        gps_fix(&message.bytes).map(|bytes| STANDARD.encode(bytes))
                    }
                    _ => Ok(STANDARD.encode(&message.bytes)),
                };
                let sent = json!(sent.map_err(|e| e.to_string())?);
                self.cached.insert((*name).into(), sent);
            }
            raw.push(message.bytes);
        }
        self.state
            .update_with_clock(&raw, || now)
            .map_err(|e| e.to_string())?;
        if now >= self.next_params {
            self.settings = PARAMS
                .iter()
                .filter_map(|key| {
                    // The C4 menu has no ShowDateTime (its own screen shows no
                    // clock): the external HUD keeps its default clock.
                    let value = if self.c4 && *key == "ShowDateTime" {
                        b"1".to_vec()
                    } else {
                        self.param(key)?
                    };
                    Some(((*key).to_owned(), json!(STANDARD.encode(value))))
                })
                .collect();
            self.next_params = now + 1.;
        }
        if now >= self.next_network {
            self.network = self
                .param("NetworkAddress")
                .and_then(|value| valid_address(&String::from_utf8_lossy(&value)))
                .or_else(socket_address);
            self.next_network = now + 2.;
        }
        if now >= self.next_label {
            let saved = crate::status::read_json(Path::new(crate::status::LINK_STATUS));
            let link = crate::status::read_fresh(Path::new(crate::status::LINK_STATUS), now);
            let model = crate::status::read_fresh(Path::new(crate::status::MODEL_STATUS), now);
            self.label = crate::status::badge(&saved, &link, &model, now)
                .filter(|badge| badge.style == "active")
                .map_or_else(String::new, |badge| badge.text);
            self.next_label = now + 1.;
        }
        let (mut received, mut mono, mut valid, mut alive) =
            (Map::new(), Map::new(), Map::new(), Map::new());
        for topic in self.state.topics() {
            let name = topic.service.name.to_owned();
            received.insert(name.clone(), json!(topic.receive_time));
            mono.insert(name.clone(), json!(topic.log_mono_time));
            // carrot's SubMaster reports an unseen service as valid.
            valid.insert(name.clone(), json!(topic.valid || !topic.seen));
            alive.insert(name, json!(topic.alive));
        }
        let mut record = Map::new();
        record.insert("version".into(), json!(1));
        record.insert("sent".into(), json!(now));
        record.insert("events".into(), Value::Object(self.cached.clone()));
        record.insert("params".into(), Value::Object(self.settings.clone()));
        if let Some(release) = &self.release {
            record.insert("jetson_release".into(), release.clone());
        }
        record.insert("vehicle_network_address".into(), json!(self.network));
        record.insert("external_compute_label".into(), json!(self.label));
        record.insert("received".into(), Value::Object(received));
        record.insert("mono".into(), Value::Object(mono));
        record.insert("valid".into(), Value::Object(valid));
        record.insert("alive".into(), Value::Object(alive));
        record.insert("cameras".into(), self.camera_previews(shared));
        record.insert(
            "signal_display".into(),
            super::signal::signal_packet(now, self.params.as_ref()),
        );
        let indicator = std::fs::read(INDICATOR_DISPLAY)
            .ok()
            .filter(|raw| raw.len() <= 1024)
            .and_then(|raw| serde_json::from_slice::<Value>(&raw).ok())
            .and_then(|value| openpilot_blink::display::clean(&value, now));
        record.insert("indicator_display".into(), json!(indicator));
        let screen_mode_seven = self.settings.get("ClusterHudScreenMode") == Some(&json!("Nw=="));
        if let Some(preview) = self
            .nav_map
            .as_mut()
            .and_then(|nav| nav.packet(screen_mode_seven, now))
        {
            record.insert("nav_map_preview".into(), preview);
        }
        if self.in_drive() {
            // An eye picture that cannot be made leaves the rest of the panel alone.
            if self.eyes.is_none() {
                self.eyes = EyeSource::new().ok();
            }
            if let Some(Ok(Some(value))) = self.eyes.as_mut().map(|eyes| eyes.sample(now)) {
                record.insert("dm_eyes".into(), value);
            }
        }
        encode(record).map_err(str::to_owned)
    }
}

pub(super) fn write_connected(connected: bool) {
    if let Ok(params) = openpilot_params::Params::for_runtime() {
        if let Err(error) = params.put_bool("ClusterHudConnected", connected) {
            eprintln!("jetlink ClusterHudConnected: {error}");
        }
    }
}

pub(super) fn run(shared: &Arc<Shared>, nav_map: bool, log_dir: Option<std::path::PathBuf>) {
    let mut scheduler = DisplayScheduler::new();
    scheduler.update();
    let mut builder = None;
    let mut next_warning = Instant::now();
    while !shared.stopped() {
        let started = Instant::now();
        scheduler.update();
        match shared.connected_param.swap(0, Ordering::AcqRel) {
            1 => write_connected(false),
            2 => write_connected(true),
            _ => {}
        }
        if builder.is_none() {
            match Builder::new(nav_map) {
                Ok(value) => builder = Some(value),
                Err(error) => {
                    if started >= next_warning {
                        crate::diag::log_dedup(
                            log_dir.as_deref(),
                            format!("hud snapshot builder unavailable: {error}"),
                        );
                        next_warning = started + Duration::from_secs(2);
                    }
                }
            }
        }
        if let Some(builder) = &mut builder {
            match builder.packet(shared) {
                Ok(packet) => {
                    if let Ok(mut slot) = shared.packet.lock() {
                        *slot = Some((crate::now_ns(), Arc::new(packet)));
                    }
                }
                Err(error) => {
                    // A transient failure expires the last snapshot; retry here
                    // without disturbing the active model session.
                    if let Ok(mut slot) = shared.packet.lock() {
                        *slot = None;
                    }
                    if started >= next_warning {
                        crate::diag::log_dedup(
                            log_dir.as_deref(),
                            format!("hud snapshot unavailable: {error}"),
                        );
                        next_warning = started + Duration::from_secs(2);
                    }
                }
            }
        }
        super::pause(
            shared,
            Duration::from_millis(100).saturating_sub(started.elapsed()),
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn oversized_snapshots_drop_optional_parts_in_carrots_order() {
        let big = "x".repeat(MAX_SNAPSHOT);
        let mut record = Map::new();
        record.insert("version".into(), json!(1));
        record.insert("events".into(), json!({"carState":"AA=="}));
        record.insert("cameras".into(), json!({"road":{"jpeg":big}}));
        record.insert("signal_display".into(), json!({"version":1}));
        record.insert("indicator_display".into(), json!({"origin":"manual_turn"}));
        let data: Value = serde_json::from_slice(&encode(record).unwrap()).unwrap();
        assert_eq!(data["cameras"], json!({}));
        assert!(data.get("signal_display").is_none());
        assert_eq!(data["events"]["carState"], "AA==");
    }

    #[test]
    fn carrot_man_reaches_the_jetson_in_its_own_places() {
        let mut message = capnp::message::Builder::new_default();
        let mut man = message.init_root::<event::Builder>().init_carrot_man();
        man.set_n_road_limit_speed(80);
        man.set_vehicle_navi_speed(70);
        // Ours alone: none of these may reach a Jetson number.
        man.set_navi_owner("app");
        man.set_navi_sequence(123_456);
        man.set_navi_owner_age_ms(120);
        man.set_navi_safety_age_ms(80);
        man.set_navi_control_allowed(true);
        man.set_external_navigation_connected(true);
        man.set_position_fix_mono_time(987_654_321);
        man.set_position_mono_time(987_654_322);
        man.set_position_source("gps");
        man.set_position_heading_valid(true);
        man.set_vehicle_navi_curve_current_speed(61.5);
        man.set_vehicle_navi_curve_is_ramp(true);
        man.set_vehicle_navi_junction_type(1);
        man.set_vehicle_navi_junction_side(2);
        man.set_vehicle_navi_junction_distance(300);
        man.set_external_route_active(true);
        man.set_x_spd_posted_kph(100);
        let sent = carrot_man(&capnp::serialize::write_message_to_words(&message)).unwrap();
        let read =
            capnp::serialize::read_message(sent.as_slice(), capnp::message::ReaderOptions::new())
                .unwrap();
        let event::CarrotMan(Ok(man)) = read.get_root::<event::Reader>().unwrap().which().unwrap()
        else {
            panic!("carrotMan");
        };
        let mut lens = capnp::message::Builder::new_default();
        lens.set_root(man).unwrap();
        let man = lens
            .get_root_as_reader::<jetson_carrot_man::Reader>()
            .unwrap();
        assert_eq!(man.get_n_road_limit_speed(), 80);
        assert_eq!(man.get_vehicle_navi_speed(), 70);
        assert_eq!(man.get_position_fix_mono_time(), 987_654_321);
        assert_eq!(man.get_position_mono_time(), 987_654_322);
        assert_eq!(man.get_position_source().unwrap(), "gps");
        assert!(man.get_position_heading_valid());
        assert_eq!(man.get_vehicle_navi_curve_current_speed(), 61.5);
        assert!(man.get_vehicle_navi_curve_is_ramp());
        assert_eq!(man.get_vehicle_navi_junction_type(), 1);
        assert_eq!(man.get_vehicle_navi_junction_side(), 2);
        assert_eq!(man.get_vehicle_navi_junction_distance(), 300);
        assert!(man.get_external_route_active());
        assert!(!man.get_vehicle_navi_atc_active());
        assert_eq!(man.get_x_spd_posted_kph(), 100);
    }

    #[test]
    fn gps_carries_the_fix_mark_only() {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_log_mono_time(5);
        let mut gps = event.init_gps_location_external();
        gps.set_has_fix(true);
        gps.set_latitude(37.5);
        let sent = gps_fix(&capnp::serialize::write_message_to_words(&message)).unwrap();
        let mut expected = capnp::message::Builder::new_default();
        let mut event = expected.init_root::<event::Builder>();
        event.set_log_mono_time(5);
        event.init_gps_location_external().set_has_fix(true);
        assert_eq!(sent, capnp::serialize::write_message_to_words(&expected));
    }

    #[test]
    fn manual_turn_is_sent_as_manual_for_older_bundles() {
        let mut record = Map::new();
        record.insert("indicator_display".into(), json!({"origin":"manual_turn"}));
        let data: Value = serde_json::from_slice(&encode(record).unwrap()).unwrap();
        assert_eq!(data["indicator_display"]["origin"], "manual");
    }

    #[test]
    fn network_addresses_reject_unusable_ones() {
        assert_eq!(
            valid_address(" 192.168.0.5\n").as_deref(),
            Some("192.168.0.5")
        );
        assert_eq!(valid_address("127.0.0.1"), None);
        assert_eq!(valid_address("169.254.1.1"), None);
        assert_eq!(valid_address("fe80::1%wlan0"), None);
    }
}
