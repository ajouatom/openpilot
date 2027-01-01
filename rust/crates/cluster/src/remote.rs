//! Cluster HUD drawn from Jetlink HUD snapshots (wire message 0x4000) on a
//! device that is not the comma: the Jetlink phone app renders the driving
//! screen itself and sends the frame to its own TURZX panel.
//!
//! The Rust form of `tools/jetlink/hud.py`: the snapshot's params feed a
//! private Params directory and its cereal events feed a mirrored `SubMaster`
//! (`RemoteSubMaster`), so the comma's live projection and renderer run as is.
use crate::{
    live,
    models::ClusterUiState,
    renderer::{CaptureOptions, ClusterUiRenderer, Options, RenderedFrame, StatsProvider, SystemStats},
    runtime_preferences::{Reader, Snapshot},
};
use base64::{engine::general_purpose::STANDARD, Engine};
use num_traits::ToPrimitive;
use openpilot_messaging::state::Mirror;
use openpilot_params::Params;
use serde_json::{Map, Value};
use std::{
    collections::HashMap,
    path::{Path, PathBuf},
};

/// Same bound as the comma's encoder (`hud::snapshot::MAX_SNAPSHOT`).
pub const MAX_SNAPSHOT: usize = 96 * 1024;
/// No snapshot for this long: every vehicle service reads as lost.
const STALE_SECONDS: f64 = 1.0;
/// Labels the HUD may show for the external compute (`hud.py`).
const LABELS: [&str; 3] = ["jetSON", "MAC", "Jetlink"];

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("HUD snapshot: {0}")]
    Snapshot(&'static str),
    #[error(transparent)]
    Json(#[from] serde_json::Error),
    #[error(transparent)]
    Live(#[from] live::Error),
    #[error(transparent)]
    Messaging(#[from] openpilot_messaging::state::Error),
    #[error(transparent)]
    Params(#[from] openpilot_params::Error),
    #[error(transparent)]
    Render(#[from] crate::renderer::Error),
}
pub type Result<T> = std::result::Result<T, Error>;

/// One decoded snapshot, applied at the next frame.
struct Pending {
    received: f64,
    record: Map<String, Value>,
}

pub struct RemoteHud {
    input: live::Input,
    renderer: ClusterUiRenderer,
    params: Params,
    params_dir: PathBuf,
    written: HashMap<String, Vec<u8>>,
    generations: HashMap<String, u64>,
    pending: Option<Pending>,
    last_received: Option<f64>,
    attached_car_params: Option<Vec<u8>>,
    preferences: Snapshot,
    label: String,
    network: Option<String>,
    frames: Vec<f64>,
    camera: std::sync::Arc<crate::camera::remote::Feed>,
    /// Last indicator record's comma stamp and its time in this device's
    /// clock (`blink_display.Remote`).
    indicator: Option<(f64, f64)>,
    /// Last signal observation (session, comma timestamp, frame) and its
    /// time in this device's clock (`RemoteSignals`).
    signal: Option<((String, f64, u64), f64)>,
    /// The comma's CPU, memory and disk for the system panel (`hud.py`'s
    /// `VehicleSystemStats`), not this phone's.
    stats: std::sync::Arc<std::sync::Mutex<SystemStats>>,
}

/// The system panel's figures from the comma's `deviceState`.
struct CommaStats(std::sync::Arc<std::sync::Mutex<SystemStats>>);
impl StatsProvider for CommaStats {
    fn sample(&mut self, _now: f64) -> SystemStats {
        self.0.lock().map(|stats| stats.clone()).unwrap_or_default()
    }
    fn close(&mut self) {}
}

fn device_stats(bytes: &[u8]) -> Option<SystemStats> {
    use openpilot_cereal::log_capnp::event;
    let message =
        capnp::serialize::read_message(&mut &bytes[..], capnp::message::ReaderOptions::new())
            .ok()?;
    let root = message.get_root::<event::Reader<'_>>().ok()?;
    let event::DeviceState(Ok(device)) = root.which().ok()? else {
        return None;
    };
    let cores: Vec<Option<f64>> = device
        .get_cpu_usage_percent()
        .ok()?
        .iter()
        .map(|value| Some(f64::from(value)))
        .collect();
    let count = cores.len().to_f64().filter(|count| *count > 0.0);
    let cpu = count.map(|count| cores.iter().flatten().sum::<f64>() / count);
    let free = f64::from(device.get_free_space_percent());
    Some(SystemStats {
        memory_used_percent: Some(f64::from(device.get_memory_usage_percent())),
        cpu_core_percents: cores,
        cpu_used_percent: cpu,
        disk_used_percent: (0.0..=100.0).contains(&free).then_some(100.0 - free),
        ..SystemStats::default()
    })
}

/// The phone gets no nav-model map: screen 7 would wait for it for ever.
fn phone_screen(mode: i64) -> i64 {
    if mode == crate::config::CLUSTER_SCREEN_MODE_NAV_MODEL {
        0
    } else {
        mode
    }
}

impl RemoteHud {
    /// `root` holds the comma's asset tree (`openpilot/selfdrive/...`);
    /// `params_dir` is a private directory for the mirrored Params.
    ///
    /// # Errors
    /// Returns Params or subscription initialization failure.
    pub fn new(root: &Path, params_dir: &Path, width: i32, height: i32) -> Result<Self> {
        std::fs::create_dir_all(params_dir).map_err(openpilot_params::Error::from)?;
        let params = Params::for_runtime_at(params_dir)?;
        // Only this renderer reads these Params; the panel is always on.
        params.put("ClusterHud", b"1")?;
        let preferences = Reader::new(Some(Params::for_runtime_at(params_dir)?)).snapshot();
        let options = Options {
            width,
            height,
            target_fps: 0,
            theme_mode: preferences.theme.into(),
            language: preferences.display.language.into(),
            is_metric: preferences.display.is_metric,
            screen_mode: phone_screen(preferences.screen_mode),
            panel_layout: preferences.panel_layout,
            ..Options::default()
        };
        let mut input = live::Input::detached(live::monotonic()?)?;
        input.set_hud_debug_mode(preferences.gate.mode);
        let camera = std::sync::Arc::new(crate::camera::remote::Feed::default());
        let mut renderer = ClusterUiRenderer::new(root, options);
        renderer.use_remote_camera(std::sync::Arc::clone(&camera));
        // The phone has no comma shm/data: the indicator line comes from the
        // snapshot and the weather cache sits beside the mirrored params.
        openpilot_ui_core::indicator_display::set_remote(None);
        crate::renderer::gear_weather_cache(
            params_dir.parent().unwrap_or(params_dir).join("ev6_weather_cache.json"),
        );
        let stats = std::sync::Arc::default();
        renderer.set_stats_provider(Box::new(CommaStats(std::sync::Arc::clone(&stats))));
        Ok(Self {
            input,
            renderer,
            params,
            params_dir: params_dir.into(),
            written: HashMap::new(),
            generations: HashMap::new(),
            pending: None,
            last_received: None,
            attached_car_params: None,
            preferences,
            label: String::new(),
            network: None,
            frames: Vec::new(),
            camera,
            indicator: None,
            signal: None,
            stats,
        })
    }

    /// Shows the comma's navigation media (0x4001, `carrot_navi_v1`), with
    /// `decoder` for its H.264 map video.
    pub fn attach_navi(&mut self, decoder: crate::media::decoder::Factory) {
        self.input.attach_media(crate::media::MediaInput::remote(decoder));
    }

    /// One 0x4001 piece from the comma; whole events reach the media input.
    ///
    /// # Errors
    /// Returns the clock failure only; bad pieces are dropped.
    pub fn feed_navi(&mut self, packet: &[u8]) -> Result<()> {
        let now = live::monotonic()?;
        if let Some(media) = self.input.media_mut() {
            media.push_fragment(packet, now);
        }
        Ok(())
    }

    /// Opens the drawing surface; call on the thread that renders.
    ///
    /// # Errors
    /// Returns the native window or font initialization error.
    pub fn open(&mut self) -> Result<()> {
        Ok(self.renderer.open(true)?)
    }

    /// Accepts one snapshot (the 0x4000 payload). Decoding errors leave the
    /// previous snapshot in place.
    ///
    /// # Errors
    /// Returns an oversized, malformed or unknown-version snapshot.
    pub fn feed(&mut self, payload: &[u8]) -> Result<()> {
        if payload.len() > MAX_SNAPSHOT {
            return Err(Error::Snapshot("exceeds bounded display allocation"));
        }
        let Value::Object(record) = serde_json::from_slice(payload)? else {
            return Err(Error::Snapshot("not an object"));
        };
        if record.get("version").and_then(Value::as_i64) != Some(1) {
            return Err(Error::Snapshot("unsupported version"));
        }
        if !record.get("sent").is_some_and(Value::is_number) {
            return Err(Error::Snapshot("missing send time"));
        }
        self.pending = Some(Pending {
            received: live::monotonic()?,
            record,
        });
        Ok(())
    }

    /// Draws one frame from the latest snapshot. `utc_offset_seconds` is the
    /// phone's local time offset for the HUD clock.
    ///
    /// # Errors
    /// Returns malformed event data or drawing failures.
    pub fn render(&mut self, utc_offset_seconds: i32) -> Result<RenderedFrame> {
        let state = self.frame(utc_offset_seconds)?;
        Ok(self.renderer.render_to_rgba_bytes(
            &state,
            CaptureOptions {
                portrait_upload: false,
                output_width: None,
                output_height: None,
            },
        )?)
    }

    /// [`Self::render`] as PNG, for host checks.
    ///
    /// # Errors
    /// Returns malformed event data or drawing failures.
    pub fn render_png(&mut self, utc_offset_seconds: i32) -> Result<Vec<u8>> {
        let state = self.frame(utc_offset_seconds)?;
        Ok(self.renderer.render_to_png_bytes(&state, false)?)
    }

    /// The projected state for this frame (also used by host tests).
    ///
    /// # Errors
    /// Returns malformed event data.
    pub fn frame(&mut self, utc_offset_seconds: i32) -> Result<ClusterUiState> {
        let now = live::monotonic()?;
        if let Some(pending) = self.pending.take() {
            self.apply(pending)?;
        } else if self
            .last_received
            .is_none_or(|received| now - received > STALE_SECONDS)
        {
            self.input.subscriber.state.mirror_lost();
            openpilot_ui_core::signal_display::set_remote(false, Value::Null);
            openpilot_ui_core::indicator_display::set_remote(None);
        } else {
            // Nothing new: keep alive/valid, apply no event twice.
            self.input.subscriber.state.mirror(&[])?;
        }
        let mut state = self.input.project_at(now)?;
        self.renderer.set_utc_offset(Some(utc_offset_seconds));
        self.adorn(&mut state, now, utc_offset_seconds);
        Ok(state)
    }

    fn apply(&mut self, pending: Pending) -> Result<()> {
        let Pending { received, record } = pending;
        let sent = record.get("sent").and_then(Value::as_f64).unwrap_or(received);
        let shift = received - sent;
        if let Some(Value::Object(params)) = record.get("params") {
            self.write_params(params)?;
        }
        self.label = record
            .get("external_compute_label")
            .and_then(Value::as_str)
            .filter(|label| LABELS.contains(label))
            .unwrap_or_default()
            .into();
        self.network = record
            .get("vehicle_network_address")
            .and_then(Value::as_str)
            .map(str::to_owned);
        let empty = Map::new();
        let section = |name: &str| record.get(name).and_then(Value::as_object).unwrap_or(&empty);
        let (events, valid, alive, times, mono) = (
            section("events"),
            section("valid"),
            section("alive"),
            section("received"),
            section("mono"),
        );
        let mut decoded = Vec::new();
        let mut names = Vec::new();
        for topic in self.input.subscriber.state.topics() {
            let name = topic.service.name;
            if !alive.contains_key(name) && !valid.contains_key(name) {
                continue;
            }
            let generation = mono.get(name).and_then(Value::as_u64).unwrap_or(0);
            let fresh = events.contains_key(name) && self.generations.get(name) != Some(&generation);
            let bytes = if fresh {
                let text = events[name]
                    .as_str()
                    .ok_or(Error::Snapshot("event is not base64 text"))?;
                Some(
                    STANDARD
                        .decode(text)
                        .map_err(|_| Error::Snapshot("event is not base64"))?,
                )
            } else {
                None
            };
            names.push((name, generation));
            decoded.push(bytes);
        }
        let entries: Vec<Mirror<'_>> = names
            .iter()
            .zip(&decoded)
            .map(|(&(name, generation), bytes)| {
                let time = times.get(name).and_then(Value::as_f64).unwrap_or(0.0);
                Mirror {
                    name,
                    event: bytes.as_deref(),
                    valid: valid.get(name).and_then(Value::as_bool).unwrap_or(false),
                    alive: alive.get(name).and_then(Value::as_bool).unwrap_or(false),
                    receive_time: if time > 0.0 { time + shift } else { 0.0 },
                    log_mono_time: shift_nanos(generation, shift),
                }
            })
            .collect();
        self.input.subscriber.state.mirror(&entries)?;
        if let Some(stats) = names
            .iter()
            .zip(&decoded)
            .find(|((name, _), _)| *name == "deviceState")
            .and_then(|(_, bytes)| bytes.as_deref())
            .and_then(device_stats)
        {
            if let Ok(mut slot) = self.stats.lock() {
                *slot = stats;
            }
        }
        for ((name, generation), bytes) in names.into_iter().zip(&decoded) {
            if bytes.is_some() {
                self.generations.insert(name.to_owned(), generation);
            }
        }
        if let Some(cameras) = record.get("cameras") {
            self.camera.publish(cameras, sent, shift);
        }
        self.signal_display(record.get("signal_display"), sent, received);
        self.indicator_display(record.get("indicator_display"), sent, received);
        self.last_received = Some(received);
        Ok(())
    }

    /// `blink_display.Remote.read`: the comma's indicator record with its
    /// stamp moved to this device's clock.
    fn indicator_display(&mut self, value: Option<&Value>, sent: f64, received: f64) {
        use openpilot_ui_core::indicator_display::{clean, set_remote};
        let Some(value) = value.and_then(|value| clean(value, sent)) else {
            set_remote(None);
            return;
        };
        let mut stamp = received - (sent - value.stamp);
        // Repeated packets never renew the source observation's lifetime.
        if let Some((key, previous)) = self.indicator {
            if key.to_bits() == value.stamp.to_bits() {
                stamp = stamp.min(previous);
            }
        }
        self.indicator = Some((value.stamp, stamp));
        set_remote(Some(serde_json::json!({
            "version": 1,
            "stamp": stamp,
            "state": value.state,
            "origin": value.origin,
            "direction": value.direction,
            "reason": value.reason,
            "lamp": value.lamp,
        })));
    }

    /// `hud_signal.py`'s `RemoteSignals.record`: the comma's traffic-light
    /// observation in this device's clock, for the camera overlay.
    fn signal_display(&mut self, value: Option<&Value>, sent: f64, received: f64) {
        let Some(value) = value.filter(|value| value["version"] == 1) else {
            openpilot_ui_core::signal_display::set_remote(false, Value::Null);
            return;
        };
        let enabled = value["enabled"] == true;
        let mut record = value["record"].clone();
        let key = (
            record["session"].as_str().map(str::to_owned),
            record["timestamp"].as_f64().filter(|stamp| stamp.is_finite()),
            record["frame_id"].as_u64(),
        );
        let (Some(session), Some(timestamp), Some(frame)) = key else {
            openpilot_ui_core::signal_display::set_remote(enabled, Value::Null);
            return;
        };
        let key = (session, timestamp, frame);
        let mut stamp = received - (sent - timestamp);
        // A repeated observation never gets a later capture time from
        // arrival jitter.
        if let Some((previous, previous_stamp)) = &self.signal {
            if *previous == key {
                stamp = stamp.min(*previous_stamp);
            }
        }
        record["timestamp"] = serde_json::json!(stamp);
        self.signal = Some((key, stamp));
        openpilot_ui_core::signal_display::set_remote(enabled, record);
    }

    fn write_params(&mut self, params: &Map<String, Value>) -> Result<()> {
        let mut changed = false;
        for (key, value) in params {
            if key == "ClusterHud" {
                continue;
            }
            let Some(text) = value.as_str() else { continue };
            let Ok(bytes) = STANDARD.decode(text) else { continue };
            if openpilot_params::metadata(key).is_none() {
                continue;
            }
            if self.written.get(key) != Some(&bytes) {
                self.params.put(key, &bytes)?;
                self.written.insert(key.clone(), bytes);
                changed = true;
            }
        }
        let gone: Vec<String> = self
            .written
            .keys()
            .filter(|key| !params.contains_key(*key))
            .cloned()
            .collect();
        for key in gone {
            self.params.remove(&key)?;
            self.written.remove(&key);
            changed = true;
        }
        if changed {
            self.refresh_preferences()?;
        }
        Ok(())
    }

    fn refresh_preferences(&mut self) -> Result<()> {
        let preferences =
            Reader::new(Some(Params::for_runtime_at(&self.params_dir)?)).snapshot();
        self.renderer.set_theme_mode(preferences.theme);
        self.renderer.set_screen_mode(phone_screen(preferences.screen_mode));
        self.renderer.set_panel_layout(preferences.panel_layout);
        self.renderer
            .set_display_preferences(preferences.display.language, preferences.display.is_metric);
        self.input.set_hud_debug_mode(preferences.gate.mode);
        self.input.set_debug_panels_enabled(
            preferences.screen_mode == 1,
            matches!(preferences.screen_mode, 3 | 4),
            false,
        );
        let car_params = self.written.get("CarParams").cloned();
        if car_params.is_some() && car_params != self.attached_car_params {
            self.input
                .attach_params(Params::for_runtime_at(&self.params_dir)?, None);
            self.attached_car_params = car_params;
        }
        self.preferences = preferences;
        Ok(())
    }

    fn adorn(&mut self, state: &mut ClusterUiState, now: f64, utc_offset_seconds: i32) {
        let active = &self.preferences;
        state.radar_info_mode = active.radar.info;
        state.radar_display_mode = active.radar.display;
        state.radar_source_color_mode = active.radar.color;
        state.camera_view_mode = active.camera_view_mode;
        state.center_clock_text = active.clock_visible.then(|| {
            let offset = chrono::FixedOffset::east_opt(utc_offset_seconds)
                .unwrap_or_else(|| chrono::FixedOffset::east_opt(0).expect("zero offset"));
            chrono::Utc::now()
                .with_timezone(&offset)
                .format("%H:%M:%S")
                .to_string()
        });
        state.network_address.clone_from(&self.network);
        state.network_connected = self.network.is_some();
        state.external_compute_label.clone_from(&self.label);
        self.frames.retain(|time| now - time < 2.0);
        self.frames.push(now);
        let span = now - self.frames[0];
        state.actual_fps = (span > 0.0)
            .then(|| (self.frames.len() - 1).to_f64())
            .flatten()
            .map(|count| count / span);
    }

    /// # Errors
    /// Returns renderer shutdown failure.
    pub fn close(&mut self) -> Result<()> {
        Ok(self.renderer.close()?)
    }
}

fn shift_nanos(mono: u64, shift: f64) -> u64 {
    if mono == 0 {
        return 0;
    }
    mono.to_f64()
        .map(|mono| mono + shift * 1e9)
        .and_then(|shifted| shifted.round_ties_even().to_u64())
        .unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 7 draws the map of mapsd, which stays on the comma.
    #[test]
    fn the_nav_model_screen_is_the_ordinary_one_on_a_phone() -> Result<()> {
        let root = tempfile::tempdir().map_err(openpilot_params::Error::from)?;
        let params_dir = root.path().join("params");
        Params::for_runtime_at(&params_dir)?.put("ClusterHudScreenMode", b"7")?;
        let mut hud = RemoteHud::new(root.path(), &params_dir, 1920, 480)?;
        assert_eq!(hud.renderer.screen_mode, 0);
        for (sent, shown) in [("Ng==", 6), ("Nw==", 0)] {
            let params = serde_json::json!({ "ClusterHudScreenMode": sent });
            hud.write_params(params.as_object().expect("an object"))?;
            assert_eq!(hud.renderer.screen_mode, shown);
        }
        Ok(())
    }
}
