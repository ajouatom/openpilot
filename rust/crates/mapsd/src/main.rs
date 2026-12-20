//! openpilot-mapsd: carrot's `selfdrive/navigation/mapsd.py`. Renders the
//! N16 route map while something wants it (an eGPU, a navigation graph, the
//! cluster HUD's nav-model view, a Carrot Web page) and a route, a position
//! and a fresh instruction exist; black otherwise. The image also goes to a
//! small PNG preview with the reason for what it shows.
use openpilot_cereal::{car_capnp::car_state, custom_capnp::carrot_man, log_capnp::event};
use openpilot_logging::{
    log_site,
    producer::{Factory, Logger},
    record::Record,
    Fields, Value,
};
use openpilot_mapsd::{
    display,
    heading::FusedHeading,
    output::{self, Map, DEMAND_PATH, MAP_BYTES},
    policy::{map_retry_policy, CarrotManNavi, StockNavi, TURN_PROBE_INTERVAL_S},
    preview,
    remote::{Archive, Mapbox},
    renderer::{MapRenderer, Position},
    route::{car_pose, usable_route, RouteSelection, RouteTracker, MAX_ROUTE_POINTS},
    tiles::{HybridTiles, Remote},
    vehicle_navi_route::{
        primary_maneuver, ramp_status_path, turn_status_path, write_status, Maneuver, TileView,
        VehicleNaviRouteSynthesizer,
    },
    Error,
};
use openpilot_messaging::{runtime::SubMaster, state::Options};
use openpilot_navd::position::{CarPark, CarrotFix, GpsFix, ParkedPosition, Sample};
use std::{
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    time::Duration,
};

fn monotonic() -> f64 {
    let t = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
    t.tv_sec as f64 + t.tv_nsec as f64 * 1e-9
}

enum Source {
    Mapbox(Mapbox),
    Archive(Archive),
}
impl Remote for Source {
    fn version(&mut self) -> Result<Option<String>, Error> {
        match self {
            Self::Mapbox(r) => r.version(),
            Self::Archive(r) => r.version(),
        }
    }
    fn fetch(&mut self, z: u8, x: u64, y: u64) -> Result<Option<Vec<u8>>, Error> {
        match self {
            Self::Mapbox(r) => r.fetch(z, x, y),
            Self::Archive(r) => r.fetch(z, x, y),
        }
    }
}

/// Why the route map was or was not drawn, summarised every 30 s while
/// something wants the map or stock navigation is active: a `mapsdStatus`
/// event in the rlog and a line on the console. Without it a drive cannot
/// tell a black map from a real one.
#[derive(Default)]
struct Status {
    since: f64,
    counts: Vec<(&'static str, i128)>,
    /// carrot's `synth_failure`: why the stock-navi route was not drawn
    /// (`route_match` alone hides whether the car, the turn or the pose failed).
    synth_failures: Vec<(&'static str, i128)>,
}

fn bump(counts: &mut Vec<(&'static str, i128)>, name: &'static str) {
    match counts.iter_mut().find(|(n, _)| *n == name) {
        Some((_, n)) => *n += 1,
        None => counts.push((name, 1)),
    }
}

impl Status {
    const INTERVAL: f64 = 30.;

    fn count(
        &mut self,
        reason: &'static str,
        synth_failure: Option<&'static str>,
        tiles: &str,
        now: f64,
        logger: Option<&mut Logger>,
    ) {
        if self.counts.is_empty() {
            self.since = now;
        }
        bump(&mut self.counts, reason);
        if let Some(failure) = synth_failure {
            bump(&mut self.synth_failures, failure);
        }
        if now - self.since < Self::INTERVAL {
            return;
        }
        let mut summary: Vec<String> = self
            .counts
            .iter()
            .map(|(name, n)| format!("{name}={n}"))
            .collect();
        summary.extend(
            self.synth_failures
                .iter()
                .map(|(name, n)| format!("synth_failure.{name}={n}")),
        );
        eprintln!(
            "mapsd: maps in the last {:.0} s (tiles from {tiles}): {}",
            now - self.since,
            summary.join(" ")
        );
        if let Some(logger) = logger {
            let mut fields = Fields::default();
            for (name, n) in &self.counts {
                fields.insert((*name).to_owned(), Value::Integer(*n));
            }
            if !self.synth_failures.is_empty() {
                let mut failures = Fields::default();
                for (name, n) in &self.synth_failures {
                    failures.insert((*name).to_owned(), Value::Integer(*n));
                }
                fields.insert("synth_failure".to_owned(), Value::Object(failures));
            }
            fields.insert("seconds".to_owned(), Value::Float(now - self.since));
            fields.insert("tiles".to_owned(), Value::Text(tiles.to_owned()));
            // Evidence only: a logging failure must not stop the map.
            if let Ok(record) = Record::event("mapsdStatus", Vec::new(), fields) {
                let _ = logger.emit(log_site!(), record);
            }
        }
        self.counts.clear();
        self.synth_failures.clear();
    }
}

fn text(params: &openpilot_params::Params, key: &str) -> String {
    params
        .get(key)
        .ok()
        .flatten()
        .map(|v| String::from_utf8_lossy(&v).trim().to_owned())
        .unwrap_or_default()
}

fn mapbox_token(params: &openpilot_params::Params) -> String {
    std::env::var("MAPBOX_TOKEN")
        .ok()
        .map(|t| t.trim().to_owned())
        .filter(|t| !t.is_empty())
        .unwrap_or_else(|| text(params, "MapboxPublicKey"))
}

// Compare the token itself, not just its length, but only log the source kind.
#[derive(PartialEq)]
enum TileConfig {
    Mapbox(String),
    Archive(String),
    Offline,
}

impl TileConfig {
    fn read(params: &openpilot_params::Params) -> Self {
        let token = mapbox_token(params);
        if !token.is_empty() {
            return Self::Mapbox(token);
        }
        let url = text(params, "MapTilesUrl");
        if url.starts_with("https://") || url.starts_with("http://") {
            Self::Archive(url)
        } else {
            Self::Offline
        }
    }

    fn connect(&self) -> Option<Source> {
        match self {
            Self::Mapbox(token) => Some(Source::Mapbox(Mapbox::new(token.clone()))),
            Self::Archive(url) => Some(Source::Archive(Archive::new(url.clone()))),
            Self::Offline => None,
        }
    }

    fn label(&self) -> &'static str {
        match self {
            Self::Mapbox(_) => "mapbox",
            Self::Archive(_) => "url",
            Self::Offline => "none",
        }
    }
}

fn store_root() -> PathBuf {
    if Path::new("/TICI").exists() {
        PathBuf::from("/data/navigation/tiles")
    } else {
        PathBuf::from(std::env::var("HOME").unwrap_or_default()).join(".comma/navigation/tiles")
    }
}

fn tile_store(config: &TileConfig) -> Result<HybridTiles<Source>, Error> {
    let clock: Box<dyn FnMut() -> f64 + Send> = Box::new(monotonic);
    HybridTiles::new(&store_root(), config.connect(), clock)
}

/// What the shared parked-position fusion (`openpilot_navd::position`) reads,
/// as mapsd.py's SubMaster gives it.
fn sample(sub: &SubMaster, now: f64) -> Sample {
    let state = &sub.state;
    let mut sample = Sample {
        now,
        ..Sample::default()
    };
    if let Ok(topic) = state.topic("carrotMan") {
        if topic.seen {
            if let Some(event::Which::CarrotMan(Ok(c))) =
                topic.event().ok().and_then(|e| e.which().ok())
            {
                let c: carrot_man::Reader = c;
                sample.carrot = Some(CarrotFix {
                    valid: topic.valid,
                    received: topic.receive_time,
                    position_source_empty: c
                        .get_position_source()
                        .ok()
                        .and_then(|s| s.to_str().ok())
                        .unwrap_or("")
                        .is_empty(),
                    heading_valid: c.get_position_heading_valid(),
                    fix_mono_ns: c.get_position_fix_mono_time(),
                    position_mono_ns: c.get_position_mono_time(),
                    latitude: f64::from(c.get_x_pos_lat()),
                    longitude: f64::from(c.get_x_pos_lon()),
                    angle: f64::from(c.get_x_pos_angle()),
                    speed: f64::from(c.get_x_pos_speed()),
                });
            }
        }
    }
    for name in ["gpsLocation", "gpsLocationExternal"] {
        let Ok(topic) = state.topic(name) else {
            continue;
        };
        if !topic.seen {
            continue;
        }
        let Ok(e) = topic.event() else { continue };
        let gps = match e.which() {
            Ok(event::Which::GpsLocation(Ok(g))) | Ok(event::Which::GpsLocationExternal(Ok(g))) => {
                g
            }
            _ => continue,
        };
        sample.gps.push(GpsFix {
            valid: topic.valid,
            has_fix: gps.get_has_fix(),
            received: topic.receive_time,
            log_mono_time: topic.log_mono_time,
            latitude: gps.get_latitude(),
            longitude: gps.get_longitude(),
            bearing: f64::from(gps.get_bearing_deg()),
            speed: f64::from(gps.get_speed()),
        });
    }
    if let Ok(topic) = state.topic("carState") {
        if topic.seen {
            if let Some(event::Which::CarState(Ok(car))) =
                topic.event().ok().and_then(|e| e.which().ok())
            {
                sample.car = Some(CarPark {
                    valid: topic.valid,
                    alive: topic.alive,
                    received: topic.receive_time,
                    park: car.get_gear_shifter() == Ok(car_state::GearShifter::Park),
                    standstill: car.get_standstill(),
                    v_ego: f64::from(car.get_v_ego()),
                });
            }
        }
    }
    sample
}

/// The newest `livePose` yaw rate, (receive time, deg/s turning right), when
/// it is new this loop and the pose filter trusts its sensors.
fn yaw_rate(sub: &SubMaster) -> Option<(f64, f64)> {
    let topic = sub.state.topic("livePose").ok()?;
    if !topic.updated || !topic.valid {
        return None;
    }
    let event::Which::LivePose(Ok(pose)) = topic.event().ok()?.which().ok()? else {
        return None;
    };
    if !pose.get_sensors_o_k() {
        return None;
    }
    // Device frame: z points down, so a positive z rate turns right.
    let z = pose.get_angular_velocity_device().ok()?.get_z();
    Some((topic.receive_time, f64::from(z).to_degrees()))
}

/// mapsd.py's demand, checked once a second: an eGPU, a Jetlink/driving nav
/// graph (DEMAND_PATH), the cluster HUD's nav-model view, or a web page.
fn demand(params: &openpilot_params::Params) -> bool {
    let model = std::fs::metadata(DEMAND_PATH)
        .and_then(|m| m.modified())
        .ok()
        .and_then(|m| std::time::SystemTime::now().duration_since(m).ok())
        .is_some_and(|age| age < Duration::from_secs(3));
    params.get_bool("UsbGpuActive").unwrap_or(false)
        || model
        || text(params, "ClusterHudScreenMode") == "7"
        || preview::fresh(Path::new(preview::WEB_DEMAND_PATH))
}

/// mapsd.py's map failure: count it, back off per `map_retry_policy` and say
/// whether the decoded tiles and the tile source must be rebuilt.
fn map_failed(error: &Error, what: &str, failures: &mut u32, retry_at: &mut f64) -> bool {
    *failures += 1;
    let (delay, reset) = map_retry_policy(error, *failures);
    eprintln!(
        "mapsd: {what} unavailable ({error}); retry in {delay:.0} seconds, \
         failures={failures}, reset={reset}"
    );
    *retry_at = monotonic() + delay;
    reset
}

/// A seen, valid topic's alive flag and event.
fn valid_event<'a>(sub: &'a SubMaster, name: &str) -> Option<(bool, event::Reader<'a>)> {
    let topic = sub.state.topic(name).ok().filter(|t| t.seen && t.valid)?;
    Some((topic.alive, topic.event().ok()?))
}

/// What mapsd.py's `stock_navi_map_active` reads from the bus.
fn stock_navi(sub: &SubMaster, enabled: bool, no_route: bool, fresh_tbt: bool) -> StockNavi {
    let mut gate = StockNavi {
        enabled,
        no_route,
        fresh_tbt,
        ..StockNavi::default()
    };
    if let Some((true, e)) = valid_event(sub, "carrotNavi") {
        if let Ok(event::Which::CarrotNavi(Ok(navi))) = e.which() {
            gate.carrot_navi_connected = navi.get_connected();
        }
    }
    if let Some((_, e)) = valid_event(sub, "carrotMan") {
        if let Ok(event::Which::CarrotMan(Ok(c))) = e.which() {
            gate.carrot_man = Some(CarrotManNavi {
                vehicle_navi_available: c.get_vehicle_navi_available(),
                x_turn_info: c.get_x_turn_info(),
                goal: c.get_n_go_pos_dist() > 0 || c.get_n_go_pos_time() > 0,
                external_route_active: c.get_external_route_active(),
            });
        }
    }
    if let Some((_, e)) = valid_event(sub, "carState") {
        if let Ok(event::Which::CarState(Ok(car))) = e.which() {
            gate.guidance_only = matches!(car.get_vehicle_navi_turn_info(), 9 | 10);
        }
    }
    gate
}

fn capnp_text(value: capnp::Result<capnp::text::Reader<'_>>) -> &str {
    value.ok().and_then(|t| t.to_str().ok()).unwrap_or("")
}

/// navInstructionCarrot's maneuver (carrot `_extract_primary_maneuver`).
fn maneuver(sub: &SubMaster) -> Option<Maneuver> {
    let (_, e) = valid_event(sub, "navInstructionCarrot")?;
    let Ok(event::Which::NavInstructionCarrot(Ok(i))) = e.which() else {
        return None;
    };
    let first = i
        .get_all_maneuvers()
        .ok()
        .filter(|all| all.len() > 0)
        .map(|all| all.get(0));
    primary_maneuver(
        first.map(|m| {
            (
                capnp_text(m.get_type()),
                capnp_text(m.get_modifier()),
                f64::from(m.get_distance()),
            )
        }),
        (
            capnp_text(i.get_maneuver_type()),
            capnp_text(i.get_maneuver_modifier()),
            f64::from(i.get_maneuver_distance()),
        ),
    )
}

/// The map panel's downloads on their own thread (it inherits the little
/// cores and nice 15). The loop only says where the car is and which style
/// the panel wants; None stops the downloads.
type PanelTarget = Option<(display::Style, (f64, f64))>;

struct PanelTiles {
    /// (Mapbox token, target)
    shared: Arc<std::sync::Mutex<(String, PanelTarget)>>,
}

impl PanelTiles {
    fn start(stop: Arc<AtomicBool>) -> std::io::Result<Self> {
        let shared = Arc::new(std::sync::Mutex::new((String::new(), None)));
        let worker = Arc::clone(&shared);
        std::thread::Builder::new()
            .name("mapsd-panel".into())
            .spawn(move || {
                let mut fetcher = display::Fetcher::new(String::new(), display::store_root());
                while !stop.load(Ordering::Relaxed) {
                    let (token, target) = match worker.lock() {
                        Ok(state) => state.clone(),
                        Err(_) => return,
                    };
                    if token != fetcher.token() {
                        fetcher = display::Fetcher::new(token, display::store_root());
                    }
                    let fetched = target.is_some_and(|(style, (longitude, latitude))| {
                        fetcher.step(style, longitude, latitude, monotonic())
                    });
                    // Back to back while tiles are missing, else 5 checks a second.
                    if !fetched {
                        std::thread::sleep(Duration::from_millis(200));
                    }
                }
            })?;
        Ok(Self { shared })
    }

    fn set_token(&self, config: &TileConfig) {
        if let Ok(mut state) = self.shared.lock() {
            match config {
                TileConfig::Mapbox(token) => state.0.clone_from(token),
                _ => state.0.clear(),
            }
        }
    }

    fn aim(&self, target: PanelTarget) {
        if let Ok(mut state) = self.shared.lock() {
            state.1 = target;
        }
    }
}

/// Auxiliary work shares only the little cores, at normal priority: never
/// compete with camera, control, radar, driving model or DM on cores 4..7.
fn little_cores() {
    let mut set = rustix::thread::CpuSet::new();
    for core in 0..4 {
        set.set(core);
    }
    if let Err(error) = rustix::thread::sched_setaffinity(None, &set) {
        eprintln!("mapsd: little-core affinity: {error}");
    }
    let _ = rustix::process::nice(15);
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let stop = Arc::new(AtomicBool::new(false));
    for signal in [signal_hook::consts::SIGTERM, signal_hook::consts::SIGINT] {
        signal_hook::flag::register(signal, Arc::clone(&stop))?;
    }
    little_cores();
    let params = openpilot_params::Params::for_runtime()?;
    let mut sub = SubMaster::for_runtime(
        &[
            "carrotMan",
            "carrotNavi",
            "gpsLocation",
            "gpsLocationExternal",
            "navRoute",
            "navInstructionCarrot",
            "carState",
            "livePose",
        ],
        Options::default(),
    )?;
    let mut renderer = MapRenderer::default();
    let mut config = TileConfig::read(&params);
    let mut tiles = tile_store(&config)?;
    let mut coordinates = Vec::new();
    let mut route_id = 0u64;
    let mut selection = RouteSelection::default();
    let mut status = Status::default();
    let mut logger = Factory::for_runtime().ok().map(|factory| factory.logger());
    let mut tracker: Option<RouteTracker> = None;
    let mut position = ParkedPosition::default();
    let panel = PanelTiles::start(Arc::clone(&stop))?;
    panel.set_token(&config);
    let mut panel_style: Option<display::Style> = None;
    let (mut route_generation, mut panel_route) = (0u64, None::<u64>);
    let (mut next_render, mut next_config, mut was_ready) = (0f64, 0f64, false);
    let (mut demand_checked, mut wanted, mut retry_at, mut next_preview) =
        (0f64, false, 0f64, 0f64);
    let (mut car_heading, mut route_align, mut imu_heading) = (true, false, false);
    let mut fused = FusedHeading::default();
    let mut map_failures = 0u32;
    let mut synthesizer = VehicleNaviRouteSynthesizer::default();
    // VehicleNaviRouteDrive; whether the last navRoute had no route to draw.
    let (mut route_drive, mut route_empty) = (false, true);
    let mut next_turn_probe = 0f64;
    let (mut last_turn, mut last_ramp) = (None, None);
    let out = Path::new(output::PATH);
    let preview_dir = Path::new(preview::PREVIEW_PATH)
        .parent()
        .unwrap_or(Path::new("/dev/shm"));
    while !stop.load(Ordering::Relaxed) {
        sub.update(Duration::from_millis(100))?;
        let now = monotonic();
        if now >= next_config {
            next_config = now + 5.;
            let current = TileConfig::read(&params);
            if current != config {
                config = current;
                panel.set_token(&config);
                tiles = tile_store(&config)?;
                // Decoded roads and cached gaps belong to the previous source.
                renderer = MapRenderer::default();
                retry_at = 0.;
                map_failures = 0;
                synthesizer.reset();
                next_render = 0.;
            }
        }
        if let Ok(topic) = sub.state.topic("navRoute") {
            if topic.updated {
                if let Some(event::Which::NavRoute(Ok(r))) =
                    topic.event().ok().and_then(|e| e.which().ok())
                {
                    coordinates.clear();
                    if topic.valid {
                        if let Ok(points) = r.get_coordinates() {
                            // Keep one extra point to distinguish oversize from exactly full.
                            let points = points.iter().take(MAX_ROUTE_POINTS + 1);
                            coordinates.extend(points.map(|p| {
                                [f64::from(p.get_longitude()), f64::from(p.get_latitude())]
                            }));
                        }
                    }
                    route_empty = !usable_route(&coordinates);
                    if let Some((id, selected)) =
                        selection.update(r.get_carrot_route_id(), &coordinates)
                    {
                        route_id = id;
                        route_generation += 1;
                        tracker = RouteTracker::new(selected);
                        synthesizer.reset();
                        next_render = 0.;
                    }
                }
            }
        }
        if let Some(rate) = yaw_rate(&sub) {
            fused.yaw_rate(rate.0, rate.1);
        }
        let fix = position.update(&sample(&sub, now), 0.5);
        if let Some(fix) = &fix {
            fused.navigation(now, fix.bearing, fix.speed);
        }
        let instruction = sub
            .state
            .topic("navInstructionCarrot")
            .ok()
            .is_some_and(|t| t.seen && t.valid && (0. ..2.).contains(&(now - t.receive_time)));
        if now >= demand_checked {
            wanted = demand(&params);
            route_drive = params.get_bool("VehicleNaviRouteDrive").unwrap_or(false);
            let mode = text(&params, "MapCarHeading");
            car_heading = mode != "0";
            // 3: as 2, headed by the IMU-fused heading (heading.rs).
            route_align = mode == "2" || mode == "3";
            imu_heading = mode == "3";
            demand_checked = now + 1.;
            panel_style = display::read_demand(Path::new(display::DEMAND_PATH));
        }
        // The onroad map panel: its route when that changed; its tiles come
        // from PanelTiles' own thread, so a slow download never delays the
        // model's map.
        if panel_style.is_some() {
            if panel_route != Some(route_generation) {
                let route = tracker.as_ref().map_or(&[][..], RouteTracker::route);
                match display::write_route(Path::new(display::ROUTE_PATH), route) {
                    Ok(()) => panel_route = Some(route_generation),
                    Err(error) => eprintln!("mapsd: write panel route: {error}"),
                }
            }
        } else {
            panel_route = None;
        }
        panel.aim(panel_style.zip(fix.as_ref().map(|f| (f.longitude, f.latitude))));
        // An empty navRoute does not replace the drawn route (RouteSelection),
        // but no route then owns the map against stock navigation either.
        let stock = stock_navi(
            &sub,
            route_drive,
            tracker.is_none() || route_empty,
            instruction,
        );
        let stock = stock.active();
        if !stock {
            synthesizer.reset();
        }
        let ready = wanted && (tracker.is_some() || stock) && fix.is_some() && instruction;
        // ATC needs the turn angle and the ramp curves even when nothing wants
        // the map image.
        if stock && !ready && now >= next_turn_probe && now >= retry_at {
            if let Some(fix) = fix.as_ref() {
                next_turn_probe = now + TURN_PROBE_INTERVAL_S;
                if map_failures > 0 {
                    tiles.retry_remote();
                }
                let mut view = TileView {
                    renderer: &mut renderer,
                    source: &mut tiles,
                };
                let probe =
                    synthesizer.synthesize(Some(fix), maneuver(&sub).as_ref(), &mut view, now);
                if let Err(error) = probe {
                    if map_failed(&error, "turn probe map", &mut map_failures, &mut retry_at) {
                        renderer = MapRenderer::default();
                        tiles = tile_store(&config)?;
                        synthesizer.reset();
                    }
                }
            }
        }
        let turn = synthesizer.turn_status.as_ref().filter(|_| stock);
        if turn != last_turn.as_ref() {
            write_status(turn, &turn_status_path());
            last_turn = turn.cloned();
        }
        let ramp = synthesizer.ramp_status.as_ref().filter(|_| stock);
        if ramp != last_ramp.as_ref() {
            write_status(ramp, &ramp_status_path());
            last_ramp = ramp.cloned();
        }
        if now < next_render && (ready || !was_ready) {
            was_ready = ready;
            continue;
        }
        was_ready = ready;
        let started = monotonic();
        let mut map = Map {
            route_id,
            rendered_ns: (started * 1e9) as u64,
            valid: false,
            image: Vec::new(),
        };
        let mut reason = if !wanted {
            "idle"
        } else if tracker.is_none() && !stock {
            "route"
        } else if fix.is_none() {
            "position"
        } else if !instruction {
            "instruction"
        } else {
            "tiles"
        };
        if ready && now >= retry_at {
            let fix = fix.expect("ready");
            if map_failures > 0 {
                tiles.retry_remote();
            }
            let rendered = if stock {
                // carrot draws the synthesized route as it is, on its own pose.
                let mut view = TileView {
                    renderer: &mut renderer,
                    source: &mut tiles,
                };
                let route =
                    synthesizer.synthesize(Some(&fix), maneuver(&sub).as_ref(), &mut view, started);
                match route {
                    Ok(Some((route, (lon, lat, bearing)))) => {
                        let position = Position {
                            latitude: lat,
                            longitude: lon,
                            bearing,
                        };
                        Some(renderer.render(&mut tiles, position, Some(&route)))
                    }
                    Ok(None) => {
                        reason = if synthesizer.last_failure == Some("tiles") {
                            "tiles"
                        } else {
                            "route_match"
                        };
                        None
                    }
                    Err(error) => Some(Err(error)),
                }
            } else if let Some(tracker) = tracker.as_mut() {
                let advance = fix.speed * (now - fix.time).max(0.);
                match tracker.update_pose(fix.longitude, fix.latitude, advance, 50.) {
                    Some(pose) => {
                        let (lon, lat, bearing) = if car_heading {
                            let bearing = if imu_heading {
                                fused.or(now, fix.bearing)
                            } else {
                                fix.bearing
                            };
                            car_pose(
                                pose,
                                fix.longitude,
                                fix.latitude,
                                bearing,
                                fix.speed,
                                advance,
                            )
                        } else {
                            pose
                        };
                        let aligned =
                            route_align.then(|| tracker.aligned_window(tracker.center(), bearing));
                        Some(renderer.render(
                            &mut tiles,
                            Position {
                                latitude: lat,
                                longitude: lon,
                                bearing,
                            },
                            Some(aligned.as_deref().unwrap_or_else(|| tracker.route())),
                        ))
                    }
                    None => {
                        reason = "route_position";
                        None
                    }
                }
            } else {
                None
            };
            match rendered {
                Some(Ok(result)) if result.valid() => {
                    map.valid = true;
                    map.image = result.image;
                    reason = "ready";
                    map_failures = 0;
                }
                Some(Ok(_)) => reason = "tiles",
                Some(Err(error)) => {
                    if map_failed(&error, "map", &mut map_failures, &mut retry_at) {
                        renderer = MapRenderer::default();
                        tiles = tile_store(&config)?;
                        synthesizer.reset();
                    }
                }
                None => {}
            }
        }
        if !map.valid {
            map.image.resize(MAP_BYTES, 0);
        }
        let finished = monotonic();
        let elapsed = finished - started;
        if elapsed >= 0.5 {
            map.valid = false;
            map.image.fill(0);
            reason = "slow";
        }
        // At most 10 Hz, ~10% of one core (carrot render_interval).
        let interval = (elapsed * 10.).max(0.1);
        next_render = finished
            + if map.valid {
                interval
            } else {
                interval.max(1.)
            };
        if wanted || stock {
            let failure = synthesizer.last_failure.filter(|_| stock);
            status.count(reason, failure, config.label(), finished, logger.as_mut());
        }
        if wanted || ready {
            if let Err(error) = output::write(out, &map) {
                eprintln!("mapsd: write map: {error}");
            }
        }
        // The shared preview for Carrot Web and the cluster HUD, twice a
        // second. Both of its readers create demand, so with none nobody can
        // be looking and the PNG work is skipped.
        if wanted && finished >= next_preview {
            if let Err(error) = preview::write(&map.image, 256, 256, reason, preview_dir) {
                eprintln!("mapsd: write preview: {error}");
            }
            next_preview = finished + 0.5;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rotating_a_token_of_the_same_length_replaces_the_map_source() {
        let old = TileConfig::Mapbox("first".into());
        let new = TileConfig::Mapbox("other".into());
        assert!(old != new);
        assert_eq!(old.label(), "mapbox");
        assert_eq!(new.label(), "mapbox");
    }
}
