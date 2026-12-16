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
    output::{self, Map, DEMAND_PATH, MAP_BYTES},
    policy::MapRetry,
    preview,
    remote::{Archive, Mapbox},
    renderer::{MapRenderer, Position},
    route::{car_pose, RouteSelection, RouteTracker, MAX_ROUTE_POINTS},
    stock_display::{ControlPath, Motion, TurnCandidate},
    stock_route::Exit,
    tiles::{HybridTiles, Remote},
    Error,
};
use openpilot_messaging::{
    runtime::{PubMaster, SubMaster},
    state::{Options, Topic},
};
use openpilot_navd::{
    position::{CarPark, CarrotFix, GpsFix, NavigationPosition, ParkedPosition, Sample},
    stock_turn::{Candidate, Turn, MIN_SPEED},
};
use std::{
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    time::Duration,
};
mod approach;
mod stock_refresh;
mod vehicle_display;
mod web_stock;
use vehicle_display::VehicleDisplay;
use web_stock::{Guidance, Target, WebStock};

fn monotonic() -> f64 {
    let t = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
    t.tv_sec as f64 + t.tv_nsec as f64 * 1e-9
}

enum Source {
    Mapbox(Mapbox),
    Archive(Archive),
}
impl Remote for Source {
    fn reconnect(&mut self) {
        match self {
            Self::Mapbox(r) => r.reconnect(),
            Self::Archive(r) => r.reconnect(),
        }
    }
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
/// something wants the map: a `mapsdStatus` event in the rlog and a line on
/// the console. Without it a drive cannot tell a black map from a real one.
#[derive(Default)]
struct Status {
    since: f64,
    counts: Vec<(&'static str, i128)>,
}

impl Status {
    const INTERVAL: f64 = 30.;

    fn count(&mut self, reason: &'static str, tiles: &str, now: f64, logger: Option<&mut Logger>) {
        if self.counts.is_empty() {
            self.since = now;
        }
        match self.counts.iter_mut().find(|(name, _)| *name == reason) {
            Some((_, n)) => *n += 1,
            None => self.counts.push((reason, 1)),
        }
        if now - self.since < Self::INTERVAL {
            return;
        }
        let summary: Vec<String> = self
            .counts
            .iter()
            .map(|(name, n)| format!("{name}={n}"))
            .collect();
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
            fields.insert("seconds".to_owned(), Value::Float(now - self.since));
            fields.insert("tiles".to_owned(), Value::Text(tiles.to_owned()));
            // Evidence only: a logging failure must not stop the map.
            if let Ok(record) = Record::event("mapsdStatus", Vec::new(), fields) {
                let _ = logger.emit(log_site!(), record);
            }
        }
        self.counts.clear();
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

/// What the shared parked-position fusion (`openpilot_navd::position`) reads,
/// as mapsd.py's SubMaster gives it.
fn sample(sub: &SubMaster, now: f64) -> (Sample, bool) {
    let state = &sub.state;
    let mut vehicle_source = false;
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
                let source = c
                    .get_position_source()
                    .ok()
                    .and_then(|s| s.to_str().ok())
                    .unwrap_or("");
                vehicle_source = source == "vehicle";
                sample.carrot = Some(CarrotFix {
                    valid: topic.valid,
                    received: topic.receive_time,
                    position_source_empty: source.is_empty(),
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
    (sample, vehicle_source)
}

fn fresh_instruction(topic: Option<&Topic>, now: f64) -> Option<&Topic> {
    topic.filter(|t| t.seen && t.valid && (0. ..2.).contains(&(now - t.receive_time)))
}

fn external_guidance(instruction: Option<&Topic>) -> bool {
    let Some(topic) = instruction else {
        return false;
    };
    let Some(event::NavInstructionCarrot(Ok(nav))) =
        topic.event().ok().and_then(|event| event.which().ok())
    else {
        return true;
    };
    !openpilot_navd::external::speed_limit_only(nav)
}

fn permits_stock_model(instruction: Option<&Topic>, external_route: bool) -> bool {
    !external_route && !external_guidance(instruction)
}

fn route_claim_without_geometry(
    id: u64,
    valid: bool,
    coordinates_read: bool,
    coordinates: &[[f64; 2]],
) -> bool {
    (id != 0 && (!valid || !coordinates_read))
        || (!coordinates.is_empty() && !openpilot_mapsd::route::usable_route(coordinates))
}

fn stock_available_for_web(
    web_wanted: bool,
    tracker: Option<&RouteTracker>,
    instruction: Option<&Topic>,
) -> bool {
    web_wanted && tracker.is_none() && !external_guidance(instruction)
}

fn stock_external_source(state: &openpilot_messaging::state::State, now: f64) -> bool {
    let event = |name| {
        state
            .topic(name)
            .ok()
            .filter(|t| t.seen && t.valid && (0. ..1.).contains(&(now - t.receive_time)))?
            .event()
            .ok()?
            .which()
            .ok()
    };
    matches!(event("carrotMan"), Some(event::CarrotMan(Ok(nav)))
        if nav.get_external_route_active() || nav.get_n_go_pos_dist() > 0 || nav.get_n_go_pos_time() > 0)
        || matches!(event("carrotNavi"), Some(event::CarrotNavi(Ok(nav)))
            if openpilot_navd::external::v2_route_claim(nav, now).unwrap_or(true))
}

fn stock_car(sub: &SubMaster, now: f64) -> Option<car_state::Reader<'_>> {
    let fresh = |topic: &str| {
        sub.state
            .topic(topic)
            .ok()
            .filter(|t| t.seen && t.valid && (0. ..1.).contains(&(now - t.receive_time)))
    };
    let event::CarrotMan(Ok(_)) = fresh("carrotMan")?.event().ok()?.which().ok()? else {
        return None;
    };
    let event::CarState(Ok(car)) = fresh("carState")?.event().ok()?.which().ok()? else {
        return None;
    };
    if !car.get_can_valid() || car.get_gear_shifter() != Ok(car_state::GearShifter::Drive) {
        return None;
    }
    Some(car)
}

fn stock_candidate(sub: &SubMaster, now: f64, car: car_state::Reader<'_>) -> Option<Candidate> {
    if car.get_gas_pressed() || car.get_brake_pressed() {
        return None;
    }
    let candidate = Candidate::read(car, (now * 1e9) as u64)?;
    let atc = sub.state.topic("carControl").ok().and_then(|topic| {
        if !topic.seen || !topic.valid || !(0. ..0.25).contains(&(now - topic.receive_time)) {
            return None;
        }
        let event::CarControl(Ok(control)) = topic.event().ok()?.which().ok()? else {
            return None;
        };
        Some([control.get_left_blinker(), control.get_right_blinker()])
    });
    candidate
        .driver_allows(
            [car.get_left_blinker(), car.get_right_blinker()],
            atc.unwrap_or_default(),
        )
        .then_some(candidate)
}

fn exit_for(candidate: Candidate) -> Option<Exit> {
    if candidate.turn.city {
        Exit::city_turn(candidate.turn.side, candidate.distance)
    } else {
        Exit::selected(true, 1, 1, candidate.turn.side, candidate.distance)
    }
}

fn send_match(publisher: &mut PubMaster, at: f64, matched: Option<(Candidate, f64)>) {
    let mut message = capnp::message::Builder::new_default();
    let mut event = message.init_root::<event::Builder>();
    event.set_log_mono_time((at * 1e9) as u64);
    event.set_valid(matched.is_some());
    let mut state = event.init_map_render_state().init_stock_junction();
    if let Some((candidate, distance)) = matched {
        state.set_route_start_mono_time(candidate.turn.epoch);
        state.set_turn_mono_time(candidate.turn.stamp);
        state.set_side(candidate.turn.side);
        state.set_city_turn(candidate.turn.city);
        state.set_distance(distance as f32);
        state.set_stock_distance(candidate.distance as f32);
    }
    if let Err(error) = publisher.send(
        "mapRenderState",
        &capnp::serialize::write_message_to_words(&message),
    ) {
        eprintln!("mapsd: publish junction match: {error}");
    }
}

fn stock_display_target(
    sub: &SubMaster,
    now: f64,
    fix: Option<&NavigationPosition>,
    vehicle_source: bool,
    display: &mut VehicleDisplay,
) -> Target {
    let car = sub
        .state
        .topic("carState")
        .ok()
        .filter(|topic| topic.seen && (0. ..1.).contains(&(now - topic.receive_time)))
        .and_then(|topic| match topic.event().ok()?.which().ok()? {
            event::CarState(Ok(car)) => Some((
                car,
                topic.valid && topic.alive && now - topic.receive_time < 0.5,
            )),
            _ => None,
        });
    let Some((car, valid)) = car else {
        *display = VehicleDisplay::default();
        return Target::Status {
            epoch: 0,
            reason: "position",
        };
    };
    display.target(car, valid, now, fix, vehicle_source)
}

fn display_target_from_car(
    car: car_state::Reader<'_>,
    valid: bool,
    now: f64,
    fix: Option<&NavigationPosition>,
    scale: &mut display::ViewScale,
) -> Target {
    if matches!(
        car.get_gear_shifter(),
        Ok(car_state::GearShifter::Park | car_state::GearShifter::Reverse)
    ) {
        return Target::Off;
    }
    let nav = car.get_vehicle_navi_display_route();
    let epoch = nav.get_display_start_mono_time();
    let reason = match nav.get_display_status() {
        1 => Some("route"),
        2 if valid && epoch != 0 => None,
        2 | 4 => Some("position"),
        3 => Some("route_recalculating"),
        _ => return Target::Off,
    };
    if let Some(reason) = reason {
        return Target::Status { epoch, reason };
    }
    let speed = f64::from(car.get_v_ego());
    let stamp = nav.get_display_turn_mono_time();
    let last_seen = nav.get_display_turn_last_mono_time();
    let side = nav.get_display_turn_side();
    let distance = f64::from(nav.get_display_turn_distance());
    let city = nav.get_display_city_turn();
    let turn = Exit::display(side, distance, city)
        .filter(|_| stamp >= epoch && last_seen >= stamp && last_seen <= (now * 1e9) as u64)
        .map(|exit| Guidance {
            candidate: TurnCandidate { exit, stamp },
            notice: display::TurnNotice {
                side,
                distance,
                city,
                confirmed: false,
                phase: None,
            },
            last_seen,
            connectable: nav.get_turn_connectable(),
        });
    let Some(fix) = fix.filter(|f| f.bearing.is_finite() && speed.is_finite()) else {
        return Target::Status {
            epoch,
            reason: "position",
        };
    };
    let view = scale.update(now, speed, turn.map(|turn| turn.notice));
    let continuity_lost = nav.get_display_continuity_lost();
    let motion = Motion {
        pose: Position {
            longitude: fix.longitude,
            latitude: fix.latitude,
            bearing: fix.bearing,
        },
        speed: fix.speed,
    };
    if car.get_standstill() || speed < MIN_SPEED || fix.speed < MIN_SPEED {
        return Target::Hold {
            epoch,
            motion,
            turn,
            view,
            continuity_lost,
        };
    }
    let merge_stamp = nav.get_display_merge_mono_time();
    let distance = f64::from(nav.get_display_merge_distance());
    let merge = (merge_stamp >= epoch
        && (0. ..2.).contains(&(now - merge_stamp as f64 / 1e9))
        && (1. ..=500.).contains(&distance))
    .then_some(openpilot_mapsd::stock_display::MergeNotice {
        distance,
        observed_at: merge_stamp,
    });
    Target::Active {
        merge,
        epoch,
        motion,
        turn,
        view,
        continuity_lost,
        selection_expired: false,
        horizon: if scale.highway() && !city {
            2_000.
        } else {
            1_000.
        },
    }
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

/// The map panel's downloads on their own thread (it inherits the little
/// cores and nice 15). The loop only says where the car is and which style
/// the panel wants; None stops the downloads.
type PanelTarget = Option<(display::Style, f64, f64, f64)>;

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
                    let fetched = target.is_some_and(|(style, longitude, latitude, view)| {
                        fetcher.step(style, longitude, latitude, view, monotonic())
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
            "gpsLocation",
            "gpsLocationExternal",
            "navRoute",
            "navInstructionCarrot",
            "carState",
            "carControl",
            "carrotNavi",
        ],
        Options::default(),
    )?;
    let mut publisher = PubMaster::for_runtime(&["mapRenderState"])?;
    let mut renderer = MapRenderer::default();
    let mut config = TileConfig::read(&params);
    let clock: Box<dyn FnMut() -> f64 + Send> = Box::new(monotonic);
    let mut tiles = HybridTiles::new(&store_root(), config.connect(), clock)?;
    let mut web_stock = WebStock::default();
    let mut vehicle_display = VehicleDisplay::default();
    let mut invalid_external_route = false;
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
    let (mut route_generation, mut panel_route) = (0u64, None);
    let (mut next_render, mut next_config, mut was_ready) = (0f64, 0f64, false);
    let (mut demand_checked, mut wanted, mut next_preview) = (0f64, false, 0f64);
    let mut map_retry = MapRetry::default();
    let (mut car_heading, mut route_align) = (true, false);
    let mut web_wanted = false;
    let mut stock_enabled = false;
    let memory_params = openpilot_params::Params::for_runtime_at(Path::new("/dev/shm/params")).ok();
    let mut refresh = stock_refresh::Refresh::default();
    let mut match_retry = MapRetry::default();
    let mut control_path: Option<ControlPath> = None;
    let mut approach = approach::Matcher::default();
    let mut approach_retry = MapRetry::default();
    let mut rejected_turn: Option<Turn> = None;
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
                let clock: Box<dyn FnMut() -> f64 + Send> = Box::new(monotonic);
                tiles = HybridTiles::new(&store_root(), config.connect(), clock)?;
                // Decoded roads and cached gaps belong to the previous source.
                renderer = MapRenderer::default();
                web_stock.set_source(|| config.connect());
                vehicle_display = VehicleDisplay::default();
                map_retry = MapRetry::default();
                next_render = 0.;
                control_path = None;
                refresh.reset_match();
                match_retry = MapRetry::default();
                approach = approach::Matcher::default();
                approach_retry = MapRetry::default();
            }
        }
        let mut route_change = None;
        if let Ok(topic) = sub.state.topic("navRoute") {
            if topic.updated {
                if let Some(event::Which::NavRoute(Ok(r))) =
                    topic.event().ok().and_then(|e| e.which().ok())
                {
                    coordinates.clear();
                    let points = r.get_coordinates();
                    let coordinates_read = points.is_ok();
                    if topic.valid {
                        if let Ok(points) = points {
                            // Keep one extra point to distinguish oversize from exactly full.
                            let points = points.iter().take(MAX_ROUTE_POINTS + 1);
                            coordinates.extend(points.map(|p| {
                                [f64::from(p.get_longitude()), f64::from(p.get_latitude())]
                            }));
                        }
                    }
                    let id = r.get_carrot_route_id();
                    if id != 0 || (topic.valid && coordinates_read) {
                        invalid_external_route = route_claim_without_geometry(
                            id,
                            topic.valid,
                            coordinates_read,
                            &coordinates,
                        );
                        // An unreadable or invalid zero-id message is not an empty route.
                        route_change = selection.update(id, &coordinates);
                    }
                }
            }
        }
        let (inputs, vehicle_source) = sample(&sub, now);
        let fix = position.update(&inputs, 0.5);
        let nav_instruction = fresh_instruction(sub.state.topic("navInstructionCarrot").ok(), now);
        let instruction = external_guidance(nav_instruction);
        let external_source = stock_external_source(&sub.state, now);
        if let Some((id, selected)) =
            route_change.or_else(|| selection.clear_if_unclaimed(instruction || external_source))
        {
            route_id = id;
            route_generation += 1;
            tracker = RouteTracker::new(selected);
            next_render = 0.;
        }
        if now >= demand_checked {
            wanted = demand(&params);
            web_wanted = preview::fresh(Path::new(preview::WEB_DEMAND_PATH));
            stock_enabled = params.get_bool("VehicleNaviRouteDrive").unwrap_or(false);
            let mode = text(&params, "MapCarHeading");
            car_heading = mode != "0";
            route_align = mode == "2";
            demand_checked = now + 1.;
            panel_style = display::read_demand(Path::new(display::DEMAND_PATH));
        }
        // The onroad map panel: its route when that changed; its tiles come
        // from PanelTiles' own thread, so a slow download never delays the
        // model's map.
        let model_stock_available = permits_stock_model(
            nav_instruction,
            tracker.is_some() || invalid_external_route || external_source,
        );
        let stock_allowed = stock_enabled
            && tracker.is_none()
            && text(&params, "NavDestination").is_empty()
            && memory_params
                .as_ref()
                .is_some_and(|p| text(p, "NavDestinationTemporary").is_empty());
        // A speed-limit-only instruction neither owns the stock junction
        // match nor becomes a new model-navigation source.
        let display_allowed = stock_allowed
            && !invalid_external_route
            && stock_available_for_web(true, tracker.as_ref(), nav_instruction)
            && !external_source;
        let display_target = if display_allowed && (web_wanted || panel_style.is_some()) {
            // A held parking anchor is never evidence of a fresh vehicle position.
            let live = fix.as_ref().filter(|_| !position.held);
            let from_vehicle = vehicle_source
                && inputs.carrot.as_ref().zip(live).is_some_and(|(c, f)| {
                    c.position_mono_ns as f64 / 1e9 == f.time
                        && c.fix_mono_ns as f64 / 1e9 == f.fix_time
                });
            stock_display_target(&sub, now, live, from_vehicle, &mut vehicle_display)
        } else {
            vehicle_display = VehicleDisplay::default();
            if invalid_external_route && tracker.is_none() {
                Target::Status {
                    epoch: 0,
                    reason: "route_match",
                }
            } else {
                Target::Off
            }
        };
        web_stock.update(
            display_target,
            panel_style.is_some(),
            web_wanted,
            now,
            || config.connect(),
            &stop,
        );
        // The panel file has one writer. Its fallback is the selected external
        // route or an empty line when that source does not have usable geometry.
        if let Some(style) = panel_style {
            let frame = web_stock.panel_frame(now);
            let view = frame
                .as_ref()
                .map_or(display::DEFAULT_VIEW_METERS, |frame| frame.view_meters);
            let key = frame
                .as_ref()
                .map_or((false, route_generation, false), |frame| {
                    (true, frame.revision, !frame.points.is_empty())
                });
            if panel_route.is_none_or(|(old, at)| old != key || (key.0 && now - at >= 0.8)) {
                let path = Path::new(display::ROUTE_PATH);
                let result = match frame {
                    Some(frame) => display::write_frame(path, &frame),
                    None => display::write_route(
                        path,
                        tracker.as_ref().map_or(&[], RouteTracker::route),
                    ),
                };
                match result {
                    Ok(()) => panel_route = Some((key, now)),
                    Err(error) => eprintln!("mapsd: write panel route: {error}"),
                }
            }
            let center = match display_target {
                Target::Off => fix.as_ref().map(|f| (f.longitude, f.latitude)),
                _ => display_target.pose().map(|p| (p.longitude, p.latitude)),
            };
            panel.aim(center.map(|(lon, lat)| (style, lon, lat, view)));
        } else {
            panel_route = None;
            panel.aim(None);
        }
        let motion = fix
            .as_ref()
            .filter(|f| f.bearing.is_finite() && f.speed >= MIN_SPEED)
            .map(|f| Motion {
                pose: Position {
                    longitude: f.longitude,
                    latitude: f.latitude,
                    bearing: f.bearing,
                },
                speed: f.speed,
            });
        let stock_input = (stock_allowed && model_stock_available)
            .then(|| stock_car(&sub, now))
            .flatten();
        let current = motion.zip(stock_input.and_then(|car| stock_candidate(&sub, now, car)));
        let observation = if current.is_none()
            && wanted
            && stock_allowed
            && model_stock_available
            && !position.held
            && vehicle_source
        {
            stock_input.and_then(|car| {
                let fix = fix.as_ref()?;
                let source = inputs.carrot.as_ref()?;
                if source.position_mono_ns as f64 / 1e9 != fix.time
                    || source.fix_mono_ns as f64 / 1e9 != fix.fix_time
                {
                    return None;
                }
                approach::Observation::read(car, now, motion?, fix.fix_time)
            })
        } else {
            None
        };
        let (approach_turn, hint) = approach::for_lookup(
            observation,
            approach_retry.ready(now) && map_retry.ready(now),
        );
        let offered = current.map(|(_, c)| c.turn).or(approach_turn);
        // Withdraw the last turn before a potentially blocking tile lookup.
        // Different turns can arrive in consecutive updates without an idle tick.
        if refresh.withdraw(offered.filter(|_| model_stock_available), out) {
            next_render = 0.;
            next_preview = 0.;
        }
        if control_path
            .as_ref()
            .is_some_and(|path| Some(path.turn) != current.map(|(_, c)| c.turn))
        {
            control_path = None;
            send_match(&mut publisher, now, None);
        }
        let mut had_match = control_path.is_some();
        if let Some((motion, candidate)) = current {
            if control_path
                .as_ref()
                .is_some_and(|path| path.turn == candidate.turn && path.distance(motion).is_none())
            {
                rejected_turn = Some(candidate.turn);
                control_path = None;
            }
            if rejected_turn != Some(candidate.turn)
                && match_retry.ready(now)
                && refresh.lookup_due(candidate.turn, now)
            {
                let exit = exit_for(candidate).expect("validated stock candidate");
                control_path = match renderer.match_stock_route(&mut tiles, motion.pose, exit) {
                    Ok(path) => {
                        match_retry = MapRetry::default();
                        path.and_then(|path| ControlPath::new(path, motion, candidate))
                    }
                    Err(error) => {
                        retry_tiles(&mut match_retry, &error, &mut renderer, &mut tiles, &config);
                        None
                    }
                };
                if monotonic() - now >= 0.5 {
                    control_path = None;
                }
                let matched = control_path
                    .as_ref()
                    .and_then(|path| path.distance(motion))
                    .map(|distance| (candidate, distance));
                // Stamp the observation, not the end of a blocking tile fetch.
                send_match(&mut publisher, now, matched);
                had_match = false;
            }
        } else {
            control_path = None;
        }
        if had_match && control_path.is_none() {
            send_match(&mut publisher, now, None);
        }
        let stock = control_path
            .as_ref()
            .zip(current)
            .filter(|(path, (motion, candidate))| {
                if !model_stock_available || !(wanted || panel_style.is_some()) {
                    return false;
                }
                // Retain the model's tighter pre-existing match window where it
                // was narrower than the new 30 m junction validation.
                let window = if candidate.turn.city {
                    (candidate.distance * 0.10).clamp(10., 22.)
                } else {
                    (candidate.distance * 0.20).clamp(15., 30.)
                };
                path.distance(*motion)
                    .is_some_and(|distance| (distance - candidate.distance).abs() <= window)
            });
        // The approach can supply model geometry only after independent
        // confirmation. Never send it as a junction speed target.
        if let Err(error) = approach.update(hint, now, |pose, exit| {
            let path = renderer.match_stock_route(&mut tiles, pose, exit)?;
            approach_retry = MapRetry::default();
            Ok((monotonic() - now < 0.5).then_some(path).flatten())
        }) {
            retry_tiles(
                &mut approach_retry,
                &error,
                &mut renderer,
                &mut tiles,
                &config,
            );
        }
        let approach_map = approach.verified(hint, now);
        let stock_active = stock.is_some() || approach_map.is_some();
        let ready = (wanted && tracker.is_some() && fix.is_some() && instruction) || stock_active;
        if refresh.update(offered.filter(|_| stock_active)) {
            next_render = 0.;
            next_preview = 0.;
        }
        if now < next_render && (ready || !was_ready) {
            was_ready = ready;
            continue;
        }
        was_ready = ready;
        let started = monotonic();
        let mut map = Map {
            route_id: if stock_active { 0 } else { route_id },
            rendered_ns: (started * 1e9) as u64,
            valid: false,
            image: Vec::new(),
        };
        let mut reason = if !wanted {
            "idle"
        } else if tracker.is_none() {
            "route"
        } else if fix.is_none() {
            "position"
        } else if !instruction {
            "instruction"
        } else {
            "tiles"
        };
        let aligned;
        let render_input = if let Some((path, (motion, _))) = stock {
            reason = "route";
            map_retry.ready(now).then_some((motion.pose, path.points()))
        } else if let Some((pose, points)) = approach_map {
            Some((pose, points))
        } else if ready && map_retry.ready(now) {
            let fix = fix.expect("ready");
            let advance = fix.speed * (now - fix.time).max(0.);
            let tracker = tracker.as_mut().expect("ready");
            match tracker.update_pose(fix.longitude, fix.latitude, advance, 50.) {
                Some(pose) => {
                    let (lon, lat, bearing) = if car_heading {
                        car_pose(
                            pose,
                            fix.longitude,
                            fix.latitude,
                            fix.bearing,
                            fix.speed,
                            advance,
                        )
                    } else {
                        pose
                    };
                    aligned =
                        route_align.then(|| tracker.aligned_window(tracker.center(), bearing));
                    Some((
                        Position {
                            latitude: lat,
                            longitude: lon,
                            bearing,
                        },
                        aligned.as_deref().unwrap_or_else(|| tracker.route()),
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
        if let Some((pose, points)) = render_input {
            match renderer.render(&mut tiles, pose, Some(points)) {
                Ok(result) if result.valid() => {
                    map.valid = true;
                    map.image = result.image;
                    reason = "ready";
                    map_retry = MapRetry::default();
                }
                Ok(_) => reason = "tiles",
                Err(error) => {
                    reason = "tiles";
                    retry_tiles(&mut map_retry, &error, &mut renderer, &mut tiles, &config);
                }
            }
        }
        if !map.valid {
            map.image.resize(MAP_BYTES, 0);
        }
        let finished = monotonic();
        let elapsed = finished - started;
        if elapsed >= 0.5 || (stock_active && finished - now >= 0.5) {
            map.valid = false;
            map.image.fill(0);
            reason = "slow";
        }
        next_render = map_retry.limit_deadline(
            finished,
            render_deadline(started, finished, stock_active, map.valid),
        );
        if wanted {
            let logged_reason = if approach_map.is_some() && map.valid {
                "approach_ready"
            } else if hint.is_some() && !stock_active {
                approach.waiting_reason()
            } else if stock_active && map.valid {
                "stock_ready"
            } else if reason == "route" && model_stock_available {
                stock_refresh::waiting_reason(stock_input, motion.is_some(), now)
            } else {
                reason
            };
            status.count(logged_reason, config.label(), finished, logger.as_mut());
        }
        if wanted || (ready && !stock_active) {
            if let Err(error) = refresh.publish(out, &map) {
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

fn retry_tiles(
    retry: &mut MapRetry,
    error: &Error,
    renderer: &mut MapRenderer,
    tiles: &mut HybridTiles<Source>,
    config: &TileConfig,
) {
    let (delay, rebuild) = retry.fail(error, monotonic());
    eprintln!("mapsd: tiles unavailable, retry in {delay:.0} seconds, rebuild={rebuild}");
    if rebuild {
        *renderer = MapRenderer::default();
        tiles.reset_remote(config.connect());
    }
}

// The model reader rejects frames aged 500 ms from render START. Schedule
// valid stock renders from that same instant, leaving room for the next tick.
// Back off expensive frames instead of changing the consumer's freshness gate.
fn render_deadline(started: f64, finished: f64, stock: bool, valid: bool) -> f64 {
    let cost = (finished - started).max(0.);
    if !valid {
        return finished + (cost * 10.).max(1.);
    }
    if stock {
        started + (cost * 11.).max(0.25)
    } else {
        finished + (cost * 10.).max(0.1)
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn slow_network_errors_do_not_extend_the_tile_retry_schedule() {
        let mut retry = MapRetry::default();
        let mut started = 10.;
        for delay in [2., 4., 8., 16., 30., 30.] {
            let finished = started + 8.;
            retry.fail(&Error::Remote("timeout".into()), finished);
            let cost_deadline = render_deadline(started, finished, true, false);
            assert_eq!(
                retry.limit_deadline(finished, cost_deadline),
                finished + delay
            );
            assert_eq!(retry.limit_deadline(finished, finished + 1.), finished + 1.);
            started = finished + delay;
            assert!(retry.ready(started));
            assert_eq!(retry.limit_deadline(started, started + 1.), started + 1.);
        }
    }

    #[test]
    fn stock_refresh_has_headroom_without_extending_frame_validity() {
        use super::render_deadline;
        assert_eq!(render_deadline(10., 10.015, true, true), 10.25);
        assert!(render_deadline(10., 10.06, true, true) > 10.6);
        assert!(render_deadline(10., 10.01, true, false) >= 11.);
        assert_eq!(render_deadline(10., 10.005, false, true), 10.005 + 0.1);
    }
    use super::*;
    use openpilot_cereal::log_capnp::nav_instruction;
    use openpilot_messaging::state::State;

    fn instruction_state(valid: bool, fill: impl FnOnce(nav_instruction::Builder<'_>)) -> State {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(valid);
        fill(event.init_nav_instruction_carrot());
        let mut state = State::new(&["navInstructionCarrot"], Options::default()).unwrap();
        state
            .update(1., &[capnp::serialize::write_message_to_words(&message)])
            .unwrap();
        state
    }

    #[test]
    fn stock_checks_both_feeds_during_a_route_handover() {
        let mut state = State::new(&["carrotMan", "carrotNavi"], Options::default()).unwrap();
        let mut man = capnp::message::Builder::new_default();
        let mut event = man.init_root::<event::Builder>();
        event.set_valid(true);
        let mut app = event.init_carrot_man();
        app.set_active_carrot(2);
        app.set_navi_owner("carrot_navi_v2");
        let mut feed = capnp::message::Builder::new_default();
        let mut event = feed.init_root::<event::Builder>();
        event.set_valid(true);
        let mut nav = event.init_carrot_navi();
        nav.set_connected(true);
        let mut status = nav.reborrow().init_navigation_status();
        let mut meta = status.reborrow().init_meta();
        meta.set_present(true);
        meta.set_received_mono_time_nanos(1_000_000_000);
        status.set_mode("guiding");
        status.set_guidance_active(true);
        let mut meta = nav.reborrow().init_guidance_current().init_meta();
        meta.set_present(true);
        meta.set_received_mono_time_nanos(1_000_000_000);
        let bytes = capnp::serialize::write_message_to_words(&feed);
        state
            .update(
                1.,
                &[
                    capnp::serialize::write_message_to_words(&man),
                    bytes.clone(),
                ],
            )
            .unwrap();
        assert!(!stock_external_source(&state, 1.1));
        // A direct TBT arrives before carrotMan processes the same update.
        let mut event = feed.get_root::<event::Builder>().unwrap();
        let event::CarrotNavi(Ok(nav)) = event.reborrow().which().unwrap() else {
            panic!()
        };
        nav.get_guidance_current().unwrap().set_turn_type(12);
        state
            .update(1.2, &[capnp::serialize::write_message_to_words(&feed)])
            .unwrap();
        assert!(stock_external_source(&state, 1.2));
        // Once the raw TBT disappears, the route veto is still authoritative.
        let mut event = man.get_root::<event::Builder>().unwrap();
        let event::CarrotMan(Ok(mut app)) = event.reborrow().which().unwrap() else {
            panic!()
        };
        app.set_external_route_active(true);
        state
            .update(
                1.3,
                &[capnp::serialize::write_message_to_words(&man), bytes],
            )
            .unwrap();
        assert!(stock_external_source(&state, 1.3));
        let mut event = man.get_root::<event::Builder>().unwrap();
        let event::CarrotMan(Ok(mut app)) = event.reborrow().which().unwrap() else {
            panic!()
        };
        app.set_external_route_active(false);
        app.set_n_go_pos_time(1);
        state
            .update(1.4, &[capnp::serialize::write_message_to_words(&man)])
            .unwrap();
        assert!(stock_external_source(&state, 1.4));
    }

    #[test]
    fn empty_route_outlives_last_turn_but_speed_only_cannot_revive_it() {
        let turn = instruction_state(true, |mut nav| nav.set_maneuver_type("turn"));
        let speed = instruction_state(true, |mut nav| {
            nav.set_maneuver_type("invalid");
            nav.set_speed_limit(13.89);
        });
        let turn = fresh_instruction(turn.topic("navInstructionCarrot").ok(), 1.1);
        let speed = fresh_instruction(speed.topic("navInstructionCarrot").ok(), 1.2);
        let mut selection = RouteSelection::default();
        let points = [[127., 37.], [127.01, 37.]];
        let (id, route) = selection.update(0, &points).unwrap();
        let mut tracker = RouteTracker::new(route);
        assert!(tracker.is_some() && external_guidance(turn));
        assert!(selection.update(0, &[]).is_none());
        assert!(selection
            .clear_if_unclaimed(external_guidance(turn))
            .is_none());
        // A live route or reroute still vetoes stock, even with only a limit.
        assert!(selection.clear_if_unclaimed(true).is_none());
        assert!(!external_guidance(speed));
        let (cleared, route) = selection
            .clear_if_unclaimed(external_guidance(speed))
            .unwrap();
        tracker = RouteTracker::new(route);
        assert_eq!(cleared, 0);
        assert!(permits_stock_model(speed, tracker.is_some()));
        assert!(stock_available_for_web(true, tracker.as_ref(), speed));
        assert!(selection.clear_if_unclaimed(false).is_none());
        assert_eq!(selection.update(0, &points).unwrap().0, id);
    }

    #[test]
    fn speed_limit_only_allows_stock_model_without_an_external_route() {
        let state = instruction_state(true, |mut nav| {
            nav.set_maneuver_type("invalid");
            nav.set_speed_limit(13.89);
        });
        let instruction = fresh_instruction(state.topic("navInstructionCarrot").ok(), 1.5);
        assert!(instruction.is_some());
        assert!(permits_stock_model(instruction, false));
        assert!(!permits_stock_model(instruction, true));
        assert!(!external_guidance(instruction));
        assert!(stock_available_for_web(true, None, instruction));
        assert!(!stock_available_for_web(false, None, instruction));

        let tracker = RouteTracker::new(vec![[127., 37.], [127.01, 37.]]);
        assert!(tracker.is_some());
        assert!(!stock_available_for_web(
            true,
            tracker.as_ref(),
            instruction
        ));
    }

    #[test]
    fn stock_model_exception_requires_only_a_positive_speed_limit() {
        for fill in [
            (|mut nav: nav_instruction::Builder<'_>| nav.set_speed_limit(0.))
                as fn(nav_instruction::Builder<'_>),
            |mut nav| nav.set_speed_limit(f32::INFINITY),
            |mut nav| nav.set_speed_limit(f32::NAN),
            |mut nav| nav.set_maneuver_type("turn"),
            |mut nav| nav.set_maneuver_modifier("left"),
            |mut nav| nav.set_maneuver_primary_text("destination"),
            |mut nav| nav.set_maneuver_secondary_text("keep right"),
            |mut nav| nav.set_maneuver_distance(-1.),
            |mut nav| nav.set_distance_remaining(f32::NAN),
            |mut nav| nav.set_time_remaining(10.),
            |mut nav| nav.set_time_remaining_typical(20.),
            |mut nav| nav.set_show_full(true),
            |nav| {
                nav.init_all_maneuvers(1);
            },
            |nav| {
                nav.init_lanes(1);
            },
        ] {
            let state = instruction_state(true, |mut nav| {
                nav.set_maneuver_type("invalid");
                nav.set_speed_limit(8.333333);
                fill(nav);
            });
            let instruction = fresh_instruction(state.topic("navInstructionCarrot").ok(), 1.5);
            assert!(!permits_stock_model(instruction, false));
        }
        assert!(permits_stock_model(None, false));
        assert!(!permits_stock_model(None, true));
    }

    #[test]
    fn fresh_guidance_blocks_web_stock() {
        for fill in [
            (|mut nav: nav_instruction::Builder<'_>| {
                nav.set_maneuver_type("turn");
            }) as fn(nav_instruction::Builder<'_>),
            |mut nav| nav.set_maneuver_distance(10.),
            |mut nav| nav.set_distance_remaining(100.),
            |nav| nav.init_all_maneuvers(1).get(0).set_type("turn"),
        ] {
            let state = instruction_state(true, fill);
            let instruction = fresh_instruction(state.topic("navInstructionCarrot").ok(), 1.5);
            assert!(external_guidance(instruction));
            assert!(!stock_available_for_web(true, None, instruction));
        }
    }

    #[test]
    fn stale_or_invalid_instruction_does_not_count_as_guidance() {
        for (valid, now) in [(true, 3.), (false, 1.5)] {
            let state = instruction_state(valid, |mut nav| nav.set_maneuver_type("turn"));
            let instruction = fresh_instruction(state.topic("navInstructionCarrot").ok(), now);
            assert!(instruction.is_none());
            assert!(!external_guidance(instruction));
        }
    }

    #[test]
    fn rotating_a_token_of_the_same_length_replaces_the_map_source() {
        let old = TileConfig::Mapbox("first".into());
        let new = TileConfig::Mapbox("other".into());
        assert!(old != new);
        assert_eq!(old.label(), "mapbox");
        assert_eq!(new.label(), "mapbox");
    }
    #[test]
    fn display_accepts_equal_epoch_and_candidate_stamps_and_shows_invalid_can_status() {
        let mut message = capnp::message::Builder::new_default();
        let mut car = message.init_root::<car_state::Builder>();
        car.set_gear_shifter(car_state::GearShifter::Drive);
        car.set_v_ego(18.);
        let mut nav = car.reborrow().init_vehicle_navi_display_route();
        nav.set_display_start_mono_time(1_000_000_000);
        nav.set_display_turn_mono_time(1_000_000_000);
        nav.set_display_turn_last_mono_time(1_000_000_000);
        nav.set_display_status(2);
        nav.set_display_turn_side(2);
        nav.set_display_turn_distance(1_800.);
        nav.set_display_continuity_lost(true);
        let fix = NavigationPosition {
            latitude: 37.,
            longitude: 127.,
            bearing: 0.,
            speed: 18.,
            time: 2.,
            fix_time: 2.,
        };
        let mut scale = display::ViewScale::default();
        assert!(
            matches!(display_target_from_car(car.reborrow_as_reader(), true, 2., Some(&fix), &mut scale),
                Target::Active { continuity_lost: true, turn: Some(turn), .. }
                    if turn.notice.distance == 1_800. && !turn.connectable
            )
        );
        car.reborrow()
            .get_vehicle_navi_display_route()
            .set_display_status(4);
        assert!(matches!(
            display_target_from_car(car.into_reader(), false, 2., None, &mut scale),
            Target::Status {
                reason: "position",
                ..
            }
        ));
    }
    #[test]
    fn a_valid_empty_external_route_releases_an_invalid_claim() {
        assert!(route_claim_without_geometry(1, false, true, &[]));
        assert!(route_claim_without_geometry(1, true, false, &[]));
        assert!(route_claim_without_geometry(1, true, true, &[[127., 37.]]));
        assert!(route_claim_without_geometry(0, true, true, &[[127., 37.]]));
        assert!(!route_claim_without_geometry(1, true, true, &[]));
        assert!(!route_claim_without_geometry(0, true, true, &[]));
        assert!(!route_claim_without_geometry(
            1,
            true,
            true,
            &[[127., 37.], [127., 37.001]]
        ));
    }
}
