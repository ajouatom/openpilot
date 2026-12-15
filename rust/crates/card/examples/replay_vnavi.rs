//! Offline Tucson replay. Usage: replay_vnavi CACHED_TILES RLOG [RLOG ...].
use ccnc_map::input::framing;
use openpilot_can::{Frame, Packet};
use openpilot_card::brands::hyundai::navigation::{
    display_route::{Route as DisplayRoute, Tracker as DisplayRouteTracker},
    selected_turn::SelectedTurn,
};
use openpilot_cereal::{car_capnp::car_state::GearShifter, log_capnp::event};
use openpilot_mapsd::{
    renderer::{MapRenderer, Position},
    route::cumulative_distance,
    stock_display::{Motion, Preview, StockDisplay, TurnCandidate},
    stock_route::Exit,
    tiles::{HybridTiles, Remote},
};
use std::{
    collections::{BTreeMap, BTreeSet},
    fs::File,
    hash::{DefaultHasher, Hash, Hasher},
    io::BufReader,
    path::Path,
};

struct Offline;

impl Remote for Offline {
    fn version(&mut self) -> Result<Option<String>, openpilot_mapsd::Error> {
        Ok(None)
    }

    fn fetch(&mut self, _: u8, _: u64, _: u64) -> Result<Option<Vec<u8>>, openpilot_mapsd::Error> {
        Ok(None)
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args_os().skip(1);
    let tile_root = args.next().ok_or("supply offline tile directory")?;
    let mut tiles = HybridTiles::<Offline>::new(Path::new(&tile_root), None, Box::new(|| 0.))?;
    let mut renderer = MapRenderer::default();
    let mut decoder = SelectedTurn::default();
    let mut web = std::env::var_os("VNAVI_WEB_REPLAY")
        .is_some()
        .then(WebReplay::default);
    let mut model_hash = DefaultHasher::new();
    let mut bytes = Vec::new();
    let mut packets = Vec::new();
    let mut fix = None;
    let (mut carrot, mut phone, mut instruction, mut route) = (None, None, None, false);
    let (mut left, mut right, mut gps, mut matched, mut rendered, mut missing_tiles) =
        (0, 0, 0, 0, 0, 0);
    let mut last_probe = 0;
    let mut tile_keys = BTreeSet::new();
    let mut samples = [None; 2];
    let mut trace = Vec::new();
    let mut checkpoints = Vec::new();
    for name in args {
        let file = File::open(name)?;
        let mut input = BufReader::new(zstd::stream::read::Decoder::new(file)?);
        while framing::next(&mut input, &mut bytes)? {
            let msg = capnp::serialize::read_message_from_flat_slice(
                &mut bytes.as_slice(),
                Default::default(),
            )?;
            let e = msg.get_root::<event::Reader<'_>>()?;
            let now = e.get_log_mono_time();
            let valid = e.get_valid();
            let Ok(message) = e.which() else { continue };
            let fresh = |stamp: u64| now.checked_sub(stamp).is_some_and(|d| d < 1_000_000_000);
            match message {
                event::Can(can) if valid => {
                    let mut frames = Vec::new();
                    for f in can? {
                        let id = f.get_address();
                        if f.get_src() == 0 && matches!(id, 0x4A3 | 0x4B4 | 0x4B9 | 0x4BF) {
                            frames.push(Frame {
                                address: id,
                                bus: 0,
                                data: f.get_dat()?.into(),
                            });
                        }
                    }
                    if !frames.is_empty() {
                        packets.push(Packet {
                            mono_time: now,
                            frames,
                        });
                    }
                }
                event::GpsLocation(Ok(g)) | event::GpsLocationExternal(Ok(g))
                    if valid && g.get_has_fix() =>
                {
                    let pose = Position {
                        latitude: g.get_latitude(),
                        longitude: g.get_longitude(),
                        bearing: f64::from(g.get_bearing_deg()),
                    };
                    if pose.latitude.abs() <= 85.
                        && pose.longitude.abs() <= 180.
                        && pose.bearing.is_finite()
                        && g.get_speed() >= 3.
                    {
                        fix = Some((now, pose, f64::from(g.get_speed())));
                    }
                }
                event::CarrotMan(Ok(c)) => {
                    carrot = valid.then_some((
                        now,
                        c.get_external_route_active()
                            || c.get_n_go_pos_dist() > 0
                            || c.get_n_go_pos_time() > 0,
                    ));
                    if valid && c.get_position_heading_valid() && c.get_x_pos_speed() >= 10.8 {
                        let pose = Position {
                            latitude: f64::from(c.get_x_pos_lat()),
                            longitude: f64::from(c.get_x_pos_lon()),
                            bearing: f64::from(c.get_x_pos_angle()),
                        };
                        if pose.latitude.abs() <= 85.
                            && pose.longitude.abs() <= 180.
                            && pose.bearing.is_finite()
                            && pose.latitude != 0.
                            && fresh(c.get_position_mono_time())
                            && fresh(c.get_position_fix_mono_time())
                        {
                            fix = Some((now, pose, f64::from(c.get_x_pos_speed()) / 3.6));
                        }
                    }
                }
                event::CarrotNavi(Ok(c)) => phone = (valid && c.get_connected()).then_some(now),
                event::NavInstructionCarrot(_) => instruction = valid.then_some(now),
                event::NavRoute(Ok(r)) if valid => route = !r.get_coordinates()?.is_empty(),
                event::CarState(Ok(c)) => {
                    let can_valid = valid && c.get_can_valid() && !c.get_can_timeout();
                    let driving = can_valid && c.get_gear_shifter() == Ok(GearShifter::Drive);
                    let hint = decoder.update(&packets, 0, now, f64::from(c.get_v_ego()), driving);
                    if let Some(web) = &mut web {
                        // The log can serialize a newly received CAN packet ahead of carState.
                        let web_now = packets.last().map_or(now, |p| now.max(p.mono_time));
                        web.update_route(web_now, &packets, can_valid);
                        web.update(
                            web_now,
                            driving,
                            hint,
                            decoder.candidate_stamp(),
                            fix.filter(|(at, _, _)| fresh(*at))
                                .map(|(_, pose, speed)| Motion { pose, speed }),
                            &mut tiles,
                        );
                    }
                    packets.clear();
                    if let Some((at, pose, _)) = fix.filter(|(at, _, _)| fresh(*at)) {
                        if trace.last().is_none_or(|(last, _)| *last != at) {
                            trace.push((at, pose));
                        }
                    }
                    let Some((side, meters)) = hint else { continue };
                    if route
                        || !carrot.is_some_and(|(at, ext)| fresh(at) && !ext)
                        || phone.is_some_and(fresh)
                        || instruction.is_some_and(fresh)
                    {
                        continue;
                    }
                    if side == 1 {
                        left += 1;
                    } else {
                        right += 1;
                    }
                    samples[usize::from(side - 1)] = Some((now, meters));
                    let Some((at, pose, _)) = fix else { continue };
                    if now.checked_sub(at).is_none_or(|age| age >= 500_000_000) {
                        continue;
                    }
                    gps += 1;
                    if now.saturating_sub(last_probe) < 500_000_000 {
                        continue;
                    }
                    last_probe = now;
                    tile_keys.extend(MapRenderer::view_tiles(pose.longitude, pose.latitude).0);
                    match renderer.stock_route(
                        &mut tiles,
                        pose,
                        Exit::city_turn(side, meters).ok_or("invalid turn")?,
                    ) {
                        Ok(Some(path)) => {
                            matched += 1;
                            let result = renderer.render(&mut tiles, pose, Some(&path))?;
                            if result.valid() {
                                result.image.hash(&mut model_hash);
                                rendered += 1;
                                let progress = cumulative_distance(&path);
                                let start = path
                                    .iter()
                                    .enumerate()
                                    .min_by(|(_, a), (_, b)| {
                                        point_distance(a, pose).total_cmp(&point_distance(b, pose))
                                    })
                                    .map_or(0., |(i, _)| progress[i]);
                                let target = start + meters + 30.;
                                if meters <= 125. {
                                    if let Some((i, bracket)) = progress
                                        .windows(2)
                                        .enumerate()
                                        .find(|(_, p)| (p[0]..p[1]).contains(&target))
                                    {
                                        let fraction =
                                            (target - bracket[0]) / (bracket[1] - bracket[0]);
                                        checkpoints.push((
                                            now,
                                            [
                                                path[i][0]
                                                    + (path[i + 1][0] - path[i][0]) * fraction,
                                                path[i][1]
                                                    + (path[i + 1][1] - path[i][1]) * fraction,
                                            ],
                                        ));
                                    }
                                }
                            }
                        }
                        Ok(None) => (),
                        Err(_) => missing_tiles += 1,
                    }
                }
                _ => (),
            }
        }
    }
    println!("left={left} right={right} fresh_position={gps} matched={matched} rendered={rendered} tiles_unavailable={missing_tiles} last_sample_left_right={samples:?}");
    let mut observed = 0;
    let mut within_15m = 0;
    for (at, point) in checkpoints {
        let closest = trace
            .iter()
            .filter(|(t, _)| (at + 1_000_000_000..at + 30_000_000_000).contains(t))
            .map(|(_, pose)| point_distance(&point, *pose))
            .min_by(f64::total_cmp);
        if let Some(distance) = closest {
            observed += 1;
            within_15m += usize::from(distance <= 15.);
        }
    }
    println!("post_turn_gps_within_15m={within_15m}/{observed}");
    println!("model_raster_hash={:016x}", model_hash.finish());
    if let Some(web) = web {
        println!("web_preview_counts={:?}", web.counts);
    }
    if std::env::var_os("VNAVI_TILE_KEYS").is_some() {
        for (x, y) in tile_keys {
            println!("15_{x}_{y}.gz");
        }
    }
    Ok(())
}

#[derive(Default)]
struct WebReplay {
    route: DisplayRouteTracker,
    display: StockDisplay,
    renderer: MapRenderer,
    counts: BTreeMap<&'static str, usize>,
    last_probe: u64,
    deviation: bool,
}

impl WebReplay {
    fn update_route(&mut self, now: u64, packets: &[Packet], valid: bool) {
        let last = self.route.route();
        self.route.update(packets, now, valid);
        let route = self.route.route();
        if route != last {
            println!("web_route_ns={now} {route:?}");
            self.deviation = false;
        }
    }

    fn update(
        &mut self,
        now: u64,
        driving: bool,
        hint: Option<(u8, f64)>,
        stamp: u64,
        motion: Option<Motion>,
        tiles: &mut HybridTiles<Offline>,
    ) {
        let route = self.route.route();
        let DisplayRoute::Active(epoch) = route else {
            return;
        };
        if !driving || now.saturating_sub(self.last_probe) < 500_000_000 {
            return;
        }
        self.last_probe = now;
        let Some(motion) = motion else { return };
        let turn = hint
            .filter(|_| route.includes(stamp))
            .and_then(|(side, meters)| Exit::city_turn(side, meters))
            .map(|exit| TurnCandidate { exit, stamp });
        let mut matched = None;
        let result = self
            .display
            .update(epoch, now as f64 * 1e-9, motion, turn, |pose, exit| {
                let path = self.renderer.stock_display_path(tiles, pose, exit)?;
                matched = path.as_ref().map(|_| {
                    if exit.is_some() {
                        "turn_matches"
                    } else {
                        "straight_matches"
                    }
                });
                Ok(path)
            });
        let mut count = |key| *self.counts.entry(key).or_default() += 1;
        if let Some(matched) = matched {
            count(matched);
        }
        count(match result {
            Ok(Preview::Deviated) => {
                if !self.deviation {
                    println!("web_deviation_ns={now}");
                    self.deviation = true;
                }
                "deviation_hidden"
            }
            Ok(Preview::NoMatch) => "no_match",
            Ok(Preview::Path(path)) => match self.renderer.render_display(tiles, motion.pose, path)
            {
                Ok(map) if map.valid_display() => "ready",
                _ => "tiles_unavailable",
            },
            Err(_) => "tiles_unavailable",
        });
        if !matches!(result, Ok(Preview::Deviated)) {
            self.deviation = false;
        }
    }
}

fn point_distance(point: &[f64; 2], pose: Position) -> f64 {
    let east = (point[0] - pose.longitude) * pose.latitude.to_radians().cos();
    east.hypot(point[1] - pose.latitude) * 111_320.
}
