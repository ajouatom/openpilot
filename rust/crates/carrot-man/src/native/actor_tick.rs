use super::super::{
    broadcast::Broadcast,
    bus, clock,
    config::Config,
    parameters::{Write, Writes},
};
use crate::{
    curve::{curve_speed, CurveInput, VisionCurveSpeed},
    geos::Geos,
    owner::Owner,
    route::RouteInput,
    serv::{merge::Place, TickInput},
    Error,
};
use openpilot_messaging::runtime::{PubMaster, SubMaster};
use openpilot_params::Params;
use std::{
    fmt::Write as _,
    sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering},
    time::Duration,
};

/// The tick runs at 20 Hz; Settings (about 20 Params files), the curve factor
/// and IsOnroad were read from disk every tick. They are read once a second
/// (every PARAMS_EVERY ticks, the first tick included) and reused between.
const PARAMS_EVERY: u32 = 20;
static PARAMS_TICK: AtomicU32 = AtomicU32::new(0);
static CURVE_FACTOR_BITS: AtomicU64 = AtomicU64::new(0);
static ONROAD: AtomicBool = AtomicBool::new(false);
pub(super) struct Tick<'a> {
    pub owner: &'a mut Owner,
    pub sub: &'a mut SubMaster,
    pub publisher: &'a mut PubMaster,
    pub vision: &'a mut VisionCurveSpeed,
    pub geos: Option<&'a Geos>,
    pub params: &'a Params,
    pub writes: &'a Writes,
    pub config: &'a Config,
    pub network_connected: &'a AtomicBool,
    pub broadcast: &'a mut Broadcast,
    pub gps: &'a str,
}
pub(super) fn tick(context: Tick<'_>) -> Result<(), Error> {
    let Tick {
        owner,
        sub,
        publisher,
        vision,
        geos,
        params,
        writes,
        config,
        network_connected,
        broadcast,
        gps,
    } = context;
    sub.update(Duration::ZERO)?;
    let refresh = PARAMS_TICK
        .fetch_add(1, Ordering::Relaxed)
        .is_multiple_of(PARAMS_EVERY);
    if refresh {
        ONROAD.store(
            params.get_bool("IsOnroad").unwrap_or(false),
            Ordering::Relaxed,
        );
        CURVE_FACTOR_BITS.store(
            crate::serv::settings::Settings::curve_factor(params)?.to_bits(),
            Ordering::Relaxed,
        );
    }
    let onroad = ONROAD.load(Ordering::Relaxed);
    let mut inputs = bus::read(&sub.state, gps)?;
    let mono = clock::monotonic();
    network_connected.store(inputs.network_connected, Ordering::Relaxed);
    if let Some(route) = &inputs.navd_route {
        // carrot_man: navd's route waits in RouteSource for its turn.
        owner.route.source.mapbox =
            crate::route_source::coordinates(route.iter().map(|c| (c.latitude, c.longitude)));
    }
    if let Some(payload) = inputs.v2.take() {
        owner.navigation.accept_v2(payload, mono);
    } else if !inputs.v2_alive {
        owner.navigation.v2_transport_lost(mono);
    }
    let odometer = inputs.selfdrive_alive.then_some(inputs.distance_traveled);
    let projected = owner
        .navigation
        .select(mono, odometer)
        .map_err(Error::Contract)?;
    let guide = owner
        .navigation
        .lane_for(&projected, mono)
        .and_then(|lane| {
            crate::serv::types::LaneGuide::from_tmap(
                lane.visible,
                lane.count,
                lane.current_lane,
                lane.distance_m,
                &lane.available,
            )
        });
    let action = owner.serv.project(projected);
    owner.serv.nav.lane_guide = guide;
    if let Some(action) = action {
        writes.send(Write::Traffic(action))?;
    }
    // carrot_man _select_navigation_route: a connected carrotNavi (or pin's
    // Naver) sends its own route; legacy TMAP's comes from 7709 or 7706.
    let v2 = owner
        .serv
        .projected
        .as_ref()
        .and_then(|p| p.selection.snapshot.as_ref())
        .filter(|s| s.source != crate::sources::Source::TmapLegacy)
        .map(|s| {
            if s.control.route_present && !s.control.off_route {
                s.control.route_points.as_slice()
            } else {
                &[]
            }
        });
    let external = crate::wire::external_route_connected(&owner.serv);
    let stock = owner.serv.vehicle_tbt.active || owner.serv.vehicle_tbt.guidance.is_some();
    if let Some((coordinates, id)) =
        owner
            .route
            .select(mono, clock::timestamp()?, external, v2, stock)?
    {
        publisher.send(
            "navRoute",
            &crate::wire::route(&coordinates, id, clock::timestamp()?)?,
        )?;
    }
    let factor = f64::from_bits(CURVE_FACTOR_BITS.load(Ordering::Relaxed));
    let curve = if inputs.model_usable {
        inputs.car.as_ref().and_then(|car| {
            curve_speed(
                &inputs.model,
                CurveInput {
                    v_ego: car.v_ego,
                    sensitivity: factor,
                    lower_limit_kph: owner.serv.curve_floor(mono),
                    speed_ratio: car.v_clu_ratio,
                    a_ego: car.a_ego,
                },
            )
        })
    } else {
        None
    };
    // In the target's units (cluster speed): see curve_speed's ratio.
    vision.ego_kph = inputs.car.as_ref().map(|car| {
        let ratio = if car.v_clu_ratio > 0.5 && car.v_clu_ratio <= 1.2 {
            car.v_clu_ratio
        } else {
            1.
        };
        car.v_ego * 3.6 / ratio
    });
    let vturn = vision.update_nanos(
        curve,
        mono,
        inputs.model_usable.then_some(inputs.model_stamp),
    );
    let preview = owner.route.preview(
        RouteInput {
            onroad,
            active_carrot: owner.serv.nav.active_carrot,
            position: (owner.serv.gps.longitude, owner.serv.gps.latitude),
            heading_deg: owner.serv.gps.bearing,
            road_limit: owner.serv.nav.road_limit,
            deceleration: owner.serv.settings.deceleration,
            v_ego: inputs.car.as_ref().map_or(0., |c| c.v_ego),
            factor: owner.serv.settings.map_turn_factor,
            lower_limit: owner.serv.settings.curve_lower_limit,
        },
        geos,
    )?;
    let mut paths = String::with_capacity(preview.points.len() * 24);
    for (p, d) in preview.points.iter().zip(&preview.distances) {
        if !paths.is_empty() {
            paths.push(';');
        }
        let _ = write!(paths, "{:.2},{:.2},{d:.2}", p.0, p.1);
    }
    if refresh {
        owner.serv.settings = crate::serv::settings::Settings::read(params)?;
        let need_links = owner.serv.settings.atc_lane_count || owner.serv.settings.atc_merge;
        if need_links {
            load_node_links(owner, mono);
        }
        owner.serv.nav.atc_lanes = if owner.serv.settings.atc_lane_count {
            node_lanes(owner)
        } else {
            None
        };
    }
    if !owner.route.active || !owner.serv.settings.atc_merge || owner.serv.off_route {
        owner.serv.merge = Default::default();
        owner.serv.nav.merge_ahead = None;
    } else if refresh {
        owner.serv.nav.merge_ahead = merge_ahead(owner);
    }
    let decision = owner.serv.tick(TickInput {
        now: mono,
        car: inputs.car.clone(),
        selfdrive_alive: inputs.selfdrive_alive,
        distance_traveled: inputs.distance_traveled,
        vision_speed: vturn,
        route_speed: preview.speed,
        gps: inputs.gps.clone(),
        nav_instruction: inputs.instruction.take(),
        lane_change_wait: inputs.lane_change_wait,
        path_bend: if inputs.model_usable {
            crate::curve::path_bend(&inputs.model)
        } else {
            None
        },
    });
    let remote = owner
        .peers
        .selected()
        .map_or(String::new(), |a| a.ip().to_string());
    publisher.send(
        "carrotMan",
        &crate::wire::carrot(&owner.serv, &decision, &remote, clock::timestamp()?, &paths)?,
    )?;
    publisher.send(
        "navInstructionCarrot",
        &crate::wire::instruction(
            &owner.serv,
            &decision,
            bus::fallback(&sub.state)?,
            clock::timestamp()?,
        )?,
    )?;
    broadcast.send(owner, &inputs, params, writes, config, mono)?;
    Ok::<_, Error>(())
}

/// Open the node-link file. It is fetched on its own thread (nodelink::ensure:
/// kept when its hash matches, else downloaded); until it is ready nothing
/// changes, and a failed fetch is tried again after an hour.
fn load_node_links(owner: &mut Owner, mono: f64) {
    if owner.nodelink.is_none() {
        let state = owner.nodelink_fetch.load(Ordering::Acquire);
        if state == 2 {
            owner.nodelink =
                crate::nodelink::NodeLinks::open(std::path::Path::new(crate::nodelink::PATH)).ok();
            if owner.nodelink.is_none() {
                owner.nodelink_fetch.store(3, Ordering::Release);
                owner.nodelink_retry = mono + 3600.;
            }
        } else if (state == 0 || state == 3) && mono >= owner.nodelink_retry {
            owner.nodelink_fetch.store(1, Ordering::Release);
            owner.nodelink_retry = mono + 3600.;
            let fetch = std::sync::Arc::clone(&owner.nodelink_fetch);
            let spawned = std::thread::Builder::new()
                .name("nodelink-fetch".into())
                .spawn(move || {
                    let done = crate::nodelink::ensure(std::path::Path::new(crate::nodelink::PATH));
                    if let Err(error) = &done {
                        eprintln!("carrot_man: node-link file unavailable: {error}");
                    }
                    fetch.store(if done.is_ok() { 2 } else { 3 }, Ordering::Release);
                });
            if spawned.is_err() {
                owner.nodelink_fetch.store(3, Ordering::Release);
            }
        }
    }
}

/// Node-link lanes where the car is and 30 m before the next turn along the
/// route (0 when that point is unknown).
fn node_lanes(owner: &mut Owner) -> Option<(u8, u8)> {
    let links = owner.nodelink.as_mut()?;
    let gps = &owner.serv.gps;
    if gps.latitude.abs() < 1. || gps.longitude.abs() < 1. {
        return None;
    }
    let here = links
        .matched(gps.latitude, gps.longitude, gps.bearing, 20., 45.)?
        .lanes;
    let distance = owner.serv.nav.x_turn_distance;
    let before = if distance > 40. {
        owner
            .route
            .ahead((gps.longitude, gps.latitude), distance - 30.)
            .and_then(|((lon, lat), bearing)| links.matched(lat, lon, bearing, 25., 45.))
            .map_or(0, |l| l.lanes)
    } else {
        0
    };
    Some((here, before))
}

/// A main-line link: expressway or urban expressway rank at a main-line
/// limit. Ramps carry the same rank at a lower limit or a single lane.
fn main_line(link: &crate::nodelink::Link) -> bool {
    link.rank >= MAIN_LINE_RANK && link.speed >= MAIN_LINE_KPH && link.lanes >= 2
}
/// An expressway ramp: main-line rank, but a ramp's limit or a single lane.
/// A road of a lower rank running on into an expressway is no merge (NAS
/// drives 2026-11/12: 13 on-ramp merges had ramp links (1-2 lanes, 10 or 9,
/// 40-60 km/h) before main-line links (2-4 lanes, 80-110 km/h); the 6 other
/// rank changes were ordinary roads (rank 3-7) becoming an expressway).
fn ramp(link: &crate::nodelink::Link) -> bool {
    link.rank >= MAIN_LINE_RANK && (link.speed < MAIN_LINE_KPH || link.lanes == 1)
}
const MAIN_LINE_RANK: u8 = 9;
const MAIN_LINE_KPH: u8 = 80;
/// Look this far (m) along the route for the main line, in these steps.
const MERGE_LOOK_M: f64 = 400.;
const MERGE_STEP_M: f64 = 25.;
/// Which side the ramp joins from: the route this far before the merge point
/// against the main line there.
const MERGE_SIDE_BACK_M: f64 = 40.;

/// What the node-link shows at (latitude, longitude), within 20 m.
fn place<R: std::io::Read + std::io::Seek>(
    links: &mut crate::nodelink::NodeLinks<R>,
    (latitude, longitude): (f64, f64),
    bearing: f64,
) -> Option<Place> {
    let here = links.matched(latitude, longitude, bearing, 20., 45.)?;
    Some(if main_line(&here) {
        Place::MainLine
    } else if ramp(&here) {
        Place::Ramp {
            beside_main_line: links
                .nearest(latitude, longitude, bearing, 20., 45., main_line)
                .is_some(),
        }
    } else {
        Place::Road
    })
}

/// The next point along the route where it leaves a ramp for the main line,
/// while the car is on a ramp it came along (merge.rs).
fn merge_ahead(owner: &mut Owner) -> Option<crate::serv::merge::MergeAhead> {
    let links = owner.nodelink.as_mut()?;
    let gps = &owner.serv.gps;
    if gps.latitude.abs() < 1. || gps.longitude.abs() < 1. {
        return None;
    }
    let place = place(links, (gps.latitude, gps.longitude), gps.bearing);
    let came_along_ramp = owner.serv.merge.on_ramp.update(place);
    if !came_along_ramp || !matches!(place, Some(Place::Ramp { .. })) {
        return None;
    }
    let position = (gps.longitude, gps.latitude);
    let mut distance = MERGE_STEP_M;
    while distance <= MERGE_LOOK_M {
        let ((lon, lat), bearing) = owner.route.ahead(position, distance)?;
        if links
            .matched(lat, lon, bearing, 15., 30.)
            .is_some_and(|link| main_line(&link))
        {
            let back = (distance - MERGE_SIDE_BACK_M).max(1.);
            let ((lon, lat), _) = owner.route.ahead(position, back)?;
            let near = links.nearest(lat, lon, bearing, 60., 30., main_line)?;
            return Some(crate::serv::merge::MergeAhead {
                distance,
                left: near.right_of_link,
            });
        }
        distance += MERGE_STEP_M;
    }
    None
}
