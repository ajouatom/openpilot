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
    serv::TickInput,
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
        if owner.serv.settings.atc_lane_count {
            load_node_links(owner, mono);
        }
        owner.serv.nav.atc_lanes = if owner.serv.settings.atc_lane_count {
            node_lanes(owner)
        } else {
            None
        };
    }
    let decision = owner.serv.tick(TickInput {
        now: mono,
        car: inputs.car.clone(),
        selfdrive_alive: inputs.selfdrive_alive,
        distance_traveled: inputs.distance_traveled,
        vision_speed: vturn,
        path_bend: if inputs.model_usable {
            crate::curve::path_bend(&inputs.model)
        } else {
            None
        },
        route_speed: preview.speed,
        gps: inputs.gps.clone(),
        nav_instruction: inputs.instruction.take(),
        lane_change_wait: inputs.lane_change_wait,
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
