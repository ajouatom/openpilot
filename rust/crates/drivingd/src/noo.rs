//! NOO input v0: the 47 navigation floats rebuilt for models trained on
//! them (`NavModelCommand` 2), and logged on `nooInput` (5 Hz) so the
//! device vector can be checked against the offline builder
//! (training PC `noo/noo_features.py`, same layout and scaling).
//!
//! | index | value |
//! |---|---|
//! | 0-15 | TMAP route points 10, 20, ... 80 m ahead (x ahead, y right) / 50, from the car's GPS position projected on the route line and the route's own direction there (GPS heading swings +-7 deg on a straight) |
//! | 16-23 | current guidance one-hot: none/straight, left, right, fork-exit left, fork-exit right, U-turn, roundabout, arrive |
//! | 24 | distance to the current guidance / 100 (0-3) |
//! | 25, 26 | next guidance side (-1 left, +1 right), distance / 100 |
//! | 27-29 | TMAP lanes: lanes to the nearest route lane / 3 (- left), valid, lane count / 6 |
//! | 30-33 | stop line distance / 50, seen; crosswalk distance / 50, seen (recognizer) |
//! | 34-39 | left solid, left dashed, right solid, right dashed, left yellow, right yellow (recognizer) |
//! | 40-44 | signal red, green, left arrow, signal valid, signal distance / 100 |
//! | 45 | route valid (route, not off route, car within 30 m of the line) |
//! | 46 | 1 (v0) |
//!
//! Without the recognizer (or older than `RECOG_MAX_AGE_S`) 30-39 stay 0;
//! the model input (`model_vector`) always leaves them 0, only the log has them.
use crate::{bus, Error};
use openpilot_cereal::{custom_capnp::carrot_navi_state, log_capnp::event};
use openpilot_messaging::state::State;
use openpilot_modeld::navigation::NAVIGATION_LEN;

/// carrotNavi arrives at 2.5-3 Hz; older than this counts as no navigation.
const NAVI_MAX_AGE_S: f64 = 1.0;
/// The recognizer answers about once a second on the phone; the offline
/// labels are 5 Hz, so a result is held this long (stop line moved by speed).
pub const RECOG_MAX_AGE_S: f64 = 1.5;
/// Beyond this the car is not on the route line.
const ROUTE_MAX_OFFSET_M: f64 = 30.0;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Route {
    pub latitude: f64,
    pub longitude: f64,
    pub polyline: Vec<(f64, f64)>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Guidance {
    pub turn_type: i32,
    pub distance_m: i32,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Lanes {
    pub count: i64,
    pub current: i64,
    pub on_route: Vec<i64>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Signal {
    pub red: bool,
    pub green: bool,
    pub left: bool,
    pub distance_m: i32,
}

/// Line kind 1 solid, 0 dashed, -1 none; colour 1 white, 2 yellow, 3 blue.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Recog {
    pub stop_m: Option<f64>,
    pub crosswalk_m: Option<f64>,
    pub left_kind: i8,
    pub left_color: i8,
    pub right_kind: i8,
    pub right_color: i8,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Inputs {
    /// `None`: no fresh carrotNavi at all.
    pub navi: Option<Navi>,
    pub recog: Option<Recog>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Navi {
    /// The car position and route, when the route is present and not off route.
    pub route: Option<Route>,
    pub current: Option<Guidance>,
    pub next: Option<Guidance>,
    pub lanes: Option<Lanes>,
    pub signal: Option<Signal>,
}

const LEFT: usize = 1;
const RIGHT: usize = 2;
const FORK_LEFT: usize = 3;
const FORK_RIGHT: usize = 4;
const UTURN: usize = 5;
const ROUNDABOUT: usize = 6;
const ARRIVE: usize = 7;

/// TMAP turnType to the guidance slot (carrot-man `serv::turn::turn_mapping`).
pub fn turn_class(turn_type: i32) -> usize {
    match turn_type {
        12 | 16 => LEFT,
        13 | 19 => RIGHT,
        102 | 105 | 112 | 115 | 7 | 44 | 17 | 75 | 76 | 118 | 1002 | 1006 => FORK_LEFT,
        101 | 104 | 111 | 114 | 6 | 43 | 73 | 74 | 123 | 124 | 117 | 1003 | 1007 => FORK_RIGHT,
        14 => UTURN,
        131..=142 => ROUNDABOUT,
        201 => ARRIVE,
        _ => 0,
    }
}

fn side(class: usize) -> f32 {
    match class {
        LEFT | FORK_LEFT => -1.,
        RIGHT | FORK_RIGHT => 1.,
        _ => 0.,
    }
}

fn interp(x: f64, xs: &[f64], points: &[(f64, f64)]) -> (f64, f64) {
    if x <= xs[0] {
        return points[0];
    }
    let last = xs.len() - 1;
    if x >= xs[last] {
        return points[last];
    }
    let i = xs.partition_point(|&v| v <= x) - 1;
    let span = xs[i + 1] - xs[i];
    let (a, b) = (points[i], points[i + 1]);
    if span <= 0. {
        return a;
    }
    (
        a.0 + (b.0 - a.0) * (x - xs[i]) / span,
        a.1 + (b.1 - a.1) * (x - xs[i]) / span,
    )
}

/// Route points 10..80 m ahead along the polyline from the car's projection,
/// in the frame of the projection point and the route direction there (5 m
/// either side), x ahead / y right. `None` off the line.
pub fn route_points(route: &Route) -> Option<[[f64; 2]; 8]> {
    fn valid(lat: f64, lon: f64) -> bool {
        (-90. ..=90.).contains(&lat) && (-180. ..=180.).contains(&lon)
    }
    if route.polyline.len() < 2 || !valid(route.latitude, route.longitude) {
        return None;
    }
    let cos = route.latitude.to_radians().cos();
    let mut points = Vec::with_capacity(route.polyline.len());
    for &(lat, lon) in &route.polyline {
        if !valid(lat, lon) {
            return None;
        }
        points.push((
            (lon - route.longitude) * 111_320.0 * cos,
            (lat - route.latitude) * 110_540.0,
        ));
    }
    let (mut best, mut best_d, mut best_u, mut best_q) = (0, f64::INFINITY, 0., (0., 0.));
    for (i, pair) in points.windows(2).enumerate() {
        let (a, b) = (pair[0], pair[1]);
        let ab = (b.0 - a.0, b.1 - a.1);
        let len2 = (ab.0 * ab.0 + ab.1 * ab.1).max(1e-6);
        let u = (-(a.0 * ab.0 + a.1 * ab.1) / len2).clamp(0., 1.);
        let q = (a.0 + ab.0 * u, a.1 + ab.1 * u);
        let d = q.0.hypot(q.1);
        if d < best_d {
            (best, best_d, best_u, best_q) = (i, d, u, q);
        }
    }
    if best_d > ROUTE_MAX_OFFSET_M {
        return None;
    }
    let mut s = vec![0.0; points.len()];
    for i in 1..points.len() {
        let (a, b) = (points[i - 1], points[i]);
        s[i] = s[i - 1] + (b.0 - a.0).hypot(b.1 - a.1);
    }
    let end = s[s.len() - 1];
    if end <= 0. {
        return None;
    }
    let s0 = s[best] + best_u * (s[best + 1] - s[best]);
    let before = interp((s0 - 5.).max(0.), &s, &points);
    let after = interp((s0 + 5.).min(end), &s, &points);
    let heading = (after.0 - before.0).atan2(after.1 - before.1);
    let (sin, cos) = heading.sin_cos();
    let mut out = [[0.; 2]; 8];
    for (k, item) in out.iter_mut().enumerate() {
        let at = (s0 + 10. * (k + 1) as f64).min(end);
        let (east, north) = interp(at, &s, &points);
        let e = east - best_q.0;
        let n = north - best_q.1;
        *item = [e * sin + n * cos, e * cos - n * sin];
    }
    Some(out)
}

pub fn vector(inputs: &Inputs) -> [f32; NAVIGATION_LEN] {
    let mut v = [0f32; NAVIGATION_LEN];
    v[46] = 1.;
    match &inputs.navi {
        None => v[16] = 1.,
        Some(navi) => {
            if let Some(points) = navi.route.as_ref().and_then(route_points) {
                for (k, [x, y]) in points.iter().enumerate() {
                    v[2 * k] = (x / 50.) as f32;
                    v[2 * k + 1] = (y / 50.) as f32;
                }
                v[45] = 1.;
            }
            let class = navi.current.map_or(0, |g| turn_class(g.turn_type));
            v[16 + class] = 1.;
            if let Some(g) = navi.current.filter(|g| class > 0 && g.distance_m >= 0) {
                v[24] = (g.distance_m as f32 / 100.).min(3.);
            }
            if let Some(g) = navi.next {
                let next = turn_class(g.turn_type);
                if next > 0 && g.distance_m >= 0 {
                    v[25] = side(next);
                    v[26] = (g.distance_m as f32 / 100.).min(3.);
                }
            }
            if let Some(lanes) = navi.lanes.as_ref() {
                if (1..=lanes.count).contains(&lanes.current) {
                    if let Some(&target) = lanes
                        .on_route
                        .iter()
                        .filter(|&&lane| (1..=lanes.count).contains(&lane))
                        .min_by_key(|&&lane| (lane - lanes.current).abs())
                    {
                        v[27] = ((target - lanes.current) as f32 / 3.).clamp(-1., 1.);
                        v[28] = 1.;
                        v[29] = lanes.count as f32 / 6.;
                    }
                }
            }
            if let Some(signal) = navi.signal {
                v[40] = f32::from(u8::from(signal.red));
                v[41] = f32::from(u8::from(signal.green));
                v[42] = f32::from(u8::from(signal.left));
                v[43] = 1.;
                v[44] = (signal.distance_m.max(0) as f32 / 100.).min(3.);
            }
        }
    }
    if let Some(recog) = inputs.recog {
        if let Some(d) = recog.stop_m {
            v[30] = (d / 50.) as f32;
            v[31] = 1.;
        }
        if let Some(d) = recog.crosswalk_m {
            v[32] = (d / 50.) as f32;
            v[33] = 1.;
        }
        v[34] = f32::from(u8::from(recog.left_kind == 1));
        v[35] = f32::from(u8::from(recog.left_kind == 0));
        v[36] = f32::from(u8::from(recog.right_kind == 1));
        v[37] = f32::from(u8::from(recog.right_kind == 0));
        v[38] = f32::from(u8::from(recog.left_color == 2));
        v[39] = f32::from(u8::from(recog.right_color == 2));
    }
    v
}

/// What the model gets: the recognizer slots (30-39) stay 0. The phone
/// recognizer answers about once a second, too slow and too uneven to steer
/// by; NOO models see stop lines and line types through the camera and learn
/// them as extra outputs from the offline recognizer labels instead (a linear
/// probe on N16's own features already finds line types and crosswalks, AUC
/// 0.86-0.95). The log (`message`) keeps the recognizer values.
pub fn model_vector(inputs: &Inputs) -> [f32; NAVIGATION_LEN] {
    without_recognizer(vector(inputs))
}

pub fn without_recognizer(mut v: [f32; NAVIGATION_LEN]) -> [f32; NAVIGATION_LEN] {
    v[30..40].fill(0.);
    v
}

/// The carrotNavi half, `None` without a fresh message.
pub fn read_navi(state: &State, now: f64) -> Result<Option<Navi>, Error> {
    let topic = state.topic("carrotNavi")?;
    let age = now - topic.receive_time;
    if !topic.seen || !topic.valid || !(0. ..NAVI_MAX_AGE_S).contains(&age) {
        return Ok(None);
    }
    let event::CarrotNavi(value) = topic.event()?.which()? else {
        return Ok(None);
    };
    navi_input(value?, topic.log_mono_time, age)
}

fn navi_input(
    navi: carrot_navi_state::Reader<'_>,
    published: u64,
    age: f64,
) -> Result<Option<Navi>, Error> {
    if !bus::navi_on_route(navi)? {
        return Ok(None);
    }
    let vehicle = navi.get_vehicle()?;
    let route = navi.get_route()?;
    let polyline = route.get_polyline()?;
    let route = (vehicle.get_meta()?.get_present()
        && vehicle.get_latitude().abs() > 1.
        && route.get_meta()?.get_present()
        && polyline.len() >= 2)
        .then(|| Route {
            latitude: vehicle.get_latitude(),
            longitude: vehicle.get_longitude(),
            polyline: polyline
                .iter()
                .map(|point| (point.get_latitude(), point.get_longitude()))
                .collect(),
        });
    let guidance = |g: carrot_navi_state::guidance::Reader<'_>| -> Result<Option<Guidance>, Error> {
        let meta = g.get_meta()?;
        // TMAP retains an unchanged turn at a stop. Only reject future receipts here.
        let present = meta.get_present() && meta.get_received_mono_time_nanos() <= published;
        Ok(present.then(|| Guidance {
            turn_type: g.get_turn_type(),
            distance_m: g.get_distance_m(),
        }))
    };
    let lanes = bus::current_lane(navi, published, age)?.map(|lane| Lanes {
        count: lane.count,
        current: lane.current,
        on_route: lane.on_route,
    });
    let signal = navi.get_traffic_signal()?;
    let meta = signal.get_meta()?;
    let fresh = bus::item_age(meta.get_received_mono_time_nanos(), published, age)
        .is_some_and(|age| age < NAVI_MAX_AGE_S);
    let signal = (meta.get_present()
        && signal.get_visible()
        && signal.get_distance_m() >= 0
        && fresh
        && (signal.get_red_valid() || signal.get_green_valid() || signal.get_left_valid()))
    .then(|| Signal {
        red: signal.get_red_valid() && signal.get_red_on(),
        green: signal.get_green_valid() && signal.get_green_on(),
        left: signal.get_left_valid() && signal.get_left_on(),
        distance_m: signal.get_distance_m(),
    });
    Ok(Some(Navi {
        route,
        current: guidance(navi.get_guidance_current()?)?,
        next: guidance(navi.get_guidance_next()?)?,
        lanes,
        signal,
    }))
}

/// A row of the recognizer's 960x540 view in the full frame (its centred
/// 16:9 crop, xiaoge `source_row`).
fn view_row(width: u32, height: u32, row: f64) -> f64 {
    let (width, height) = (f64::from(width), f64::from(height));
    let crop = if width * 9. >= height * 16. {
        height
    } else {
        (width * 9. / 16.).floor()
    };
    ((height - crop) / 2.).floor() + row * crop / 540.
}

/// The recognizer half from the xiaoge JSON (`lane` and, on newer Apps,
/// `recog`), `None` when missing or older than `RECOG_MAX_AGE_S`.
pub fn parse_recog(
    json: &serde_json::Value,
    age: f64,
    rpy: Option<[f64; 3]>,
    v_ego: f64,
) -> Option<Recog> {
    parse_items(json, Some(age), Some(age), rpy, v_ego)
}

fn parse_items(
    json: &serde_json::Value,
    lane_age: Option<f64>,
    recog_age: Option<f64>,
    rpy: Option<[f64; 3]>,
    v_ego: f64,
) -> Option<Recog> {
    let fresh = 0. ..=RECOG_MAX_AGE_S;
    let lane = json.get("lane").filter(|lane| {
        lane_age.is_some_and(|age| (0. ..=0.5).contains(&age))
            && lane.get("valid").and_then(serde_json::Value::as_bool) == Some(true)
    });
    let recog = json.get("recog").filter(|recog| {
        recog.is_object() && recog.get("valid").is_none_or(|v| v.as_bool() == Some(true))
    });
    let observation = recog.zip(recog_age.filter(|age| fresh.contains(age)));
    if lane.is_none() && observation.is_none() {
        return None;
    }
    let field = |key: &str| {
        lane?
            .get(key)
            .and_then(serde_json::Value::as_i64)
            .and_then(|v| i8::try_from(v).ok())
    };
    let mut out = Recog {
        stop_m: None,
        crosswalk_m: None,
        left_kind: field("leftLine").unwrap_or(-1),
        left_color: field("leftColor").unwrap_or(0),
        right_kind: field("rightLine").unwrap_or(-1),
        right_color: field("rightColor").unwrap_or(0),
    };
    if let (Some((recog, age)), Some(rpy)) = (observation, rpy.filter(|_| v_ego.is_finite())) {
        let width = recog
            .get("frameWidth")
            .and_then(serde_json::Value::as_u64)
            .and_then(|w| u32::try_from(w).ok());
        let height = recog
            .get("frameHeight")
            .and_then(serde_json::Value::as_u64)
            .and_then(|h| u32::try_from(h).ok());
        if let (Some(width), Some(height)) = (width, height) {
            let moved = v_ego.max(0.) * age;
            let seen = |flag: &str| {
                recog
                    .get(flag)
                    .and_then(serde_json::Value::as_bool)
                    .unwrap_or(false)
            };
            let row = |key: &str| {
                recog
                    .get(key)
                    .and_then(serde_json::Value::as_f64)
                    .filter(|&r| r >= 0.)
            };
            if seen("stopLine") {
                out.stop_m = row("stopLineRow")
                    .and_then(|r| bus::ground_distance(r, width, height, rpy))
                    .map(|d| (d - moved).max(0.));
            }
            if seen("crosswalk") {
                out.crosswalk_m = row("crosswalkY")
                    .and_then(|r| {
                        bus::ground_distance(view_row(width, height, r), width, height, rpy)
                    })
                    .map(|d| (d - moved).max(0.));
            }
        }
    }
    Some(out)
}

pub fn read_recog(
    state: &State,
    rpy: Option<[f64; 3]>,
    v_ego: f64,
    now: f64,
) -> Result<Option<Recog>, Error> {
    let topic = state.topic("customReservedRawData0")?;
    if !topic.fresh(now, RECOG_MAX_AGE_S) {
        return Ok(None);
    }
    let since_receive = now - topic.receive_time;
    let event::CustomReservedRawData0(bytes) = topic.event()?.which()? else {
        return Ok(None);
    };
    let Ok(json) = serde_json::from_slice::<serde_json::Value>(bytes?) else {
        return Ok(None);
    };
    // Lane and stop-line inference are published independently. A fresh item
    // cannot refresh another, and an old result must not hide a fresh one.
    let age = |key: &str| match json.get(key)?.get("receivedMonoTimeNanos") {
        Some(stamp) => {
            let received = stamp.as_u64()?;
            if received == 0 {
                return None;
            }
            bus::item_age(received, topic.log_mono_time, since_receive)
        }
        None => Some(since_receive),
    };
    Ok(parse_items(&json, age("lane"), age("recog"), rpy, v_ego))
}

pub fn read(state: &State, rpy: Option<[f64; 3]>, v_ego: f64, now: f64) -> Inputs {
    Inputs {
        navi: read_navi(state, now).unwrap_or(None),
        recog: read_recog(state, rpy, v_ego, now).unwrap_or(None),
    }
}

/// The `nooInput` event (cereal `Custom.NooInput`).
pub fn message(
    v: &[f32; NAVIGATION_LEN],
    inputs: &Inputs,
    mono_ns: u64,
    mode: i64,
) -> Result<Vec<u8>, Error> {
    let mut message = capnp::message::Builder::new_default();
    let mut event = message.init_root::<event::Builder>();
    event.set_valid(true);
    event.set_log_mono_time(mono_ns);
    let mut noo = event.init_noo_input();
    noo.set_version(0);
    noo.set_nav_model_command(i8::try_from(mode).unwrap_or(-1));
    noo.set_navi_present(inputs.navi.is_some());
    noo.set_recog_present(inputs.recog.is_some());
    let mut vector = noo.init_vector(NAVIGATION_LEN as u32);
    for (i, &x) in v.iter().enumerate() {
        vector.set(i as u32, x);
    }
    Ok(capnp::serialize::write_message_to_words(&message))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// lat/lon of a point `east`, `north` metres from (lat0, lon0).
    fn at(lat0: f64, lon0: f64, east: f64, north: f64) -> (f64, f64) {
        (
            lat0 + north / 110_540.0,
            lon0 + east / (111_320.0 * lat0.to_radians().cos()),
        )
    }

    fn navigation(visible: bool, distance: i32, red_valid: bool, received: u64) -> Navi {
        let mut message = capnp::message::Builder::new_default();
        let mut navi = message.init_root::<carrot_navi_state::Builder>();
        navi.set_schema_version(1);
        navi.set_connected(true);
        navi.set_session_id("test");

        let mut lane = navi.reborrow().init_lane_current();
        lane.reborrow().init_meta().set_present(true);
        lane.set_visible(visible);
        lane.set_count(2);
        lane.set_current_lane(1);
        lane.set_distance_m(distance);
        let mut available = lane.init_available(3);
        available.set(1, 1);
        available.set(2, 1);

        let mut signal = navi.reborrow().init_traffic_signal();
        signal.set_visible(true);
        signal.set_red_valid(red_valid);
        signal.set_red_on(true);
        signal.set_green_on(true);
        signal.set_left_on(true);
        signal.set_distance_m(35);
        let mut meta = signal.init_meta();
        meta.set_present(true);
        meta.set_received_mono_time_nanos(received);

        let reader: carrot_navi_state::Reader<'_> = message.get_root_as_reader().unwrap();
        navi_input(reader, 10_000_000_000, 0.25).unwrap().unwrap()
    }

    #[test]
    fn hidden_or_passed_lanes_cannot_guide_the_model() {
        assert!(navigation(false, 40, false, 0).lanes.is_none());
        assert!(navigation(true, -1, false, 0).lanes.is_none());
        let lanes = navigation(true, 40, false, 0).lanes.unwrap();
        assert_eq!((lanes.count, lanes.current), (2, 1));
        assert_eq!(lanes.on_route, [2]);
    }

    #[test]
    fn a_new_heartbeat_cannot_enable_invalid_or_expired_lamps() {
        let signal = |valid, received| navigation(true, 40, valid, received).signal;
        assert!(signal(false, 0).is_none());
        assert!(signal(true, 9_200_000_000).is_none());
        assert!(signal(true, 10_000_000_001).is_none());
        let light = signal(true, 9_500_000_000).unwrap();
        assert!(light.red && !light.green && !light.left);
        assert_eq!(light.distance_m, 35);
    }

    #[test]
    fn invalid_or_zero_length_routes_are_not_projection_candidates() {
        let mut route = Route {
            latitude: 37.,
            longitude: 127.,
            polyline: vec![(37., 127.), (37., 127.)],
        };
        assert!(route_points(&route).is_none());
        route.polyline.push((37.001, 127.));
        let p = route_points(&route).unwrap();
        assert!((p[0][0] - 10.).abs() < 1e-6);
        route.polyline.push((f64::NAN, 127.));
        assert!(route_points(&route).is_none());
        route.polyline[2] = (37., 181.);
        assert!(route_points(&route).is_none());
    }

    #[test]
    fn lanes_outside_the_road_are_not_model_guidance() {
        let mut lanes = Lanes {
            count: 2,
            current: 2,
            on_route: vec![i64::MIN, 3],
        };
        let lane_features = |lanes| {
            let nav = Navi {
                lanes: Some(lanes),
                ..Navi::default()
            };
            let v = model_vector(&Inputs {
                navi: Some(nav),
                recog: None,
            });
            [v[27], v[28], v[29]]
        };
        assert_eq!(lane_features(lanes.clone()), [0.; 3]);
        lanes.on_route.push(1);
        assert_eq!(lane_features(lanes.clone())[1], 1.);
        lanes.current = 3;
        assert_eq!(lane_features(lanes), [0.; 3]);
    }

    #[test]
    fn a_left_turn_ahead_bends_the_route_points_left() {
        let (lat0, lon0) = (37.5, 127.0);
        // route north 40 m then west 100 m; car 3 m east of the line (lane offset) at the start
        let polyline = vec![
            at(lat0, lon0, 0., -20.),
            at(lat0, lon0, 0., 40.),
            at(lat0, lon0, -100., 40.),
        ];
        let route = Route {
            latitude: lat0,
            longitude: lon0 + 3. / (111_320.0 * lat0.to_radians().cos()),
            polyline,
        };
        let p = route_points(&route).unwrap();
        // 10, 20, 30, 40 m straight ahead from the projection (the 3 m offset is dropped)
        for (k, [x, y]) in p.iter().take(4).enumerate() {
            assert!((x - 10. * (k + 1) as f64).abs() < 0.05, "{k} {x}");
            assert!(y.abs() < 0.05, "{k} {y}");
        }
        // 80 m = 40 m past the corner, to the left (y < 0)
        assert!(
            (p[7][0] - 40.).abs() < 0.1 && (p[7][1] + 40.).abs() < 0.1,
            "{:?}",
            p[7]
        );
        // off the line by more than 30 m: none
        let far = Route {
            longitude: lon0 + 40. / (111_320.0 * lat0.to_radians().cos()),
            ..route
        };
        assert!(route_points(&far).is_none());
    }

    #[test]
    fn the_vector_matches_the_offline_layout() {
        let navi = Navi {
            route: None,
            current: Some(Guidance {
                turn_type: 12,
                distance_m: 120,
            }),
            next: Some(Guidance {
                turn_type: 43,
                distance_m: 900,
            }),
            lanes: Some(Lanes {
                count: 4,
                current: 1,
                on_route: vec![3, 4],
            }),
            signal: Some(Signal {
                red: true,
                green: false,
                left: true,
                distance_m: 80,
            }),
        };
        let recog = Recog {
            stop_m: Some(25.),
            crosswalk_m: None,
            left_kind: 1,
            left_color: 2,
            right_kind: 0,
            right_color: 1,
        };
        let v = vector(&Inputs {
            navi: Some(navi),
            recog: Some(recog),
        });
        assert_eq!(v[16 + LEFT], 1.);
        assert!((v[24] - 1.2).abs() < 1e-6);
        assert_eq!((v[25], v[26]), (1., 3.));
        assert!((v[27] - 2. / 3.).abs() < 1e-6 && v[28] == 1. && (v[29] - 4. / 6.).abs() < 1e-6);
        assert!((v[30] - 0.5).abs() < 1e-6 && v[31] == 1. && v[33] == 0.);
        assert_eq!(&v[34..40], &[1., 0., 0., 1., 1., 0.]);
        assert_eq!(&v[40..44], &[1., 0., 1., 1.]);
        assert!((v[44] - 0.8).abs() < 1e-6);
        assert_eq!((v[45], v[46]), (0., 1.));
        // no navigation, no recognizer: only "none" and the version flag
        let empty = vector(&Inputs::default());
        assert_eq!(empty.iter().filter(|&&x| x != 0.).count(), 2);
        assert_eq!((empty[16], empty[46]), (1., 1.));
    }

    #[test]
    fn the_model_never_gets_the_recognizer() {
        let recog = Recog {
            stop_m: Some(25.),
            crosswalk_m: Some(30.),
            left_kind: 1,
            left_color: 2,
            right_kind: 0,
            right_color: 1,
        };
        let inputs = Inputs {
            navi: Some(Navi {
                current: Some(Guidance {
                    turn_type: 13,
                    distance_m: 50,
                }),
                ..Navi::default()
            }),
            recog: Some(recog),
        };
        let log = vector(&inputs);
        let model = model_vector(&inputs);
        assert_eq!(model, without_recognizer(log));
        assert_eq!(&log[..30], &model[..30]);
        assert_eq!(&log[40..], &model[40..]);
        assert!(model[30..40].iter().all(|&x| x == 0.));
        assert_eq!(model[16 + RIGHT], 1.);
        assert!(log[30..40].iter().any(|&x| x != 0.));
    }

    #[test]
    fn turn_types_follow_carrot_man() {
        assert_eq!(turn_class(12), LEFT);
        assert_eq!(turn_class(19), RIGHT);
        assert_eq!(turn_class(44), FORK_LEFT);
        assert_eq!(turn_class(104), FORK_RIGHT);
        assert_eq!(turn_class(14), UTURN);
        assert_eq!(turn_class(201), ARRIVE);
        assert_eq!(turn_class(51), 0);
    }

    #[test]
    fn the_recognizer_is_used_only_while_fresh() {
        let json: serde_json::Value = serde_json::from_str(
            r#"{"type":"xiaogeVision","lane":{"leftLine":1,"rightLine":0,"leftColor":2,"rightColor":1,"valid":true},
               "recog":{"stopLine":true,"stopLineRow":765.5,"frameWidth":1928,"frameHeight":1208,"crosswalk":false,"crosswalkY":-1}}"#,
        )
        .unwrap();
        let r = parse_recog(&json, 0.5, Some([0.0; 3]), 10.).unwrap();
        // row 765.5 on a level 1928x1208 camera = 20 m, 5 m driven in 0.5 s
        assert!((r.stop_m.unwrap() - 15.).abs() < 0.05, "{:?}", r.stop_m);
        assert_eq!((r.left_kind, r.left_color, r.right_kind), (1, 2, 0));
        assert!(parse_recog(&json, 2.0, Some([0.0; 3]), 10.).is_none());
        let no_lane = parse_recog(&json, 0.501, Some([0.0; 3]), 10.).unwrap();
        assert_eq!(no_lane.left_kind, -1);
        assert!(no_lane.stop_m.is_some());
        // an older App without `recog`: line types only
        let old: serde_json::Value =
            serde_json::from_str(r#"{"lane":{"leftLine":1,"rightLine":1,"valid":true}}"#).unwrap();
        let r = parse_recog(&old, 0.2, Some([0.0; 3]), 10.).unwrap();
        assert_eq!((r.stop_m, r.left_kind), (None, 1));
    }

    fn recognizer_state(lane: u64, stop: u64, valid: bool) -> State {
        let json = serde_json::json!({
            "lane": {
                "valid": true, "leftLine": 1, "leftColor": 2, "receivedMonoTimeNanos": lane
            },
            "recog": {
                "valid": valid, "stopLine": true, "stopLineRow": 765.5,
                "frameWidth": 1928, "frameHeight": 1208, "receivedMonoTimeNanos": stop
            }
        });
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(true);
        event.set_log_mono_time(10_000_000_000);
        event.set_custom_reserved_raw_data0(&serde_json::to_vec(&json).unwrap());
        let topics = ["modelV2", "customReservedRawData0"];
        let mut state = State::new(&topics, Default::default()).unwrap();
        let bytes = capnp::serialize::write_message_to_words(&message);
        state.update(10., &[bytes]).unwrap();
        state
    }

    #[test]
    fn lane_and_stop_line_receipts_are_independent() {
        let rpy = Some([0.; 3]);
        let fresh = 10_000_000_000;
        let old = 8_000_000_000;
        let state = recognizer_state(old, fresh, true);
        let obs = read_recog(&state, rpy, 10., 10.2).unwrap().unwrap();
        assert_eq!((obs.left_kind, obs.left_color), (-1, 0));
        let stop = bus::stop_line(&state, rpy, 10., 10.2).unwrap();
        assert!((stop - 18.).abs() < 0.05);
        assert_eq!(obs.stop_m, Some(stop));
        assert!(bus::stop_line(&state, rpy, 10., 9.9).is_none());
        assert!(bus::stop_line(&state, rpy, 10., 10.41).is_none());

        for (stamp, valid) in [(old, true), (fresh + 1, true), (fresh, false), (0, true)] {
            let state = recognizer_state(fresh, stamp, valid);
            let obs = read_recog(&state, rpy, 10., 10.2).unwrap().unwrap();
            assert_eq!((obs.left_kind, obs.left_color), (1, 2));
            assert!(obs.stop_m.is_none());
            assert!(bus::stop_line(&state, rpy, 10., 10.2).is_none());
        }
    }

    #[test]
    fn view_rows_map_to_the_full_frame() {
        // 1928x1208: the 16:9 crop is 1928x1084, 62 rows from the top
        assert!((view_row(1928, 1208, 0.) - 62.).abs() < 1e-9);
        assert!((view_row(1928, 1208, 540.) - (62. + 1084.)).abs() < 1e-9);
    }
}
