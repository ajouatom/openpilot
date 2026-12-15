//! Stock-navigation ADASISv2 curve & junction decoder (Hyundai/Kia/Genesis CAN-FD).
//!
//! Ported from `joongyu01/carrot-wip-dev` (`opendbc/car/hyundai/carstate.py`):
//! decodes PROSHORT (`0x094`/`0x4BA`/`0x4B7`), ramp PROSHORT (`0x098`/`0x4B0`),
//! STUB (`0x09A`/`0x4BF`), and HDA road class (`0x364`/`0x4A3`) into curve preview
//! and junction outputs on `CarState`.

use super::{
    super::{parameters::setting_int, wire::Values, Error},
    profile::Segment,
    tbt::AnchorKey,
};
use openpilot_params::Params;

pub const MAX_CURVES: usize = 128;
/// R >= 800 m straight/ultra-gentle samples never constrain speed; storing them
/// evicted distant IC/JC loop ramps (joongyu01 000003a8 Dunnae IC).
pub const CURVE_MAX_STORED_SPEED: f64 = 150.0;
pub const CURVE_MAX_DISTANCE: f64 = 8190.0;
/// joongyu01: R ~= 3.8 * |v0 - 511| m, calibrated against the EV4 IMU.
pub const CURVE_RADIUS_SCALE: f64 = 3.8;
pub const CURVE_DISTANCE_FACTOR: f64 = 2.0;
pub const CURVE_SHORT_SPOT_MAX_DISTANCE: f64 = 10.0;
pub const CURVE_SHORT_SPOT_MAX_SPEED: f64 = 60.0;
/// External-navi carrot_man `V_CURVE_LOOKUP_BP` / `V_CRUVE_LOOKUP_VALS` (curvature 1/m -> km/h).
const CURVE_LOOKUP_BP: [f64; 13] = [
    0.0,
    1.0 / 800.0,
    1.0 / 670.0,
    1.0 / 560.0,
    1.0 / 440.0,
    1.0 / 360.0,
    1.0 / 265.0,
    1.0 / 190.0,
    1.0 / 135.0,
    1.0 / 85.0,
    1.0 / 55.0,
    1.0 / 30.0,
    1.0 / 25.0,
];
const CURVE_LOOKUP_VALS: [f64; 13] = [
    300.0, 150.0, 120.0, 110.0, 100.0, 90.0, 80.0, 70.0, 60.0, 50.0, 40.0, 15.0, 5.0,
];
pub const STUB_EXIT_BRANCH_TYPE: u32 = 0x49;
pub const STUB_MERGE_BRANCH_TYPE: u32 = 0x01;
pub const JUNCTION_MAX_DISTANCE: f64 = 2500.0;
pub const MAX_JUNCTIONS: usize = 16;
pub const HDA_TIMEOUT_NS: i128 = 2_000_000_000;
/// 0x4B9/0x099 SEGMENT is event-driven (~300 s refresh); 0x4A3/0x364 (2 s) gates liveness.
pub const ROUTE_TIMEOUT_NS: i128 = 600_000_000_000;
const MS_TO_KPH: f64 = 3.6;
/// Keep an armed ramp preview across the blinker-off -> ramp-entry handoff.
const RAMP_HOLD_NS: u64 = 6_000_000_000;
/// TBT rounding and taper/turn-point offsets.
const RAMP_TBT_JUNCTION_TOLERANCE: f64 = 200.0;
const RAMP_TBT_HOLD_POSITION_TOLERANCE: f64 = 60.0;
const RAMP_TBT_MAX_DISTANCE: f64 = 500.0;
/// A taken exit resets the horizon (route 2); 0000039c showed the JC loop only 20-40 m
/// before it. When the TBT exit counted down within 60 m no more than 200 m back, the
/// armed 0x098 ramp profile becomes the new path's curves.
const RAMP_PROMOTE_TBT_NEAR_M: f64 = 60.0;
const RAMP_PROMOTE_WINDOW_M: f64 = 200.0;
const RAMP_ENTRY_NEAR_M: f64 = 25.0;
/// Exits without a lane zone or stub: on the MPP path 9 is the other branch at the next
/// diverge, accepted when the TBT says exit there and the ramp profile starts at the point.
const RAMP_TBT_ONLY_MAX_DISTANCE: f64 = 300.0;
const RAMP_TBT_ONLY_START_BEFORE_M: f64 = 100.0;
const RAMP_TBT_ONLY_START_AFTER_M: f64 = 250.0;
const RAMP_TBT_ONLY_PASSED_EXIT_M: f64 = 300.0;
/// About 1 deg/s toward the matched exit.
const RAMP_ENTRY_YAW_RAD_S: f64 = 0.018;
const RAMP_PROMOTED_TIMEOUT_NS: i128 = 12_000_000_000;

/// Explicit-TBT and motion inputs of the ramp-curve arming (joongyu01 carstate.py).
#[derive(Clone, Copy, Debug)]
pub struct RampInput {
    /// Explicit 0x2A3 xTurnInfo (-1 inactive); ADASIS turns never arm a ramp.
    pub turn_info: i8,
    pub turn_distance: f64,
    /// (anchor key, anchor odometer) of the explicit TBT distance.
    pub anchor: Option<(AnchorKey, f64)>,
    /// A CarPlay icon change is not yet confirmed.
    pub pending: bool,
    pub yaw_rate: f64,
    pub ev4: bool,
}

impl Default for RampInput {
    fn default() -> Self {
        Self {
            turn_info: -1,
            turn_distance: 0.0,
            anchor: None,
            pending: false,
            yaw_rate: 0.0,
            ev4: false,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct CurveConfig {
    pub speed_factor: f64,
    pub lower_limit: f64,
    pub decel_rate: f64,
    pub control_end: f64,
    pub ramp_control: bool,
}

impl Default for CurveConfig {
    fn default() -> Self {
        Self {
            speed_factor: 1.0,
            lower_limit: 30.0,
            decel_rate: 1.2,
            control_end: 3.0,
            ramp_control: true,
        }
    }
}

impl CurveConfig {
    pub fn read(params: &Params) -> Result<Self, Error> {
        let raw_factor = setting_int(params, "VehicleNaviCurveSpeedFactor")?;
        let factor = if raw_factor <= 0 { 100 } else { raw_factor };
        let raw_lower = setting_int(params, "AutoCurveSpeedLowerLimit")?;
        let lower = if raw_lower <= 0 { 30 } else { raw_lower };
        let raw_decel = setting_int(params, "AutoNaviSpeedDecelRate")?;
        let decel = if raw_decel <= 0 { 120 } else { raw_decel };
        let raw_end = match params.get("VehicleNaviCurveCtrlEnd")? {
            Some(bytes) if !bytes.is_empty() => setting_int(params, "VehicleNaviCurveCtrlEnd")?,
            _ => 3,
        };
        let ramp_control = match params.get("VehicleNaviRampCurveControl")? {
            Some(bytes) if !bytes.is_empty() => params.get_bool("VehicleNaviRampCurveControl")?,
            _ => true,
        };
        Ok(Self {
            speed_factor: (f64::from(factor) * 0.01).clamp(0.5, 3.0),
            lower_limit: f64::from(lower).max(5.0),
            decel_rate: (f64::from(decel) * 0.01).max(0.01),
            control_end: f64::from(raw_end).max(0.0),
            ramp_control,
        })
    }
}

#[derive(Clone, Copy, Debug)]
pub struct DecodedCurve {
    pub offset: f64,
    pub path_index: u8,
    pub span: f64,
    pub curvature: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct CurvePoint {
    pub target: f64,
    pub span: f64,
    pub curvature: f64,
    pub speed: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JunctionSource {
    Taper,
    Stub,
}

#[derive(Clone, Copy, Debug)]
pub struct DecodedJunction {
    pub offset: f64,
    pub path_index: u8,
    pub kind: u8,
    pub length: f64,
    pub lane: u8,
    pub side: u8,
    pub source: JunctionSource,
}

#[derive(Clone, Copy, Debug)]
pub struct Junction {
    pub start: f64,
    pub end: f64,
    pub kind: u8,
    pub side: u8,
    pub lane: u8,
    pub source: JunctionSource,
}

/// joongyu01 `vehicleNaviExitPoints`: raw exit branch points and exit tapers at their
/// own positions (the merged junction list folds a stub into a nearby taper).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ExitPoint {
    /// 1 stub (branch point), 2 taper (lane-zone start).
    pub source: u8,
    /// Stubs: 0 unknown, 1 left, 2 right; tapers: 0.
    pub side: u8,
    /// Odometer position, m.
    pub position: f64,
    /// Taper length, m (0 for stubs).
    pub length: f64,
}

#[derive(Clone, Copy, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct CurveOutput {
    pub distance: f64,
    pub speed: f64,
    pub curvature: f64,
    pub route_active: bool,
    pub route_state: u8,
    pub target_speed: f64,
    pub is_ramp: bool,
    pub road_allowed: bool,
    pub junction_type: u8,
    pub junction_side: u8,
    pub junction_distance: f64,
    pub junction_lane: u8,
    pub frw_info: u8,
}

#[derive(Debug)]
pub struct CurveState {
    pub config: CurveConfig,
    pub curves: Vec<CurvePoint>,
    pub ramp_curves: Vec<CurvePoint>,
    pub junctions: Vec<Junction>,
    pub exit_points: Vec<ExitPoint>,
    /// (side, end odometer) of the last exit junction the car passed.
    pub passed_exit: Option<(u8, f64)>,
    /// Ramp profile kept as the new path's curves after a taken exit's horizon reset.
    pub promoted_curves: Vec<CurvePoint>,
    pub promoted_at: Option<(u64, f64)>,
    pub ramp_hold_side: u8,
    pub ramp_hold_until: u64,
    pub ramp_hold_tbt_position: Option<f64>,
    pub ramp_hold_tbt_anchor: Option<(AnchorKey, f64)>,
    /// (now, odometer) of an EV4 ramp entry on the armed exit.
    pub ramp_handoff: Option<(u64, f64)>,
    pub tbt_exit_near_odom: Option<f64>,
    pub route_state: u8,
    pub route_active: bool,
    pub path_index: Option<u8>,
    pub segment_timestamp: u64,
    pub proshort_timestamp: u64,
    pub proshort_4b7_timestamp: u64,
    pub ramp_timestamp: u64,
    pub ramp_4b0_timestamp: u64,
    pub stub_timestamp: u64,
    /// Curve-only route reset. The source shares one reset timestamp with the
    /// camera/bump events; here a route 3 / path 0|63 segment only drops curve
    /// input, so stock camera/bump control is unchanged when curves are off.
    pub route_reset_timestamp: u64,
}

impl Default for CurveState {
    fn default() -> Self {
        Self {
            config: CurveConfig::default(),
            curves: Vec::new(),
            ramp_curves: Vec::new(),
            junctions: Vec::new(),
            exit_points: Vec::new(),
            passed_exit: None,
            promoted_curves: Vec::new(),
            promoted_at: None,
            ramp_hold_side: 0,
            ramp_hold_until: 0,
            ramp_hold_tbt_position: None,
            ramp_hold_tbt_anchor: None,
            ramp_handoff: None,
            tbt_exit_near_odom: None,
            route_state: 3,
            route_active: false,
            path_index: None,
            segment_timestamp: 0,
            proshort_timestamp: 0,
            proshort_4b7_timestamp: 0,
            ramp_timestamp: 0,
            ramp_4b0_timestamp: 0,
            stub_timestamp: 0,
            route_reset_timestamp: 0,
        }
    }
}

fn value_i64(values: &Values, key: &str, default: i64) -> i64 {
    values.get(key).map_or(default, |v| v.trunc() as i64)
}

/// joongyu01 `_vehicle_navi_hda_state`: (LinkClass, Frwinfo, fresh) of the HDA info within 2 s.
pub fn hda_state(hda: Option<&Values>, hda_timestamp: u64, last_update: u64) -> (u8, u8, bool) {
    match hda {
        Some(values)
            if hda_timestamp > 0
                && (0..=HDA_TIMEOUT_NS)
                    .contains(&(i128::from(last_update) - i128::from(hda_timestamp))) =>
        {
            (
                u8::try_from(value_i64(values, "LinkClass", 0)).unwrap_or(0),
                u8::try_from(value_i64(values, "Frwinfo", 0)).unwrap_or(0),
                true,
            )
        }
        _ => (0, 0, false),
    }
}

/// Decode Hyundai CAN-FD PROSHORT ptype=1 10-bit radius code: R ~= 3.8 * |v0 - 511| m.
pub fn decode_curvature(raw: i64) -> Option<f64> {
    if !(0..1023).contains(&raw) || raw == 511 {
        return None;
    }
    let coded = raw - 511;
    let radius = (coded.abs() as f64) * CURVE_RADIUS_SCALE;
    Some(if coded > 0 {
        1.0 / radius
    } else {
        -1.0 / radius
    })
}

/// joongyu01 `_vehicle_navi_curve_reference_speed`: the external-navi curve table, linear between points.
pub fn reference_speed(curvature: f64) -> f64 {
    let curvature = curvature.abs();
    if curvature < 1e-7 {
        return 250.0;
    }
    let last = CURVE_LOOKUP_BP.len() - 1;
    if curvature >= CURVE_LOOKUP_BP[last] {
        return CURVE_LOOKUP_VALS[last];
    }
    for i in 1..=last {
        if curvature <= CURVE_LOOKUP_BP[i] {
            let t = (curvature - CURVE_LOOKUP_BP[i - 1])
                / (CURVE_LOOKUP_BP[i] - CURVE_LOOKUP_BP[i - 1]);
            let speed =
                CURVE_LOOKUP_VALS[i - 1] + t * (CURVE_LOOKUP_VALS[i] - CURVE_LOOKUP_VALS[i - 1]);
            return speed.clamp(5.0, 250.0);
        }
    }
    CURVE_LOOKUP_VALS[last].clamp(5.0, 250.0)
}

pub fn decode_curve(values: &Values) -> Option<DecodedCurve> {
    if value_i64(values, "PROSHORT_PROFILE_TYPE", 0) != 1 {
        return None;
    }
    let offset = value_i64(values, "PROSHORT_OFFSET", 8191);
    let path_index = value_i64(values, "PROSHORT_PATH_INDEX", 63);
    let distance = value_i64(values, "PROSHORT_DISTANCE", 1023);
    let raw_curvature = value_i64(values, "PROSHORT_VALUE_0", 1023);
    if !(0..=(CURVE_MAX_DISTANCE as i64)).contains(&offset) || matches!(path_index, 0 | 63) {
        return None;
    }
    let curvature = decode_curvature(raw_curvature)?;
    let span = if (0..1023).contains(&distance) {
        (distance as f64) * CURVE_DISTANCE_FACTOR
    } else {
        0.0
    };
    Some(DecodedCurve {
        offset: offset as f64,
        path_index: u8::try_from(path_index).ok()?,
        span,
        curvature,
    })
}

pub fn decode_junction_zone(values: &Values) -> Option<DecodedJunction> {
    if value_i64(values, "PROSHORT_PROFILE_TYPE", 31) != 16 {
        return None;
    }
    let v0 = value_i64(values, "PROSHORT_VALUE_0", 1023);
    if !matches!(v0, 1 | 2) {
        return None;
    }
    let offset = value_i64(values, "PROSHORT_OFFSET", 8191);
    if !(0..=(JUNCTION_MAX_DISTANCE as i64)).contains(&offset) {
        return None;
    }
    let distance = value_i64(values, "PROSHORT_DISTANCE", 0);
    let v1 = value_i64(values, "PROSHORT_VALUE_1", 0);
    let path_index = u8::try_from(value_i64(values, "PROSHORT_PATH_INDEX", 63)).ok()?;
    let length = if (0..1023).contains(&distance) {
        distance.max(0) as f64
    } else {
        0.0
    };
    let lane = if (0..1023).contains(&v1) && (v1 >> 1) <= 255 {
        u8::try_from(v1 >> 1).unwrap_or(0)
    } else {
        0
    };
    Some(DecodedJunction {
        offset: offset as f64,
        path_index,
        kind: u8::try_from(v0).ok()?,
        length,
        lane,
        side: 0,
        source: JunctionSource::Taper,
    })
}

pub fn decode_stub(values: &Values) -> Option<DecodedJunction> {
    let offset = value_i64(values, "STUB_OFFSET", 8191);
    if !(0..=(JUNCTION_MAX_DISTANCE as i64)).contains(&offset) {
        return None;
    }
    let btype = u32::try_from(value_i64(values, "STUB_BRANCH_TYPE", 0xff)).ok()?;
    let kind = match btype {
        STUB_EXIT_BRANCH_TYPE => 1,
        STUB_MERGE_BRANCH_TYPE => 2,
        _ => return None,
    };
    let path_index = u8::try_from(value_i64(values, "STUB_PATH_INDEX", 63)).ok()?;
    // carrot-wip 13ff4306a: path 0 and 63 carry no route.
    if matches!(path_index, 0 | 63) {
        return None;
    }
    let turn_angle = values.get("STUB_TURN_ANGLE").copied().unwrap_or(0.0);
    let side = if turn_angle > 0.0 {
        2
    } else if turn_angle < 0.0 {
        1
    } else {
        0
    };
    Some(DecodedJunction {
        offset: offset as f64,
        path_index,
        kind,
        length: 0.0,
        lane: 0,
        side,
        source: JunctionSource::Stub,
    })
}

impl CurveState {
    pub fn clear(&mut self) {
        self.curves.clear();
        self.ramp_curves.clear();
        self.junctions.clear();
        self.exit_points.clear();
        self.passed_exit = None;
        self.reset_ramp_hold();
        self.ramp_hold_tbt_position = None;
        self.ramp_hold_tbt_anchor = None;
        self.tbt_exit_near_odom = None;
    }

    fn reset_ramp_hold(&mut self) {
        self.ramp_hold_side = 0;
        self.ramp_hold_until = 0;
        self.ramp_handoff = None;
    }

    fn handoff_active(&self, now: u64, total_distance: f64) -> bool {
        self.ramp_handoff.is_some_and(|(at, odometer)| {
            (0..=i128::from(RAMP_HOLD_NS)).contains(&(i128::from(now) - i128::from(at)))
                && (0.0..=RAMP_PROMOTE_WINDOW_M).contains(&(total_distance - odometer))
        })
    }

    /// The armed ramp profile, only when the car is demonstrably taking that exit: armed
    /// for a side and the TBT exit counted down to the diverge (or an EV4 entry handoff).
    fn ramp_curves_for_taken_exit(&self, timestamp: u64, total_distance: f64) -> Vec<CurvePoint> {
        let armed = matches!(self.ramp_hold_side, 1 | 2)
            && (timestamp == 0 || timestamp <= self.ramp_hold_until);
        let near_armed_exit = armed
            && self.tbt_exit_near_odom.is_some_and(|near| {
                (0.0..=RAMP_PROMOTE_WINDOW_M).contains(&(total_distance - near))
            });
        if !(near_armed_exit || self.handoff_active(timestamp, total_distance)) {
            return Vec::new();
        }
        self.ramp_curves
            .iter()
            .filter(|c| c.target + c.span >= total_distance)
            .copied()
            .collect()
    }

    fn record_exit_point(&mut self, total_distance: f64, junction: &DecodedJunction) {
        if junction.kind != 1 {
            return;
        }
        let source = if junction.source == JunctionSource::Stub {
            1
        } else {
            2
        };
        let position = total_distance + junction.offset;
        if let Some(point) = self
            .exit_points
            .iter_mut()
            .find(|point| point.source == source && (point.position - position).abs() < 60.0)
        {
            point.position = position;
            point.length = junction.length;
            if matches!(junction.side, 1 | 2) {
                point.side = junction.side;
            }
            return;
        }
        self.exit_points.push(ExitPoint {
            source,
            side: junction.side,
            position,
            length: junction.length,
        });
        self.exit_points
            .sort_by(|a, b| a.position.total_cmp(&b.position));
        self.exit_points.truncate(MAX_JUNCTIONS);
    }

    pub fn apply_segment(&mut self, segment: &Segment, timestamp: u64, total_distance: f64) {
        self.segment_timestamp = timestamp;
        let mut route = segment.route;
        let path_index = segment.path;
        if matches!(path_index, 0 | 63) && matches!(route, 0 | 1) {
            route = 3;
        }
        match route {
            1 => {
                if self.route_state != 1 || self.path_index != Some(path_index) {
                    self.clear();
                }
                self.route_state = 1;
                self.route_active = true;
                self.path_index = Some(path_index);
            }
            0 => {
                if self.route_state != 0 || self.path_index != Some(path_index) {
                    self.clear();
                }
                self.route_state = 0;
                self.route_active = false;
                self.path_index = Some(path_index);
            }
            2 => {
                let promoted = self.ramp_curves_for_taken_exit(timestamp, total_distance);
                self.route_reset_timestamp = timestamp;
                self.route_state = 2;
                self.route_active = false;
                self.path_index = None;
                self.clear();
                if !promoted.is_empty() {
                    self.promoted_curves = promoted;
                    self.promoted_at = Some((timestamp, total_distance));
                }
            }
            _ => {
                self.route_reset_timestamp = timestamp;
                self.route_state = 3;
                self.route_active = false;
                self.path_index = None;
                self.clear();
                self.promoted_curves.clear();
            }
        }
    }

    pub fn expire_route(&mut self, last_update: u64) {
        let age = i128::from(last_update) - i128::from(self.segment_timestamp);
        if matches!(self.route_state, 0 | 1) && !(0..=ROUTE_TIMEOUT_NS).contains(&age) {
            self.route_state = 3;
            self.route_active = false;
            self.path_index = None;
            self.clear();
        }
    }

    fn add_curve(
        target_list: &mut Vec<CurvePoint>,
        total_distance: f64,
        curve: DecodedCurve,
        is_ramp: bool,
    ) {
        let target = total_distance + curve.offset;
        let speed = reference_speed(curve.curvature);
        if speed >= CURVE_MAX_STORED_SPEED {
            return;
        }
        let short_spot = !is_ramp && curve.span > 0.0 && curve.span < CURVE_SHORT_SPOT_MAX_DISTANCE;
        if short_spot && speed <= CURVE_SHORT_SPOT_MAX_SPEED {
            return;
        }
        if let Some(nearest) = target_list
            .iter_mut()
            .min_by(|a, b| {
                (a.target - target)
                    .abs()
                    .total_cmp(&(b.target - target).abs())
            })
            .filter(|item| (item.target - target).abs() <= 2.0)
        {
            nearest.target = target;
            nearest.span = curve.span;
            nearest.curvature = curve.curvature;
            nearest.speed = speed;
        } else {
            target_list.push(CurvePoint {
                target,
                span: curve.span,
                curvature: curve.curvature,
                speed,
            });
        }
        target_list.sort_by(|a, b| a.target.total_cmp(&b.target));
        // Evict the gentlest (highest speed, farthest on ties) so sharp upcoming ramps are never dropped.
        while target_list.len() > MAX_CURVES {
            let gentlest = target_list
                .iter()
                .enumerate()
                .max_by(|(_, a), (_, b)| {
                    a.speed
                        .total_cmp(&b.speed)
                        .then(a.target.total_cmp(&b.target))
                })
                .map(|(index, _)| index);
            if let Some(index) = gentlest {
                target_list.remove(index);
            }
        }
    }

    pub fn add_junction(&mut self, total_distance: f64, mut junction: DecodedJunction) {
        self.record_exit_point(total_distance, &junction);
        let target = total_distance + junction.offset;
        let min_len: f64 = if junction.source == JunctionSource::Stub {
            30.0
        } else {
            0.0
        };
        let end = target + min_len.max(junction.length);
        let kind = junction.kind;
        if junction.source == JunctionSource::Stub {
            if let Some(nearest_taper) = self
                .junctions
                .iter_mut()
                .filter(|j| {
                    j.kind == kind
                        && j.source == JunctionSource::Taper
                        && (j.start - target).abs() <= 350.0
                })
                .min_by(|a, b| {
                    (a.start - target)
                        .abs()
                        .total_cmp(&(b.start - target).abs())
                })
            {
                if matches!(junction.side, 1 | 2) {
                    nearest_taper.side = junction.side;
                }
                return;
            }
            if let Some(existing) = self.junctions.iter_mut().find(|j| {
                j.kind == kind
                    && j.source == JunctionSource::Stub
                    && (j.start - target).abs() <= 50.0
            }) {
                existing.start = target;
                existing.end = end;
                if junction.side != 0 {
                    existing.side = junction.side;
                }
                return;
            }
        } else {
            let mut nearby_stubs: Vec<(f64, u8)> = self
                .junctions
                .iter()
                .filter(|j| {
                    j.kind == kind
                        && j.source == JunctionSource::Stub
                        && (j.start - target).abs() <= 350.0
                })
                .map(|j| ((j.start - target).abs(), j.side))
                .collect();
            nearby_stubs.sort_by(|a, b| a.0.total_cmp(&b.0));
            let inherited_side = nearby_stubs
                .iter()
                .find_map(|&(_, s)| matches!(s, 1 | 2).then_some(s))
                .unwrap_or(0);
            if !nearby_stubs.is_empty() {
                self.junctions.retain(|j| {
                    !(j.kind == kind
                        && j.source == JunctionSource::Stub
                        && (j.start - target).abs() <= 350.0)
                });
            }
            if let Some(existing) = self.junctions.iter_mut().find(|j| {
                j.kind == kind
                    && j.source == JunctionSource::Taper
                    && (j.start - target).abs() <= 50.0
            }) {
                existing.start = target;
                existing.end = existing.end.max(end);
                if junction.lane != 0 {
                    existing.lane = junction.lane;
                }
                if inherited_side != 0 {
                    existing.side = inherited_side;
                }
                return;
            }
            if inherited_side != 0 {
                junction.side = inherited_side;
            }
        }
        self.junctions.push(Junction {
            start: target,
            end,
            kind,
            side: junction.side,
            lane: junction.lane,
            source: junction.source,
        });
        self.junctions.sort_by(|a, b| a.start.total_cmp(&b.start));
        self.junctions.truncate(MAX_JUNCTIONS);
    }

    pub fn consume_proshort(
        &mut self,
        values: &Values,
        timestamp: u64,
        route_reset_timestamp: u64,
        total_distance: f64,
        is_alt_4b7: bool,
    ) {
        let last_ts = if is_alt_4b7 {
            &mut self.proshort_4b7_timestamp
        } else {
            &mut self.proshort_timestamp
        };
        if timestamp <= *last_ts {
            return;
        }
        *last_ts = timestamp;
        if timestamp <= route_reset_timestamp {
            return;
        }
        match value_i64(values, "PROSHORT_PROFILE_TYPE", 0) {
            1 => {
                if let Some(curve) = decode_curve(values) {
                    let path_matches = self.path_index.is_none_or(|path| path == curve.path_index);
                    if path_matches {
                        Self::add_curve(&mut self.curves, total_distance, curve, false);
                    }
                }
            }
            16 => {
                if let Some(junction) = decode_junction_zone(values) {
                    let path_matches = self
                        .path_index
                        .is_none_or(|path| path == junction.path_index);
                    if path_matches {
                        self.add_junction(total_distance, junction);
                    }
                }
            }
            _ => {}
        }
    }

    pub fn consume_ramp(
        &mut self,
        values: &Values,
        timestamp: u64,
        route_reset_timestamp: u64,
        total_distance: f64,
        is_alt_4b0: bool,
    ) {
        let last_ts = if is_alt_4b0 {
            &mut self.ramp_4b0_timestamp
        } else {
            &mut self.ramp_timestamp
        };
        if timestamp <= *last_ts {
            return;
        }
        *last_ts = timestamp;
        if timestamp <= route_reset_timestamp {
            return;
        }
        if let Some(curve) = decode_curve(values) {
            if curve.path_index == 9 && self.path_index == Some(8) {
                Self::add_curve(&mut self.ramp_curves, total_distance, curve, true);
            }
        }
    }

    /// joongyu01 13ff4306a: every stub accepted in this CAN update, each with its own
    /// receipt time; a burst can end in MPP/empty padding that would hide the exits.
    pub fn consume_stub_batch(
        &mut self,
        batch: &[(u64, Values)],
        route_reset_timestamp: u64,
        total_distance: f64,
    ) {
        let mut latest = self.stub_timestamp;
        for (timestamp, values) in batch {
            if *timestamp <= self.stub_timestamp.max(route_reset_timestamp) {
                continue;
            }
            latest = latest.max(*timestamp);
            if let Some(stub) = decode_stub(values) {
                if self.path_index.is_none_or(|path| path == stub.path_index) {
                    self.add_junction(total_distance, stub);
                }
            }
        }
        self.stub_timestamp = latest;
    }

    /// joongyu01 `_update_vehicle_navi_curve_output` ramp arming: a matching TBT exit, a TBT
    /// exit alone where the MPP ramp profile starts, or a matching blinker arms the ramp
    /// profile for 6 s; the near TBT countdown and EV4 ramp entry carry it into the exit.
    fn ramp_armed(
        &mut self,
        total: f64,
        (link_class, frw_info): (u8, u8),
        [left, right]: [bool; 2],
        now: u64,
        ramp: &RampInput,
    ) -> bool {
        let both_blinkers = left && right;
        let single_blinker = left != right;
        let blinker_side = if left {
            1
        } else if right {
            2
        } else {
            0
        };
        let expected_exit = self
            .junctions
            .iter()
            .filter(|j| j.kind == 1 && j.end >= total && j.start - total <= 600.0)
            .find(|j| matches!(j.side, 1 | 2))
            .copied();
        let expected_side = expected_exit.map_or(0, |j| j.side);
        let tbt_exit_side = match ramp.turn_info {
            3 => 1,
            4 => 2,
            _ => 0,
        };
        let tbt_dist = ramp.turn_distance;
        // Frwinfo alone cannot identify the exit of a short TBT prompt.
        let mut tbt_matches_exit = expected_exit.is_some_and(|exit| {
            tbt_exit_side == expected_side
                && (0.0..=RAMP_TBT_MAX_DISTANCE).contains(&tbt_dist)
                && (tbt_dist - (exit.start - total).max(0.0)).abs() <= RAMP_TBT_JUNCTION_TOLERANCE
        });
        if !tbt_matches_exit && expected_exit.is_none() && matches!(tbt_exit_side, 1 | 2) {
            let tbt_point = total + tbt_dist;
            let ramp_starts_at_tbt = self.ramp_curves.iter().any(|c| {
                (tbt_point - RAMP_TBT_ONLY_START_BEFORE_M..=tbt_point + RAMP_TBT_ONLY_START_AFTER_M)
                    .contains(&c.target)
            });
            let other_side_exit_just_passed = self
                .junctions
                .iter()
                .filter(|j| j.kind == 1 && matches!(j.side, 1 | 2) && j.end < total)
                .map(|j| (j.side, j.end))
                .chain(self.passed_exit)
                .any(|(side, end)| {
                    side != tbt_exit_side && total - end <= RAMP_TBT_ONLY_PASSED_EXIT_M
                });
            tbt_matches_exit = self.route_state == 0
                && matches!(frw_info, 1..=4)
                && (0.0..=RAMP_TBT_ONLY_MAX_DISTANCE).contains(&tbt_dist)
                && ramp_starts_at_tbt
                && !other_side_exit_just_passed;
        }
        // Active TBT guiding straight or elsewhere: a highway lane-change blinker is not an exit.
        let tbt_suppresses_blinker = ramp.pending || (ramp.turn_info > 0 && !tbt_matches_exit);
        let in_ramp_zone = matches!(frw_info, 1..=4);
        // On the EV4 mainline a matching blinker can be a lane change: wait for a ramp link.
        let on_ramp = matches!(link_class, 2 | 3);
        let blinker_matches_exit = (on_ramp || !ramp.ev4)
            && !tbt_suppresses_blinker
            && single_blinker
            && matches!(expected_side, 1 | 2)
            && blinker_side == expected_side;
        // Odometer-relative turn points, so the countdown alone cannot invalidate the hold.
        let tbt_position = total + tbt_dist;
        let same_held_tbt_exit = self.ramp_hold_tbt_position.is_some_and(|held| {
            tbt_exit_side == self.ramp_hold_side
                && ((tbt_position - held).abs() <= RAMP_TBT_HOLD_POSITION_TOLERANCE
                    || (ramp.anchor.is_some() && ramp.anchor == self.ramp_hold_tbt_anchor))
        });
        let manual_hold_left_ramp = ramp.ev4 && !on_ramp && self.ramp_hold_tbt_position.is_none();
        if !self.config.ramp_control || both_blinkers || manual_hold_left_ramp {
            self.reset_ramp_hold();
        } else if matches!(self.ramp_hold_side, 1 | 2)
            && ((single_blinker && blinker_side != self.ramp_hold_side && !same_held_tbt_exit)
                || (matches!(expected_side, 1 | 2) && expected_side != self.ramp_hold_side))
        {
            self.reset_ramp_hold();
        }
        let direct_arm = self.config.ramp_control
            && !both_blinkers
            && in_ramp_zone
            && (tbt_matches_exit || blinker_matches_exit);
        let armed = if direct_arm {
            if !same_held_tbt_exit {
                self.ramp_handoff = None;
                self.tbt_exit_near_odom = None;
            }
            self.ramp_hold_tbt_position = tbt_matches_exit.then_some(tbt_position);
            self.ramp_hold_tbt_anchor = if tbt_matches_exit { ramp.anchor } else { None };
            self.ramp_hold_side = if tbt_matches_exit {
                tbt_exit_side
            } else {
                blinker_side
            };
            self.ramp_hold_until = if now > 0 {
                now.saturating_add(RAMP_HOLD_NS)
            } else {
                0
            };
            true
        } else {
            let hold_active = self.config.ramp_control
                && matches!(self.ramp_hold_side, 1 | 2)
                && now > 0
                && now <= self.ramp_hold_until;
            if !hold_active && !self.handoff_active(now, total) {
                self.reset_ramp_hold();
            }
            hold_active
        };
        // Some loop connectors still report LinkClass 1: a near countdown to the same armed
        // exit, then yaw toward it as the fork warning clears, bridges to the next horizon.
        let toward = if tbt_exit_side == 1 { 1.0 } else { -1.0 };
        let turning_toward_exit = ramp.yaw_rate * toward >= RAMP_ENTRY_YAW_RAD_S;
        if armed && same_held_tbt_exit && (0.0..=RAMP_PROMOTE_TBT_NEAR_M).contains(&tbt_dist) {
            self.tbt_exit_near_odom = Some(total);
        }
        if ramp.ev4
            && armed
            && same_held_tbt_exit
            && (0.0..=RAMP_ENTRY_NEAR_M).contains(&tbt_dist)
            && (on_ramp || (!in_ramp_zone && turning_toward_exit))
            && self.ramp_handoff.is_none()
        {
            self.ramp_handoff = Some((now, total));
        }
        armed || self.handoff_active(now, total)
    }

    /// joongyu01 `_emit_vehicle_navi_curve`: the spot that needs the lowest speed now.
    fn emit(&self, out: &mut CurveOutput, candidates: Vec<(CurvePoint, bool)>, total: f64) {
        let best = candidates
            .into_iter()
            .filter(|(c, _)| c.speed < 250.0)
            .map(|(c, is_ramp)| {
                let distance = (c.target - total).max(0.0);
                let target_speed = self
                    .config
                    .lower_limit
                    .max(c.speed * self.config.speed_factor);
                let safe_speed = target_speed / MS_TO_KPH;
                let decel_distance = (distance - safe_speed * self.config.control_end).max(0.0);
                let preview_speed = (safe_speed * safe_speed
                    + 2.0 * self.config.decel_rate * decel_distance)
                    .sqrt()
                    * MS_TO_KPH;
                (preview_speed, distance, target_speed, c, is_ramp)
            })
            .min_by(|a, b| a.0.total_cmp(&b.0));
        if let Some((_, distance, target_speed, curve, is_ramp)) = best {
            out.distance = distance;
            out.speed = curve.speed;
            out.target_speed = target_speed;
            out.curvature = curve.curvature;
            out.is_ramp = is_ramp;
        }
    }

    pub fn update_outputs(
        &mut self,
        total_distance: f64,
        hda: Option<&Values>,
        hda_timestamp: u64,
        last_update: u64,
        blinkers: [bool; 2],
        ramp: &RampInput,
    ) -> CurveOutput {
        let (link_class, frw_info, hda_fresh) = hda_state(hda, hda_timestamp, last_update);
        let now = last_update;

        // Keep a curve until its far end so the target holds through the bend (distance 0 inside it).
        self.curves.retain(|c| c.target + c.span >= total_distance);
        self.ramp_curves
            .retain(|c| c.target + c.span >= total_distance);
        self.promoted_curves
            .retain(|c| c.target + c.span >= total_distance);

        // Freeway (1), IC (2) and JC (3).
        let road_allowed = hda_fresh && matches!(link_class, 1..=3);
        let mut out = CurveOutput {
            route_active: self.route_active,
            route_state: self.route_state,
            road_allowed,
            frw_info: if road_allowed { frw_info } else { 0 },
            ..CurveOutput::default()
        };

        let promoted_expired = self.promoted_at.is_some_and(|(at, odometer)| {
            i128::from(now) - i128::from(at) > RAMP_PROMOTED_TIMEOUT_NS
                || total_distance - odometer > RAMP_PROMOTE_WINDOW_M
        });
        if !road_allowed || !self.config.ramp_control || promoted_expired {
            self.promoted_curves.clear();
        }
        if road_allowed && matches!(self.route_state, 0 | 1) {
            let mut candidates: Vec<(CurvePoint, bool)> =
                self.curves.iter().map(|&c| (c, false)).collect();
            candidates.extend(self.promoted_curves.iter().map(|&c| (c, true)));
            if self.ramp_armed(total_distance, (link_class, frw_info), blinkers, now, ramp) {
                candidates.extend(self.ramp_curves.iter().map(|&c| (c, true)));
            }
            self.emit(&mut out, candidates, total_distance);
        } else {
            self.reset_ramp_hold();
            if road_allowed && self.route_state == 2 && !self.promoted_curves.is_empty() {
                // Between the exit's horizon reset and the new path's curves, the promoted
                // ramp profile is all we know.
                let promoted = self.promoted_curves.iter().map(|&c| (c, true)).collect();
                self.emit(&mut out, promoted, total_distance);
            }
        }

        // Junction output (joongyu01 `_update_vehicle_navi_junction_output`): the curve logic
        // above still saw an exit ending in this frame.
        self.exit_points
            .retain(|p| p.position + p.length >= total_distance - 60.0);
        // rev(): max_by keeps the last of equal ends, the source keeps the first.
        if let Some(last) = self
            .junctions
            .iter()
            .rev()
            .filter(|j| j.end < total_distance && j.kind == 1 && matches!(j.side, 1 | 2))
            .max_by(|a, b| a.end.total_cmp(&b.end))
        {
            self.passed_exit = Some((last.side, last.end));
        }
        self.junctions.retain(|j| j.end >= total_distance);
        if road_allowed && matches!(self.route_state, 0 | 1) {
            if let Some(best) = self
                .junctions
                .iter()
                .filter(|j| j.start - total_distance <= 600.0)
                .min_by(|a, b| {
                    let da = (a.start - total_distance).max(0.0);
                    let db = (b.start - total_distance).max(0.0);
                    let pa = u8::from(a.source != JunctionSource::Taper);
                    let pb = u8::from(b.source != JunctionSource::Taper);
                    da.total_cmp(&db).then(pa.cmp(&pb))
                })
            {
                out.junction_type = best.kind;
                out.junction_side = best.side;
                out.junction_distance = (best.start - total_distance).max(0.0);
                out.junction_lane = best.lane;
                return out;
            }
        }
        if hda_fresh && matches!(link_class, 1..=3) && matches!(frw_info, 1..=4) {
            out.junction_type = 1;
            out.junction_side = 0;
            out.junction_distance = 500.0;
            out.junction_lane = 0;
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn map(pairs: &[(&str, f64)]) -> Values {
        pairs.iter().map(|&(k, v)| (k.into(), v)).collect()
    }

    #[test]
    fn decodes_signed_curvature_and_reference_speed() {
        assert!(decode_curvature(511).is_none());
        assert!(decode_curvature(1023).is_none());
        let left = decode_curvature(511 + 50).unwrap();
        let right = decode_curvature(511 - 50).unwrap();
        assert!((left - 1.0 / 190.0).abs() < 1e-9);
        assert!((right + 1.0 / 190.0).abs() < 1e-9);
        assert!((reference_speed(left) - 70.0).abs() < 1e-9);
        assert!((reference_speed(right) - 70.0).abs() < 1e-9);
    }

    #[test]
    fn reference_speed_follows_the_external_navi_curve_table() {
        for (radius, expected) in [
            (800.0, 150.0),
            (440.0, 100.0),
            (135.0, 60.0),
            (55.0, 40.0),
            (30.0, 15.0),
            (25.0, 5.0),
            (10.0, 5.0),
        ] {
            let speed = reference_speed(1.0 / radius);
            assert!((speed - expected).abs() < 1e-9, "R {radius}: {speed}");
        }
        // Halfway between 1/85 (50) and 1/55 (40) in curvature.
        let mid = (1.0 / 85.0 + 1.0 / 55.0) / 2.0;
        assert!((reference_speed(mid) - 45.0).abs() < 1e-9);
        assert_eq!(reference_speed(0.0), 250.0);
        assert_eq!(reference_speed(1.0 / 5000.0), 250.0);
    }

    // joongyu01 carstate.py `_read_vehicle_navi_curve_params`: min(3.0, max(0.5, raw * 0.01)),
    // 0 or missing reads as 100 (pin capped it at 2.0).
    #[test]
    fn curve_speed_factor_stays_between_half_and_triple() {
        for (raw, expected) in [("0", 1.0), ("40", 0.5), ("250", 2.5), ("350", 3.0)] {
            let temp = tempfile::tempdir().unwrap();
            let settings = Params::open(temp.path(), "d").unwrap();
            settings
                .put("VehicleNaviCurveSpeedFactor", raw.as_bytes())
                .unwrap();
            let factor = CurveConfig::read(&settings).unwrap().speed_factor;
            assert!((factor - expected).abs() < 1e-9, "{raw}: {factor}");
        }
    }

    fn curve(offset: f64, span: f64, curvature: f64) -> DecodedCurve {
        DecodedCurve {
            offset,
            path_index: 8,
            span,
            curvature,
        }
    }

    // joongyu01 test_ev4_curve_buffer_skips_straight_samples_and_preserves_distant_tight_ramp.
    #[test]
    fn curve_buffer_skips_straight_samples_and_keeps_a_distant_tight_ramp() {
        let total = 3750.0;
        let mut curves = Vec::new();
        for i in 0..100 {
            let i = f64::from(i);
            CurveState::add_curve(
                &mut curves,
                total,
                curve(10.0 + i * 15.0, 20.0, 1.0 / (800.0 + i * 10.0)),
                false,
            );
        }
        assert!(curves.is_empty());
        for i in 0..(MAX_CURVES + 20) {
            let i = i as f64;
            CurveState::add_curve(
                &mut curves,
                total,
                curve(10.0 + i * 10.0, 20.0, 1.0 / 700.0),
                false,
            );
        }
        CurveState::add_curve(&mut curves, total, curve(1708.0, 100.0, 1.0 / 49.4), false);
        assert_eq!(curves.len(), MAX_CURVES);
        assert!(curves
            .iter()
            .any(|c| (c.target - (total + 1708.0)).abs() < 1.0 && c.speed < 40.0));
    }

    fn on_route(state: &mut CurveState, timestamp: u64) {
        state.apply_segment(
            &Segment {
                route: 1,
                path: 8,
                road: 1,
                offset: 0,
            },
            timestamp,
            0.0,
        );
    }

    #[test]
    fn curve_target_holds_through_its_span_on_a_junction_road() {
        let mut state = CurveState::default();
        on_route(&mut state, 100);
        // v0 = 511 + 20 -> R = 76 m, span 2 * 50 = 100 m.
        let sample = map(&[
            ("PROSHORT_PROFILE_TYPE", 1.0),
            ("PROSHORT_OFFSET", 200.0),
            ("PROSHORT_PATH_INDEX", 8.0),
            ("PROSHORT_DISTANCE", 50.0),
            ("PROSHORT_VALUE_0", 531.0),
        ]);
        state.consume_proshort(&sample, 200, 0, 0.0, false);
        // JC connector (LinkClass 3) is a curve road too.
        let hda = map(&[("LinkClass", 3.0), ("Frwinfo", 0.0)]);
        let ahead = state.update_outputs(
            0.0,
            Some(&hda),
            300,
            400,
            [false, false],
            &RampInput::default(),
        );
        assert!(ahead.road_allowed);
        assert!((ahead.distance - 200.0).abs() < 1e-9);
        let inside = state.update_outputs(
            250.0,
            Some(&hda),
            300,
            400,
            [false, false],
            &RampInput::default(),
        );
        assert_eq!(inside.distance, 0.0);
        assert!((inside.target_speed - ahead.target_speed).abs() < 1e-9);
        let past = state.update_outputs(
            301.0,
            Some(&hda),
            300,
            400,
            [false, false],
            &RampInput::default(),
        );
        assert_eq!(past.target_speed, 0.0);
        assert!(state.curves.is_empty());
    }

    #[test]
    fn curve_route_lasts_600_seconds_without_a_new_segment() {
        let mut state = CurveState::default();
        on_route(&mut state, 1_000_000_000);
        state.expire_route(1_000_000_000 + 300_000_000_000);
        assert_eq!(state.route_state, 1);
        state.expire_route(1_000_000_000 + 600_000_000_001);
        assert_eq!(state.route_state, 3);
    }

    #[test]
    fn exit_points_keep_raw_stub_and_taper_positions_and_the_passed_exit() {
        let mut state = CurveState::default();
        on_route(&mut state, 100);
        let taper = map(&[
            ("PROSHORT_PROFILE_TYPE", 16.0),
            ("PROSHORT_OFFSET", 300.0),
            ("PROSHORT_PATH_INDEX", 8.0),
            ("PROSHORT_DISTANCE", 120.0),
            ("PROSHORT_VALUE_0", 1.0),
            ("PROSHORT_VALUE_1", 4.0),
        ]);
        state.consume_proshort(&taper, 200, 0, 0.0, false);
        let stub = map(&[
            ("STUB_OFFSET", 500.0),
            ("STUB_PATH_INDEX", 8.0),
            ("STUB_BRANCH_TYPE", f64::from(STUB_EXIT_BRANCH_TYPE)),
            ("STUB_TURN_ANGLE", 16.875),
        ]);
        state.consume_stub_batch(&[(210, stub)], 0, 0.0);
        // The stub only lends its side to the taper but keeps its own exit point.
        assert_eq!(state.junctions.len(), 1);
        assert_eq!(state.junctions[0].side, 2);
        assert_eq!(
            state.exit_points,
            [
                ExitPoint {
                    source: 2,
                    side: 0,
                    position: 300.0,
                    length: 120.0,
                },
                ExitPoint {
                    source: 1,
                    side: 2,
                    position: 500.0,
                    length: 0.0,
                },
            ]
        );
        let hda = map(&[("LinkClass", 1.0), ("Frwinfo", 0.0)]);
        // Past the taper end (420 m) the exit is remembered; points stay until 60 m behind.
        state.update_outputs(
            430.0,
            Some(&hda),
            300,
            400,
            [false, false],
            &RampInput::default(),
        );
        assert_eq!(state.passed_exit, Some((2, 420.0)));
        assert!(state.junctions.is_empty());
        assert_eq!(state.exit_points.len(), 2);
        state.update_outputs(
            561.0,
            Some(&hda),
            300,
            400,
            [false, false],
            &RampInput::default(),
        );
        assert!(state.exit_points.is_empty());
    }

    fn ramp_sample(offset: f64) -> Values {
        // Path 9, v0 = 511 + 20 -> R = 76 m (~48 km/h), span 10 m.
        map(&[
            ("PROSHORT_PROFILE_TYPE", 1.0),
            ("PROSHORT_OFFSET", offset),
            ("PROSHORT_PATH_INDEX", 9.0),
            ("PROSHORT_DISTANCE", 5.0),
            ("PROSHORT_VALUE_0", 531.0),
        ])
    }

    fn right_exit(offset: f64) -> Values {
        map(&[
            ("STUB_OFFSET", offset),
            ("STUB_PATH_INDEX", 8.0),
            ("STUB_BRANCH_TYPE", f64::from(STUB_EXIT_BRANCH_TYPE)),
            ("STUB_TURN_ANGLE", 30.0),
        ])
    }

    fn tbt(turn_info: i8, turn_distance: f64) -> RampInput {
        RampInput {
            turn_info,
            turn_distance,
            ..RampInput::default()
        }
    }

    fn exit_with_ramp(route: u8) -> CurveState {
        let mut state = CurveState::default();
        state.apply_segment(
            &Segment {
                route,
                path: 8,
                road: 1,
                offset: 0,
            },
            100,
            0.0,
        );
        if route == 1 {
            state.consume_stub_batch(&[(200, right_exit(250.0))], 0, 0.0);
        }
        state.consume_ramp(&ramp_sample(260.0), 200, 0, 0.0, false);
        state
    }

    const S: u64 = 1_000_000_000;

    #[test]
    fn tbt_exit_arms_the_ramp_and_holds_it_for_six_seconds() {
        let mut state = exit_with_ramp(1);
        let hda = map(&[("LinkClass", 1.0), ("Frwinfo", 2.0)]);
        let armed = state.update_outputs(0.0, Some(&hda), S, S, [false, false], &tbt(4, 240.0));
        assert!(armed.is_ramp);
        let at = S + 3_000_000_000;
        let held = state.update_outputs(
            10.0,
            Some(&hda),
            at,
            at,
            [false, false],
            &RampInput::default(),
        );
        assert!(held.is_ramp);
        let at = S + 7_000_000_000;
        let expired = state.update_outputs(
            20.0,
            Some(&hda),
            at,
            at,
            [false, false],
            &RampInput::default(),
        );
        assert!(!expired.is_ramp);
    }

    #[test]
    fn tbt_guidance_elsewhere_keeps_a_lane_change_blinker_from_arming() {
        let mut state = exit_with_ramp(1);
        let hda = map(&[("LinkClass", 1.0), ("Frwinfo", 2.0)]);
        let straight = state.update_outputs(0.0, Some(&hda), S, S, [false, true], &tbt(9, 1500.0));
        assert!(!straight.is_ramp);
        let pending = RampInput {
            pending: true,
            ..RampInput::default()
        };
        assert!(
            !state
                .update_outputs(0.0, Some(&hda), S, S, [false, true], &pending)
                .is_ramp
        );
        let free =
            state.update_outputs(0.0, Some(&hda), S, S, [false, true], &RampInput::default());
        assert!(free.is_ramp);
    }

    #[test]
    fn tbt_exit_alone_arms_an_mpp_ramp_that_starts_at_the_turn_point() {
        let hda = map(&[("LinkClass", 1.0), ("Frwinfo", 2.0)]);
        let mut state = exit_with_ramp(0);
        assert!(
            state
                .update_outputs(0.0, Some(&hda), S, S, [false, false], &tbt(4, 200.0))
                .is_ramp
        );
        // An exit on the other side was just passed: this branch is not the TBT exit.
        let mut other = exit_with_ramp(0);
        other.passed_exit = Some((1, -100.0));
        assert!(
            !other
                .update_outputs(0.0, Some(&hda), S, S, [false, false], &tbt(4, 200.0))
                .is_ramp
        );
        let mut far = exit_with_ramp(0);
        assert!(
            !far.update_outputs(0.0, Some(&hda), S, S, [false, false], &tbt(4, 350.0))
                .is_ramp
        );
    }

    #[test]
    fn taken_exit_promotes_the_ramp_profile_across_the_horizon_reset() {
        let mut state = CurveState::default();
        on_route(&mut state, 100);
        state.consume_stub_batch(&[(200, right_exit(250.0))], 0, 0.0);
        state.consume_ramp(&ramp_sample(300.0), 200, 0, 0.0, false);
        let mainline = map(&[("LinkClass", 1.0), ("Frwinfo", 2.0)]);
        let anchor = Some(((4, 0x42, 250, false), 0.0));
        let approach = RampInput {
            anchor,
            ..tbt(4, 250.0)
        };
        assert!(
            state
                .update_outputs(0.0, Some(&mainline), S, S, [false, false], &approach)
                .is_ramp
        );
        // Same exit counted down within 60 m.
        let near = RampInput {
            anchor,
            ..tbt(4, 50.0)
        };
        let at = 2 * S;
        state.update_outputs(200.0, Some(&mainline), at, at, [false, false], &near);
        assert_eq!(state.tbt_exit_near_odom, Some(200.0));
        let reset = Segment {
            route: 2,
            path: 0,
            road: 7,
            offset: 0,
        };
        state.apply_segment(&reset, 2_500_000_000, 260.0);
        assert_eq!(state.promoted_curves.len(), 1);
        let ramp_link = map(&[("LinkClass", 2.0), ("Frwinfo", 0.0)]);
        let at = 3 * S;
        let promoted = state.update_outputs(
            270.0,
            Some(&ramp_link),
            at,
            at,
            [false, false],
            &RampInput::default(),
        );
        assert!(promoted.is_ramp);
        assert!((promoted.distance - 30.0).abs() < 1e-9);
        let at = 15 * S;
        let expired = state.update_outputs(
            280.0,
            Some(&ramp_link),
            at,
            at,
            [false, false],
            &RampInput::default(),
        );
        assert_eq!(expired.target_speed, 0.0);
        assert!(state.promoted_curves.is_empty());
    }

    #[test]
    fn ev4_blinker_alone_waits_for_the_ramp_link() {
        let mut state = exit_with_ramp(1);
        let ev4 = RampInput {
            ev4: true,
            ..RampInput::default()
        };
        let mainline = map(&[("LinkClass", 1.0), ("Frwinfo", 2.0)]);
        let ramp_link = map(&[("LinkClass", 2.0), ("Frwinfo", 2.0)]);
        assert!(
            !state
                .update_outputs(0.0, Some(&mainline), S, S, [false, true], &ev4)
                .is_ramp
        );
        assert!(
            state
                .update_outputs(0.0, Some(&ramp_link), S, S, [false, true], &ev4)
                .is_ramp
        );
        // Back on the mainline a blinker-only hold is dropped.
        assert!(
            !state
                .update_outputs(0.0, Some(&mainline), S + 1, S + 1, [false, false], &ev4)
                .is_ramp
        );
    }

    #[test]
    fn stub_on_mpp_or_invalid_path_is_ignored() {
        for path in [0.0, 63.0] {
            let stub = map(&[
                ("STUB_OFFSET", 250.0),
                ("STUB_PATH_INDEX", path),
                ("STUB_BRANCH_TYPE", f64::from(STUB_EXIT_BRANCH_TYPE)),
            ]);
            assert!(decode_stub(&stub).is_none(), "path {path}");
        }
    }

    #[test]
    fn ignores_short_sharp_main_road_discontinuity_but_keeps_ramp_sample() {
        let mut state = CurveState::default();
        state.apply_segment(
            &Segment {
                route: 1,
                path: 8,
                road: 1,
                offset: 0,
            },
            100,
            0.0,
        );
        let reset_ts = state.route_reset_timestamp;
        // Main road short spot (dist=4 => span=8m < 10m, sharp curve v0=521 => R=44m => ~33kph)
        let short = map(&[
            ("PROSHORT_PROFILE_TYPE", 1.0),
            ("PROSHORT_OFFSET", 200.0),
            ("PROSHORT_PATH_INDEX", 8.0),
            ("PROSHORT_DISTANCE", 4.0),
            ("PROSHORT_VALUE_0", 521.0),
        ]);
        state.consume_proshort(&short, 200, reset_ts, 0.0, false);
        assert!(state.curves.is_empty());

        // Same sharpness on ramp (path=9) is kept.
        let ramp = map(&[
            ("PROSHORT_PROFILE_TYPE", 1.0),
            ("PROSHORT_OFFSET", 200.0),
            ("PROSHORT_PATH_INDEX", 9.0),
            ("PROSHORT_DISTANCE", 5.0),
            ("PROSHORT_VALUE_0", 521.0),
        ]);
        state.consume_ramp(&ramp, 200, reset_ts, 0.0, false);
        assert_eq!(state.ramp_curves.len(), 1);
    }

    #[test]
    fn ramp_curve_arms_only_with_matching_single_blinker_and_exit_side() {
        let mut state = CurveState::default();
        state.apply_segment(
            &Segment {
                route: 1,
                path: 8,
                road: 1,
                offset: 0,
            },
            100,
            0.0,
        );
        let reset_ts = state.route_reset_timestamp;
        let stub = map(&[
            ("STUB_OFFSET", 250.0),
            ("STUB_PATH_INDEX", 8.0),
            ("STUB_BRANCH_TYPE", f64::from(STUB_EXIT_BRANCH_TYPE)),
            ("STUB_TURN_ANGLE", 30.0), // positive => right (side=2)
        ]);
        state.consume_stub_batch(&[(200, stub)], reset_ts, 0.0);
        let ramp = map(&[
            ("PROSHORT_PROFILE_TYPE", 1.0),
            ("PROSHORT_OFFSET", 260.0),
            ("PROSHORT_PATH_INDEX", 9.0),
            ("PROSHORT_DISTANCE", 5.0),
            ("PROSHORT_VALUE_0", 531.0),
        ]);
        state.consume_ramp(&ramp, 200, reset_ts, 0.0, false);
        let hda = map(&[("LinkClass", 1.0), ("Frwinfo", 2.0)]);

        // No blinker -> ramp not armed
        let out_none = state.update_outputs(
            0.0,
            Some(&hda),
            300,
            400,
            [false, false],
            &RampInput::default(),
        );
        assert!(!out_none.is_ramp);
        assert_eq!(out_none.speed, 0.0);
        assert_eq!(out_none.junction_type, 1);
        assert_eq!(out_none.junction_side, 2);

        // Hazards -> ramp not armed
        let out_haz = state.update_outputs(
            0.0,
            Some(&hda),
            300,
            400,
            [true, true],
            &RampInput::default(),
        );
        assert!(!out_haz.is_ramp);

        // Wrong side (left) -> ramp not armed
        let out_left = state.update_outputs(
            0.0,
            Some(&hda),
            300,
            400,
            [true, false],
            &RampInput::default(),
        );
        assert!(!out_left.is_ramp);

        // Matching right blinker -> ramp armed!
        let out_right = state.update_outputs(
            0.0,
            Some(&hda),
            300,
            400,
            [false, true],
            &RampInput::default(),
        );
        assert!(out_right.is_ramp);
        assert!(out_right.speed > 0.0);
    }

    #[test]
    fn hda_frwinfo_fallback_emits_diverge_when_no_junction_buffered() {
        let mut state = CurveState::default();
        let hda = map(&[("LinkClass", 1.0), ("Frwinfo", 1.0)]);
        let out = state.update_outputs(
            0.0,
            Some(&hda),
            300,
            400,
            [false, false],
            &RampInput::default(),
        );
        assert_eq!(out.junction_type, 1);
        assert_eq!(out.junction_side, 0);
        assert_eq!(out.junction_distance, 500.0);
    }
}
