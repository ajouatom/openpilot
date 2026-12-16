//! Stock-navigation ADASISv2 curve & junction decoder (Hyundai/Kia/Genesis CAN-FD).
//!
//! Ported from `joongyu01/carrot-wip-dev` (`opendbc/car/hyundai/carstate.py`):
//! decodes PROSHORT (`0x094`/`0x4BA`/`0x4B7`), ramp PROSHORT (`0x098`/`0x4B0`),
//! STUB (`0x09A`/`0x4BF`), and HDA road class (`0x364`/`0x4A3`) into curve preview
//! and junction outputs on `CarState`.

use super::{
    super::{parameters::setting_int, wire::Values, Error},
    profile::Segment,
};
use openpilot_params::Params;

pub const MAX_CURVES: usize = 64;
pub const CURVE_MAX_DISTANCE: f64 = 8190.0;
pub const CURVE_RADIUS_SCALE: f64 = 4.4;
pub const CURVE_DISTANCE_FACTOR: f64 = 2.0;
pub const CURVE_SHORT_SPOT_MAX_DISTANCE: f64 = 10.0;
pub const CURVE_SHORT_SPOT_MAX_SPEED: f64 = 60.0;
pub const CURVE_TARGET_LAT_ACCEL: f64 = 1.9;
pub const STUB_EXIT_BRANCH_TYPE: u32 = 0x49;
pub const STUB_MERGE_BRANCH_TYPE: u32 = 0x01;
pub const JUNCTION_MAX_DISTANCE: f64 = 2500.0;
pub const MAX_JUNCTIONS: usize = 16;
pub const HDA_TIMEOUT_NS: i128 = 2_000_000_000;
pub const ROUTE_TIMEOUT_NS: i128 = 2_000_000_000;
const MS_TO_KPH: f64 = 3.6;
/// A turn signal on the exit side still counts for this long after it goes
/// off: the stock navigation sends the ramp curve 6-10 s after the driver
/// signals (2026-12-12 drive), by which time the lever has self-cancelled.
pub const BLINKER_LATCH_NS: u64 = 12_000_000_000;
/// Without a turn signal the ramp curve may only pull the target down to
/// this speed, so a through car on a controlled-access road loses at most
/// the margin above it. The signal (or its latch) lifts the floor.
pub const PRE_ARM_FLOOR_KPH: f64 = 80.0;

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
    pub(super) fn target_speed(self, speed: f64) -> f64 {
        self.lower_limit.max(speed * self.speed_factor)
    }

    pub(super) fn preview_speed(self, distance: f64, target_speed: f64) -> f64 {
        let safe_speed = target_speed / MS_TO_KPH;
        let decel_distance = (distance - safe_speed * self.control_end).max(0.0);
        (safe_speed * safe_speed + 2.0 * self.decel_rate * decel_distance).sqrt() * MS_TO_KPH
    }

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
            speed_factor: (f64::from(factor) * 0.01).clamp(0.5, 2.0),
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
    /// Oldest signal contributing to this junction, for the web map only.
    pub display_stamp: u64,
    pub start: f64,
    pub end: f64,
    pub kind: u8,
    pub side: u8,
    pub lane: u8,
    pub source: JunctionSource,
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
    pub display_junction_stamp: u64,
    pub config: CurveConfig,
    pub curves: Vec<CurvePoint>,
    pub ramp_curves: Vec<CurvePoint>,
    pub junctions: Vec<Junction>,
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
    /// Last single turn-signal side (1 left, 2 right) and when it was seen.
    pub blinker_latch: Option<(u8, u64)>,
}

impl Default for CurveState {
    fn default() -> Self {
        Self {
            display_junction_stamp: 0,
            config: CurveConfig::default(),
            curves: Vec::new(),
            ramp_curves: Vec::new(),
            junctions: Vec::new(),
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
            blinker_latch: None,
        }
    }
}

fn value_i64(values: &Values, key: &str, default: i64) -> i64 {
    values.get(key).map_or(default, |v| v.trunc() as i64)
}

/// Decode Hyundai CAN-FD PROSHORT ptype=1 10-bit radius code: R ~= 4.4 * |v0 - 511| m.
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

pub fn reference_speed(curvature: f64) -> f64 {
    if curvature.abs() < 1e-7 {
        return 250.0;
    }
    ((CURVE_TARGET_LAT_ACCEL / curvature.abs()).sqrt() * MS_TO_KPH).clamp(5.0, 250.0)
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
    }

    pub fn apply_segment(&mut self, segment: &Segment, timestamp: u64) {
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
                self.route_reset_timestamp = timestamp;
                self.route_state = 2;
                self.route_active = false;
                self.path_index = None;
                self.clear();
            }
            _ => {
                self.route_reset_timestamp = timestamp;
                self.route_state = 3;
                self.route_active = false;
                self.path_index = None;
                self.clear();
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
        target_list.truncate(MAX_CURVES);
    }

    fn add_junction(&mut self, total_distance: f64, mut junction: DecodedJunction, mut stamp: u64) {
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
                    nearest_taper.display_stamp = nearest_taper.display_stamp.min(stamp);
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
                existing.display_stamp = existing.display_stamp.min(stamp);
                return;
            }
        } else {
            let mut nearby_stubs: Vec<_> = self
                .junctions
                .iter()
                .filter(|j| {
                    j.kind == kind
                        && j.source == JunctionSource::Stub
                        && (j.start - target).abs() <= 350.0
                })
                .map(|j| ((j.start - target).abs(), j.side, j.display_stamp))
                .collect();
            nearby_stubs.sort_by(|a, b| a.0.total_cmp(&b.0));
            let inherited_side = nearby_stubs
                .iter()
                .find_map(|&(_, side, source)| matches!(side, 1 | 2).then_some((side, source)))
                .map_or(0, |(side, source)| {
                    stamp = stamp.min(source);
                    side
                });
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
                existing.display_stamp = existing.display_stamp.min(stamp);
                return;
            }
            if inherited_side != 0 {
                junction.side = inherited_side;
            }
        }
        self.junctions.push(Junction {
            display_stamp: stamp,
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
                        self.add_junction(total_distance, junction, timestamp);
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

    pub fn consume_stub(
        &mut self,
        values: &Values,
        timestamp: u64,
        route_reset_timestamp: u64,
        total_distance: f64,
    ) {
        if timestamp <= self.stub_timestamp {
            return;
        }
        self.stub_timestamp = timestamp;
        if timestamp <= route_reset_timestamp {
            return;
        }
        if let Some(stub) = decode_stub(values) {
            let path_matches = self.path_index.is_none_or(|path| path == stub.path_index);
            if path_matches {
                self.add_junction(total_distance, stub, timestamp);
            }
        }
    }

    pub fn update_outputs(
        &mut self,
        total_distance: f64,
        hda: Option<&Values>,
        hda_timestamp: u64,
        last_update: u64,
        blinkers: [bool; 2],
    ) -> CurveOutput {
        self.display_junction_stamp = 0;
        let (link_class, frw_info, hda_fresh) = match hda {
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
        };

        self.curves.retain(|c| c.target >= total_distance);
        self.ramp_curves.retain(|c| c.target >= total_distance);
        self.junctions.retain(|j| j.end >= total_distance);

        let road_allowed = hda_fresh && matches!(link_class, 1 | 2);
        let mut out = CurveOutput {
            route_active: self.route_active,
            route_state: self.route_state,
            road_allowed,
            frw_info: if road_allowed { frw_info } else { 0 },
            ..CurveOutput::default()
        };

        if road_allowed && matches!(self.route_state, 0 | 1) {
            // (curve, is ramp, floor on the displayed curve speed in km/h)
            let mut candidates_raw: Vec<(CurvePoint, bool, f64)> =
                self.curves.iter().map(|&c| (c, false, 0.0)).collect();
            let [left_blinker, right_blinker] = blinkers;
            let single_blinker = left_blinker != right_blinker;
            let blinker_side = if left_blinker {
                1
            } else if right_blinker {
                2
            } else {
                0
            };
            if single_blinker {
                self.blinker_latch = Some((blinker_side, last_update));
            } else if left_blinker {
                // Hazard lights: no exit signal.
                self.blinker_latch = None;
            }
            let latched_side = self
                .blinker_latch
                .filter(|&(_, at)| last_update >= at && last_update - at <= BLINKER_LATCH_NS)
                .map_or(0, |(side, _)| side);
            let signalled_side = if single_blinker {
                blinker_side
            } else if left_blinker {
                0
            } else {
                latched_side
            };
            let expected_exit_side = self
                .junctions
                .iter()
                .filter(|j| {
                    j.kind == 1 && j.end >= total_distance && j.start - total_distance <= 600.0
                })
                .find_map(|j| matches!(j.side, 1 | 2).then_some(j.side))
                .unwrap_or(0);
            let ramp_ready = self.config.ramp_control && matches!(frw_info, 1..=4);
            // The driver signalled the exit side now or within the latch window.
            let ramp_armed =
                ramp_ready && signalled_side != 0 && signalled_side == expected_exit_side;
            // No signal at all but a known exit side: start early with a
            // bounded target, the signal then lifts the floor.
            let hazard = left_blinker && right_blinker;
            let ramp_pre_armed =
                ramp_ready && !hazard && signalled_side == 0 && expected_exit_side != 0;
            if ramp_armed {
                candidates_raw.extend(self.ramp_curves.iter().map(|&c| (c, true, 0.0)));
            } else if ramp_pre_armed {
                candidates_raw.extend(
                    self.ramp_curves
                        .iter()
                        .map(|&c| (c, true, PRE_ARM_FLOOR_KPH)),
                );
            }

            let best = candidates_raw
                .into_iter()
                .filter(|(c, _, _)| c.speed < 250.0)
                .map(|(mut c, is_ramp, floor)| {
                    // carrot-man derives its target from the curve speed.
                    c.speed = c.speed.max(floor / self.config.speed_factor);
                    let distance = c.target - total_distance;
                    let target_speed = self.config.target_speed(c.speed);
                    let preview_speed = self.config.preview_speed(distance, target_speed);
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
                self.display_junction_stamp = best.display_stamp;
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
        assert!((left - 1.0 / 220.0).abs() < 1e-9);
        assert!((right + 1.0 / 220.0).abs() < 1e-9);
        let spd = reference_speed(left);
        assert!(spd > 70.0 && spd < 80.0);
    }

    #[test]
    fn ignores_short_sharp_main_road_discontinuity_but_keeps_ramp_sample() {
        let mut state = CurveState::default();
        state.apply_segment(
            &Segment {
                route: 1,
                path: 8,
                road: 1,
            },
            100,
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
            },
            100,
        );
        let reset_ts = state.route_reset_timestamp;
        let stub = map(&[
            ("STUB_OFFSET", 250.0),
            ("STUB_PATH_INDEX", 8.0),
            ("STUB_BRANCH_TYPE", f64::from(STUB_EXIT_BRANCH_TYPE)),
            ("STUB_TURN_ANGLE", 30.0), // positive => right (side=2)
        ]);
        state.consume_stub(&stub, 200, reset_ts, 0.0);
        let ramp = map(&[
            ("PROSHORT_PROFILE_TYPE", 1.0),
            ("PROSHORT_OFFSET", 260.0),
            ("PROSHORT_PATH_INDEX", 9.0),
            ("PROSHORT_DISTANCE", 5.0),
            ("PROSHORT_VALUE_0", 531.0),
        ]);
        state.consume_ramp(&ramp, 200, reset_ts, 0.0, false);
        let hda = map(&[("LinkClass", 1.0), ("Frwinfo", 2.0)]);

        // No blinker, exit side known -> pre-armed, but never below the floor.
        let out_none = state.update_outputs(0.0, Some(&hda), 300, 400, [false, false]);
        assert!(out_none.is_ramp);
        assert!(out_none.speed >= PRE_ARM_FLOOR_KPH);
        assert_eq!(out_none.junction_type, 1);
        assert_eq!(out_none.junction_side, 2);

        // Hazards -> ramp not armed
        let out_haz = state.update_outputs(0.0, Some(&hda), 300, 400, [true, true]);
        assert!(!out_haz.is_ramp);

        // Wrong side (left) -> ramp not armed
        let out_left = state.update_outputs(0.0, Some(&hda), 300, 400, [true, false]);
        assert!(!out_left.is_ramp);

        // Matching right blinker -> ramp armed with the real curve speed
        let out_right = state.update_outputs(0.0, Some(&hda), 300, 400, [false, true]);
        assert!(out_right.is_ramp);
        assert!(out_right.speed > 0.0 && out_right.speed < PRE_ARM_FLOOR_KPH);

        // The web can hide this same physical exit across a route boundary.
        // Changing only its display provenance must leave all control outputs identical.
        assert_eq!(state.display_junction_stamp, 200);
        state.junctions[0].display_stamp = 101;
        let out_same = state.update_outputs(0.0, Some(&hda), 300, 400, [false, true]);
        assert_eq!(state.display_junction_stamp, 101);
        assert_eq!(
            serde_json::to_vec(&out_right).unwrap(),
            serde_json::to_vec(&out_same).unwrap(),
        );
    }

    #[test]
    fn exit_signal_stays_armed_for_the_latch_window_then_falls_back_to_the_floor() {
        let mut state = CurveState::default();
        state.apply_segment(
            &Segment {
                route: 1,
                path: 8,
                road: 1,
            },
            100,
        );
        let reset_ts = state.route_reset_timestamp;
        let stub = map(&[
            ("STUB_OFFSET", 250.0),
            ("STUB_PATH_INDEX", 8.0),
            ("STUB_BRANCH_TYPE", f64::from(STUB_EXIT_BRANCH_TYPE)),
            ("STUB_TURN_ANGLE", 30.0),
        ]);
        state.consume_stub(&stub, 200, reset_ts, 0.0);
        let ramp = map(&[
            ("PROSHORT_PROFILE_TYPE", 1.0),
            ("PROSHORT_OFFSET", 260.0),
            ("PROSHORT_PATH_INDEX", 9.0),
            ("PROSHORT_DISTANCE", 5.0),
            ("PROSHORT_VALUE_0", 531.0),
        ]);
        state.consume_ramp(&ramp, 200, reset_ts, 0.0, false);
        let hda = map(&[("LinkClass", 1.0), ("Frwinfo", 2.0)]);
        let at = |state: &mut CurveState, ns: u64, blinkers: [bool; 2]| {
            state.update_outputs(0.0, Some(&hda), ns, ns, blinkers)
        };
        let base = 1_000_000_000;
        assert!(at(&mut state, base, [false, true]).speed < PRE_ARM_FLOOR_KPH);
        // Signal off for 9 s (the 2026-12-12 case): still the real curve speed.
        let latched = at(&mut state, base + 9_000_000_000, [false, false]);
        assert!(latched.is_ramp && latched.speed < PRE_ARM_FLOOR_KPH);
        // Past the window: back to the bounded pre-arm.
        let expired = at(
            &mut state,
            base + BLINKER_LATCH_NS + 1_000_000_000,
            [false, false],
        );
        assert!(expired.is_ramp && expired.speed >= PRE_ARM_FLOOR_KPH);
        // A wrong-side signal latches the wrong side: no ramp at all.
        let wrong = at(&mut state, base + 30_000_000_000, [true, false]);
        assert!(!wrong.is_ramp);
        let wrong_off = at(&mut state, base + 32_000_000_000, [false, false]);
        assert!(!wrong_off.is_ramp);
        // Hazard lights clear the latch.
        at(&mut state, base + 40_000_000_000, [false, true]);
        at(&mut state, base + 41_000_000_000, [true, true]);
        assert!(state.blinker_latch.is_none());
    }

    #[test]
    fn no_ramp_without_a_known_exit_side() {
        let mut state = CurveState::default();
        state.apply_segment(
            &Segment {
                route: 1,
                path: 8,
                road: 1,
            },
            100,
        );
        let reset_ts = state.route_reset_timestamp;
        let ramp = map(&[
            ("PROSHORT_PROFILE_TYPE", 1.0),
            ("PROSHORT_OFFSET", 260.0),
            ("PROSHORT_PATH_INDEX", 9.0),
            ("PROSHORT_DISTANCE", 5.0),
            ("PROSHORT_VALUE_0", 531.0),
        ]);
        state.consume_ramp(&ramp, 200, reset_ts, 0.0, false);
        let hda = map(&[("LinkClass", 1.0), ("Frwinfo", 2.0)]);
        let out = state.update_outputs(0.0, Some(&hda), 300, 400, [false, true]);
        assert!(!out.is_ramp);
    }
    #[test]
    fn hda_frwinfo_fallback_emits_diverge_when_no_junction_buffered() {
        let mut state = CurveState::default();
        let hda = map(&[("LinkClass", 1.0), ("Frwinfo", 1.0)]);
        let out = state.update_outputs(0.0, Some(&hda), 300, 400, [false, false]);
        assert_eq!(out.junction_type, 1);
        assert_eq!(out.junction_side, 0);
        assert_eq!(out.junction_distance, 500.0);
    }
}
