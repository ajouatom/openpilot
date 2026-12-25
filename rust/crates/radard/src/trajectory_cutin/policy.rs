use super::{
    constants::*,
    history::{
        front_confidence, front_noise, horizon, median_slope, motion, values_since, LatchInput,
        Motion, Stage, Track,
    },
    support::{existence_supported, vision_brackets, vision_supports},
    Estimate, Frame,
};
use crate::{
    math::{maximum, median, minimum},
    model::VisionLead,
    path::Projection,
    point::{Point, TrackId},
    scope::turning_entry_allowed,
    Error,
};

pub struct Evaluation<'a, 'b> {
    pub frame: &'a Frame<'b>,
    pub point: &'a Point,
    /// The front radar return paired with this corner radar return.
    pub cross: Option<&'a Point>,
    pub projection: Projection,
    pub vision: Option<VisionLead>,
    pub speed: f64,
    pub lane_supported: bool,
    pub sensitivity: i32,
}

/// One corner radar return that is closing in and moving over, clearly in front
/// of the present lead. Uses the raw lateral position and speed, which need no
/// history or path, so it leads the confirmed cut-in by 0.6 to 1.1 s (68
/// 1708.19 s, 6b 875.21 s, 12-19 track 3228). It never selects a lead and never
/// alerts: it only starts the pre-deceleration.
fn early_entry(point: &Point, frame: &Frame<'_>) -> bool {
    point.corner()
        && point.measured
        && point.v_rel <= -EARLY_ENTRY_MIN_CLOSING_MPS
        && -1_f64.copysign(point.y_rel) * point.yv_rel >= EARLY_ENTRY_MIN_INWARD_MPS
        && point.y_rel.abs() <= EARLY_ENTRY_MAX_ABS_YREL_M
        && EARLY_ENTRY_MIN_DREL_M < point.d_rel
        && point.d_rel <= EARLY_ENTRY_MAX_DREL_M
        // Not a parked car, and not my own turn sweeping past one.
        && point.v_lead >= EARLY_ENTRY_MIN_VLEAD_MPS
        && frame.steering_angle_deg.abs() < EARLY_ENTRY_MAX_STEERING_DEG
        && frame.primary.is_none_or(|lead| {
            !lead.status || point.d_rel < lead.d_rel - EARLY_ENTRY_MIN_LEAD_MARGIN_M
        })
}

/// What the return has done across the path so far. Measured, not judged.
struct Seen {
    history_s: f64,
    long: Motion,
    short: Motion,
    side: f64,
    short_inward: f64,
    reported: f64,
    inward: f64,
    horizon_s: f64,
    relative_speed: f64,
    overlap_time: Option<f64>,
    pass_time: f64,
    v_rel_min: f64,
    v_rel_spread: f64,
    yaw_max: f64,
    /// Median reported inward speed over 0.5 s.
    steady_inward: f64,
    vision: bool,
    exists: bool,
    overlap: bool,
    ahead: bool,
    predicted: bool,
    recent_predicted: bool,
}

impl Seen {
    fn new(state: &Track, input: &Evaluation<'_, '_>) -> Result<Self, Error> {
        let Evaluation {
            frame,
            point,
            cross,
            projection,
            speed,
            ..
        } = *input;
        let history_s = state
            .observations
            .back()
            .zip(state.observations.front())
            .filter(|_| state.observations.len() >= 2)
            .map_or(0., |(last, first)| last.time_s - first.time_s);
        let long = motion(&state.observations, LONG_MOTION_WINDOW_S, |value| {
            value.d_path
        });
        let short = motion(&state.observations, SHORT_MOTION_WINDOW_S, |value| {
            value.d_path
        });
        let side = 1_f64.copysign(if projection.d_path != 0. {
            projection.d_path
        } else if point.y_rel != 0. {
            point.y_rel
        } else {
            1.
        });
        let short_inward = maximum(short.inward_rate, maximum(0., -side * short.rate));
        let recent = values_since(&state.observations, 0.50);
        let v_rels = || recent.iter().map(|value| value.v_rel);
        let v_rel_min = v_rels().reduce(minimum).unwrap_or(point.v_rel);
        let v_rel_spread = v_rels().reduce(maximum).unwrap_or(point.v_rel) - v_rel_min;
        let yaw_max = values_since(&state.observations, 0.75)
            .iter()
            .map(|value| value.yaw_rate_rad_s.abs())
            .reduce(maximum)
            .unwrap_or(frame.yaw_rate.abs());
        // `Detector::update` has just pushed this sample.
        let reported = state
            .observations
            .back()
            .map_or(0., |value| value.reported_inward);
        let inward = maximum(long.inward_rate, minimum(short_inward, reported + 0.35));
        let mut horizon_s = horizon(speed);
        if point.v_rel.abs() >= 5.
            && (long.jittering
                || long.consistency < 0.75
                || (long.inward_rate - reported).abs() > 0.75)
        {
            horizon_s *= maximum(0.50, 1. - 0.07 * (point.v_rel.abs() - 5.));
        }
        let target_speed = median_slope(
            &state.observations.iter().copied().collect::<Vec<_>>(),
            |value| value.global_path_s,
            LONG_MOTION_WINDOW_S,
        );
        let relative_speed = if history_s >= 0.20 {
            target_speed - speed
        } else {
            point.v_rel
        };
        let relative_speed = maximum(point.v_rel - 3., minimum(point.v_rel + 3., relative_speed));
        let clearance = maximum(0., projection.d_path.abs() - PATH_OVERLAP_HALF_WIDTH_M);
        let overlap_time = if clearance <= 0. {
            Some(0.)
        } else if inward > 0.05 {
            Some(clearance / inward)
        } else {
            None
        };
        let ahead = overlap_time.is_some_and(|time| point.d_rel + relative_speed * time > 0.5);
        let recent_time = if short_inward > 0.05 {
            clearance / short_inward
        } else {
            f64::INFINITY
        };
        let closing_speed = maximum(maximum(-point.v_rel, -relative_speed), 0.);
        let vision = vision_supports(point, frame.model, false)?;
        Ok(Self {
            history_s,
            side,
            short_inward,
            reported,
            inward,
            horizon_s,
            relative_speed,
            overlap_time,
            pass_time: if closing_speed > 0.1 {
                point.d_rel / closing_speed
            } else {
                f64::INFINITY
            },
            v_rel_min,
            v_rel_spread,
            yaw_max,
            steady_inward: median(
                &recent
                    .iter()
                    .map(|value| value.reported_inward)
                    .collect::<Vec<_>>(),
            ),
            vision,
            exists: existence_supported(point, history_s, vision, cross.is_some()),
            overlap: projection.d_path.abs() <= PATH_OVERLAP_HALF_WIDTH_M,
            ahead,
            predicted: ahead && overlap_time.is_some_and(|time| time <= horizon_s),
            recent_predicted: recent_time <= horizon_s
                && point.d_rel + relative_speed * recent_time > 0.5,
            long,
            short,
        })
    }
    fn consistent(&self) -> bool {
        self.long.inward_progress >= MIN_INWARD_PROGRESS_M
            && self.inward >= MIN_INWARD_RATE_MPS
            && self.long.consistency >= MIN_DIRECTION_CONSISTENCY
    }
    fn overlaps_within(&self, seconds: f64) -> bool {
        self.overlap_time.is_some_and(|time| time <= seconds)
    }
}

/// What the rules of one radar make of it.
#[derive(Default)]
struct Verdict {
    /// Good enough for a cut-in or a risk at all.
    common: bool,
    raw: bool,
    /// No confirmation time.
    at_once: bool,
    /// Ends a confirmed cut-in and a risk.
    refused: bool,
    /// Ends a confirmed cut-in only.
    refused_cutin: bool,
    /// Not steady now: no cut-in this frame, its hold runs on.
    unsteady: bool,
    /// The paired front return is in the lane: not withdrawn.
    paired_overlap: bool,
    bracket_entry: bool,
    controls: bool,
    risks: bool,
    rear_pass: bool,
    parallel: bool,
    passing_before: bool,
    stationary_alias: bool,
}

/// A front radar return alone (`cross` is for corner returns only).
fn front(state: &Track, input: &Evaluation<'_, '_>, m: &Seen) -> Verdict {
    let Evaluation {
        frame,
        point,
        projection,
        ..
    } = *input;
    let wide = (point.d_rel > 8. || m.vision) && point.d_rel <= 20.;
    let body_overlap = point.y_rel.abs()
        <= if wide {
            2.15
        } else {
            PATH_OVERLAP_HALF_WIDTH_M
        };
    let steady = m.yaw_max < 0.020 && point.v_rel.abs() <= 5.;
    let history = frame.vision_required_front
        && !m.vision
        && m.history_s >= 0.50
        && point.d_rel <= 20.
        && projection.d_path.abs() <= 3.20
        && steady
        && m.v_rel_min >= 0.50
        && m.v_rel_spread <= 1.
        && ((m.short.inward_progress >= 0.18
            && m.short_inward >= 0.35
            && m.short.consistency >= 0.85)
            || (m.long.inward_progress >= 0.35 && m.inward >= 0.35 && m.long.consistency >= 0.75));
    let moves = m.vision
        || history
        || front_confidence(point.d_rel, &m.long, &m.short) >= FRONT_LATERAL_CONFIDENCE_MIN;
    let curve_ok = m.yaw_max < FRONT_CURVE_ALIAS_MIN_ABS_YAW_RATE_RAD_S
        || m.vision
        || m.reported >= PAIRED_OUTER_BODY_MIN_REPORTED_INWARD_MPS;
    let seen_from = |d_rel: f64| state.observations.iter().any(|value| value.d_rel >= d_rel);
    let unsteady = frame.vision_required_front && !steady;
    let common = m.exists
        && state
            .observations
            .iter()
            .any(|value| value.y_rel.abs() >= PATH_OVERLAP_HALF_WIDTH_M + OUTSIDE_HISTORY_MARGIN_M)
        && seen_from(FRONT_NEW_CUTIN_MIN_DREL_M)
        && (m.vision
            || seen_from(FRONT_CLOSE_BORN_MIN_DREL_M)
            || (m.yaw_max < 0.020
                && m.reported >= 0.50
                && m.long.inward_progress >= 0.30
                && m.long.consistency >= 0.75))
        && !unsteady
        && (!frame.vision_required_front || m.vision || history)
        && MIN_MOVING_VLEAD_MPS < point.v_lead
        && 0.8 < point.d_rel
        && point.d_rel <= CUTIN_MAX_DREL_M
        && (!m.long.jittering
            || history
            || (m.vision && m.long.inward_progress >= 0.45 && m.long.consistency >= 0.65))
        && curve_ok;
    Verdict {
        common,
        raw: common
            && moves
            && ((body_overlap && m.pass_time >= 1.20 && m.consistent())
                || (m.vision
                    && m.predicted
                    && m.long.inward_progress >= 0.18
                    && m.inward >= 0.20
                    && m.long.consistency >= 0.75)
                || (history && m.recent_predicted)),
        at_once: history,
        refused: !curve_ok,
        unsteady,
        controls: body_overlap,
        risks: moves,
        ..Verdict::default()
    }
}

/// The paired front return enters too, or is a parked thing beside the path.
fn paired_front(state: &Track, front: &Point, m: &Seen, paired_overlap: bool) -> (bool, bool) {
    let Some(last) = state.front_observations.back() else {
        return (false, false);
    };
    let mut inward = last.reported_inward;
    let moved = motion(&state.front_observations, LONG_MOTION_WINDOW_S, |value| {
        value.d_path
    });
    if state.front_observations.len() >= 3
        && moved.inward_progress >= 0.75 * front_noise(front.d_rel)
        && moved.consistency >= 0.75
    {
        inward = maximum(inward, -1_f64.copysign(last.d_path) * moved.rate);
    }
    let clearance = maximum(0., last.d_path.abs() - PATH_OVERLAP_HALF_WIDTH_M);
    let enters = if clearance == 0. {
        front.d_rel > 0.5
    } else {
        let time = clearance / inward;
        inward >= MIN_INWARD_RATE_MPS
            && time <= m.horizon_s
            && front.d_rel + front.v_rel * time > 0.5
    };
    let parked = front.v_lead.abs() <= MIN_MOVING_VLEAD_MPS
        && !m.vision
        && !m.overlap
        && !paired_overlap
        && clearance > 0.
        && inward < MIN_INWARD_RATE_MPS
        && m.reported < MIN_INWARD_RATE_MPS
        && m.long.inward_rate - m.reported > 0.75;
    (enters, parked)
}

/// A close entrant can be well established by both radars before the camera
/// switches from the original lead. Require the moving front return to converge
/// beyond its lateral noise floor and both bodies to remain ahead at the crossing.
fn radar_pair_entry(state: &Track, point: &Point, front: &Point, m: &Seen) -> bool {
    let (Some(last), Some(first)) = (
        state.front_observations.back(),
        state.front_observations.front(),
    ) else {
        return false;
    };
    let ahead = m.overlap_time.is_some_and(|time| {
        0. < time
            && time <= 1.90
            && point.d_rel + minimum(m.relative_speed, m.v_rel_min) * time > 0.5
            && front.d_rel + front.v_rel * time > 0.5
    });
    if !(point.measured
        && front.measured
        && point.v_rel < 0.
        && point.d_rel <= CROSS_SENSOR_SLOT_HANDOFF_MAX_DREL_M
        && front.v_lead > MIN_MOVING_VLEAD_MPS
        && m.side * last.d_path > 0.
        && ahead
        && last.time_s - first.time_s >= 0.50)
    {
        return false;
    }
    let moved = motion(&state.front_observations, LONG_MOTION_WINDOW_S, |value| {
        value.d_path
    });
    // A shared shift of the predicted path affects both dPath histories,
    // so check the actual lateral displacement of each body return as well.
    let corner_body = motion(&state.observations, MAX_HISTORY_S, |value| value.y_rel);
    let front_body = motion(&state.front_observations, MAX_HISTORY_S, |value| {
        value.y_rel
    });
    minimum(corner_body.inward_progress, front_body.inward_progress) >= TARGET_HALF_WIDTH_M
        && moved.inward_progress >= front_noise(front.d_rel)
        && moved.net_fraction >= 0.65
        && moved.consistency >= 0.85
        && moved.inward_rate >= MIN_INWARD_RATE_MPS
        && last.reported_inward >= MIN_INWARD_RATE_MPS
}

/// A changing model path can jitter dPath while both measured bodies move
/// steadily inward: a slow entry close to the car, seen by both radars.
fn body_entry(
    state: &Track,
    input: &Evaluation<'_, '_>,
    m: &Seen,
    bracketed: bool,
) -> Result<bool, Error> {
    let Evaluation {
        frame,
        point,
        cross,
        vision,
        speed,
        ..
    } = *input;
    let (Some(front), Some(last), Some(first)) = (
        cross,
        state.front_observations.back(),
        state.front_observations.front(),
    ) else {
        return Ok(false);
    };
    if !(point.measured
        && front.measured
        && state.front_observations.len() >= 3
        && last.time_s - first.time_s >= 0.50
        && m.overlap
        && 0.8 < point.d_rel
        && point.d_rel <= 8.
        && speed <= 12.
        && -5. <= point.v_rel
        && point.v_rel < -0.1
        && point.d_rel / -point.v_rel >= 1.20
        && frame.time_s <= state.outside_until_s
        && m.side == state.outside_side
        && m.history_s >= 0.75
        && m.yaw_max < 0.020
        && m.reported >= 0.10
        && vision.is_some_and(|vision| vision.probability >= 0.90)
        && (vision_supports(point, frame.model, true)? || bracketed))
    {
        return Ok(false);
    }
    let body = motion(&state.observations, LONG_MOTION_WINDOW_S, |value| {
        value.y_rel
    });
    let front_body = motion(&state.front_observations, LONG_MOTION_WINDOW_S, |value| {
        value.y_rel
    });
    Ok(body.inward_progress >= 0.10
        && body.net_fraction >= 0.65
        && body.consistency >= 0.80
        && front_body.inward_progress >= 0.20
        && front_body.net_fraction >= 0.50
        && front_body.consistency >= 0.75
        && last.reported_inward >= 0.10)
}

/// A corner radar return, with the front return of the same body if there is one.
fn corner(state: &mut Track, input: &Evaluation<'_, '_>, m: &Seen) -> Result<Verdict, Error> {
    let Evaluation {
        frame,
        point,
        cross,
        projection,
        vision,
        lane_supported,
        ..
    } = *input;
    let now = frame.time_s;
    let d_path = projection.d_path.abs();
    let paired = cross.is_some();
    let witness = m.vision || paired;
    let (long, short) = (&m.long, &m.short);
    let outside = PATH_OVERLAP_HALF_WIDTH_M + OUTSIDE_HISTORY_MARGIN_M;
    if point.measured && d_path >= outside {
        state.outside_until_s = now + SLOW_ENTRY_OUTSIDE_MEMORY_S;
        state.outside_side = m.side;
    }
    let paired_overlap = cross.is_some_and(|front| {
        front.y_rel.abs() <= 2.15
            || (front.y_rel.abs() <= PAIRED_CLOSE_BODY_HALF_WIDTH_M
                && m.reported >= PAIRED_OUTER_BODY_MIN_REPORTED_INWARD_MPS
                && point.v_rel <= PAIRED_OUTER_BODY_MAX_VREL_MPS
                && m.yaw_max < PAIRED_OUTER_BODY_MAX_ABS_YAW_RATE_RAD_S
                && long.inward_progress >= PAIRED_OUTER_BODY_MIN_INWARD_PROGRESS_M)
    });
    let paired_inward = paired
        && m.history_s >= 0.75
        && long.inward_progress >= 0.15
        && short.inward_progress >= 0.06
        && long.inward_rate >= MIN_INWARD_RATE_MPS
        && m.short_inward >= MIN_INWARD_RATE_MPS
        && long.consistency >= 0.75
        && short.consistency >= 0.75
        && m.reported >= MIN_INWARD_RATE_MPS
        && (m.reported - long.inward_rate).abs() <= 0.50;
    let bracketed = vision_brackets(point, cross, vision, frame.primary, frame.path);
    if paired_inward && bracketed {
        state.paired_motion_support_until_s = now + MAX_OBSERVATION_GAP_S;
    } else if !paired_inward {
        state.paired_motion_support_until_s = f64::NEG_INFINITY;
    }
    let pair_entry =
        paired_inward && cross.is_some_and(|front| radar_pair_entry(state, point, front, m));
    let pair_moves = now <= state.paired_motion_support_until_s || pair_entry;
    let resolved = m.vision || pair_moves || m.overlap;
    if !resolved
        && point.d_rel <= CROSS_SENSOR_SLOT_HANDOFF_MAX_DREL_M
        && point.v_rel < -0.1
        && m.yaw_max >= PAIRED_OUTER_BODY_RANGE_CHECK_MIN_ABS_YAW_RATE_RAD_S
        && cross.is_some_and(|front| {
            front.y_rel.abs() > 2.15
                && (point.d_rel - front.d_rel).abs() > PAIRED_OUTER_BODY_MAX_DREL_DELTA_M
        })
    {
        state.outer_body_ambiguous_until_s = now + CROSS_SENSOR_ALIAS_HOLD_S;
    } else if resolved || cross.is_some_and(|front| front.y_rel.abs() <= 2.15) {
        state.outer_body_ambiguous_until_s = f64::NEG_INFINITY;
    }
    let ambiguous = now <= state.outer_body_ambiguous_until_s;
    let beside = paired && !m.vision && !m.overlap;
    let rear_pass = beside
        && state.minimum_d_rel <= PAIRED_REAR_PASS_MAX_INITIAL_DREL_M
        && point.v_rel >= PAIRED_REAR_PASS_MIN_PULL_AWAY_MPS
        && long.inward_progress < PAIRED_REAR_PASS_MAX_INWARD_PROGRESS_M
        && m.reported < PAIRED_REAR_PASS_MAX_REPORTED_INWARD_MPS;
    let confirmed_continues = now <= state.cutin_until_s
        && long.inward_rate >= MIN_INWARD_RATE_MPS
        && m.short_inward >= MIN_INWARD_RATE_MPS
        && long.consistency >= 0.75
        && short.consistency >= 0.75;
    let parallel = beside
        && m.history_s >= PAIRED_PARALLEL_MIN_HISTORY_S
        && point.v_rel.abs() <= PAIRED_PARALLEL_MAX_ABS_VREL_MPS
        && long.inward_progress < PAIRED_PARALLEL_MAX_INWARD_PROGRESS_M
        && m.reported < PAIRED_PARALLEL_MAX_REPORTED_INWARD_MPS
        && !confirmed_continues;
    let body_entry = paired_overlap && body_entry(state, input, m, bracketed)?;
    let (front_enters, stationary_alias) = cross.map_or((false, false), |front| {
        paired_front(state, front, m, paired_overlap)
    });
    let paired_ahead = m.overlap_time.is_some_and(|time| {
        point.d_rel + minimum(minimum(point.v_rel, m.relative_speed), m.v_rel_min) * time > 0.5
    });
    let entry_ahead = m.overlap || (m.ahead && paired_ahead) || front_enters;
    let fast_pass = -point.v_rel >= PAIRED_FAST_PASS_MIN_CLOSING_SPEED_MPS
        && point.d_rel / maximum(-point.v_rel, 0.1) <= PAIRED_FAST_PASS_MAX_TTC_S
        && m.history_s < PAIRED_FAST_PASS_MIN_HISTORY_S;
    let near_pair = paired_overlap
        && point.d_rel <= 8.
        && d_path <= 2.75
        && long.inward_progress >= 0.06
        && m.inward >= 0.15
        && long.consistency >= 0.75
        && !fast_pass;
    let close_entry = near_pair && entry_ahead;
    let direct_entry = point.d_rel <= 8.
        && d_path <= 2.85
        && m.history_s >= 0.50
        && long.inward_progress >= 0.20
        && m.inward >= 0.25
        && m.reported >= 0.20
        && long.consistency >= 0.85
        && m.predicted
        && !fast_pass;
    let curving = m.yaw_max >= CORNER_CURVE_ALIAS_MIN_ABS_YAW_RATE_RAD_S;
    let curve_alias = !turning_entry_allowed(point, projection.d_path, frame.yaw_rate, false)
        || (curving
            && point.y_rel.abs() >= CORNER_CURVE_ALIAS_MIN_ABS_YREL_M
            && point.y_rel.abs() - d_path >= CORNER_CURVE_ALIAS_MIN_OFFSET_DISCREPANCY_M
            && !m.vision
            && m.reported < PAIRED_OUTER_BODY_MIN_REPORTED_INWARD_MPS)
        || (curving
            && m.reported > CORNER_CURVE_MAX_REPORTED_INWARD_MPS
            && m.reported - long.inward_rate >= CORNER_CURVE_MIN_RATE_DISAGREEMENT_MPS);
    let common = m.exists
        && !ambiguous
        && (body_entry
            || state
                .observations
                .iter()
                .any(|value| value.d_path.abs() >= outside))
        && MIN_MOVING_VLEAD_MPS < point.v_lead
        && 0.8 < point.d_rel
        && point.d_rel <= CUTIN_MAX_DREL_M
        && (!long.jittering
            || body_entry
            || (witness && long.inward_progress >= 0.45 && long.consistency >= 0.65))
        && (point.d_rel <= 8.
            || vision_supports(point, frame.model, true)?
            || point.y_rel.abs() <= 1.
            || lane_supported)
        && !curve_alias
        && (frame.yaw_rate.abs() < 0.10
            || (witness && (0.15..=3.).contains(&m.reported) && long.inward_progress >= 0.35))
        // A corner slot below 1000 can swap to the next car.
        && (point.track_id >= TrackId(1000)
            || near_pair
            || (0.25..=3.).contains(&m.reported))
        && (witness
            || (long.inward_rate <= maximum(2., m.reported + 1.)
                && (point.v_rel <= 0.5 || point.d_rel <= 30.)
                && m.reported >= 0.50))
        && !stationary_alias;
    let committed = long.inward_progress >= 0.60 && long.consistency >= 0.90;
    let commitment = m.overlap || m.reported >= 0.43 || d_path <= 2.30 || committed;
    let entry = body_entry
        || (commitment
            && (point.v_rel <= 0.5 || m.overlap || d_path <= 2.35 || m.reported >= 0.43)
            && ((m.overlap && m.consistent())
                || (m.predicted
                    && long.inward_progress >= MIN_PREDICTED_INWARD_PROGRESS_M
                    && long.inward_rate >= MIN_INWARD_RATE_MPS
                    && long.consistency >= MIN_DIRECTION_CONSISTENCY
                    && (point.d_rel > 8. || m.vision))));
    let bracket_entry = bracketed
        && m.history_s >= 1.
        && long.inward_progress >= PAIRED_OUTER_BODY_MIN_INWARD_PROGRESS_M
        && long.inward_rate >= 0.20
        && m.short_inward >= 0.20
        && long.consistency >= 0.85
        && short.consistency >= 0.75
        && long.net_fraction >= 0.65
        && (m.yaw_max < PAIRED_OUTER_BODY_RANGE_CHECK_MIN_ABS_YAW_RATE_RAD_S
            || now <= state.paired_motion_support_until_s)
        && point.v_rel <= -0.5
        && m.predicted
        && paired_ahead
        && cross
            .zip(m.overlap_time)
            .is_some_and(|(front, time)| front.d_rel + front.v_rel * time > 0.5);
    let weak_nonclosing = point.d_rel > 15.
        && -0.1 <= point.v_rel
        && point.v_rel <= 2.
        && !m.vision
        && !m.overlap
        && d_path > 2.30
        && !committed;
    let pair_agrees =
        point.d_rel <= 8. || !beside || m.yaw_max < 0.020 || paired_overlap || front_enters;
    // While the car turns, its own yaw moves every neighbour across the model
    // path, so dPath progress alone does not show an entry: route 6b 1031.7 s
    // (left turn) braked to -1.8 m/s2 for a car that kept its lane 2.5 m away.
    // Then control also needs a second witness or a yaw-compensated inward
    // speed. Tracking, confirmation and the pre-deceleration risk are untouched.
    let entering = !curving
        || m.overlap
        || m.vision
        || pair_moves
        || m.steady_inward >= TURNING_MIN_STEADY_INWARD_MPS;
    let passing_before = paired && point.d_rel <= 8. && m.overlap_time.is_some() && !entry_ahead;
    let non_entry = rear_pass || parallel;
    Ok(Verdict {
        common,
        raw: common
            && !non_entry
            && !weak_nonclosing
            && pair_agrees
            && (entry || close_entry || direct_entry || bracket_entry || pair_entry),
        at_once: close_entry || body_entry,
        refused: curve_alias || ambiguous || stationary_alias,
        refused_cutin: non_entry || passing_before,
        unsteady: false,
        paired_overlap,
        bracket_entry,
        controls: entering
            && (point.d_rel <= 8.
                || m.vision
                || (long.consistency >= 0.90 && long.net_fraction >= 0.80))
            && (m.overlap
                || close_entry
                || direct_entry
                || (m.overlaps_within(1.90) && (bracket_entry || commitment))),
        risks: !non_entry
            && (m.reported >= 0.40
                || d_path <= 2.30
                || long.inward_progress >= 0.60
                || point.d_rel <= 6.),
        rear_pass,
        parallel,
        passing_before,
        stationary_alias,
    })
}

pub fn evaluate(state: &mut Track, input: Evaluation<'_, '_>) -> Result<Estimate, Error> {
    let m = Seen::new(state, &input)?;
    let verdict = if input.point.corner() {
        corner(state, &input, &m)?
    } else {
        front(state, &input, &m)
    };
    let Evaluation {
        frame,
        point,
        cross,
        projection,
        speed,
        sensitivity,
        ..
    } = input;
    let now = frame.time_s;
    let long = &m.long;
    let less_sensitive = 0.05 * f64::from(3 - sensitivity);
    let still_inward = maximum(MIN_INWARD_RATE_MPS, 0.5 * long.inward_rate);
    let outside = !verdict.raw && !m.overlap && !m.vision && !m.recent_predicted;
    let withdrawn = outside
        && !verdict.paired_overlap
        && m.history_s >= 0.75
        && m.short_inward < still_inward
        && m.reported < still_inward;
    let mut confirmed = state.latch(
        now,
        LatchInput {
            raw: verdict.raw,
            stage: Stage::Cutin,
            confirmation: if verdict.at_once {
                0.
            } else if m.overlap {
                maximum(0., CUTIN_CURRENT_OVERLAP_CONFIRMATION_S + less_sensitive)
            } else {
                maximum(0., CUTIN_CONFIRMATION_S + less_sensitive)
            },
            hold: CUTIN_HOLD_S,
        },
    );
    let reversed = outside
        && !m.predicted
        && m.short.inward_progress < 0.05
        && m.short.consistency < 0.35
        && cross.is_none();
    if reversed || withdrawn || verdict.refused || verdict.refused_cutin {
        state.cutin_until_s = f64::NEG_INFINITY;
        confirmed = false;
    }
    confirmed &= !verdict.unsteady;
    let relevant = point.v_rel >= 0.5
        || point.d_rel <= 15.
        || (point.v_rel < -0.1 && point.d_rel / -point.v_rel <= CONTROL_MAX_CLOSING_TIME_S)
        || (long.inward_progress >= 0.60 && (long.inward_rate - m.reported).abs() <= 0.30);
    let control = confirmed && relevant && verdict.controls;
    let low_speed_entry = speed <= 12. && point.d_rel <= 6. && m.pass_time >= 1.20;
    let raw_risk = verdict.common
        && verdict.risks
        && 2. < point.d_rel
        && point.d_rel <= 45.
        && point.v_rel <= -0.5
        && m.overlaps_within(3.)
        && (m.ahead || low_speed_entry)
        && (long.inward_progress >= 0.25 || verdict.bracket_entry || control)
        && m.inward >= 0.12
        && long.consistency >= 0.60;
    let mut risk = state.latch(
        now,
        LatchInput {
            raw: raw_risk,
            stage: Stage::Risk,
            confirmation: maximum(0., RISK_CONFIRMATION_S + less_sensitive),
            hold: RISK_HOLD_S,
        },
    );
    if risk && (withdrawn || point.v_rel >= -0.1 || m.overlap_time.is_none() || verdict.refused) {
        state.risk_until_s = f64::NEG_INFINITY;
        risk = false;
    }
    let early_entry = state.latch(
        now,
        LatchInput {
            raw: early_entry(point, frame),
            stage: Stage::Early,
            confirmation: EARLY_ENTRY_CONFIRMATION_S,
            hold: RISK_HOLD_S,
        },
    );
    let support_score = f64::from(m.vision || cross.is_some());
    Ok(Estimate {
        point: point.clone(),
        continuity_id: state.continuity_id,
        d_path: projection.d_path,
        d_path_rate: long.rate,
        time_to_overlap_s: m.overlap_time,
        inward_progress: long.inward_progress,
        confidence: minimum(
            1.,
            maximum(
                0.,
                0.25 * minimum(m.history_s / 0.50, 1.)
                    + 0.25 * minimum(long.inward_progress / 0.50, 1.)
                    + 0.20 * long.consistency
                    + 0.15 * minimum(m.inward / 0.75, 1.)
                    + 0.15 * support_score,
            ),
        ),
        vision_supported: m.vision,
        cross_sensor_supported: cross.is_some(),
        current_path: m.exists
            && m.history_s >= 0.25
            && projection.d_path.abs() <= 1.
            && point.v_lead > 2.
            && point.d_rel > 0.8,
        confirmed_cutin: confirmed,
        control_eligible: control,
        predecel_risk: risk,
        early_entry,
        rear_pass: verdict.rear_pass,
        parallel_drift: verdict.parallel,
        passing_before_overlap: verdict.passing_before,
        entry_withdrawn: withdrawn,
        stationary_pair_alias: verdict.stationary_alias,
    })
}
