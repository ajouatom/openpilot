//! NOO auxiliary head → traffic light and stop line (`nooAux`, every model frame).
//!
//! A model exported with `noo_aux` (training PC `noo/export_noo.py` + `noo/train_noo_aux.py`)
//! appends 17 raw values to its outputs, all from the current frame's vision features and
//! the NOO input vector:
//!
//! | index | value |
//! |---|---|
//! | 0-4 | logits: light visible, red, green, yellow, left arrow |
//! | 5 | light box height / crop height (nearer = larger) |
//! | 6, 7 | stop line visible logit, distance / 50 m |
//! | 8, 9 | crosswalk visible logit, distance / 50 m |
//! | 10-16 | logits: left solid, left dashed, right solid, right dashed, left yellow, right yellow, blue |
//!
//! The light is the model's colour (light visible at least 0.5, red at least [`RED_MIN_PROB`],
//! green and yellow at least 0.5), held for [`LIGHT_HOLD_S`] over single dropped frames; the
//! left arrow is held the same way.  Then the route turn rules, only when the guided turn is
//! at this light's intersection ([`turn_here`]): with a left turn or U-turn a red with the
//! left arrow is green and a green without it is red (a straight green is not a left-turn
//! signal; an unprotected left is the driver's), with a right turn there is no light
//! (Korean right turns are the driver's).  The stop line needs [`STOP_CONFIRM`] consistent
//! sightings before it is used, is dead-reckoned with the car speed between sightings and
//! kept until [`LOST_AFTER_M`] of driving without one, so it survives the line passing under
//! the bonnet and a long stop.  Within [`NEAR_LINE_M`] a farther line cannot replace it before
//! the car has passed it.  plannerd's NOO stop (`noo_signal_stop.rs`, NooSignalStop)
//! reads this.
use crate::{noo, Error};
use openpilot_cereal::log_capnp::event;
use openpilot_modeld::prediction::NOO_AUX_LEN;

pub const NONE: u8 = 0;
pub const RED: u8 = 1;
pub const GREEN: u8 = 2;
pub const YELLOW: u8 = 3;
/// Red probability needed for a red (test set: precision 53 % at 0.5, 88 % at 0.9).
pub const RED_MIN_PROB: f32 = 0.9;
/// A colour or the left arrow survives this long without a confident frame.
pub const LIGHT_HOLD_S: f64 = 0.5;
/// Driving this far without seeing the stop line drops it.
pub const LOST_AFTER_M: f64 = 40.;
/// Model stop-line distances outside this range are not used (labels reach about 60 m).
pub const STOP_RANGE_M: [f64; 2] = [1., 80.];
/// A sighting this far from the track (or 25 %) starts a replacement candidate.
pub const STOP_TOLERANCE_M: f64 = 5.;
pub const STOP_GAIN: f64 = 0.3;
/// A tracked line this close is kept until the car passes it. It leaves the camera's view about
/// 9 m ahead and the model then reports the line across the junction (12-14 drive, 00000d1e
/// segment 1, red light: 8.6 m -> 26 m, the braking was released before the line). Braking hard
/// pitches the car and the line reads up to twice as far (00000d1d segment 11), hence 20 m.
pub const NEAR_LINE_M: f64 = 20.;
/// Consistent sightings, none more than [`LIGHT_HOLD_S`] apart, before a new line is used.
pub const STOP_CONFIRM: u32 = 3;
/// Turn guidance this close is read (left, right).
pub const TURN_RANGE_M: [i32; 2] = [150, 100];
/// Guidance older than this is forgotten.
pub const TURN_MAX_AGE_S: f64 = 2.;
/// The guided turn point is this far past the stop line when the turn is at its
/// intersection; with no stop line the turn must be this close.
pub const TURN_PAST_LINE_M: [f64; 2] = [-10., 50.];
pub const TURN_NO_LINE_M: f64 = 60.;
/// Lane line probabilities are smoothed with this time constant.
pub const LINE_TAU_S: f64 = 0.7;
/// A smoothed solid or yellow this sure blocks that side, released below the second.
pub const LINE_BLOCK: [f32; 2] = [0.6, 0.4];
/// A lane anchor (left yellow, right edge) has to last this long.
pub const LANE_ANCHOR_S: f64 = 1.;
/// No anchoring while a lane change runs and this long after it (the smoothed lines lag).
pub const LANE_ANCHOR_AFTER_CHANGE_S: f64 = 3.;

/// Smoothed line probability that holds a turn's desire (desire `noo_turn_lines`).
pub const TURN_LINE_PROB: f32 = 0.5;

/// Lines a turn must not cross yet: left = the yellow centre line, right = a solid
/// white or yellow edge (a slip lane's island, the edge before the junction).
pub fn turn_lines(p: &[f32; 7]) -> [bool; 2] {
    [p[4] >= TURN_LINE_PROB, p[2].max(p[5]) >= TURN_LINE_PROB]
}

pub const LINE_UNKNOWN: u8 = 0;
pub const LINE_DASHED: u8 = 1;
pub const LINE_SOLID: u8 = 2;
pub const LINE_YELLOW: u8 = 3;

fn sigmoid(x: f32) -> f32 {
    1. / (1. + (-x).exp())
}

/// The current guidance: -1 left turn or U-turn within 150 m, +1 right turn within 100 m,
/// else 0, with its distance.
pub fn turn(inputs: &noo::Inputs) -> (i8, f64) {
    let Some(g) = inputs.navi.as_ref().and_then(|n| n.current) else {
        return (0, f64::NAN);
    };
    let side = match noo::turn_class(g.turn_type) {
        1 | 5 if (0..=TURN_RANGE_M[0]).contains(&g.distance_m) => -1,
        2 if (0..=TURN_RANGE_M[1]).contains(&g.distance_m) => 1,
        _ => 0,
    };
    (side, f64::from(g.distance_m))
}

/// Whether a guided turn `turn_m` ahead is at the intersection of the stop line `stop_m`.
pub fn turn_here(turn_m: f64, stop_m: Option<f64>) -> bool {
    match stop_m {
        Some(s) => (TURN_PAST_LINE_M[0]..=TURN_PAST_LINE_M[1]).contains(&(turn_m - s)),
        None => turn_m <= TURN_NO_LINE_M,
    }
}

/// The light recognizer's result older than this (from its camera frames) is not used.
pub const VISION_MAX_AGE_S: f64 = 1.0;
/// xiaoge's message older than this is not read at all.
const VISION_MESSAGE_MAX_AGE_S: f64 = 1.5;

/// The NOO traffic light recognizer (xiaoge `light`, `NooLightVision`, md 12-15): while
/// fresh its colour replaces the head's light outputs, as the recordings were scored on
/// the training PC (noo/tl_small_score.py, rule R2, 1,216 segments).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Vision {
    /// -1 unsure (or a first red), 0 none, 1 red, 2 green, 3 yellow.
    pub state: i8,
    pub arrow: f32,
    pub age_s: f64,
}

impl Vision {
    /// Visible, red, green, yellow, left arrow in place of the head's.
    pub fn probs(&self) -> [f32; 5] {
        let s = self.state;
        let colour = |on: bool| {
            if on {
                0.97
            } else if s == -1 {
                0.3
            } else {
                0.02
            }
        };
        [
            if s != 0 { 0.97 } else { 0.03 },
            colour(s == 1),
            colour(s == 2),
            if s == 3 { 0.97 } else { 0.02 },
            self.arrow.clamp(0.001, 0.999),
        ]
    }

    fn usable(&self) -> bool {
        (-1..=3).contains(&self.state)
            && self.arrow.is_finite()
            && (0. ..=VISION_MAX_AGE_S).contains(&self.age_s)
    }
}

/// xiaoge's `light` item (`customReservedRawData0`) when its frames are fresh.
pub fn read_vision(state: &openpilot_messaging::state::State, now: f64) -> Option<Vision> {
    let topic = state.topic("customReservedRawData0").ok()?;
    if !topic.fresh(now, VISION_MESSAGE_MAX_AGE_S) {
        return None;
    }
    let since_receive = now - topic.receive_time;
    let event::CustomReservedRawData0(bytes) = topic.event().ok()?.which().ok()? else {
        return None;
    };
    let json: serde_json::Value = serde_json::from_slice(bytes.ok()?).ok()?;
    let light = json.get("light")?;
    if light.get("valid")?.as_bool() != Some(true) {
        return None;
    }
    let received = light.get("receivedMonoTimeNanos")?.as_u64()?;
    if received == 0 {
        return None;
    }
    let vision = Vision {
        state: i8::try_from(light.get("state")?.as_i64()?).ok()?,
        arrow: light.get("arrow")?.as_f64()? as f32,
        age_s: crate::bus::item_age(received, topic.log_mono_time, since_receive)?,
    };
    vision.usable().then_some(vision)
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Output {
    /// A finite observation from a valid model frame.
    pub valid: bool,
    /// After the hold and the turn rules.
    pub light: u8,
    /// This frame's model colour.
    pub model_light: u8,
    /// Visible, red, green, yellow, left arrow (the recognizer's when `light_source` 1).
    pub probs: [f32; 5],
    /// 0 the NOO head, 1 the light recognizer (`Vision`).
    pub light_source: u8,
    /// The recognizer's state when used, else 0, and its age (NaN when not used).
    pub vision_state: i8,
    pub vision_age_s: f64,
    pub stop_prob: f32,
    pub stop_model_m: f32,
    pub stop_m: Option<f64>,
    pub stop_age_s: f64,
    pub crosswalk_prob: f32,
    pub crosswalk_m: f32,
    /// The guided turn the rules used (0 when it is not at this intersection).
    pub turn: i8,
    /// Smoothed left solid, left dashed, right solid, right dashed, left yellow, right yellow, blue.
    pub line_probs: [f32; 7],
    /// LINE_* on the left, right.
    pub lines: [u8; 2],
    /// A solid or yellow line on the left, right (NooLaneLineGuard).
    pub line_block: [bool; 2],
    /// Estimated lane from the left, 1-based, 0 unknown, its source (0 none, 1 left yellow,
    /// 2 right edge, 3 counted lane change) and seconds since the last anchor.
    pub lane: i8,
    pub lane_source: u8,
    pub lane_age_s: f64,
    /// TMAP lane count and lane, 0 unknown.
    pub map_lanes: [i8; 2],
    /// Completed lane changes this drive, left negative.
    pub lane_changes: i16,
}

#[derive(Clone, Debug, Default)]
pub struct Filter {
    last_now: Option<f64>,
    stop_m: Option<f64>,
    seen_at: f64,
    since_seen_m: f64,
    /// A new line being confirmed: distance, sightings, last sighting time.
    candidate: Option<(f64, u32, f64)>,
    light: u8,
    light_at: f64,
    arrow_at: Option<f64>,
    turn: i8,
    turn_m: f64,
    turn_at: f64,
    line_probs: Option<[f32; 7]>,
    line_block: [bool; 2],
    /// Since when the left yellow / right edge anchor has held.
    anchor_since: [Option<f64>; 2],
    lane: i8,
    lane_source: u8,
    lane_at: f64,
    map_lanes: [i8; 2],
    lane_changes: i16,
    /// The lane change in progress (1 left, 2 right).
    changing: u8,
    /// When the last counted lane change finished.
    changed_at: Option<f64>,
    /// This frame's light recognizer result (`set_vision`).
    vision: Option<Vision>,
}

impl Filter {
    /// The light recognizer's result for the next `update` (`None` = the head's light).
    pub fn set_vision(&mut self, vision: Option<Vision>) {
        self.vision = vision.filter(Vision::usable);
    }

    pub fn set_turn(&mut self, (turn, distance_m): (i8, f64), now: f64) {
        self.turn = turn;
        self.turn_m = distance_m;
        self.turn_at = now;
    }

    /// TMAP's lane count and lane (`carrotNavi.laneCurrent`), 0 unknown.
    pub fn set_map_lanes(&mut self, count: i64, current: i64) {
        let c = |x: i64| i8::try_from(x.clamp(0, 20)).unwrap_or(0);
        self.map_lanes = [c(count), c(current)];
    }

    /// The desire helper's lane change state (`laneChangeState` 2 starting, 3 finishing)
    /// and direction (1 left, 2 right), every frame: a change that reaches finishing moves
    /// the estimated lane by one.
    pub fn lane_change(&mut self, state: u8, direction: u8) {
        match state {
            2 if matches!(direction, 1 | 2) => self.changing = direction,
            3 if self.changing != 0 && self.changing == direction => {
                let step: i8 = if self.changing == 1 { -1 } else { 1 };
                self.lane_changes = self.lane_changes.saturating_add(i16::from(step));
                if self.lane > 0 {
                    let top = if self.map_lanes[0] > 0 {
                        self.map_lanes[0]
                    } else {
                        i8::MAX
                    };
                    self.lane = self.lane.saturating_add(step).clamp(1, top);
                    self.lane_source = 3;
                }
                self.changing = 0;
                self.changed_at = self.last_now;
                self.anchor_since = [None; 2];
            }
            _ => self.changing = 0,
        }
    }

    fn lines(&mut self, aux: &[f32; NOO_AUX_LEN], dt: f64, now: f64) -> ([f32; 7], [u8; 2]) {
        let raw: [f32; 7] = std::array::from_fn(|i| sigmoid(aux[10 + i]));
        let k = (dt / LINE_TAU_S).clamp(0., 1.) as f32;
        let p = match self.line_probs {
            Some(old) => std::array::from_fn(|i| old[i] + k * (raw[i] - old[i])),
            None => raw,
        };
        self.line_probs = Some(p);
        let kind = |solid: f32, dashed: f32, yellow: f32| {
            if yellow >= LINE_BLOCK[0] {
                LINE_YELLOW
            } else if solid >= LINE_BLOCK[0] && solid > dashed {
                LINE_SOLID
            } else if dashed >= 0.5 {
                LINE_DASHED
            } else {
                LINE_UNKNOWN
            }
        };
        let lines = [kind(p[0], p[1], p[4]), kind(p[2], p[3], p[5])];
        for (side, (solid, yellow)) in [(p[0], p[4]), (p[2], p[5])].into_iter().enumerate() {
            let sure = solid.max(yellow);
            if sure >= LINE_BLOCK[0] && lines[side] != LINE_DASHED {
                self.line_block[side] = true;
            } else if sure < LINE_BLOCK[1] || lines[side] == LINE_DASHED {
                self.line_block[side] = false;
            }
        }
        // Lane anchors: a yellow line on the left is lane 1; a solid white right edge
        // (no yellow) with TMAP's count known is the last lane.
        let anchors = [
            lines[0] == LINE_YELLOW,
            lines[1] == LINE_SOLID && p[3] < 0.3 && p[5] < 0.4 && self.map_lanes[0] >= 2,
        ];
        let settling = self.changing != 0
            || self
                .changed_at
                .is_some_and(|t| now - t < LANE_ANCHOR_AFTER_CHANGE_S);
        for (i, on) in anchors.into_iter().enumerate() {
            if !on || settling {
                self.anchor_since[i] = None;
                continue;
            }
            let since = *self.anchor_since[i].get_or_insert(now);
            if now - since >= LANE_ANCHOR_S {
                self.lane = if i == 0 { 1 } else { self.map_lanes[0] };
                self.lane_source = i as u8 + 1;
                self.lane_at = now;
            }
        }
        if self.map_lanes[0] > 0 && self.lane > self.map_lanes[0] {
            self.lane = self.map_lanes[0];
        }
        (p, lines)
    }

    fn sighting(&mut self, seen: f64, now: f64) {
        let tolerance = |d: f64| STOP_TOLERANCE_M.max(0.25 * d.abs());
        if let Some(d) = self.stop_m {
            if (seen - d).abs() <= tolerance(d) {
                self.stop_m = Some(d + STOP_GAIN * (seen - d));
                self.candidate = None;
                self.seen_at = now;
                self.since_seen_m = 0.;
                return;
            }
            if (0. ..=NEAR_LINE_M).contains(&d) && seen > d {
                return;
            }
        }
        // A rejected sighting neither refreshes the tracked line nor proves
        // that unrelated outliers belong to one replacement line.
        let candidate = match self.candidate {
            Some((d, n, _)) if (seen - d).abs() <= tolerance(d) => {
                (d + STOP_GAIN * (seen - d), n + 1, now)
            }
            _ => (seen, 1, now),
        };
        if candidate.1 >= STOP_CONFIRM {
            self.candidate = None;
            self.stop_m = Some(candidate.0);
            self.seen_at = now;
            self.since_seen_m = 0.;
        } else {
            self.candidate = Some(candidate);
        }
    }

    pub fn update(&mut self, aux: &[f32; NOO_AUX_LEN], v_ego: f64, now: f64) -> Output {
        if !now.is_finite() || !v_ego.is_finite() || !aux.iter().all(|x| x.is_finite()) {
            // A bad logit must not become a colour or poison the line smoother.
            // Retain a previous lane block until there is another usable frame.
            return Output {
                line_block: self.line_block,
                line_probs: self.line_probs.unwrap_or_default(),
                ..Output::default()
            };
        }
        let new_frame = self.last_now != Some(now);
        let dt = self.last_now.map_or(0., |last| now - last);
        self.last_now = Some(now);
        let v = v_ego.max(0.);
        if !(0. ..=0.5).contains(&dt) {
            // A clock jump or a long gap (model restart): nothing carried over.
            self.stop_m = None;
            self.candidate = None;
            self.light = NONE;
            self.arrow_at = None;
            self.line_probs = None;
            self.line_block = [false; 2];
            self.anchor_since = [None; 2];
            self.changing = 0;
            if dt < 0. {
                self.changed_at = None;
                self.lane = 0;
                self.lane_source = 0;
            }
        }
        let step = v * dt.clamp(0., 0.2);
        if let Some(d) = self.stop_m.as_mut() {
            *d -= step;
        }
        if let Some(c) = self.candidate.as_mut() {
            c.0 -= step;
        }
        if self.candidate.is_some_and(|c| now - c.2 > LIGHT_HOLD_S) {
            self.candidate = None;
        }
        self.since_seen_m += step;
        self.turn_m -= step;

        let (line_probs, lines) = self.lines(aux, dt.clamp(0., 0.5), now);
        let head: [f32; 5] = std::array::from_fn(|i| sigmoid(aux[i]));
        let vision = self.vision;
        let probs = vision.map_or(head, |v| v.probs());
        let stop_prob = sigmoid(aux[6]);
        let stop_model_m = aux[7] * 50.;
        let seen = f64::from(stop_model_m);
        if new_frame
            && stop_prob >= 0.5
            && seen.is_finite()
            && (STOP_RANGE_M[0]..STOP_RANGE_M[1]).contains(&seen)
        {
            self.sighting(seen, now);
        }
        if self.stop_m.is_some_and(|d| d < -5.) || self.since_seen_m > LOST_AFTER_M {
            self.stop_m = None;
        }

        let model_light = if probs[0] < 0.5 {
            NONE
        } else {
            [
                (RED, probs[1], RED_MIN_PROB),
                (GREEN, probs[2], 0.5),
                (YELLOW, probs[3], 0.5),
            ]
            .into_iter()
            .filter(|c| c.1 >= c.2)
            .fold(
                (NONE, 0_f32),
                |best, c| if c.1 >= best.1 { (c.0, c.1) } else { best },
            )
            .0
        };
        if model_light != NONE {
            self.light = model_light;
            self.light_at = now;
        } else if now - self.light_at > LIGHT_HOLD_S {
            self.light = NONE;
        }
        if probs[4] >= 0.5 {
            self.arrow_at = Some(now);
        }
        let arrow = self.arrow_at.is_some_and(|t| now - t <= LIGHT_HOLD_S);
        let turn = if (0. ..=TURN_MAX_AGE_S).contains(&(now - self.turn_at))
            && turn_here(self.turn_m, self.stop_m)
        {
            self.turn
        } else {
            0
        };
        let light = match (turn, self.light) {
            (1, _) => NONE,
            (-1, RED) if arrow => GREEN,
            (-1, GREEN) if !arrow => RED,
            (_, light) => light,
        };
        Output {
            valid: true,
            light,
            model_light,
            probs,
            light_source: u8::from(vision.is_some()),
            vision_state: vision.map_or(0, |v| v.state),
            vision_age_s: vision.map_or(f64::NAN, |v| v.age_s),
            stop_prob,
            stop_model_m,
            stop_m: self.stop_m,
            stop_age_s: if self.stop_m.is_some() {
                now - self.seen_at
            } else {
                f64::NAN
            },
            crosswalk_prob: sigmoid(aux[8]),
            crosswalk_m: aux[9] * 50.,
            turn,
            line_probs,
            lines,
            line_block: self.line_block,
            lane: self.lane,
            lane_source: self.lane_source,
            lane_age_s: if self.lane > 0 {
                now - self.lane_at
            } else {
                f64::NAN
            },
            map_lanes: self.map_lanes,
            lane_changes: self.lane_changes,
        }
    }
}

/// CLOCK_BOOTTIME ns, the clock of plannerd's stop-line samples.
pub fn boot_ns() -> u64 {
    let now = rustix::time::clock_gettime(rustix::time::ClockId::Boottime);
    u64::try_from(now.tv_sec)
        .unwrap_or(0)
        .saturating_mul(1_000_000_000)
        .saturating_add(u64::try_from(now.tv_nsec).unwrap_or(0))
}

/// The `nooAux` event (cereal `Custom.NooAux`).
pub fn message(
    aux: &[f32; NOO_AUX_LEN],
    out: &Output,
    frame_id: u32,
    mono_ns: u64,
    sample_boot_ns: u64,
    policy: Option<(
        &[f32; openpilot_modeld::prediction::KR_LATERAL_LEN],
        &[f32; openpilot_modeld::navigation::NAVIGATION_LEN],
    )>,
) -> Result<Vec<u8>, Error> {
    let mut message = capnp::message::Builder::new_default();
    let mut event = message.init_root::<event::Builder>();
    event.set_valid(out.valid);
    event.set_log_mono_time(mono_ns);
    let mut m = event.init_noo_aux();
    m.set_version(0);
    m.set_frame_id(frame_id);
    let mut raw = m.reborrow().init_raw(NOO_AUX_LEN as u32);
    for (i, &x) in aux.iter().enumerate() {
        raw.set(i as u32, x);
    }
    if let Some((metrics, navigation)) = policy {
        let mut trace = m.reborrow().init_kr_lateral(metrics.len() as u32);
        for (i, &x) in metrics.iter().enumerate() {
            trace.set(i as u32, x);
        }
        let mut vector = m.reborrow().init_kr_navigation(navigation.len() as u32);
        for (i, &x) in navigation.iter().enumerate() {
            vector.set(i as u32, x);
        }
    }
    m.set_sample_boot_time(sample_boot_ns);
    m.set_light(out.light);
    m.set_model_light(out.model_light);
    m.set_light_prob(out.probs[0]);
    m.set_red_prob(out.probs[1]);
    m.set_green_prob(out.probs[2]);
    m.set_yellow_prob(out.probs[3]);
    m.set_left_arrow_prob(out.probs[4]);
    m.set_stop_line_prob(out.stop_prob);
    m.set_stop_line_model(out.stop_model_m);
    m.set_stop_line_distance(out.stop_m.map_or(f32::NAN, |d| d as f32));
    m.set_stop_line_age(out.stop_age_s as f32);
    m.set_crosswalk_prob(out.crosswalk_prob);
    m.set_crosswalk_distance(out.crosswalk_m);
    m.set_turn(out.turn);
    m.set_left_line(out.lines[0]);
    m.set_right_line(out.lines[1]);
    m.set_left_block(out.line_block[0]);
    m.set_right_block(out.line_block[1]);
    let mut lp = m.reborrow().init_line_probs(7);
    for (i, &x) in out.line_probs.iter().enumerate() {
        lp.set(i as u32, x);
    }
    m.set_lane_index(out.lane);
    m.set_lane_index_source(out.lane_source);
    m.set_lane_index_age(out.lane_age_s as f32);
    m.set_map_lane_count(out.map_lanes[0]);
    m.set_map_lane(out.map_lanes[1]);
    m.set_lane_changes(out.lane_changes);
    m.set_light_source(out.light_source);
    m.set_vision_light(out.vision_state);
    m.set_vision_age(out.vision_age_s as f32);
    Ok(capnp::serialize::write_message_to_words(&message))
}

#[cfg(test)]
mod tests {
    use super::*;

    const ON: f32 = 4.;
    const OFF: f32 = -4.;

    fn aux(light: u8, arrow: bool, stop_m: Option<f32>) -> [f32; NOO_AUX_LEN] {
        let mut a = [OFF; NOO_AUX_LEN];
        if light != NONE {
            a[0] = ON;
            a[usize::from(light)] = ON;
        }
        if arrow {
            a[4] = ON;
        }
        a[5] = 0.;
        if let Some(d) = stop_m {
            a[6] = ON;
            a[7] = d / 50.;
        } else {
            a[7] = 0.;
        }
        a[9] = 0.;
        a
    }

    /// Three sightings at `d` (moving `v` m/s, 50 ms apart) from time `t`; returns the time.
    fn confirm(f: &mut Filter, light: u8, d: f32, v: f64, mut t: f64) -> (Output, f64) {
        let mut out = Output::default();
        for k in 0..3 {
            out = f.update(
                &aux(light, false, Some(d - (v * 0.05) as f32 * k as f32)),
                v,
                t,
            );
            t += 0.05;
        }
        (out, t - 0.05)
    }

    #[test]
    fn red_with_a_stop_line_is_tracked_and_dead_reckoned_under_the_bonnet() {
        let mut f = Filter::default();
        let (mut out, mut t) = confirm(&mut f, RED, 41., 10., 0.);
        assert_eq!(out.light, RED);
        assert!((out.stop_m.unwrap() - 40.).abs() < 0.1, "{:?}", out.stop_m);
        // 0.5 m per frame closer, a noisy sighting is pulled in by STOP_GAIN.
        let before = out.stop_m.unwrap();
        t += 0.05;
        out = f.update(&aux(RED, false, Some((before - 0.5 + 2.) as f32)), 10., t);
        assert!((out.stop_m.unwrap() - (before - 0.5 + 0.3 * 2.)).abs() < 1e-3);
        // The line disappears: dead reckoning only.
        let before = out.stop_m.unwrap();
        for _ in 0..20 {
            t += 0.05;
            out = f.update(&aux(RED, false, None), 10., t);
        }
        assert!((out.stop_m.unwrap() - (before - 10.)).abs() < 1e-6);
        // Stopped for a long red: kept.
        for _ in 0..1200 {
            t += 0.05;
            out = f.update(&aux(RED, false, None), 0., t);
        }
        assert!(out.stop_m.is_some());
        assert_eq!(out.light, RED);
    }

    #[test]
    fn a_new_stop_line_needs_three_consistent_sightings() {
        let mut f = Filter::default();
        // One frame then nothing: never used.
        assert_eq!(f.update(&aux(RED, false, Some(30.)), 10., 0.).stop_m, None);
        for k in 1..20 {
            assert_eq!(
                f.update(&aux(RED, false, None), 10., 0.05 * f64::from(k))
                    .stop_m,
                None
            );
        }
        // Two then a far one: the far one starts again.
        let mut t = 2.;
        f.update(&aux(NONE, false, Some(30.)), 0., t);
        t += 0.05;
        f.update(&aux(NONE, false, Some(30.)), 0., t);
        t += 0.05;
        assert_eq!(f.update(&aux(NONE, false, Some(60.)), 0., t).stop_m, None);
        t += 0.05;
        assert_eq!(f.update(&aux(NONE, false, Some(30.)), 0., t).stop_m, None);
        // Sightings too far apart in time do not add up.
        let mut f = Filter::default();
        for k in 0..5 {
            assert_eq!(
                f.update(&aux(NONE, false, Some(30.)), 0., 0.6 * f64::from(k))
                    .stop_m,
                None
            );
            f.update(&aux(NONE, false, None), 0., 0.6 * f64::from(k) + 0.3);
        }
    }

    #[test]
    fn the_stop_line_is_lost_after_driving_without_it() {
        let mut f = Filter::default();
        let (_, mut t) = confirm(&mut f, NONE, 70., 10., 0.);
        let mut out = Output::default();
        for _ in 0..81 {
            t += 0.05;
            out = f.update(&aux(NONE, false, None), 10., t);
        }
        assert_eq!(out.stop_m, None);
    }

    #[test]
    fn outliers_need_three_in_a_row_to_restart_the_line() {
        let mut f = Filter::default();
        let (_, mut t) = confirm(&mut f, NONE, 30., 0., 0.);
        for k in 0..3 {
            t += 0.05;
            let out = f.update(&aux(NONE, false, Some(60.)), 0., t);
            let want = if k < 2 { 30. } else { 60. };
            assert!(
                (out.stop_m.unwrap() - want).abs() < 1e-3,
                "{k} {:?}",
                out.stop_m
            );
        }
    }

    #[test]
    fn a_near_line_is_kept_until_the_car_has_passed_it() {
        let mut f = Filter::default();
        let (mut out, mut t) = confirm(&mut f, RED, 16., 4., 0.);
        // The near line goes under the bonnet, the one across the junction is seen instead.
        for _ in 0..60 {
            let before = out.stop_m.unwrap();
            t += 0.05;
            out = f.update(&aux(RED, false, Some(35.)), 4., t);
            assert!((out.stop_m.unwrap() - (before - 0.2)).abs() < 1e-6);
        }
        // Standing in front of it on a long red: still the near line.
        let before = out.stop_m.unwrap();
        assert!((0. ..5.).contains(&before), "{before}");
        for _ in 0..1200 {
            t += 0.05;
            out = f.update(&aux(RED, false, Some(32.)), 0., t);
        }
        assert!((out.stop_m.unwrap() - before).abs() < 1e-6);
        // Driven over it: the next line is taken after its three sightings.
        for _ in 0..30 {
            t += 0.05;
            out = f.update(&aux(GREEN, false, Some(32.)), 4., t);
        }
        assert!((out.stop_m.unwrap() - 32.).abs() < 1., "{:?}", out.stop_m);
    }

    #[test]
    fn a_nearer_line_still_replaces_a_near_one() {
        let mut f = Filter::default();
        let (_, t) = confirm(&mut f, RED, 18., 0., 0.);
        let (out, _) = confirm(&mut f, RED, 9., 0., t + 0.05);
        assert!((out.stop_m.unwrap() - 9.).abs() < 1e-3, "{:?}", out.stop_m);
    }

    #[test]
    fn unrelated_outliers_do_not_move_or_refresh_the_tracked_line() {
        let mut f = Filter::default();
        let (_, t) = confirm(&mut f, RED, 30., 0., 0.);
        for (index, distance) in [60., 10., 70., 30.].into_iter().enumerate() {
            let age = (index + 1) as f64 * 0.05;
            let out = f.update(&aux(RED, false, Some(distance)), 0., t + age);
            assert!((out.stop_m.unwrap() - 30.).abs() < 1e-3);
            let expected = if index == 3 { 0. } else { age };
            assert!((out.stop_age_s - expected).abs() < 1e-6);
        }
        let out = f.update(&aux(RED, false, Some(60.)), 0., t + 0.25);
        assert!((out.stop_m.unwrap() - 30.).abs() < 1e-3);
    }

    #[test]
    fn a_dropped_frame_keeps_the_colour_for_half_a_second() {
        let mut f = Filter::default();
        f.update(&aux(RED, false, None), 5., 0.);
        assert_eq!(f.update(&aux(NONE, false, None), 5., 0.3).light, RED);
        assert_eq!(f.update(&aux(NONE, false, None), 5., 0.6).light, NONE);
    }

    #[test]
    fn a_weak_red_is_no_light() {
        let mut f = Filter::default();
        let mut a = aux(RED, false, None);
        a[1] = 1.5; // 0.82
        assert_eq!(f.update(&a, 5., 0.).model_light, NONE);
        a[1] = 2.5; // 0.92
        assert_eq!(f.update(&a, 5., 0.05).model_light, RED);
        // A weak green still counts.
        let mut g = aux(GREEN, false, None);
        g[2] = 0.5;
        assert_eq!(f.update(&g, 5., 0.1).model_light, GREEN);
    }

    #[test]
    fn route_turns_change_the_light_at_their_intersection() {
        let mut f = Filter::default();
        // Left turn 40 m ahead, no stop line: this intersection.
        f.set_turn((-1, 40.), 0.);
        assert_eq!(f.update(&aux(RED, true, None), 5., 0.05).light, GREEN);
        // The arrow drops out for a frame: still green.
        assert_eq!(f.update(&aux(RED, false, None), 5., 0.1).light, GREEN);
        assert_eq!(f.update(&aux(RED, false, None), 5., 0.7).light, RED);
        // A straight green without the arrow is a stop for the left turn.
        let out = f.update(&aux(GREEN, false, None), 5., 0.75);
        assert_eq!((out.light, out.model_light, out.turn), (RED, GREEN, -1));
        assert_eq!(f.update(&aux(GREEN, true, None), 5., 0.8).light, GREEN);
        // Right turn here: the driver's.
        f.set_turn((1, 30.), 0.85);
        let out = f.update(&aux(RED, false, None), 5., 0.9);
        assert_eq!((out.light, out.model_light), (NONE, RED));
        // Stale guidance is ignored.
        assert_eq!(f.update(&aux(RED, false, None), 5., 3.).light, RED);
    }

    #[test]
    fn a_turn_past_the_next_intersection_does_not_change_its_light() {
        let mut f = Filter::default();
        // Stop line 20 m, right turn 95 m: the turn is at a later intersection.
        let (_, t) = confirm(&mut f, RED, 20., 0., 0.);
        f.set_turn((1, 95.), t);
        let out = f.update(&aux(RED, false, Some(20.)), 0., t + 0.05);
        assert_eq!((out.light, out.turn), (RED, 0));
        f.set_turn((-1, 95.), t + 0.05);
        assert_eq!(
            f.update(&aux(GREEN, false, Some(20.)), 0., t + 0.1).light,
            GREEN
        );
        // The same turn 35 m past the line: this one.
        f.set_turn((-1, 55.), t + 0.1);
        assert_eq!(
            f.update(&aux(GREEN, false, Some(20.)), 0., t + 0.15).light,
            RED
        );
        // No stop line and the turn 100 m away: not this one.
        let mut f = Filter::default();
        f.set_turn((1, 100.), 0.);
        assert_eq!(f.update(&aux(RED, false, None), 5., 0.05).light, RED);
    }

    /// `aux(NONE, ..)` with the lane line logits at `on` set high (10 + index).
    fn lines(on: &[usize]) -> [f32; NOO_AUX_LEN] {
        let mut a = aux(NONE, false, None);
        for &i in on {
            a[10 + i] = ON;
        }
        a
    }

    /// `n` frames 50 ms apart from `t`; returns the last output and time.
    fn hold(f: &mut Filter, a: &[f32; NOO_AUX_LEN], n: usize, mut t: f64) -> (Output, f64) {
        let mut out = Output::default();
        for _ in 0..n {
            t += 0.05;
            out = f.update(a, 15., t);
        }
        (out, t)
    }

    #[test]
    fn a_solid_line_blocks_its_side_after_smoothing_and_a_dashed_one_releases() {
        let mut f = Filter::default();
        // Left solid, right dashed.
        let (out, t) = hold(&mut f, &lines(&[0, 3]), 40, 0.);
        assert_eq!(out.lines, [LINE_SOLID, LINE_DASHED]);
        assert_eq!(out.line_block, [true, false]);
        // One dashed frame does not release (0.7 s smoothing).
        let (out, t) = hold(&mut f, &lines(&[1, 3]), 1, t);
        assert!(out.line_block[0]);
        let (out, _) = hold(&mut f, &lines(&[1, 3]), 40, t);
        assert_eq!(out.lines[0], LINE_DASHED);
        assert!(!out.line_block[0]);
        // Yellow blocks too.
        let mut f = Filter::default();
        let (out, _) = hold(&mut f, &lines(&[0, 4]), 40, 0.);
        assert_eq!((out.lines[0], out.line_block[0]), (LINE_YELLOW, true));
    }

    #[test]
    fn the_lane_is_anchored_by_the_lines_and_moved_by_lane_changes() {
        let mut f = Filter::default();
        f.set_map_lanes(3, 0);
        // Unknown until an anchor holds for a second.
        let (out, t) = hold(&mut f, &lines(&[1, 3]), 40, 0.);
        assert_eq!(out.lane, 0);
        let (out, t) = hold(&mut f, &lines(&[0, 4, 3]), 15, t);
        assert_eq!(out.lane, 0, "yellow on the left, not yet a second");
        let (out, t) = hold(&mut f, &lines(&[0, 4, 3]), 30, t);
        assert_eq!((out.lane, out.lane_source), (1, 1));
        // A lane change to the right: lane 2.
        f.lane_change(1, 2);
        f.lane_change(2, 2);
        f.lane_change(3, 2);
        f.lane_change(3, 2);
        let (out, t) = hold(&mut f, &lines(&[1, 3]), 40, t);
        assert_eq!((out.lane, out.lane_source, out.lane_changes), (2, 3, 1));
        // A started change that is cancelled does not count.
        f.lane_change(2, 1);
        f.lane_change(0, 0);
        let (out, t) = hold(&mut f, &lines(&[1, 3]), 1, t);
        assert_eq!((out.lane, out.lane_changes), (2, 1));
        // Right edge (solid white, no dashed) with TMAP's 3 lanes: lane 3.
        let (out, _) = hold(&mut f, &lines(&[1, 2]), 60, t);
        assert_eq!((out.lane, out.lane_source), (3, 2));
        // Without TMAP's count the right edge says nothing.
        let mut f = Filter::default();
        let (out, _) = hold(&mut f, &lines(&[1, 2]), 60, 0.);
        assert_eq!(out.lane, 0);
    }

    #[test]
    fn duplicate_sightings_and_future_guidance_do_not_advance_the_filter() {
        let mut f = Filter::default();
        f.set_turn((1, 30.), 2.);
        let frame = aux(RED, false, Some(30.));
        for _ in 0..3 {
            let out = f.update(&frame, 0., 1.);
            assert_eq!(out.light, RED);
            assert!(out.stop_m.is_none());
        }
        assert!(f.update(&frame, 0., 1.05).stop_m.is_none());
        assert!(f.update(&frame, 0., 1.10).stop_m.is_some());
    }

    #[test]
    fn finishing_after_a_direction_change_or_gap_does_not_move_the_lane() {
        let mut f = Filter {
            lane: 2,
            ..Filter::default()
        };
        let frame = aux(NONE, false, None);
        f.update(&frame, 0., 1.);
        f.lane_change(2, 1);
        f.lane_change(3, 2);
        f.lane_change(3, 1);
        assert_eq!((f.lane, f.lane_changes), (2, 0));
        f.lane_change(2, 2);
        f.update(&frame, 0., 2.);
        f.lane_change(3, 2);
        assert_eq!((f.lane, f.lane_changes), (2, 0));
        let out = f.update(&frame, 0., 0.5);
        assert_eq!((out.lane, out.lane_source), (0, 0));
    }

    #[test]
    fn lane_count_saturates_when_the_map_has_no_upper_bound() {
        let mut f = Filter {
            lane: i8::MAX,
            ..Filter::default()
        };
        f.lane_change(2, 2);
        f.lane_change(3, 2);
        assert_eq!(f.lane, i8::MAX);
        assert_eq!(f.lane_changes, 1);
    }

    #[test]
    fn turn_reads_the_current_guidance_class_and_distance() {
        let at = |turn_type, distance_m| noo::Inputs {
            navi: Some(noo::Navi {
                current: Some(noo::Guidance {
                    turn_type,
                    distance_m,
                }),
                ..Default::default()
            }),
            recog: None,
        };
        assert_eq!(turn(&at(12, 120)), (-1, 120.));
        assert_eq!(turn(&at(14, 50)).0, -1);
        assert_eq!(turn(&at(12, 200)).0, 0);
        assert_eq!(turn(&at(13, 80)), (1, 80.));
        assert_eq!(turn(&at(13, 120)).0, 0);
        assert_eq!(turn(&noo::Inputs::default()).0, 0);
    }

    #[test]
    fn invalid_logits_are_not_published_as_valid_or_folded_into_lane_history() {
        let mut f = Filter::default();
        let (before, t) = hold(&mut f, &lines(&[0]), 20, 0.);
        let mut bad = aux(GREEN, false, None);
        bad[0] = f32::NAN;
        bad[10] = f32::INFINITY;
        let out = f.update(&bad, 5., t + 0.05);
        assert!(!out.valid);
        assert_eq!(out.light, NONE);
        assert_eq!(out.line_block, before.line_block);
        let bytes = message(&bad, &out, 8, 12, 14, None).unwrap();
        let reader =
            capnp::serialize::read_message(&mut bytes.as_slice(), Default::default()).unwrap();
        assert!(!reader.get_root::<event::Reader>().unwrap().get_valid());
        let recovered = f.update(&lines(&[0]), 5., t + 0.1);
        assert!(recovered.valid && recovered.line_block[0]);
        assert!(recovered.line_probs.iter().all(|p| p.is_finite()));
    }

    #[test]
    fn the_message_carries_the_raw_values_and_a_nan_line() {
        let a = aux(GREEN, false, None);
        let mut f = Filter::default();
        let out = f.update(&a, 3., 1.);
        let bytes = message(&a, &out, 7, 11, 13, Some((&[0.25; 10], &[-1.; 47]))).unwrap();
        let reader =
            capnp::serialize::read_message(&mut bytes.as_slice(), Default::default()).unwrap();
        let e = reader.get_root::<event::Reader>().unwrap();
        assert!(e.get_valid());
        let Ok(event::Which::NooAux(Ok(m))) = e.which() else {
            panic!("not nooAux");
        };
        assert_eq!(
            (m.get_frame_id(), m.get_sample_boot_time(), m.get_light()),
            (7, 13, GREEN)
        );
        assert_eq!(m.get_raw().unwrap().len(), NOO_AUX_LEN as u32);
        assert_eq!(m.get_kr_lateral().unwrap().get(1), 0.25);
        assert_eq!(m.get_kr_navigation().unwrap().get(46), -1.);
        assert!(m.get_stop_line_distance().is_nan());
    }

    #[test]
    fn a_fresh_recognizer_light_replaces_the_heads() {
        let mut f = Filter::default();
        // The head sees green, the recognizer red.
        f.set_vision(Some(Vision {
            state: 1,
            arrow: 0.1,
            age_s: 0.3,
        }));
        let out = f.update(&aux(GREEN, false, None), 10., 0.);
        assert_eq!(out.light_source, 1);
        assert_eq!(out.model_light, RED);
        assert_eq!(out.light, RED);
        assert_eq!(out.vision_state, 1);
        // Older than VISION_MAX_AGE_S: the head again.
        f.set_vision(Some(Vision {
            state: 1,
            arrow: 0.1,
            age_s: 1.2,
        }));
        let out = f.update(&aux(GREEN, false, None), 10., 0.05);
        assert_eq!(out.light_source, 0);
        assert_eq!(out.model_light, GREEN);
        assert!(out.vision_age_s.is_nan());
    }

    #[test]
    fn an_unsure_recognizer_light_is_no_colour_and_its_arrow_counts() {
        let mut f = Filter::default();
        f.set_vision(Some(Vision {
            state: -1,
            arrow: 0.8,
            age_s: 0.2,
        }));
        let out = f.update(&aux(RED, false, None), 10., 0.);
        assert_eq!(out.model_light, NONE);
        assert_eq!(out.probs[1], 0.3);
        assert_eq!(out.probs[2], 0.3);
        assert!(out.probs[4] > 0.5);
        f.set_vision(None);
        let out = f.update(&aux(RED, false, None), 10., 0.05);
        assert_eq!((out.light_source, out.model_light), (0, RED));
    }
}
