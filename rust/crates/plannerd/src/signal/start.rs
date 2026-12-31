use super::transport::SERVICE_MAX_AGE;
use serde::{Deserialize, Serialize};
use serde_json::Value;

const OBSERVATION_MAX_AGE: f64 = 0.65;

#[derive(Clone, Debug, Deserialize)]
struct Track {
    #[serde(rename = "box")]
    bounds: [f64; 4],
    raw: String,
    id: Option<i64>,
    #[serde(default)]
    seen_red: bool,
    /// The left arrow is lit beside this red.
    #[serde(default)]
    arrow: bool,
}
/// A lamp the standing car has in view, and for how long.
#[derive(Clone, Debug)]
struct Lamp {
    bounds: [f64; 4],
    lit: f64,
    last: f64,
    count: u64,
    /// An arrow: a red was read beside one in these pictures, not only followed by its image.
    red: bool,
}
#[derive(Clone, Debug)]
struct Anchor {
    bounds: [f64; 4],
    id: Option<i64>,
    red: bool,
    pending: String,
    count: u64,
    since: f64,
}
#[derive(Debug, Default, Serialize)]
pub struct Decision {
    pub hold: bool,
    pub warn: bool,
    pub released: bool,
    pub reason: String,
    pub green_confirmed: bool,
    /// The left arrow beside the red is lit and this car stands in its lane.
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub left_arrow: bool,
    /// `left_arrow` came on with this decision.
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub arrow_began: bool,
    /// A single driver request is not evidence that the light turned green.
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub driver_start: bool,
}
#[derive(Debug)]
pub struct Guard {
    hold: bool,
    warned: bool,
    session: Option<String>,
    bounds: Option<[f64; 4]>,
    frame: i64,
    timestamp: f64,
    pending: String,
    since: f64,
    count: u64,
    anchors: Vec<Anchor>,
    track_id: Option<i64>,
    release_authorized: bool,
    green_evidence: bool,
    last_now: f64,
    cooldown: f64,
    last_override: Option<f64>,
    unrecognized_since: Option<f64>,
    /// Since when the car has been standing, and since when with a left turn in the model.
    still_since: Option<f64>,
    left_since: Option<f64>,
    /// The model expected a left turn during this stop.
    left_turn: bool,
    /// Standing with no car ahead: a green now is not for this lane.
    waiting: bool,
    /// Greens it waited through.
    greens: Vec<Lamp>,
    arrow: Option<Lamp>,
    /// The model has wanted to go since the arrow is lit; its wish comes and goes.
    arrow_wish: bool,
    arrow_ours: bool,
    /// The reds in the last road picture.
    reds: Vec<[f64; 4]>,
    /// The same rules on the wide camera's picture.
    wide: Option<Box<Guard>>,
}
/// A lamp may be missed in between: a red tracked by its image alone has no arrow.
const LAMP_GAP: f64 = 0.5;
/// A stopped-car veto owns only the stop/creep phase, up to 5 km/h.
pub fn departed_signal_stop(speed: f64) -> bool {
    speed.is_finite() && speed.abs() > 5. / 3.6
}

impl Default for Guard {
    fn default() -> Self {
        Self {
            hold: false,
            warned: false,
            session: None,
            bounds: None,
            frame: -1,
            timestamp: f64::NEG_INFINITY,
            pending: String::new(),
            since: 0.,
            count: 0,
            anchors: Vec::new(),
            track_id: None,
            release_authorized: false,
            green_evidence: false,
            last_now: f64::NEG_INFINITY,
            cooldown: f64::NEG_INFINITY,
            last_override: None,
            unrecognized_since: None,
            still_since: None,
            left_since: None,
            left_turn: false,
            waiting: false,
            greens: Vec::new(),
            arrow: None,
            arrow_wish: false,
            arrow_ours: false,
            reds: Vec::new(),
            wide: None,
        }
    }
}
fn valid_box(b: [f64; 4]) -> bool {
    b.iter().all(|v| v.is_finite())
        && 0. <= b[0]
        && b[0] < b[2]
        && b[2] <= 1344.
        && 0. <= b[1]
        && b[1] < b[3]
        && b[3] <= 760.
}
fn front(b: [f64; 4]) -> bool {
    valid_box(b)
        && (0.3..=0.75).contains(&((b[0] + b[2]) / 2688.))
        && (0.08..=0.55).contains(&((b[1] + b[3]) / 1520.))
}
fn intersection(a: [f64; 4], b: [f64; 4]) -> f64 {
    (a[2].min(b[2]) - a[0].max(b[0])).max(0.) * (a[3].min(b[3]) - a[1].max(b[1])).max(0.)
}
fn matches(a: [f64; 4], b: [f64; 4]) -> bool {
    let i = intersection(a, b);
    i / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i) >= 0.6
}
/// The same signal head, whichever of its lamps is lit: a box covers the head.
fn same_head(a: [f64; 4], b: [f64; 4]) -> bool {
    let near = |i: usize| {
        let size = (a[i + 2] - a[i]).max(b[i + 2] - b[i]);
        ((a[i] + a[i + 2] - b[i] - b[i + 2]) / 2.).abs() <= 0.6 * size
    };
    near(0) && near(1)
}
impl Lamp {
    fn see(&mut self, bounds: [f64; 4], ts: f64) {
        let gap = ts - self.last;
        if gap > LAMP_GAP {
            self.lit = 0.;
            self.count = 0;
            self.red = false;
        } else {
            self.lit += gap;
        }
        self.bounds = bounds;
        self.last = ts;
        self.count += 1;
    }
    fn new(bounds: [f64; 4], ts: f64) -> Self {
        Self {
            bounds,
            lit: 0.,
            last: ts,
            count: 1,
            red: false,
        }
    }
}
fn anchor_matches(b: [f64; 4], id: Option<i64>, t: &Track) -> bool {
    if matches(b, t.bounds) {
        return true;
    }
    if id.is_none() || id != t.id || !t.seen_red {
        return false;
    }
    let o = t.bounds;
    let (w, h, ow, oh) = (b[2] - b[0], b[3] - b[1], o[2] - o[0], o[3] - o[1]);
    let i = intersection(b, o);
    (0.5..=2.).contains(&(ow * oh / (w * h)))
        && i / (w * h + ow * oh - i) >= 0.4
        && ((b[0] + b[2] - o[0] - o[2]) / 2.).abs() <= 0.25 * w
        && ((b[1] + b[3] - o[1] - o[3]) / 2.).abs() <= 0.25 * h
}
fn is_green(evidence: &str) -> bool {
    ["green", "green_group", "green_transition", "green_wide"].contains(&evidence)
}
/// A box of the wide camera's picture in the road camera's, which is 2.7 times as large.
fn in_road(b: [f64; 4]) -> [f64; 4] {
    let place = |v: f64, centre: f64| centre + (v - centre) * 1141.5 / 425.25;
    [
        place(b[0], 672.),
        place(b[1], 380.),
        place(b[2], 672.),
        place(b[3], 380.),
    ]
}
fn separate(red: [f64; 4], a: [f64; 4], b: [f64; 4]) -> bool {
    red[2] - red[0] <= 0.7 * (a[2] - a[0]).min(b[2] - b[0])
        && red[3] - red[1] <= 0.7 * (a[3] - a[1]).min(b[3] - b[1])
        && red[1] >= a[3].max(b[3]) + 2. * (a[3] - a[1]).max(b[3] - b[1])
}
impl Guard {
    pub(crate) fn holding(&self) -> bool {
        self.hold
    }
    /// The lead-follow exception did not emit a refusal; retain red memory so
    /// a disappearing lead can restore the veto and its one-shot warning.
    pub(crate) fn clear_unemitted_warning(&mut self) {
        self.warned = false;
    }
    fn reset(&mut self) {
        let (last_now, cooldown) = (self.last_now, self.cooldown);
        *self = Self::default();
        self.last_now = last_now;
        self.cooldown = cooldown;
    }
    fn reset_votes(&mut self) {
        self.green_evidence = false;
        self.pending.clear();
        self.count = 0;
        for a in &mut self.anchors {
            a.pending.clear();
            a.count = 0;
        }
        if let Some(wide) = &mut self.wide {
            wide.reset_votes();
        }
    }
    fn note_lamps(&mut self, tracks: &[Track], ts: f64) {
        if let Some(t) = tracks.iter().find(|t| t.arrow) {
            match &mut self.arrow {
                Some(lamp) => lamp.see(t.bounds, ts),
                None => self.arrow = Some(Lamp::new(t.bounds, ts)),
            }
            // The heads over one stop line show the same: either may be read.
            if let Some(lamp) = &mut self.arrow {
                lamp.red |= tracks.iter().any(|t| t.arrow && t.raw == "red");
            }
        } else if self.arrow.as_ref().is_some_and(|a| ts - a.last > LAMP_GAP) {
            self.arrow = None;
        }
        if !self.waiting {
            return;
        }
        for t in tracks.iter().filter(|t| t.raw == "green") {
            // Once waited through, a green stays so for this stop.
            let known = self
                .greens
                .iter()
                .position(|g| same_head(g.bounds, t.bounds));
            match known {
                Some(i) if self.greens[i].lit < 2. => self.greens[i].see(t.bounds, ts),
                None if self.greens.len() < 8 => self.greens.push(Lamp::new(t.bounds, ts)),
                _ => {}
            }
        }
    }
    /// An observer that stopped leaves its last picture as it was.
    fn fresh(&self, now: f64) -> bool {
        (0. ..=OBSERVATION_MAX_AGE).contains(&(now - self.timestamp))
    }
    /// The left arrow has been lit for 0.7 s, as long as a green needs, beside a lamp read
    /// as red meanwhile (letters running over an LED sign are not), and this car
    /// is there to turn left, which no turn signal has to say: it stood through a
    /// green of the same head, or the driving model, which sees the lane, expects a left
    /// turn or wants to go. In other lanes the model did neither while such arrows were
    /// lit (14 stops, 12-14..12-23).
    fn left_arrow(&mut self, now: f64, model_green: bool, left_lane: bool) -> bool {
        let fresh = self.fresh(now);
        self.arrow = self
            .arrow
            .take()
            .filter(|a| fresh && self.timestamp - a.last <= LAMP_GAP);
        self.arrow_wish = self.arrow.is_some() && (self.arrow_wish || model_green);
        self.arrow.as_ref().is_some_and(|a| {
            a.red
                && a.count >= 4
                && a.lit >= 0.7 - 1e-9
                && (self.arrow_ours
                    || self.arrow_wish
                    || left_lane
                    || self
                        .greens
                        .iter()
                        .any(|g| g.lit >= 2. && same_head(g.bounds, a.bounds)))
        })
    }
    fn group(&mut self, tracks: &[Track], ts: f64, gap: f64) -> Option<&'static str> {
        let reds: Vec<_> = tracks.iter().filter(|t| t.raw == "red").collect();
        for t in &reds {
            if self.anchors.len() < 8
                && !self
                    .anchors
                    .iter()
                    .any(|a| anchor_matches(a.bounds, a.id, t))
            {
                self.anchors.push(Anchor {
                    bounds: t.bounds,
                    id: t.id,
                    red: false,
                    pending: String::new(),
                    count: 0,
                    since: ts,
                });
            }
        }
        let mut greens = Vec::new();
        for a in &mut self.anchors {
            let candidates: Vec<_> = tracks
                .iter()
                .filter(|t| anchor_matches(a.bounds, a.id, t))
                .collect();
            let mut color = if candidates.len() == 1 {
                candidates[0].raw.as_str()
            } else {
                "unknown"
            };
            if color == "green"
                && (!a.red || reds.iter().any(|t| !separate(t.bounds, a.bounds, a.bounds)))
            {
                color = "unknown";
            }
            if !["red", "green"].contains(&color) || color != a.pending || gap > 0.7 {
                a.pending = color.into();
                a.since = ts;
                a.count = 1;
            } else {
                a.count += 1;
            }
            if color == "red" {
                a.bounds = candidates[0].bounds;
                a.id = candidates[0].id;
                if a.count >= 2 && ts - a.since >= 0.15 - 1e-9 {
                    a.red = true;
                }
            } else if color == "green" && a.count >= 3 && ts - a.since >= 0.7 - 1e-9 {
                greens.push(a.bounds);
            }
        }
        if reds.is_empty()
            && greens
                .iter()
                .any(|b| (0.45..=0.55).contains(&((b[0] + b[2]) / 2688.)))
        {
            return Some("green_transition");
        }
        for (i, a) in greens.iter().enumerate() {
            for b in &greens[i + 1..] {
                let (aw, bw) = (a[2] - a[0], b[2] - b[0]);
                if a[2].min(b[2]) <= a[0].max(b[0])
                    && aw.max(bw) <= 2. * aw.min(bw)
                    && ((a[1] + a[3] - b[1] - b[3]) / 2.).abs() <= (a[3] - a[1]).max(b[3] - b[1])
                    && reds.iter().all(|t| separate(t.bounds, *a, *b))
                {
                    return Some("green_group");
                }
            }
        }
        None
    }
    /// The lamps over the first car in line are above the road camera's picture or too
    /// large in it: the wide camera's is read by the same rules, on its own.
    fn look_wide(&mut self, now: f64, observation: Option<&Value>) {
        let Some(value) = observation.and_then(|v| v.get("wide")) else {
            self.wide = None;
            return;
        };
        let wide = self.wide.get_or_insert_default();
        wide.waiting = self.waiting;
        let evidence = wide.observe(now, Some(value));
        match evidence {
            "repeated_or_reordered" => {}
            // The observer goes on sending the last picture of a camera that stopped:
            // nothing of it may stay, an arrow would hide the road picture's red.
            "missing" | "malformed" | "stale_or_future" => self.wide = None,
            _ => wide.green_evidence = is_green(evidence),
        }
        // As for a green: the road picture shows a red that is not far beyond it, and none
        // of its reds has an arrow. Then this one is a sign's or another road's.
        if let Some(wide) = self.wide.as_mut().filter(|_| self.arrow.is_none()) {
            wide.arrow = wide.arrow.take().filter(|a| {
                let lamp = in_road(a.bounds);
                self.reds.iter().all(|&red| separate(red, lamp, lamp))
            });
        }
    }
    /// A green of the wide camera by the rules of the road picture releases this car,
    /// unless a red in the road picture is not far beyond it.
    fn wide_green(&self, now: f64) -> bool {
        self.wide.as_ref().is_some_and(|wide| {
            let ts = wide.timestamp;
            wide.green_evidence
                && wide.fresh(now)
                && wide.anchors.iter().any(|a| {
                    let lamp = in_road(a.bounds);
                    a.pending == "green"
                        && a.count >= 3
                        && ts - a.since >= 0.7 - 1e-9
                        && self.reds.iter().all(|&red| separate(red, lamp, lamp))
                })
        })
    }
    fn observe(&mut self, now: f64, value: Option<&Value>) -> &'static str {
        // Only consecutive, valid observer frames count as loss of color.
        // A missing service, a camera restart or invalid data breaks the run.
        let previous_unknown = self.unrecognized_since.take();
        let Some(value) = value.filter(|v| match v {
            Value::Null => false,
            Value::Bool(v) => *v,
            Value::Array(v) => !v.is_empty(),
            Value::Object(v) => !v.is_empty(),
            Value::String(v) => !v.is_empty(),
            Value::Number(v) => v.as_f64() != Some(0.),
        }) else {
            return "missing";
        };
        // Parse time before identity/tracks to retain source stale-data precedence.
        let Some(ts) = value.get("timestamp").and_then(super::transport::numeric) else {
            self.reset_votes();
            return "malformed";
        };
        if !ts.is_finite() || !(0. ..=OBSERVATION_MAX_AGE).contains(&(now - ts)) {
            self.reset_votes();
            return "stale_or_future";
        }
        let frame = value
            .get("frame_id")
            .and_then(|v| v.as_i64().or_else(|| v.as_bool().map(i64::from)));
        let session = value.get("session").and_then(Value::as_str);
        let (Some(frame), Some(session)) = (frame, session) else {
            self.reset_votes();
            return "malformed";
        };
        if session.is_empty() {
            self.reset_votes();
            return "malformed";
        }
        if self.session.as_deref() != Some(session) {
            self.session = Some(session.into());
            self.bounds = None;
            self.track_id = None;
            self.release_authorized = false;
            self.green_evidence = false;
            self.timestamp = f64::NEG_INFINITY;
            self.frame = -1;
            self.pending.clear();
            self.count = 0;
            self.anchors.clear();
            self.arrow = None;
        }
        if ts <= self.timestamp || frame <= self.frame {
            if ts == self.timestamp && frame == self.frame {
                self.unrecognized_since = previous_unknown;
            }
            return "repeated_or_reordered";
        }
        let gap = ts - self.timestamp;
        self.timestamp = ts;
        self.frame = frame;
        let mut tracks = Vec::new();
        let Some(values) = value.get("tracks").and_then(Value::as_array) else {
            self.reset_votes();
            return "malformed";
        };
        let mut unrecognized = true;
        for value in values {
            if value.get("box").is_none() {
                self.reset_votes();
                return "malformed";
            }
            let Some(bounds) = value
                .get("box")
                .and_then(|v| serde_json::from_value::<[f64; 4]>(v.clone()).ok())
            else {
                unrecognized = false;
                continue;
            };
            unrecognized &=
                valid_box(bounds) && value.get("raw").and_then(Value::as_str) == Some("unknown");
            if !front(bounds) {
                continue;
            }
            let Some(raw) = value.get("raw") else {
                self.reset_votes();
                return "malformed";
            };
            tracks.push(Track {
                bounds,
                raw: raw.as_str().unwrap_or("unknown").into(),
                id: value.get("id").and_then(Value::as_i64),
                seen_red: value
                    .get("seen_red")
                    .and_then(Value::as_bool)
                    .unwrap_or(false),
                arrow: value.get("arrow").and_then(Value::as_bool) == Some(true),
            });
        }
        self.note_lamps(&tracks, ts);
        self.reds = tracks
            .iter()
            .filter(|t| t.raw == "red")
            .map(|t| t.bounds)
            .collect();
        // Empty tracks are a valid observation. Invalid boxes are not.
        if unrecognized {
            self.unrecognized_since = if gap <= OBSERVATION_MAX_AGE {
                previous_unknown.or(Some(ts))
            } else {
                Some(ts)
            };
        }
        let group = self.group(&tracks, ts, gap);
        let candidates: Vec<_> = tracks
            .iter()
            .filter(|t| {
                self.bounds
                    .is_some_and(|b| anchor_matches(b, self.track_id, t))
            })
            .collect();
        let reds: Vec<_> = tracks.iter().filter(|t| t.raw == "red").collect();
        let selected = if self.bounds.is_none() || (candidates.is_empty() && !reds.is_empty()) {
            let s = reds.iter().copied().min_by(|a, b| {
                (((a.bounds[0] + a.bounds[2]) / 2688.) - 0.5)
                    .abs()
                    .total_cmp(&(((b.bounds[0] + b.bounds[2]) / 2688.) - 0.5).abs())
            });
            if let Some(t) = s {
                self.bounds = Some(t.bounds);
                self.track_id = t.id;
                self.pending.clear();
                self.count = 0;
            }
            s
        } else {
            candidates
                .iter()
                .copied()
                .find(|t| t.raw == "red")
                .or_else(|| {
                    if candidates.len() == 1 {
                        Some(candidates[0])
                    } else {
                        None
                    }
                })
        };
        let mut color = selected.map_or("unknown", |t| t.raw.as_str());
        if color == "red" {
            let t = selected.unwrap();
            self.bounds = Some(t.bounds);
            self.track_id = t.id;
        }
        if color == "green" && !reds.is_empty() {
            color = "unknown";
        }
        if let Some(g) = group {
            return g;
        }
        if !["red", "green"].contains(&color) || color != self.pending || gap > 0.7 {
            self.pending = color.into();
            self.since = ts;
            self.count = 1;
        } else {
            self.count += 1;
        }
        if color == "red" && self.count >= 2 && ts - self.since >= 0.15 - 1e-9 {
            return "red";
        }
        if color == "green" && self.count >= 3 && ts - self.since >= 0.7 - 1e-9 {
            return "green";
        }
        "unconfirmed"
    }
    /// Complete policy state for deterministic replay diagnostics.
    pub fn snapshot(&self) -> Value {
        fn pending(v: &str) -> Option<&str> {
            if v.is_empty() {
                None
            } else {
                Some(v)
            }
        }
        let mut state = serde_json::json!({"hold":self.hold,"warned":self.warned,"session":self.session,"box":self.bounds,
            "frame":self.frame,"timestamp":self.timestamp,"pending":pending(&self.pending),"since":self.since,"count":self.count,
            "red_anchors":self.anchors.iter().map(|a|serde_json::json!({"box":a.bounds,"id":a.id,"red":a.red,"pending":pending(&a.pending),"count":a.count,"since":a.since})).collect::<Vec<_>>(),
            "track_id":self.track_id,"release_authorized":self.release_authorized,"green_evidence":self.green_evidence,
            "last_now":self.last_now,"cooldown":self.cooldown});
        if let Some(t) = self.last_override {
            state["last_override"] = Value::from(t);
        }
        state
    }
    /// A gas override drops longActive even though ACC is still engaged.
    /// Keep only a confirmed red, without carrying green votes across the
    /// handover. The controller may consume the last inactive plan on release.
    pub(crate) fn update_vehicle(&mut self, input: &Input, acc_engaged: bool) -> Decision {
        // Bound the inactive tail from the last pedal sample, not from each
        // inactive frame. Use the same freshness window as carControl.
        let handover = !input.enabled
            && self
                .last_override
                .is_some_and(|t| (0. ..=SERVICE_MAX_AGE).contains(&(input.now - t)));
        if self.hold
            && acc_engaged
            && input.drive
            && input.valid
            && input.speed.is_finite()
            && !departed_signal_stop(input.speed)
            && (0. ..=SERVICE_MAX_AGE).contains(&(input.now - self.last_now))
            && (input.gas || handover)
        {
            if input.gas {
                self.last_override = Some(input.now);
            }
            self.last_now = input.now;
            // Read the real observer during override. The published color is
            // intentionally zero when longitudinal control is inactive.
            self.observe(input.now, input.observation.as_ref());
            self.reset_votes();
            self.warned = false;
            return Decision {
                hold: !input.enabled,
                reason: "pedal_override".into(),
                ..Decision::default()
            };
        }
        self.last_override = None;
        self.update(input)
    }

    pub fn update(&mut self, input: &Input) -> Decision {
        let Input {
            now,
            enabled,
            valid,
            drive,
            gas,
            speed,
            departure,
            ..
        } = *input;
        let decision = |hold, reason: &str| Decision {
            hold,
            reason: reason.into(),
            ..Decision::default()
        };
        if !enabled || !drive {
            self.reset();
            self.last_now = if now.is_finite() {
                now
            } else {
                f64::NEG_INFINITY
            };
            return decision(false, "disabled");
        }
        if gas {
            self.reset();
            self.last_now = if now.is_finite() {
                now
            } else {
                f64::NEG_INFINITY
            };
            self.cooldown = if now.is_finite() {
                now + 10.
            } else {
                f64::INFINITY
            };
            return decision(false, "driver_gas");
        }
        // Lead following can bypass the effective veto while retaining this latch.
        // Retire it once outside stop/creep scope. None of this grants green rights.
        if departed_signal_stop(speed) {
            self.reset();
            self.last_now = if now.is_finite() {
                now
            } else {
                f64::NEG_INFINITY
            };
            return decision(false, "departed_stop");
        }
        if !now.is_finite() || now < self.last_now {
            self.unrecognized_since = None;
            self.pending.clear();
            self.count = 0;
            self.bounds = None;
            self.session = None;
            self.anchors.clear();
            self.release_authorized = false;
            self.green_evidence = false;
            self.wide = None;
            return decision(self.hold, "clock_discontinuity");
        }
        self.last_now = now;
        if now < self.cooldown {
            return decision(false, "driver_cooldown");
        }
        if !valid || !speed.is_finite() {
            self.unrecognized_since = None;
            self.reset_votes();
            return decision(self.hold, "invalid_context");
        }
        if !self.hold && speed.abs() > 0.3 && !(self.release_authorized && speed.abs() < 5. / 3.6) {
            self.reset();
            return decision(false, "moving_no_entry");
        }
        let still = speed.abs() <= 0.3;
        self.still_since = still.then(|| self.still_since.unwrap_or(now));
        self.waiting = still && !input.lead;
        let evidence = self.observe(now, input.observation.as_ref());
        // While the car rolls to its stop the model still goes along with it, in any lane
        // (12-22 23:21, route 6e segment 7).
        let settled = self.still_since.is_some_and(|since| now - since >= 2.);
        // Of ten left turns as the first car, without a turn signal, the model expected five
        // this clearly; at red with an arrow 0.26 to 0.35, in other lanes 0.14 at most.
        let left = still && input.turn_left >= 0.2;
        self.left_since = left.then(|| self.left_since.unwrap_or(now));
        let left_lane = settled && self.left_since.is_some_and(|since| now - since >= 1.);
        self.left_turn |= left_lane;
        self.look_wide(now, input.observation.as_ref().filter(|_| !input.lead));
        let model_green = input.model_green && settled;
        let mut arrow = self.left_arrow(now, model_green, left_lane);
        if let Some(wide) = &mut self.wide {
            arrow |= wide.left_arrow(now, model_green, left_lane);
            wide.arrow_ours = arrow;
        }
        if arrow {
            // The red beside it is for the other lanes. Whether to go is left to the
            // model and the driver; without the arrow the red counts again.
            self.hold = false;
            self.warned = false;
            self.release_authorized = false;
            self.green_evidence = false;
            return Decision {
                left_arrow: true,
                arrow_began: !std::mem::replace(&mut self.arrow_ours, true),
                reason: "left_arrow".into(),
                ..Decision::default()
            };
        }
        // Its pictures stopped: the red beside it counts again.
        let lost = !self.fresh(now) || evidence == "malformed";
        self.hold |= std::mem::take(&mut self.arrow_ours) && lost;
        let tap = input.standstill_tap_time;
        if self.hold
            && tap > 0.
            && (0. ..=SERVICE_MAX_AGE).contains(&(now - tap))
            && self.timestamp >= tap
            && (0. ..=SERVICE_MAX_AGE).contains(&(now - self.timestamp))
            && self
                .unrecognized_since
                .is_some_and(|since| tap - since >= OBSERVATION_MAX_AGE)
            && matches!(evidence, "unconfirmed" | "repeated_or_reordered")
        {
            // Give the ordinary departure state machine one driver edge.
            // No green authorization, gas cooldown or release of future reds.
            self.reset();
            return Decision {
                driver_start: true,
                reason: "driver_tap".into(),
                ..Decision::default()
            };
        }
        // It sees the straight green over a left-turn lane too (12-21 12:32, route 65
        // segment 2): there only the arrow counts.
        let wide = !self.left_turn && self.wide_green(now);
        let evidence = if wide { "green_wide" } else { evidence };
        let mut released = false;
        let green = is_green(evidence);
        if evidence != "repeated_or_reordered" {
            self.green_evidence = green;
        }
        if evidence == "red" {
            self.release_authorized = false;
            self.hold = self.hold || speed.abs() <= 0.3;
        } else if green && (self.hold || wide && !self.release_authorized) {
            released = true;
            self.hold = false;
            self.warned = false;
            self.release_authorized = true;
        }
        // Not while an arrow is lit: it may be ours in a moment.
        let arrow_lit =
            self.arrow.is_some() || self.wide.as_ref().is_some_and(|w| w.arrow.is_some());
        let warn = self.hold && departure && !self.warned && !arrow_lit;
        self.warned |= warn;
        Decision {
            hold: self.hold,
            warn,
            released,
            reason: evidence.into(),
            driver_start: false,
            green_confirmed: self.release_authorized
                && self.green_evidence
                && !self.hold
                && self.fresh(now),
            ..Decision::default()
        }
    }
}
#[derive(Debug, Deserialize)]
pub struct Input {
    pub now: f64,
    pub observation: Option<Value>,
    pub enabled: bool,
    pub valid: bool,
    pub drive: bool,
    pub gas: bool,
    pub speed: f64,
    pub departure: bool,
    #[serde(default)]
    pub standstill_tap_time: f64,
    /// A car close ahead: then a standstill at a green says nothing about the lane.
    #[serde(default)]
    pub lead: bool,
    /// The driving model wants to go.
    #[serde(default)]
    pub model_green: bool,
    /// The driving model's probability of a left turn (`desireState[1]`).
    #[serde(default)]
    pub turn_left: f64,
}
/// Colors in the current camera observation (bit 0 red, bit 1 green), or `None`
/// without one: detector off, stale, or malformed. `Some(0)` is a camera that
/// looks now and sees neither color.
pub fn observed_color(input: &Input) -> Option<u8> {
    if !(input.enabled && input.valid && input.drive) {
        return None;
    }
    camera_color(input.now, input.observation.as_ref())
}
/// The same whatever the state of control: the camera looks on while the driver's gas
/// suspends it, and what it saw counts at once when the foot lifts.
pub fn camera_color(now: f64, observation: Option<&Value>) -> Option<u8> {
    let value = observation?;
    let ts = value.get("timestamp").and_then(super::transport::numeric)?;
    if !(now.is_finite() && ts.is_finite()) || !(0. ..=OBSERVATION_MAX_AGE).contains(&(now - ts)) {
        return None;
    }
    let tracks = value.get("tracks").and_then(Value::as_array)?;
    let mut color = 0;
    for t in tracks {
        let b = t
            .get("box")
            .and_then(|v| serde_json::from_value::<[f64; 4]>(v.clone()).ok())?;
        if front(b) {
            match t.get("raw").and_then(Value::as_str) {
                Some("red") => color |= 1,
                Some("green") => color |= 2,
                Some(_) => {}
                None => return None,
            }
        }
    }
    Some(color)
}

#[cfg(test)]
mod pedal_tests {
    use super::*;

    fn sample(now: f64, speed: f64, gas: bool, color: &str) -> Input {
        Input {
            now,
            speed,
            enabled: !gas,
            drive: true,
            valid: true,
            gas,
            departure: true,
            standstill_tap_time: 0.,
            lead: false,
            model_green: false,
            turn_left: 0.,
            observation: Some(serde_json::json!({
                "timestamp": now, "frame_id": (now * 1000.) as i64, "session": "road",
                "tracks": [{"box":[640,250,680,270],"raw":color}]
            })),
        }
    }

    fn stopped() -> Guard {
        let mut guard = Guard::default();
        for t in [0., 0.2, 0.4] {
            guard.update_vehicle(&sample(t, 0., false, "red"), true);
        }
        assert!(guard.holding());
        guard
    }

    #[test]
    fn pedal_yields_control_then_recovers_only_the_confirmed_stop() {
        let mut guard = stopped();
        for t in [0.5, 0.7, 0.9, 1.] {
            let decision = guard.update_vehicle(&sample(t, 0.1, true, "green"), true);
            assert!(decision.hold && !decision.warn && !decision.green_confirmed);
        }
        let mut handover = sample(1.05, 0.5, false, "red");
        handover.enabled = false;
        assert!(guard.update_vehicle(&handover, true).hold);
        let d = guard.update_vehicle(&sample(1.1, 0.60, false, "red"), true);
        assert!(d.hold && d.warn && !d.green_confirmed);
        let mut missing = sample(1.2, 0.5, false, "red");
        missing.observation = None;
        assert!(guard.update_vehicle(&missing, true).hold);
        let mut stale = sample(1.25, 0., false, "green");
        stale.observation.as_mut().unwrap()["timestamp"] = serde_json::json!(0.);
        let d = guard.update_vehicle(&stale, true);
        assert!(d.hold && !d.green_confirmed);
        for t in [1.3, 1.7] {
            assert!(
                guard
                    .update_vehicle(&sample(t, 0., false, "green"), true)
                    .hold
            );
        }
        let green = guard.update_vehicle(&sample(2.1, 0., false, "green"), true);
        assert!(green.green_confirmed && green.released && !green.hold);
    }

    #[test]
    fn active_driver_and_expired_handover_get_no_veto() {
        let mut guard = stopped();
        let mut pedal = sample(0.5, 0.1, true, "red");
        pedal.enabled = true;
        assert!(!guard.update_vehicle(&pedal, true).hold);
        assert!(guard.holding());
        let mut handover = sample(0.7, 0.6, false, "red");
        handover.enabled = false;
        assert!(guard.update_vehicle(&handover, true).hold);
        handover.now = 0.8;
        assert!(!guard.update_vehicle(&handover, true).hold);
        assert!(!guard.holding());
    }

    #[test]
    fn no_hold_in_free_creep_or_after_departure_cancel_or_invalid_override() {
        for (speed, engaged, valid, drive) in [
            (1.5, true, true, true),
            (0.1, false, true, true),
            (0.1, true, false, true),
            (0.1, true, true, false),
        ] {
            let mut guard = stopped();
            let mut pedal = sample(0.5, speed, true, "red");
            pedal.valid = valid;
            pedal.drive = drive;
            assert!(!guard.update_vehicle(&pedal, engaged).hold);
            assert!(!guard.holding());
            assert!(
                !guard
                    .update_vehicle(&sample(0.6, 0.60, false, "red"), true)
                    .hold
            );
        }
        let mut guard = Guard::default();
        for t in [0.5, 0.7, 0.9] {
            assert!(
                !guard
                    .update_vehicle(&sample(t, 0.60, false, "red"), true)
                    .hold
            );
        }
    }
}

/// The stop of 12-22 22:43 (route 6c segment 12) and what must stay a red.
#[cfg(test)]
mod left_arrow_tests {
    use super::*;
    const RED: [f64; 4] = [773., 217., 813., 237.];
    const GREEN: [f64; 4] = [783., 218., 815., 234.];
    /// The next junction's head, seen over the same road.
    const FAR: [f64; 4] = [680., 297., 696., 313.];

    #[derive(Default)]
    struct Stop {
        guard: Guard,
        frame: i32,
        lead: bool,
        model_green: bool,
        turn_left: f64,
        speed: f64,
    }
    impl Stop {
        /// One lamp in every camera frame (10 Hz) of `seconds`; "arrow" is a red with one.
        fn see(&mut self, seconds: f64, lamp: &str, bounds: [f64; 4]) -> Vec<Decision> {
            (0..(seconds * 10.) as i32)
                .map(|i| {
                    self.frame += 1;
                    let now = 100. + f64::from(self.frame) / 10.;
                    // "flicker": every other frame follows the red by its image only
                    let arrow = lamp == "arrow" || lamp == "flicker" && i % 2 == 0;
                    let raw = match lamp {
                        "flicker" if !arrow => "unknown",
                        "arrow" | "flicker" => "red",
                        other => other,
                    };
                    self.guard.update(&Input {
                        now,
                        observation: Some(
                            serde_json::json!({"timestamp": now, "frame_id": self.frame,
                            "session": "camera", "tracks": [{"box": bounds, "raw": raw, "id": 7,
                            "seen_red": raw == "red", "arrow": arrow}]}),
                        ),
                        enabled: true,
                        valid: true,
                        drive: true,
                        gas: false,
                        speed: self.speed,
                        departure: self.model_green,
                        standstill_tap_time: 0.,
                        lead: self.lead,
                        model_green: self.model_green,
                        turn_left: self.turn_left,
                    })
                })
                .collect()
        }
    }

    #[test]
    fn a_car_that_waited_through_the_green_is_told_of_its_arrow() {
        for lamp in ["arrow", "flicker"] {
            let mut stop = Stop::default();
            assert!(stop.see(8., "green", GREEN).iter().all(|d| !d.hold));
            assert!(stop.see(2., "unknown", GREEN).iter().all(|d| !d.hold));
            let out = stop.see(5., lamp, RED);
            // Red until the arrow is sure, then no hold and no refusal, and one sound.
            let first = out.iter().position(|d| d.left_arrow).unwrap();
            assert!((7..=9).contains(&first), "{lamp}: {first}");
            // A red in every other frame is too little for the hold, not for the arrow.
            assert_eq!(out[..first].iter().any(|d| d.hold), lamp == "arrow");
            assert!(out[first..]
                .iter()
                .all(|d| d.left_arrow && !d.hold && !d.warn));
            assert!(out.iter().all(|d| !d.released && !d.green_confirmed));
            assert_eq!(out.iter().filter(|d| d.arrow_began).count(), 1);
            // The arrow goes out: the red holds again.
            let out = stop.see(3., "red", RED);
            assert!(out[9..].iter().all(|d| d.hold && !d.left_arrow));
        }
    }

    #[test]
    fn the_model_may_want_to_go_with_the_arrow() {
        // 12-22 23:23 (route 6e segment 9): red all the time, no green before
        let mut stop = Stop::default();
        assert!(stop.see(5., "red", RED).last().unwrap().hold);
        // The wish came with the arrow, for a moment, and was refused with a sound then.
        stop.model_green = true;
        let mut out = stop.see(0.2, "arrow", RED);
        stop.model_green = false;
        out.extend(stop.see(3., "arrow", RED));
        let first = out.iter().position(|d| d.left_arrow).unwrap();
        assert!((7..=9).contains(&first), "{first}");
        assert!(out[first..].iter().all(|d| d.left_arrow && !d.hold));
        assert!(out.iter().all(|d| !d.warn));
        // It does not count for the next arrow.
        stop.see(3., "red", RED);
        assert!(stop.see(3., "arrow", RED).iter().all(|d| !d.left_arrow));
        // A model that wants to go on a plain red is still refused.
        let mut stop = Stop::default();
        stop.see(2., "red", RED);
        stop.model_green = true;
        let out = stop.see(3., "red", RED);
        assert!(out.iter().all(|d| d.hold && !d.left_arrow));
        assert!(out.iter().any(|d| d.warn));
    }

    #[test]
    fn the_model_knows_the_left_turn_lane() {
        // 12-21 12:43: arrived at the red, the arrow came before any green, and the model
        // did not want to go in the 8 s until the driver did.
        let freed = |turn_left: f64, seconds: f64| {
            let mut stop = Stop::default();
            stop.see(20., "red", RED);
            stop.turn_left = turn_left;
            stop.see(seconds, "red", RED);
            if seconds < 1. {
                stop.see(0.1, "arrow", RED);
                stop.turn_left = 0.;
            }
            let out = stop.see(5., "arrow", RED);
            out.iter().position(|d| d.left_arrow)
        };
        assert!((6..=9).contains(&freed(0.28, 5.).unwrap()));
        assert_eq!(freed(0.14, 5.), None);
        assert_eq!(freed(0.28, 0.5), None);
    }

    #[test]
    fn an_arrow_for_other_lanes_stays_a_red() {
        let holds = |stop: &mut Stop| {
            let out = stop.see(10., "arrow", RED);
            assert!(out.iter().all(|d| !d.left_arrow && !d.arrow_began));
            out[3..].iter().all(|d| d.hold)
        };
        // Stopped at the red: nothing says that this is the left-turn lane.
        let mut stop = Stop::default();
        stop.see(20., "red", RED);
        assert!(holds(&mut stop));
        // A green that lit for too short a time, or while a car stood ahead.
        let mut stop = Stop::default();
        stop.see(1.5, "green", GREEN);
        assert!(holds(&mut stop));
        let mut stop = Stop {
            lead: true,
            ..Stop::default()
        };
        stop.see(10., "green", GREEN);
        stop.lead = false;
        assert!(holds(&mut stop));
        // The green of the next junction.
        let mut stop = Stop::default();
        stop.see(10., "green", FAR);
        assert!(holds(&mut stop));
        // The model wants to go on until just after the car came to its stop.
        let mut stop = Stop::default();
        (stop.speed, stop.model_green) = (0.8, true);
        stop.see(3., "arrow", RED);
        stop.speed = 0.2;
        stop.see(0.4, "arrow", RED);
        (stop.speed, stop.model_green) = (0., false);
        assert!(holds(&mut stop));
        // A green passed on the way here.
        let mut stop = Stop {
            speed: 10.,
            ..Stop::default()
        };
        stop.see(10., "green", GREEN);
        stop.speed = 0.;
        assert!(holds(&mut stop));
        // An arrow of half a second: a red just turning green.
        let mut stop = Stop::default();
        stop.see(8., "green", GREEN);
        assert!(stop.see(0.5, "arrow", RED).iter().all(|d| !d.left_arrow));
    }
}

/// The stop of 12-29 06:11 (route 7d segment 5): the lamps are above the road camera's
/// picture, and it sees only the next junction's red.
#[cfg(test)]
mod wide_tests {
    use super::*;
    const FAR: [f64; 4] = [683., 309., 695., 315.];
    const OURS: [f64; 4] = [812., 234., 856., 256.];
    const BESIDE: [f64; 4] = [700., 234., 744., 256.];
    const WALKERS: [f64; 4] = [890., 336., 906., 344.];

    fn input(frame: i32, road: [f64; 4], wide: &Value) -> Input {
        let now = 100. + f64::from(frame) / 5.;
        Input {
            now,
            observation: Some(serde_json::json!({
                "timestamp": now, "frame_id": frame, "session": "s",
                "tracks": [{"box": road, "raw": "red", "id": 1, "seen_red": true}],
                "wide": {"timestamp": now - 0.1, "frame_id": frame, "session": "s",
                    "tracks": wide},
            })),
            enabled: true,
            valid: true,
            drive: true,
            gas: false,
            speed: 0.,
            departure: false,
            standstill_tap_time: 0.,
            lead: false,
            model_green: false,
            turn_left: 0.,
        }
    }
    /// 6 s of red, then 2 s of green over the car; the first release after the change.
    fn released(road: [f64; 4], wide: impl Fn(bool) -> Value, lead: bool) -> Option<f64> {
        run(road, wide, lead, 0.).0
    }
    fn run(
        road: [f64; 4],
        wide: impl Fn(bool) -> Value,
        lead: bool,
        turn_left: f64,
    ) -> (Option<f64>, bool) {
        let mut arrow = false;
        let mut guard = Guard::default();
        let (mut first, mut held) = (None, false);
        for frame in 0..40 {
            let green = frame >= 30;
            let mut input = input(frame, road, &wide(green));
            input.lead = lead;
            // it comes and goes
            if (10..20).contains(&frame) {
                input.turn_left = turn_left;
            }
            let decision = guard.update(&input);
            arrow |= decision.left_arrow;
            held |= decision.hold;
            assert!(!decision.released || green);
            if decision.green_confirmed && !decision.hold {
                first = first.or(Some(input.now - 106.));
            }
        }
        assert!(held);
        (first, arrow)
    }
    fn lamps(green: bool) -> Value {
        let raw = if green { "green" } else { "red" };
        serde_json::json!([{"box": OURS, "raw": raw, "id": 3, "seen_red": true},
            {"box": BESIDE, "raw": raw, "id": 5, "seen_red": true},
            {"box": WALKERS, "raw": "red", "id": 4, "seen_red": true}])
    }

    #[test]
    fn the_wide_camera_releases_the_first_car() {
        let after = released(FAR, lamps, false).unwrap();
        assert!((0.7..=1.).contains(&after), "{after}");
    }

    #[test]
    fn a_red_of_this_junction_in_either_picture_keeps_the_stop() {
        assert_eq!(released([831., 150., 859., 164.], lamps, false), None);
        let beside = |green| {
            let mut v = lamps(green);
            v[2]["box"] = serde_json::json!([900., 236., 940., 256.]);
            v
        };
        assert_eq!(released(FAR, beside, false), None);
        // A green it has not seen red, and a car ahead of it.
        let new = |green| {
            if green {
                lamps(true)
            } else {
                serde_json::json!([])
            }
        };
        assert_eq!(released(FAR, new, false), None);
        assert_eq!(released(FAR, lamps, true), None);
    }

    #[test]
    fn one_lamp_at_the_side_is_no_more_in_the_wide_picture() {
        // The red in the middle is not read any more; the head beside it turns green.
        let side = |green| {
            let mut v = lamps(green);
            if green {
                v[1]["raw"] = "unknown".into();
            }
            v
        };
        assert_eq!(released(FAR, side, false), None);
    }

    #[test]
    fn a_green_does_not_count_on_across_an_interruption() {
        let release = |cut: fn(&mut Input)| {
            let mut guard = Guard::default();
            (0..50).find(|&frame| {
                let mut input = input(frame, FAR, &lamps(frame >= 30));
                // 0.4 s of green, then 0.4 s without.
                if (33..35).contains(&frame) {
                    cut(&mut input);
                }
                guard.update_vehicle(&input, true).released
            })
        };
        assert_eq!(release(|_| ()), Some(34));
        assert_eq!(release(|i| (i.gas, i.enabled) = (true, false)), Some(39));
        assert_eq!(release(|i| i.valid = false), Some(39));
        // After a jump of the clock the red has to be seen again, as in the road picture.
        assert_eq!(release(|i| i.now -= 5.), None);
    }

    #[test]
    fn an_arrow_of_the_wide_picture_sounds_once() {
        let arrow = serde_json::json!([{"box": OURS, "raw": "red", "id": 3,
            "seen_red": true, "arrow": true}]);
        let mut guard = Guard::default();
        let (mut began, mut warned) = (0, 0);
        for frame in 0..150 {
            let wide = if frame < 20 {
                lamps(false)
            } else {
                arrow.clone()
            };
            let mut input = input(frame, FAR, &wide);
            input.departure = true;
            // It comes and goes, 2 s each.
            input.turn_left = if frame % 20 < 10 { 0.3 } else { 0. };
            let decision = guard.update(&input);
            began += u32::from(decision.arrow_began);
            warned += u32::from(decision.warn);
        }
        assert_eq!((began, warned), (1, 1));
        // Not known yet whose arrow it is: no refusal for wanting to go.
        let mut guard = Guard::default();
        for frame in 0..20 {
            let mut input = input(frame, FAR, &arrow);
            input.departure = frame >= 5;
            assert!(!guard.update(&input).warn);
        }
    }

    #[test]
    fn a_running_led_sign_is_no_arrow() {
        // 12-24 18:07, route 77 segment 30: in the lane that turns left at a T junction,
        // both lamps red. Red letters, then green ones, ran over a sign beside the road:
        // tracked by its image, an arrow in every picture of 2.2 s, never read as a red. Here
        // the road camera does not see our lamps, as at a stop line under them.
        const SIGN: [f64; 4] = [948., 257., 992., 279.];
        let arrow = |raws: &[&str]| {
            let mut guard = Guard::default();
            let red = std::iter::repeat_n("", 20);
            red.chain(raws.iter().copied())
                .enumerate()
                .filter(|&(_, raw)| raw != "no picture")
                .find_map(|(frame, raw)| {
                    let mut wide = serde_json::json!([{"box": SIGN, "raw": raw, "id": 62,
                        "seen_red": true, "arrow": !raw.is_empty()}]);
                    if raw == "beside" {
                        let other = serde_json::json!({"box": OURS, "raw": "red", "arrow": true});
                        wide.as_array_mut().unwrap().push(other);
                    }
                    let mut input = input(frame as i32, FAR, &wide);
                    input.turn_left = 0.3;
                    let decision = guard.update(&input);
                    assert_eq!(decision.hold, frame > 0 && !decision.left_arrow);
                    decision.left_arrow.then_some(frame)
                })
        };
        let mut sign = [["unknown"; 8], ["green"; 8]].concat();
        assert_eq!(arrow(&sign), None);
        // A head: its red is read in one of the pictures, and it counts as soon as before.
        sign[2] = "red";
        assert_eq!(arrow(&sign), Some(24));
        // Two heads, 12-27, route 7a segment 181: only the other one was read as a red.
        sign[2] = "beside";
        assert_eq!(arrow(&sign), Some(24));
        // A red read before the pictures broke off says nothing of the light after them.
        sign[3..6].fill("no picture");
        assert_eq!(arrow(&sign), None);
    }

    #[test]
    fn a_plain_red_in_the_road_picture_refutes_a_wide_arrow() {
        // 12-20, route 5a: green lights along a footbridge beside a far red, which the road
        // camera reads as a red alone.
        const FAR_HEAD: [f64; 4] = [694., 319., 714., 329.];
        const SEEN: [f64; 4] = [735., 220., 779., 242.];
        // The cycles with the arrow of 40; `own`: the road picture has it too, from then on.
        let arrow = |road: [f64; 4], own: i32| {
            let mut guard = Guard::default();
            let wide = serde_json::json!([{"box": FAR_HEAD, "raw": "red", "id": 3,
                "seen_red": true, "arrow": true}]);
            let lit = (0..40).filter(|&frame| {
                let own = frame >= own;
                let mut input = input(frame, if own { SEEN } else { road }, &wide);
                input.turn_left = 0.3;
                input.observation.as_mut().unwrap()["tracks"][0]["arrow"] = own.into();
                guard.update(&input).left_arrow
            });
            lit.count()
        };
        const BEYOND: [f64; 4] = [683., 350., 695., 356.];
        assert_eq!(arrow(SEEN, 40), 0);
        let all = arrow(BEYOND, 40);
        assert!(all >= 25, "{all}");
        // It comes into the road picture as well: no new wait.
        assert_eq!(arrow(BEYOND, 30), all);
    }

    /// The observer stops with the arrow as its last picture, before or after the arrow let
    /// this car go; then the model wants to go.
    #[test]
    fn an_arrow_does_not_outlive_the_road_pictures() {
        // No picture, the last one again and again, one from the future, one without a time,
        // pictures without their lamps.
        for fault in 0..5 {
            for (left, wish) in [(0., 60), (0., 34), (0.3, 60)] {
                let mut guard = Guard::default();
                for frame in 0..100 {
                    let mut input = input(frame, OURS, &Value::Null);
                    input.turn_left = left;
                    input.model_green = frame == wish || frame > 75;
                    input.departure = input.model_green;
                    let o = input.observation.as_mut().unwrap();
                    o["tracks"][0]["arrow"] = true.into();
                    if (30..70).contains(&frame) {
                        match fault {
                            0 => input.observation = None,
                            1 => {
                                o["timestamp"] = 105.8.into();
                                o["frame_id"] = 29.into();
                            }
                            2 => o["timestamp"] = 1000.into(),
                            3 => o["timestamp"] = Value::Null,
                            _ => o["tracks"] = Value::Null,
                        }
                    }
                    let d = guard.update(&input);
                    let name = format!("{fault} {left} {wish} {frame} {d:?}");
                    if (33..70).contains(&frame) {
                        // The red beside it holds, and the driver is told.
                        assert!(d.hold && !d.left_arrow, "{name}");
                        assert_eq!(d.warn, frame == wish, "{name}");
                    } else if frame < 30 {
                        assert_eq!(d.left_arrow, left > 0. && frame >= 10, "{name}");
                    } else if frame >= 70 {
                        // It needs 0.7 s and its own reason again: the model's wish of then is
                        // forgotten.
                        let open = if left > 0. { 74 } else { 76 };
                        assert_eq!(d.left_arrow, frame >= open, "{name}");
                        assert_eq!(d.arrow_began, frame == open, "{name}");
                    }
                }
            }
        }
        // The camera helper started anew.
        let mut guard = Guard::default();
        for frame in 0..20 {
            let mut input = input(frame, OURS, &Value::Null);
            input.turn_left = 0.3;
            let o = input.observation.as_mut().unwrap();
            o["tracks"][0]["arrow"] = true.into();
            o["session"] = if frame < 15 { "a" } else { "b" }.into();
            assert_eq!(
                guard.update(&input).left_arrow,
                matches!(frame, 10..=14 | 19),
                "{frame}"
            );
        }
    }

    #[test]
    fn an_arrow_does_not_outlive_the_wide_pictures() {
        let arrow = serde_json::json!([{"box": OURS, "raw": "red", "id": 3,
            "seen_red": true, "arrow": true}]);
        // The last picture again and again, one from the future, one without a time.
        for time in [Some(105.7), Some(1000.), None] {
            let mut guard = Guard::default();
            for frame in 0..80 {
                let mut input = input(frame, FAR, &arrow);
                input.turn_left = 0.3;
                input.departure = frame >= 60;
                if frame >= 30 {
                    let wide = &mut input.observation.as_mut().unwrap()["wide"];
                    wide["timestamp"] = time.into();
                    wide["frame_id"] = 29.into();
                }
                let decision = guard.update(&input);
                if frame == 29 {
                    assert!(decision.left_arrow && !decision.hold);
                }
                if frame >= 33 {
                    assert!(!decision.left_arrow && decision.hold, "{time:?} {frame}");
                    assert_eq!(decision.warn, frame == 60);
                }
            }
        }
    }

    #[test]
    fn in_a_left_turn_lane_only_the_arrow_counts() {
        assert_eq!(run(FAR, lamps, false, 0.3), (None, false));
        // It stood through the green of this head (12-29 06:14, route 7d segment 8).
        let arrow = |late| {
            serde_json::json!([{"box": OURS, "raw": if late { "red" } else { "green" },
                "id": 3, "seen_red": late, "arrow": late}])
        };
        assert_eq!(run(FAR, arrow, false, 0.), (None, true));
        let plain = |late| {
            let mut v = arrow(late);
            v[0]["arrow"] = false.into();
            v
        };
        assert_eq!(run(FAR, plain, false, 0.), (None, false));
    }
}
