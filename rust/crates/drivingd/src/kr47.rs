//! KR47 v1 input for a Jetlink graph declaring the kr_lateral_v1 trace.
//! In mode 2 only, replace the ten reserved recognizer slots with causal
//! context. Slot 46 is -1 for KR47 and 0 when a blocked turn is vetoed.
//! Nothing in this module writes an actuator, lane-change desire or plan.
use crate::{bus::Inputs, clock, noo, Error};
use openpilot_cereal::log_capnp::event;
use openpilot_desire::{helper::DesireHelper, types::State as Change};
use openpilot_messaging::{
    runtime::SubMaster,
    state::{Options, State},
};
use openpilot_modeld::{navigation::NAVIGATION_LEN, prediction::DrivingPrediction};
use std::time::Duration;

type Vector = [f32; NAVIGATION_LEN];

#[derive(Default)]
pub struct Kr47 {
    legacy: Option<SubMaster>,
    session: String,
    generation: String,
    last: Option<(u32, f64)>,
    history: History,
    turn: TurnPermit,
    pending: bool,
}

// A pulse can remain in the 132-frame model queue after a cancellation
// or steering override. Once interrupted, require a new turn request.
#[derive(Default)]
struct TurnPermit {
    last: u8,
    live: bool,
}

impl TurnPermit {
    fn update(&mut self, v: &mut Vector, desire: u8, clear: bool) {
        let side = match (v[17], v[18]) {
            (1., 0.) => 1,
            (0., 1.) => 2,
            _ => 0,
        };
        let continuing = self.live && self.last == desire;
        self.live =
            (self.last == 0 || continuing) && clear && side != 0 && desire == side && v[45] == 1.;
        self.last = desire;

        // On a blocked turn frame the P9 reduction is already zero.
        // Withhold KR47 opt-in so a recent pulse cannot apply the P10b
        // refinement. Keep the route, desire queue and history intact.
        if !self.live && v[30] == 1. && (v[17] > 0. || v[18] > 0.) {
            v[46] = 0.;
        }
    }
}

fn turn_clear(direction: u8, left: bool, right: bool, signal: u8, signal_lane: bool) -> bool {
    let unopposed = match direction {
        1 => !right,
        2 => !left,
        _ => false,
    };
    unopposed && (signal == 0 || (signal == direction && !signal_lane))
}

#[derive(Default)]
struct History {
    frames: u32,
    motion: [f32; 10],
    lead_run: u8,
    lead: Option<(u8, f32, f32)>,
    stable: u8,
    lane: Option<Approach>,
    weak_age: Option<u8>,
}

struct Approach {
    age: u16,
    center: f32,
    side: f32,
    yaw: f32,
    distance: f32,
}

fn unit(x: f32) -> f32 {
    x.clamp(0., 1.)
}

impl History {
    fn fill(&self, v: &mut Vector) {
        v[30..40].fill(0.);
        v[30] = if self.frames < 14 { 1. } else { 0. };
        v[31] = self.motion.iter().sum::<f32>() / self.frames.clamp(1, 10) as f32;
        if let Some((age, probability, y)) = self.lead {
            // Only evidence of a possible departure. Never extrapolate a lost
            // lead's trajectory as the ego target.
            let fade = unit((24. - f32::from(age)) * 0.05);
            v[32] = probability * fade;
            v[33] = y * fade;
        }
        if let Some(lane) = &self.lane {
            let confidence =
                unit((200. - f32::from(lane.age)) * 0.025) * unit((103. - lane.distance) * 0.05);
            v[34] = confidence;
            v[35] = confidence * lane.center;
            v[36] = confidence * lane.side;
            v[38] = confidence * lane.yaw.clamp(-0.2, 0.2);
            v[39] = confidence * unit(lane.distance * 0.01);
        }
        if let Some(age) = self.weak_age {
            v[37] = unit((62. - f32::from(age)) * 0.05);
        }
        v[46] = -1.;
    }

    fn observe(&mut self, p: &DrivingPrediction, speed: f32) {
        let x = p.leads.mean[0];
        let y = p.leads.mean[1];
        let prob = p.lead_prob[0];
        let lane = &p.lanes.mean;
        let center = 0.5 * (lane[66] + lane[132]);
        let ahead = 0.5 * (lane[86] + lane[152]);
        let width = lane[132] - lane[66];
        let confidence = p.lane_prob[3].min(p.lane_prob[5]);
        let yaw = p.plan[0][14].clamp(-0.8, 0.8);
        let v = p.plan[0][3].clamp(0., 45.);
        if ![x, y, prob, center, ahead, width, confidence, yaw, v, speed]
            .iter()
            .all(|x| x.is_finite())
        {
            *self = Self::default();
            return;
        }
        self.frames = self.frames.saturating_add(1);
        self.motion.rotate_left(1);
        self.motion[9] = (yaw * v).clamp(-4., 4.);
        self.lead_run = if prob > 0.62 && (4. ..=40.).contains(&x) && y.abs() < 6. {
            self.lead_run.saturating_add(1)
        } else {
            0
        };
        if self.lead_run >= 8 {
            self.lead = Some((0, prob, y));
        }
        self.lead = self
            .lead
            .and_then(|(age, prob, y)| (age < 23).then_some((age + 1, prob, y)));
        if confidence < 0.37 && v > 2.5 {
            self.weak_age = Some(0);
        }
        self.weak_age = self.weak_age.and_then(|age| (age < 61).then_some(age + 1));
        let steady = confidence > 0.65
            && width > 2.5
            && width < 4.35
            && center.abs() < 0.43
            && (ahead - center).abs() < 0.72
            && (v * yaw).abs() < 0.48
            && v > 2.8;
        self.stable = if steady {
            self.stable.saturating_add(1)
        } else {
            0
        };
        if self.stable >= 3 {
            let narrow = |prob: f32, edge: f32| prob < 0.16 && edge > 1.1 && edge < 3.6;
            let right = narrow(p.lane_prob[7], p.edges.mean[66]);
            let left = narrow(p.lane_prob[1], -p.edges.mean[0]);
            self.lane = Some(Approach {
                age: 0,
                center,
                side: f32::from(u8::from(right)) - f32::from(u8::from(left)),
                yaw: (center - ahead) / 18.75,
                distance: 0.,
            });
        }
        if let Some(lane) = &mut self.lane {
            lane.age += 1;
            lane.yaw += yaw * 0.05;
            lane.distance += speed.clamp(0., 50.) * 0.05;
            if lane.age >= 200 || lane.distance >= 103. {
                self.lane = None;
            }
        }
    }
}

impl Kr47 {
    /// Only the previous accepted publication may influence these inputs.
    #[expect(
        clippy::too_many_arguments,
        reason = "Keep the existing KR47 frame preparation API"
    )]
    pub fn prepare(
        &mut self,
        v: &mut Vector,
        state: &State,
        src: &Inputs<'_>,
        desire: &DesireHelper,
        frame: u32,
        generation: &str,
        now: f64,
    ) {
        if self.generation != generation {
            *self = Self::default();
            self.generation.push_str(generation);
        }
        if v[45] == 0. {
            // An invalid legacy packet must not evict valid v2 guidance or be
            // mistaken for evidence of a straight road.
            if let Ok(Some(route)) = self.legacy_route(state, src, now) {
                *v = route;
            }
        }
        let car = src.car;
        let valid = state.topic("carState").is_ok_and(|t| t.fresh(now, 0.10))
            && car.get_can_valid()
            && !car.get_can_timeout();
        self.pending = valid
            && !car.get_left_blinker()
            && !car.get_right_blinker()
            && !car.get_steering_pressed()
            && desire.desire == 0
            && desire.auto_turn_signal == 0
            && desire.lane_change_state == Change::Off;
        let continuous = self.last.is_some_and(|(prev, stamp)| {
            prev.wrapping_add(1) == frame && now > stamp && now - stamp <= 0.145
        });
        if !self.pending || !continuous {
            self.history = History::default();
        }
        self.last = Some((frame, now));
        self.history.fill(v);
        let clear = continuous
            && valid
            && !car.get_steering_pressed()
            && desire.lane_change_state == Change::Off
            && turn_clear(
                desire.desire,
                car.get_left_blinker(),
                car.get_right_blinker(),
                desire.auto_turn_signal,
                desire.auto_turn_signal_lane_change,
            );
        self.turn.update(v, desire.desire, clear);
    }

    pub fn commit(&mut self, p: &DrivingPrediction, speed: f32) {
        if self.pending && p.kr_lateral.is_some() {
            self.history.observe(p, speed);
        }
        self.pending = false;
    }

    // Legacy TMAP has a navRoute but no connected carrotNavi. Do not add
    // this optional, on-demand subscriber to the model's health checks.
    fn legacy_route(
        &mut self,
        state: &State,
        src: &Inputs<'_>,
        now: f64,
    ) -> Result<Option<Vector>, Error> {
        let modern = state.topic("carrotNavi")?;
        if modern.seen && modern.valid && (0. ..1.).contains(&(now - modern.receive_time)) {
            if let event::CarrotNavi(navi) = modern.event()?.which()? {
                if navi?.get_connected() {
                    return Ok(None);
                }
            }
        }
        let topic = state.topic("carrotMan")?;
        let car = src.navigation;
        let id = car.get_navi_session_id()?.to_str()?;
        let stamp = topic.log_mono_time;
        let recent =
            |ts: u64, window: u64| ts > 0 && stamp.checked_sub(ts).is_some_and(|age| age < window);
        if !topic.fresh(now, 0.5)
            || car.get_navi_owner()?.to_str()? != "tmap_legacy"
            || car.get_navi_lifecycle()?.to_str()? != "guiding"
            || !car.get_navi_control_allowed()
            || !car.get_external_route_active()
            || !(0..1000).contains(&car.get_navi_owner_age_ms())
            || id.is_empty()
            || !recent(car.get_position_fix_mono_time(), 1_500_000_000)
            || !recent(car.get_position_mono_time(), 500_000_000)
            || car.get_x_pos_lat().abs() <= 1.
        {
            self.legacy = None;
            return Ok(None);
        }
        if id != self.session.as_str() {
            self.legacy = None;
            self.session = id.to_owned();
        }
        let sm = match &mut self.legacy {
            Some(sm) => sm,
            slot @ None => slot.insert(SubMaster::for_runtime(&["navRoute"], Options::default())?),
        };
        sm.update(Duration::ZERO)?;
        let t = sm.state.topic("navRoute")?;
        let now = clock::monotonic();
        if !t.fresh(now, 3.) || !(0. ..3.).contains(&(now - t.log_mono_time as f64 * 1e-9)) {
            return Ok(None);
        }
        let event::NavRoute(route) = t.event()?.which()? else {
            return Ok(None);
        };
        let route = route?;
        let coords = route.get_coordinates()?;
        if route.get_carrot_route_id() == 0 || !(2..=4096).contains(&coords.len()) {
            return Ok(None);
        }
        let points = noo::route_points(&noo::Route {
            latitude: f64::from(car.get_x_pos_lat()),
            longitude: f64::from(car.get_x_pos_lon()),
            polyline: coords
                .iter()
                .map(|p| (f64::from(p.get_latitude()), f64::from(p.get_longitude())))
                .collect(),
        });
        Ok(points.map(|xy| legacy_vector(xy, car.get_x_turn_info(), car.get_x_dist_to_turn())))
    }
}

fn legacy_vector(points: [[f64; 2]; 8], turn: i32, distance: i32) -> Vector {
    let mut v = [0.; NAVIGATION_LEN];
    for (i, [x, y]) in points.into_iter().enumerate() {
        v[i * 2] = (x / 50.) as f32;
        v[i * 2 + 1] = (y / 50.) as f32;
    }
    let class = if distance < 0 {
        0
    } else {
        match turn {
            1..=4 => turn as usize,
            5 => 6,
            7 => 5,
            8 => 7,
            _ => 0,
        }
    };
    v[16 + class] = 1.;
    if class != 0 {
        v[24] = (distance as f32 / 100.).min(3.);
    }
    v[45] = 1.;
    v[46] = 1.;
    v
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn legacy_maneuver_distances_and_absence_are_explicit() {
        let v = legacy_vector([[10., -1.]; 8], 2, 69);
        assert_eq!(
            [v[0], v[1], v[18], v[24], v[45]],
            [0.2, -0.02, 1., 0.69, 1.]
        );
        assert_eq!(legacy_vector([[10., 0.]; 8], 2, -1)[16], 1.);
        assert_eq!(legacy_vector([[10., 0.]; 8], 7, 500)[24], 3.);
    }
    #[test]
    fn history_is_opt_in_and_does_not_replace_the_guidance() {
        let mut v = legacy_vector([[10., 0.]; 8], 2, 50);
        let h = History {
            frames: 20,
            lead: Some((14, 1., 2.)),
            weak_age: Some(42),
            ..History::default()
        };
        h.fill(&mut v);
        assert_eq!(
            [v[18], v[30], v[32], v[33], v[37], v[46]],
            [1., 0., 0.5, 1., 1., -1.]
        );
        History::default().fill(&mut v);
        assert_eq!(
            [v[18], v[30], v[32], v[33], v[37], v[46]],
            [1., 1., 0., 0., 0., -1.]
        );
    }

    #[test]
    fn direction_requires_a_live_turn_and_no_opposing_blinker() {
        for (side, left, right) in [(1, true, false), (2, false, true)] {
            assert!(turn_clear(side, false, false, 0, true));
            assert!(turn_clear(side, left, right, side, false));
            assert!(!turn_clear(side, right, left, side, false));
            assert!(!turn_clear(side, true, true, side, false));
            assert!(!turn_clear(side, left, right, 3 - side, false));
            assert!(!turn_clear(side, left, right, side, true));
        }
        for d in [0, 3, 4, 5, 6, 7, 255] {
            assert!(!turn_clear(d, false, false, 0, false));
        }
    }

    #[test]
    fn no_rearm_after_a_takeover_gap_or_conflict() {
        for d in [1, 2] {
            let mut permit = TurnPermit::default();
            let mut step = |desire, clear, instr: u8, valid| {
                let mut v = [0.; NAVIGATION_LEN];
                v[16 + instr as usize] = 1.;
                v[30] = 1.;
                v[45] = valid;
                v[46] = -1.;
                let origin = v;
                permit.update(&mut v, desire, clear);
                assert_eq!(v[..46], origin[..46]);
                v[46]
            };
            assert_eq!(step(0, true, d, 1.), 0.);
            assert_eq!(step(d, true, d, 1.), -1.);
            assert_eq!(step(d, true, d, 1.), -1.);
            assert_eq!(step(d, false, d, 1.), 0.);
            assert_eq!(step(d, true, d, 1.), 0.);
            assert_eq!(step(0, true, d, 1.), 0.);
            assert_eq!(step(d, true, d, 1.), -1.);
            assert_eq!(step(d, true, 3 - d, 1.), 0.);
            assert_eq!(step(d, true, d, 1.), 0.);
            assert_eq!(step(0, true, d, 1.), 0.);
            assert_eq!(step(d, true, d, 0.), 0.);
            assert_eq!(step(d, true, d, 1.), 0.);
        }
    }

    #[test]
    fn inactive_context_and_normal_guidance_keep_the_input() {
        let mut permit = TurnPermit::default();
        for instr in 0..8 {
            for blocked in [0., 1.] {
                let mut v = [0.; NAVIGATION_LEN];
                v[16 + instr] = 1.;
                v[30] = blocked;
                v[45] = 1.;
                v[46] = -1.;
                let mut expected = v;
                if blocked == 1. && matches!(instr, 1 | 2) {
                    expected[46] = 0.;
                }
                permit.update(&mut v, 0, false);
                assert_eq!(v, expected);
            }
        }
    }
}
