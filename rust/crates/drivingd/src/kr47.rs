//! KR47 v1 input for a Jetlink graph declaring the kr_lateral_v1 trace.
//! In mode 2 only, replace the ten reserved recognizer slots with causal
//! context. A negative final slot distinguishes this from v0 and N16.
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
    pending: bool,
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
        self.pending = state.topic("carState").is_ok_and(|t| t.fresh(now, 0.10))
            && car.get_can_valid()
            && !car.get_can_timeout()
            && !car.get_left_blinker()
            && !car.get_right_blinker()
            && !car.get_steering_pressed()
            && desire.desire == 0
            && desire.auto_turn_signal == 0
            && desire.lane_change_state == Change::Off;
        if !self.pending
            || !self.last.is_some_and(|(prev, stamp)| {
                prev.wrapping_add(1) == frame && now > stamp && now - stamp <= 0.145
            })
        {
            self.history = History::default();
        }
        self.last = Some((frame, now));
        self.history.fill(v);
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
}
