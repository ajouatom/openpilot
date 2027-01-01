//! carrot-wip `signal_model_course.py` + `signal_model_evidence.py`
//! (5e4acd63a, 2a12d238d, 490c2fa88): `ModelVSignalDecel`, the closed-course
//! trial that lowers the acceleration target for at most three seconds while a
//! forward red light, a bend and a predicted model slowdown coincide.
//!
//! The only output is a lower acceleration target; it never raises one, never
//! requests a stop and never touches the cruise setting.
use super::PrepareAccel;
use crate::{
    car_state::CarState,
    carrot::{CarrotPlanner, TrafficState, XState},
    driving_mode::DrivingMode,
    model::Model,
    radar::Radar,
    types::PlannerMode,
};
use openpilot_cereal::log_capnp::LaneChangeState;
use serde_json::Value;

pub const CONFIRM_S: f64 = 0.5;
pub const MAX_GAP_S: f64 = 0.16;
const MISMATCH_GRACE_S: f64 = 0.25;
const MAX_MISMATCH_KPH: f64 = 8.;
const MAX_RUN: f64 = 3.;
const MAX_REDUCTION: f64 = 0.5;
const REARM_S: f64 = 10.;

/// What the signal source read this cycle (runtime `prepare()`).
#[derive(Clone, Debug, Default)]
pub struct Frame {
    /// Signal assistance mode 2 (`signal_mode() == 2`).
    pub actuate: bool,
    /// The preparation observation, kept only in mode 2 with a valid,
    /// enabled, driving context and a certain yaw rate.
    pub observation: Option<Value>,
    pub yaw_deg_s: Option<f64>,
    /// carState, carControl, radarState, modelV2, selfdriveState and
    /// controlsState valid, alive and received within `MAX_GAP_S`.
    pub fresh: bool,
}

/// Everything else the trial reads at the planner hook.
pub struct View<'a> {
    pub carrot: &'a CarrotPlanner,
    pub car: &'a CarState,
    pub model: &'a Model,
    pub radar: &'a Radar,
    pub model_ns: u64,
    pub can_valid: bool,
    pub drive: bool,
    pub enabled: bool,
    pub experimental: bool,
    pub force_decel: bool,
    /// carControl.longActive (with the input checks).
    pub long_active: bool,
}

#[derive(Debug, PartialEq)]
struct Evidence {
    reason: &'static str,
    enter: bool,
    bend: bool,
    v: Option<[f64; 3]>,
}

impl Evidence {
    fn brief_mismatch(&self, now: f64, last_match: Option<f64>, ego: f64) -> bool {
        let (Some([v0, v3, v5]), Some(last)) = (self.v, last_match) else {
            return false;
        };
        self.reason == "speed_mismatch"
            && (0. ..=MISMATCH_GRACE_S + 1e-9).contains(&(now - last))
            && (v0 - ego).abs() <= MAX_MISMATCH_KPH
            && v0.min(ego) - v3 >= 2.
            && v0.min(ego) - v5 >= 4.
    }
}

fn interp(x: f64, xs: &[f64], ys: &[f64]) -> f64 {
    if x <= xs[0] {
        return ys[0];
    }
    for i in 1..xs.len() {
        if x <= xs[i] {
            let f = (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
            return ys[i - 1] + f * (ys[i] - ys[i - 1]);
        }
    }
    ys[xs.len() - 1]
}

/// `model_evidence(sm, carrot, target, should_stop=False, now=t, dt, received)`.
fn evidence(
    v: &View<'_>,
    frame: Option<&Frame>,
    target: f64,
    t: f64,
    dt: f64,
    received: f64,
) -> Evidence {
    let c = v.carrot;
    let car = v.car;
    let ego = car.v_ego * 3.6;
    let mut reason = if !(0. < dt && dt <= MAX_GAP_S) {
        "model_gap"
    } else if !frame.is_some_and(|f| f.actuate)
        || c.config.traffic_light_mode == 0
        || c.signal_detection_suspended
        || c.driving_mode == DrivingMode::High
    {
        "disabled"
    } else if !v.can_valid
        || !target.is_finite()
        || !(0. ..=MAX_GAP_S).contains(&(received - t))
        || !frame.is_some_and(|f| f.fresh)
    {
        "invalid_input"
    } else if car.brake_pressed {
        "brake"
    } else if car.gas_pressed {
        "gas"
    } else if !v.long_active || c.mode != PlannerMode::Acc || car.soft_hold_active != 0 {
        "control_inactive"
    } else if car.left_blinker
        || car.right_blinker
        || v.model.meta.lane_change_state != LaneChangeState::Off
    {
        "lane_change"
    } else if c.traffic_state == TrafficState::Red
        || !matches!(c.x_state, XState::E2eCruise | XState::E2eStopPrepare)
    {
        "planner_handover"
    } else if super::prepare_lead_blocked(v.radar) {
        "lead"
    } else if !(25. ..82.).contains(&ego) {
        "speed"
    } else if c.signal_observation_color != 1 {
        match c.signal_observation_color {
            2 => "green",
            3 => "mixed",
            _ => "lost_red",
        }
    } else {
        ""
    };
    let mut speeds = None;
    let mut y = None;
    if reason.is_empty() {
        let ts = &v.model.velocity.t;
        let vs = &v.model.velocity.x;
        let ys = &v.model.position.y;
        let valid = ts.len() == 33
            && vs.len() == 33
            && ys.len() == 33
            && ts[0] == 0.
            && ts[32] >= 5.
            && ts.iter().chain(vs).all(|x| x.is_finite())
            && ys[32].is_finite()
            && ts.windows(2).all(|w| w[0] < w[1]);
        if valid {
            let [v0, v3, v5] = [0., 3., 5.].map(|x| interp(x, ts, vs) * 3.6);
            speeds = Some([v0, v3, v5]);
            y = Some(ys[32]);
            if (v0 - ego).abs() > 5. {
                reason = "speed_mismatch";
            } else if v0 - v3 < 2. || v0 - v5 < 4. {
                reason = "model_recovered";
            }
        } else {
            reason = "invalid_trajectory";
        }
    }
    let enter = reason.is_empty()
        && c.x_state == XState::E2eCruise
        && !c.prepare_control_active
        && speeds.is_some_and(|[v0, v3, v5]| v0 - v3 >= 4. && v0 - v5 >= 8.);
    let yaw = frame.and_then(|f| f.yaw_deg_s);
    let bend = y.is_some_and(|y: f64| y.abs() >= 5.) || yaw.is_some_and(|w| w.abs() > 1.5);
    Evidence {
        reason,
        enter,
        bend,
        v: speeds,
    }
}

/// A confirmed, currently visible red from the preparation camera transport.
fn front(b: &[f64; 4]) -> bool {
    b.iter().all(|v| v.is_finite())
        && 0. <= b[0]
        && b[0] < b[2]
        && b[2] <= 1344.
        && 0. <= b[1]
        && b[1] < b[3]
        && b[3] <= 760.
        && (0.3..=0.75).contains(&((b[0] + b[2]) / 2688.))
        && (0.08..=0.55).contains(&((b[1] + b[3]) / 1520.))
}

fn current_red(obs: Option<&Value>, now: f64) -> bool {
    let Some(obs) = obs else { return false };
    let stamp = obs.get("timestamp").and_then(super::transport::numeric);
    if !stamp.is_some_and(|s| (0. ..=0.30).contains(&(now - s)))
        || obs
            .get("session")
            .and_then(Value::as_str)
            .is_none_or(str::is_empty)
        || obs
            .get("frame_id")
            .and_then(Value::as_i64)
            .is_none_or(|f| f < 0)
    {
        return false;
    }
    let mut red = false;
    for t in obs
        .get("tracks")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
    {
        let fresh = t.get("age").and_then(Value::as_f64) == Some(0.);
        let in_front = t
            .get("box")
            .and_then(|b| serde_json::from_value::<[f64; 4]>(b.clone()).ok())
            .is_some_and(|b| front(&b));
        if !fresh || !in_front {
            continue;
        }
        let raw = t["evidence"]["raw"].as_str();
        let state = t["state"].as_str();
        if raw == Some("green") || state == Some("green") {
            return false;
        }
        if raw == Some("red")
            && state == Some("red")
            && t.get("observations")
                .and_then(Value::as_f64)
                .is_some_and(|n| n >= 3.)
        {
            red = true;
        }
    }
    red
}

fn camera(obs: &Value) -> Option<(String, i64, f64)> {
    Some((
        obs.get("session")?.as_str()?.to_owned(),
        obs.get("frame_id")?.as_i64()?,
        obs.get("timestamp").and_then(super::transport::numeric)?,
    ))
}

#[derive(Default)]
struct BendRun {
    since: Option<f64>,
    start: Option<f64>,
    last_match: Option<f64>,
    last_camera: Option<(String, i64, f64)>,
    last_model: u64,
    limit: PrepareAccel,
    reason: &'static str,
}

impl BendRun {
    fn reject(&mut self, reason: &'static str) -> Option<f64> {
        self.since = None;
        self.last_match = None;
        self.last_camera = None;
        self.reason = reason;
        None
    }

    fn step(&mut self, v: &View<'_>, target: f64, previous: f64, now: f64) -> Option<f64> {
        let c = v.carrot;
        let frame = c.course_frame.as_ref();
        let ns = v.model_ns;
        let dt = (ns as f64 - self.last_model as f64) * 1e-9;
        self.last_model = ns;
        if self.start.is_some_and(|s| now - s >= MAX_RUN - 1e-9) {
            return self.reject("time_limit");
        }
        if !v.drive
            || v.car.standstill
            || !v.enabled
            || v.experimental
            || v.force_decel
            || !frame.is_some_and(|f| f.fresh)
            || !crate::traffic_stop::entry_allowed(v.car.steering_angle_deg)
            || c.traffic_starting_count != 0
            || v.car.paddle_stop_active
            || c.soft_hold_active != 0
            || !matches!(c.config.traffic_light_mode, 1 | 2)
            || c.prepare_control_active
            || c.x_state != XState::E2eCruise
        {
            return self.reject("handover");
        }
        let t = ns as f64 * 1e-9;
        let e = evidence(v, frame, target, t, dt, now);
        if !e.reason.is_empty() {
            if self.start.is_none() || !e.brief_mismatch(t, self.last_match, v.car.v_ego * 3.6) {
                return self.reject(e.reason);
            }
        } else {
            self.last_match = Some(t);
        }
        let obs = frame.and_then(|f| f.observation.as_ref());
        if !current_red(obs, now) {
            return self.reject("camera");
        }
        let Some(cam) = obs.and_then(camera) else {
            return self.reject("camera");
        };
        if let Some((session, id, stamp)) = &self.last_camera {
            if cam != (session.clone(), *id, *stamp)
                && (cam.0 != *session
                    || cam.1 <= *id
                    || !(0. < cam.2 - stamp && cam.2 - stamp <= 0.25))
            {
                return self.reject("camera_gap");
            }
        }
        self.last_camera = Some(cam);
        if self.start.is_none() {
            if !e.enter || !e.bend || target <= -0.5 {
                return self.reject("entry");
            }
            let since = *self.since.get_or_insert(t);
            if t - since < CONFIRM_S - 1e-9 {
                return None;
            }
            self.start = Some(now);
        }
        self.reason = "active";
        let cap = self.limit.apply(target, previous, dt, true);
        Some((target - MAX_REDUCTION).max(cap))
    }
}

/// carrot `CourseSession`: rechecks the switch on every enabled cycle and
/// needs a new approach (a green at least ten seconds after release) after
/// each intervention.
#[derive(Default)]
pub struct Session {
    run: Option<BendRun>,
    next_poll: f64,
    next_report: f64,
    rearm_after: Option<f64>,
    events: Vec<Value>,
}

impl Session {
    /// carrot `for_vehicle`: openpilot longitudinal, not passive, not notCar.
    pub fn for_vehicle(capable: bool) -> Option<Self> {
        capable.then(Self::default)
    }

    pub fn take_events(&mut self) -> Vec<Value> {
        std::mem::take(&mut self.events)
    }

    fn end(&mut self, now: f64, reason: &str) {
        if let Some(start) = self.run.take().and_then(|r| r.start) {
            self.rearm_after = Some(now + REARM_S);
            self.events.push(serde_json::json!({
                "phase": "end", "reason": reason, "elapsed_s": now - start,
            }));
        }
    }

    /// `switch` reads `ModelVSignalDecel` (`None`: unreadable).
    pub fn limit(
        &mut self,
        switch: &mut dyn FnMut() -> Option<bool>,
        v: &View<'_>,
        target: f64,
        previous: f64,
        now: f64,
        blocked: bool,
    ) -> f64 {
        if now < self.next_poll {
            return target;
        }
        match switch() {
            Some(true) => {}
            Some(false) => {
                self.next_poll = now + 0.5;
                self.end(now, "off");
                return target;
            }
            None => {
                self.next_poll = now + 0.5;
                self.end(now, "error");
                return target;
            }
        }
        if let Some(rearm) = self.rearm_after {
            if now < rearm || v.carrot.signal_observation_color != 2 {
                return target;
            }
            self.rearm_after = None;
        }
        if blocked || !previous.is_finite() {
            self.end(now, "planner");
            return target;
        }
        let run = self.run.get_or_insert_with(BendRun::default);
        let started = run.start;
        let result = run.step(v, target, previous, now);
        let Some(limited) = result else {
            if started.is_some() {
                let reason = run.reason;
                self.end(now, reason);
            }
            return target;
        };
        if started.is_none() || now >= self.next_report {
            self.next_report = now + 0.5;
            let start = run.start.unwrap_or(now);
            self.events.push(serde_json::json!({
                "phase": if started.is_some() { "sample" } else { "start" },
                "frame_id": v.model.frame_id, "elapsed_s": now - start,
                "target_a": target, "limited_a": limited,
            }));
        }
        limited
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::Trajectory;

    struct Rig {
        carrot: CarrotPlanner,
        car: CarState,
        model: Model,
        radar: Radar,
        clock: f64,
        session: Session,
        switch: bool,
        previous: Option<f64>,
        dt: f64,
        edit_frame: fn(&mut Frame),
        edit_view: fn(&mut View<'_>),
    }

    struct Zero;
    impl crate::parameters::Parameters for Zero {
        fn integer(&mut self, _: &'static str) -> Result<i32, crate::Error> {
            Ok(0)
        }
        fn float(&mut self, _: &'static str) -> Result<f64, crate::Error> {
            Ok(0.)
        }
    }

    fn rig() -> Rig {
        let mut carrot = CarrotPlanner::new(&mut Zero).unwrap();
        carrot.config.traffic_light_mode = 2;
        carrot.x_state = XState::E2eCruise;
        carrot.mode = PlannerMode::Acc;
        carrot.signal_observation_color = 1;
        let car = CarState {
            v_ego: 20.,
            ..Default::default()
        };
        let t: Vec<f64> = (0..33).map(|i| 10. * (i as f64 / 32.).powi(2)).collect();
        // 72 km/h now, 64 at 3 s, 54 at 5 s, a path ending 10 m to the right.
        let x: Vec<f64> = t.iter().map(|t| (72. - 3.6 * t.min(6.)) / 3.6).collect();
        let model = Model {
            velocity: Trajectory {
                t: t.clone(),
                x,
                y: vec![0.; 33],
                z: vec![0.; 33],
            },
            position: Trajectory {
                t,
                x: vec![0.; 33],
                y: (0..33).map(|i| if i == 32 { -10. } else { 0. }).collect(),
                z: vec![0.; 33],
            },
            ..Default::default()
        };
        Rig {
            carrot,
            car,
            model,
            radar: Radar::default(),
            clock: 100.,
            session: Session::default(),
            switch: true,
            previous: None,
            dt: 0.05,
            edit_frame: |_| {},
            edit_view: |_| {},
        }
    }

    impl Rig {
        fn step(&mut self, target: f64, blocked: bool) -> f64 {
            self.clock += self.dt;
            self.model.frame_id += 1;
            let mut frame = Frame {
                actuate: true,
                observation: Some(serde_json::json!({
                    "timestamp": self.clock - 0.12, "session": "test",
                    "frame_id": self.model.frame_id,
                    "tracks": [{"state": "red", "age": 0., "observations": 6,
                        "box": [620, 250, 670, 265], "evidence": {"raw": "red"}}],
                })),
                yaw_deg_s: Some(0.),
                fresh: true,
            };
            (self.edit_frame)(&mut frame);
            self.carrot.course_frame = Some(frame);
            let mut view = View {
                carrot: &self.carrot,
                car: &self.car,
                model: &self.model,
                radar: &self.radar,
                model_ns: (self.clock * 1e9).round() as u64,
                can_valid: true,
                drive: true,
                enabled: true,
                experimental: false,
                force_decel: false,
                long_active: true,
            };
            (self.edit_view)(&mut view);
            let on = self.switch;
            let previous = self.previous.unwrap_or(0.);
            let out = self.session.limit(
                &mut || Some(on),
                &view,
                target,
                previous,
                self.clock + 0.01,
                blocked,
            );
            self.previous = Some(out);
            assert!(out <= target);
            out
        }
    }

    fn activate(r: &mut Rig) {
        for _ in 0..11 {
            assert_eq!(r.step(0., false), 0.);
        }
        assert!((r.step(0., false) + 0.0125).abs() < 1e-9);
        assert_eq!(r.session.take_events()[0]["phase"], "start");
    }

    #[test]
    fn starts_after_half_a_second_and_ends_after_three() {
        let mut r = rig();
        activate(&mut r);
        let mut last = -0.0125;
        let mut steps = 1;
        loop {
            let out = r.step(0., false);
            if out == 0. {
                break;
            }
            assert!(out <= last && out >= -0.5);
            last = out;
            steps += 1;
        }
        assert!((59..=61).contains(&steps), "{steps}");
        let end = r.session.take_events();
        assert_eq!(end.last().unwrap()["reason"], "time_limit");
        // Re-arming needs a green ten seconds after release.
        for _ in 0..400 {
            assert_eq!(r.step(0., false), 0.);
        }
        r.carrot.signal_observation_color = 2;
        assert_eq!(r.step(0., false), 0.);
        r.carrot.signal_observation_color = 1;
        r.previous = None;
        let again = (0..12).position(|_| r.step(0., false) < 0.);
        assert_eq!(again, Some(10));
    }

    #[test]
    fn the_switch_and_the_planner_block_it() {
        let mut r = rig();
        r.switch = false;
        for _ in 0..50 {
            assert_eq!(r.step(0.23, false), 0.23);
        }
        r.switch = true;
        r.clock += 1.;
        for _ in 0..30 {
            assert_eq!(r.step(0., true), 0.);
        }
        activate(&mut r);
        r.switch = false;
        assert_eq!(r.step(0., false), 0.);
        assert_eq!(r.session.take_events().last().unwrap()["reason"], "off");
    }

    #[test]
    fn a_straight_road_a_lead_or_a_green_never_start_it() {
        for case in 0..3 {
            let mut r = rig();
            match case {
                0 => r.model.position.y[32] = 1.,
                1 => {
                    r.radar.lead_one.status = true;
                    r.radar.lead_one.d_rel = 40.;
                }
                _ => r.carrot.signal_observation_color = 2,
            }
            for _ in 0..40 {
                assert_eq!(r.step(0., false), 0.);
            }
            assert!(r.session.take_events().is_empty());
        }
    }

    #[test]
    fn the_reduction_stays_within_half_a_metre_per_second_squared() {
        let mut r = rig();
        activate(&mut r);
        let mut out = 0.;
        for _ in 0..50 {
            out = r.step(0.3, false);
            assert!(out >= 0.3 - MAX_REDUCTION - 1e-9);
        }
        assert!((out - (0.3 - MAX_REDUCTION)).abs() < 1e-9);
    }

    // test_signal_model_course.py test_exits_without_rearming
    #[test]
    fn every_veto_ends_it_at_once() {
        type Fault = fn(&mut Rig);
        fn track(f: &mut Frame, path: &str, value: Value) {
            *f.observation.as_mut().unwrap().pointer_mut(path).unwrap() = value;
        }
        let faults: &[Fault] = &[
            |r| r.car.brake_pressed = true,
            |r| r.car.gas_pressed = true,
            |r| r.car.right_blinker = true,
            |r| r.car.steering_angle_deg = 55.,
            |r| r.car.standstill = true,
            |r| r.car.paddle_stop_active = true,
            |r| r.carrot.x_state = XState::E2eStop,
            |r| r.carrot.signal_observation_color = 2,
            |r| r.carrot.traffic_starting_count = 1,
            |r| r.model.velocity.x = vec![20.; 33],
            |r| {
                r.radar.lead_one.status = true;
                r.radar.lead_one.d_rel = 40.;
            },
            |r| r.dt = 0.2,
            |r| r.dt = 0.,
            |r| r.edit_frame = |f| f.actuate = false,
            |r| r.edit_frame = |f| f.fresh = false,
            |r| r.edit_frame = |f| f.observation = None,
            |r| r.edit_frame = |f| track(f, "/timestamp", 99.4.into()),
            |r| r.edit_frame = |f| track(f, "/session", "new".into()),
            |r| r.edit_frame = |f| track(f, "/tracks/0/evidence/raw", "green".into()),
            |r| r.edit_frame = |f| track(f, "/tracks/0", Value::Null),
            |r| r.edit_view = |v| v.force_decel = true,
            |r| r.edit_view = |v| v.experimental = true,
            |r| r.edit_view = |v| v.drive = false,
            |r| r.edit_view = |v| v.long_active = false,
        ];
        for (i, fault) in faults.iter().enumerate() {
            let mut r = rig();
            activate(&mut r);
            fault(&mut r);
            assert_eq!(r.step(0., false), 0., "fault {i}");
            assert!(r.session.run.is_none(), "fault {i}");
            assert_eq!(r.session.take_events().last().unwrap()["phase"], "end");
        }
    }
}
