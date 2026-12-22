//! Port of selfdrive/car/parallax_auto.py: selects the section for
//! CarrotCruiseMode 3. Never issues cruise, steering or turn-signal commands.
use super::CruiseCarrot;
use crate::core::Error;
use openpilot_cereal::{
    car_capnp::{
        car_control,
        car_state::{self, button_event::Type as Button, GearShifter},
    },
    custom_capnp::carrot_man,
    log_capnp::{
        event, live_pose, longitudinal_plan, model_data_v2, radar_state, x_y_z_t_data,
        LaneChangeDirection, LaneChangeState,
    },
};
use openpilot_messaging::state::State;

pub const SECTION: u8 = 1;
pub const OFF: u8 = 2;
pub const CROSSING: u8 = 3;
pub const CURVE: u8 = 4;
pub const STOPPED_LEAD: u8 = 5;
pub const READY: u8 = 6;

macro_rules! service {
    ($function:ident, $name:literal, $variant:ident, $module:ident) => {
        fn $function(sm: &State) -> Result<$module::Reader<'_>, Error> {
            let event::Which::$variant(value) = sm.topic($name)?.event()?.which()? else {
                return Err(Error::Event($name));
            };
            Ok(value?)
        }
    };
}
service!(control, "carControl", CarControl, car_control);
service!(
    plan,
    "longitudinalPlan",
    LongitudinalPlan,
    longitudinal_plan
);
service!(model, "modelV2", ModelV2, model_data_v2);
service!(radar, "radarState", RadarState, radar_state);
service!(live_pose, "livePose", LivePose, live_pose);
service!(navigation, "carrotMan", CarrotMan, carrot_man);

fn fresh(sm: &State, name: &str, now: f64, limit: f64) -> Result<bool, Error> {
    let topic = sm.topic(name)?;
    let age = now - topic.log_mono_time as f64 * 1e-9;
    Ok(topic.seen && topic.valid && topic.alive && 0. <= age && age < limit)
}

fn pose_valid(pose: live_pose::Reader<'_>) -> Result<bool, Error> {
    Ok(pose.get_inputs_o_k()
        && pose.get_sensors_o_k()
        && pose.get_posenet_o_k()
        && pose.get_angular_velocity_device()?.get_valid())
}

fn near_maneuver(
    nav: carrot_man::Reader<'_>,
    speed: f64,
    previous_distance: Option<i32>,
) -> Result<bool, Error> {
    // Only current route guidance. Exclude prepare/canceled ATC, straight and speed-only messages.
    if !(nav.get_external_route_active() || nav.get_vehicle_navi_atc_active())
        || !(1..=4).contains(&nav.get_x_turn_info())
    {
        return Ok(false);
    }
    // With automatic turn control disabled the publisher still supplies TBT but sets atcType to "none".
    if !matches!(
        nav.get_atc_type()?.to_str()?,
        "none" | "turn left" | "turn right" | "fork left" | "fork right" | "atc left" | "atc right"
    ) {
        return Ok(false);
    }
    let approach = (speed * 6.).clamp(35., 120.);
    // Braking on approach should not push the same point back outside the entry window.
    let limit = previous_distance.map_or(approach, |d| approach.max(f64::from(d) + 10.));
    let distance = nav.get_x_dist_to_turn();
    Ok(0 < distance && f64::from(distance) <= limit)
}

/// Finishes an already selected maneuver, without initiating one after the TBT point.
struct ManeuverExit {
    kind: i32,
    started: f64,
    last: f64,
    distance: f64,
    turning: bool,
    straight_since: Option<f64>,
}
impl ManeuverExit {
    fn new(kind: i32, now: f64) -> Self {
        Self {
            kind,
            started: now,
            last: now,
            distance: 0.,
            turning: false,
            straight_since: None,
        }
    }
    fn continuing(
        &mut self,
        cs: car_state::Reader<'_>,
        sm: &State,
        now: f64,
    ) -> Result<bool, Error> {
        let speed = f64::from(cs.get_v_ego());
        self.distance += speed * (now - self.last);
        self.last = now;
        let elapsed = now - self.started;
        if elapsed >= 8. || self.distance >= 65. || cs.get_standstill() || speed < 0.3 {
            return Ok(false);
        }
        if matches!(self.kind, 3 | 4) {
            if !fresh(sm, "modelV2", now, 0.15)? {
                return Ok(false);
            }
            let meta = model(sm)?.get_meta()?;
            let direction = if self.kind == 3 {
                LaneChangeDirection::Left
            } else {
                LaneChangeDirection::Right
            };
            return Ok(meta.get_lane_change_direction()? == direction
                && matches!(
                    meta.get_lane_change_state()?,
                    LaneChangeState::LaneChangeStarting | LaneChangeState::LaneChangeFinishing
                ));
        }
        if !fresh(sm, "livePose", now, 0.15)? {
            return Ok(false);
        }
        let pose = live_pose(sm)?;
        if !pose_valid(pose)? {
            return Ok(false);
        }
        let sign = if self.kind == 1 { 1. } else { -1. };
        // Device yaw is positive to the right, steering wheel angle to the left.
        let yaw = -sign * f64::from(pose.get_angular_velocity_device()?.get_z()).to_degrees();
        let angle = sign * f64::from(cs.get_steering_angle_deg());
        if !(yaw.is_finite() && angle.is_finite()) || yaw < -5. || angle < -20. {
            return Ok(false);
        }
        if yaw >= 5. && angle >= 15. {
            self.turning = true;
        }
        if !self.turning {
            // Navigation can switch to the next instruction just before the car starts turning.
            return Ok(elapsed < 1.5 && self.distance < 12.);
        }
        if yaw.abs() > 3. || angle.abs() > 12. {
            self.straight_since = None;
            return Ok(true);
        }
        Ok(now - *self.straight_since.get_or_insert(now) < 0.5)
    }
}

fn predicts_braking(velocity: x_y_z_t_data::Reader<'_>, speed: f64) -> Result<bool, Error> {
    let times: Vec<f64> = velocity.get_t()?.iter().map(f64::from).collect();
    let values: Vec<f64> = velocity.get_x()?.iter().map(f64::from).collect();
    if times.len() != values.len()
        || times.len() < 3
        || times[0] != 0.
        || times[times.len() - 1] < 5.
        || !times.iter().chain(&values).all(|v| v.is_finite())
        || times.windows(2).any(|pair| pair[0] >= pair[1])
        || (values[0] - speed).abs() >= 5. / 3.6
    {
        return Ok(false);
    }
    // The checks above keep 3 s and 5 s inside the forecast.
    let loss = |t: f64| {
        let i = times.partition_point(|&time| time < t);
        let f = (t - times[i - 1]) / (times[i] - times[i - 1]);
        values[0] - (values[i - 1] + f * (values[i] - values[i - 1]))
    };
    Ok(loss(3.) >= 4. / 3.6 && loss(5.) >= 8. / 3.6)
}

/// Demands a sustained speed prediction AND an independent target, never a speed drop alone.
#[derive(Default)]
struct Approach {
    frame: Option<u64>,
    /// Section and target: the radar track, or the curve's direction.
    key: Option<(u8, i32)>,
    since: u64,
    forecast_since: Option<u64>,
}
impl Approach {
    fn update(
        &mut self,
        cs: car_state::Reader<'_>,
        sm: &State,
        now: f64,
        curves: bool,
    ) -> Result<u8, Error> {
        let plan = plan(sm)?;
        let speed = f64::from(cs.get_v_ego());
        let frame = sm.topic("modelV2")?.log_mono_time;
        if self.frame != Some(frame) {
            if self
                .frame
                .and_then(|previous| frame.checked_sub(previous))
                .is_none_or(|gap| gap >= 150_000_000)
            {
                self.key = None;
                self.forecast_since = None;
            }
            self.frame = Some(frame);
            if !predicts_braking(model(sm)?.get_velocity()?, speed)? {
                self.forecast_since = None;
            } else if self.forecast_since.is_none() {
                self.forecast_since = Some(frame);
            }
        }
        let forecast_since = match self.forecast_since {
            Some(since)
                if (25. ..82.).contains(&(speed * 3.6))
                    && !plan.get_should_stop()
                    && plan.get_signal_assist_action() == 0
                    && plan.get_traffic_state() != 1
                    && !matches!(plan.get_signal_observation_color(), 1 | 3) =>
            {
                since
            }
            _ => {
                self.key = None;
                return Ok(0);
            }
        };
        let lead = radar(sm)?.get_lead_one()?;
        let mut key = None;
        if lead.get_status() {
            let [distance, v_lead, v_rel] =
                [lead.get_d_rel(), lead.get_v_lead(), lead.get_v_rel()].map(f64::from);
            if lead.get_radar()
                && lead.get_radar_track_id() >= 0
                && 4. < distance
                && distance <= 80.
                && v_lead.abs() < 2.
                && -speed - 3. < v_rel
                && v_rel < -2.
                && (speed + v_rel - v_lead).abs() < 3.
            {
                key = Some((STOPPED_LEAD, lead.get_radar_track_id()));
            }
        } else if curves && !plan.get_has_lead() && fresh(sm, "carrotMan", now, 0.3)? {
            let limit = f64::from(navigation(sm)?.get_v_turn_speed());
            if 0. < limit.abs() && limit.abs() <= speed * 3.6 + 5. {
                key = Some((CURVE, i32::from(limit > 0.)));
            }
        }
        if key != self.key {
            self.key = key;
            self.since = frame;
        }
        // Radar often confirms a vehicle after the speed prediction has already fallen.
        Ok(match key {
            Some((section, _))
                if frame - self.since >= 250_000_000 && frame - forecast_since >= 500_000_000 =>
            {
                section
            }
            _ => 0,
        })
    }
}

/// Observes a guarded departure. Never authorizes or initiates one.
#[derive(Default)]
struct Crossing {
    red: Option<f64>,
    green: Option<f64>,
    started: Option<f64>,
    last: f64,
    straight: Option<f64>,
    distance: f64,
}
impl Crossing {
    fn update(&mut self, cs: car_state::Reader<'_>, sm: &State, now: f64) -> Result<u8, Error> {
        let p = plan(sm)?;
        let speed = f64::from(cs.get_v_ego());
        let standstill = cs.get_standstill();
        let (traffic, action, color) = (
            p.get_traffic_state(),
            p.get_signal_assist_action(),
            p.get_signal_observation_color(),
        );
        if p.get_signal_detection_suspended()
            || p.get_has_lead()
            || radar(sm)?.get_lead_one()?.get_status()
        {
            *self = Self::default();
            return Ok(0);
        }
        if traffic == 1 || action == 1 || matches!(color, 1 | 3) {
            self.green = None;
            self.started = None;
            if standstill
                && speed.abs() < 0.1
                && traffic == 1
                && p.get_x_state() == 5
                && color == 1
                && action == 1
            {
                self.red = Some(now);
            } else if !standstill || color == 3 {
                self.red = None;
            }
            return Ok(0);
        }
        let green = if let Some(green) = self.green {
            green
        } else {
            if self.red.is_none_or(|red| now - red > 3.)
                || action != 3
                || traffic != 2
                || color != 2
                || speed >= 5. / 3.6
            {
                return Ok(0);
            }
            self.red = None;
            self.green = Some(now);
            now
        };
        let started = if let Some(started) = self.started {
            started
        } else {
            if now - green > 4. || action == 2 || (standstill && action != 3) {
                *self = Self::default();
                return Ok(0);
            }
            if standstill || speed < 5. / 3.6 || p.get_should_stop() {
                return Ok(0);
            }
            self.started = Some(now);
            self.last = now;
            self.distance = 0.;
            self.straight = None;
            now
        };
        let pose = live_pose(sm)?;
        let yaw = f64::from(pose.get_angular_velocity_device()?.get_z())
            .to_degrees()
            .abs();
        let angle = f64::from(cs.get_steering_angle_deg()).abs();
        self.distance += speed * (now - self.last);
        self.last = now;
        // `straight`: a NaN yaw or angle must end the crossing.
        let straight = yaw <= 8. && angle <= 25.;
        if standstill
            || speed < 0.3
            || p.get_should_stop()
            || !control(sm)?.get_lat_active()
            || !fresh(sm, "livePose", now, 0.15)?
            || !pose_valid(pose)?
            || !straight
            || now - started >= 9.
            || self.distance >= 65.
        {
            *self = Self::default();
            return Ok(0);
        }
        if self.distance < 35. || yaw > 3. || angle > 12. {
            self.straight = None;
        } else if now - *self.straight.get_or_insert(now) >= 0.5 {
            *self = Self::default();
            return Ok(0);
        }
        Ok(if now - started >= 0.2 { CROSSING } else { 0 })
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Source {
    Turn(i32),
    Signal,
}

pub struct ParallaxAuto {
    paused: bool,
    crossing: Crossing,
    approach: Approach,
    last_update: Option<f64>,
    since: f64,
    nearest: Option<i32>,
    exit: Option<ManeuverExit>,
    source: Option<Source>,
    active: bool,
}
impl Default for ParallaxAuto {
    fn default() -> Self {
        Self::new(true)
    }
}
impl ParallaxAuto {
    fn new(paused: bool) -> Self {
        Self {
            paused,
            crossing: Crossing::default(),
            approach: Approach::default(),
            last_update: None,
            since: 0.,
            nearest: None,
            exit: None,
            source: None,
            active: false,
        }
    }
    fn reset(&mut self) {
        *self = Self::new(self.paused);
    }
    fn clear_section(&mut self) {
        self.nearest = None;
        self.exit = None;
        self.source = None;
        self.active = false;
    }
    pub fn toggle_pause(&mut self) {
        *self = Self::new(!self.paused);
    }

    /// `state`. `held`: card's own soft hold, cancel latch or cruise-off
    /// request of this frame, which the carState under construction lacks.
    fn state(
        &mut self,
        cs: car_state::Reader<'_>,
        sm: &State,
        now: f64,
        curves: bool,
        held: bool,
    ) -> Result<u8, Error> {
        Ok(match self.update(cs, sm, now, curves, held)? {
            0 => READY,
            section => section,
        })
    }

    fn update(
        &mut self,
        cs: car_state::Reader<'_>,
        sm: &State,
        now: f64,
        curves: bool,
        held: bool,
    ) -> Result<u8, Error> {
        if self.paused {
            return Ok(OFF);
        }
        if self
            .last_update
            .is_some_and(|last| !(0. ..0.15).contains(&(now - last)))
        {
            self.reset();
        }
        self.last_update = Some(now);
        let cc = control(sm)?;
        let speed = f64::from(cs.get_v_ego());
        if !cs.get_can_valid()
            || cs.get_gear_shifter()? != GearShifter::Drive
            || !speed.is_finite()
            || (speed < 0. && !(cs.get_standstill() && speed >= -0.002 && cs.get_v_ego_raw() == 0.))
            || cs.get_gas_pressed()
            || cs.get_brake_pressed()
            || held
            || cs.get_brake_hold_active()
            || cs.get_parking_brake()
            || cs.get_steering_pressed()
            || !cc.get_enabled()
            || !cc.get_long_active()
            || !fresh(sm, "carControl", now, 0.15)?
            || !fresh(sm, "longitudinalPlan", now, 0.15)?
            || cs
                .get_button_events()?
                .iter()
                .any(|b| b.get_type() == Ok(Button::Cancel))
        {
            self.reset();
            return Ok(0);
        }
        let plan = plan(sm)?;
        let mut source = None;
        if fresh(sm, "carrotMan", now, 0.3)? {
            let nav = navigation(sm)?;
            let (turn, distance) = (nav.get_x_turn_info(), nav.get_x_dist_to_turn());
            let same_turn = self.source == Some(Source::Turn(turn));
            let previous = self.nearest.filter(|_| self.active && same_turn);
            // A few positive metres after crossing zero may be GPS jitter, not another turn.
            let same_exit = self.exit.is_some() && same_turn && distance <= 15;
            if !same_exit && near_maneuver(nav, speed, previous)? {
                self.exit = None;
                source = Some(Source::Turn(turn));
                self.nearest = Some(previous.map_or(distance, |d| d.min(distance)));
            } else if let (true, Some(nearest), Some(Source::Turn(kind))) =
                (self.active, self.nearest, self.source)
            {
                if nearest <= 15
                    && (nav.get_external_route_active() || nav.get_vehicle_navi_atc_active())
                    && !nav.get_atc_type()?.to_str()?.contains("canceled")
                    && (self.exit.is_some()
                        || distance <= 0
                        || !same_turn
                        || distance > nearest + 10)
                    && self
                        .exit
                        .get_or_insert_with(|| ManeuverExit::new(kind, now))
                        .continuing(cs, sm, now)?
                {
                    source = self.source;
                }
            }
        }
        // A clear road can produce a green prediction. Require an actual red-light stop plan.
        if source.is_none() && plan.get_traffic_state() == 1 && matches!(plan.get_x_state(), 3 | 5)
        {
            source = Some(Source::Signal);
            self.nearest = None;
            self.exit = None;
        }
        let mut extra = 0;
        if matches!(source, Some(Source::Turn(_)))
            || plan.get_fcw()
            || cs.get_left_blinker()
            || cs.get_right_blinker()
            || !fresh(sm, "modelV2", now, 0.15)?
            || !fresh(sm, "radarState", now, 0.15)?
            || model(sm)?.get_meta()?.get_lane_change_state()? != LaneChangeState::Off
        {
            self.crossing = Crossing::default();
            self.approach = Approach::default();
        } else {
            extra = self.crossing.update(cs, sm, now)?;
            if self.crossing.green.is_none() {
                extra = self.approach.update(cs, sm, now, curves)?;
            } else {
                self.approach = Approach::default();
            }
        }
        if source.is_none() {
            self.clear_section();
            return Ok(extra);
        }
        if source != self.source {
            self.source = source;
            self.since = now;
        }
        // Debounce entry, but never extend a stale or canceled request.
        self.active |= now - self.since >= 0.2;
        Ok(if self.active { SECTION } else { 0 })
    }
}

/// CarrotCruiseMode: 0 legacy, 1 and 2 Parallax while Carrot Cruise is on, 3 automatic sections.
#[derive(Default)]
pub struct CarrotMode {
    pub mode: i32,
    pub auto: ParallaxAuto,
    curves: bool,
    /// carState.parallaxAutoState of this frame.
    pub state: u8,
}
impl CruiseCarrot {
    /// The CarrotCruiseMode part of `update_params`, after LfaButtonMode.
    pub(super) fn update_carrot_mode(&mut self) -> Result<(), Error> {
        let mode = self.int("CarrotCruiseMode")?;
        let previous = std::mem::replace(&mut self.s.parallax.mode, mode);
        if mode != previous && (mode == 3 || previous == 3) {
            self.s.parallax.auto = ParallaxAuto::default();
            self.s.carrot_cruise_active = false;
        }
        if mode == 3 && self.s._lfa_button_mode != 2 {
            self.s.parallax.auto = ParallaxAuto::default();
        }
        self.s.parallax.curves = mode == 3 && matches!(self.int("TurnSpeedControlMode")?, 1 | 2);
        Ok(())
    }

    /// A speed adjustment keeps Carrot Cruise only while engaged in modes 1 and 2.
    pub(super) fn keep_carrot(&self, enabled: bool) -> bool {
        self.s.carrot_cruise_active && enabled && matches!(self.s.parallax.mode, 1 | 2)
    }

    pub(super) fn lfa_carrot(&mut self) {
        match self.s.parallax.mode {
            // Let the driver deselect Parallax even while the model is unavailable.
            3 => self.s.parallax.auto.toggle_pause(),
            1 | 2 => self.s.carrot_cruise_active = !self.s.carrot_cruise_active,
            _ => self.s.carrot_cruise_active = true,
        }
    }

    pub(super) fn update_parallax_state(
        &mut self,
        cs: car_state::Reader<'_>,
        sm: &State,
        now: f64,
    ) -> Result<(), Error> {
        let held = self.s._soft_hold_active != 0
            || self.s._cruise_cancel_state
            || self.s._activate_cruise < 0;
        let parallax = &mut self.s.parallax;
        parallax.state = if parallax.mode == 3 {
            parallax.auto.state(cs, sm, now, parallax.curves, held)?
        } else {
            0
        };
        Ok(())
    }
}

/// Scenarios of selfdrive/car/tests/test_parallax_auto.py and the
/// CarrotCruiseMode part of test_carrot_cruise_buttons.py.
#[cfg(test)]
mod tests {
    use super::{super::pedals::tests::cruise, *};
    use crate::cruise::Number;

    type Message = capnp::message::Builder<capnp::message::HeapAllocator>;

    struct Scene {
        car: Message,
        topics: Vec<(&'static str, Message)>,
        sm: State,
        auto: ParallaxAuto,
        now: f64,
        held: bool,
    }
    macro_rules! edit {
        ($function:ident, $name:literal, $variant:ident, $module:ident) => {
            fn $function(&mut self, change: impl FnOnce($module::Builder<'_>)) {
                let event::Which::$variant(value) = self.topic($name).which().unwrap() else {
                    panic!()
                };
                change(value.unwrap());
            }
        };
    }
    impl Scene {
        fn new() -> Self {
            let mut scene = Self {
                car: Message::new_default(),
                topics: [
                    "carControl",
                    "livePose",
                    "longitudinalPlan",
                    "carrotMan",
                    "radarState",
                    "modelV2",
                ]
                .map(|name| (name, Message::new_default()))
                .into(),
                sm: subscriptions(),
                auto: ParallaxAuto::new(false),
                now: 10.,
                held: false,
            };
            for (name, message) in &mut scene.topics {
                let mut event = message.init_root::<event::Builder<'_>>();
                event.set_valid(true);
                match *name {
                    "carControl" => {
                        let mut cc = event.init_car_control();
                        cc.set_enabled(true);
                        cc.set_long_active(true);
                        cc.set_lat_active(true);
                    }
                    "livePose" => {
                        let mut pose = event.init_live_pose();
                        pose.set_inputs_o_k(true);
                        pose.set_sensors_o_k(true);
                        pose.set_posenet_o_k(true);
                        pose.init_angular_velocity_device().set_valid(true);
                    }
                    "longitudinalPlan" => event.init_longitudinal_plan().set_x_state(1),
                    "carrotMan" => {
                        let mut nav = event.init_carrot_man();
                        nav.set_external_route_active(true);
                        nav.set_atc_type("turn left");
                        nav.set_x_turn_info(1);
                        nav.set_x_dist_to_turn(200);
                    }
                    "radarState" => {
                        event.init_radar_state();
                    }
                    _ => {
                        event.init_model_v2();
                    }
                }
            }
            let mut cs = scene.car.init_root::<car_state::Builder<'_>>();
            cs.set_can_valid(true);
            cs.set_gear_shifter(GearShifter::Drive);
            cs.set_v_ego(15.);
            scene
        }
        fn topic(&mut self, name: &str) -> event::Builder<'_> {
            let (_, message) = self.topics.iter_mut().find(|(n, _)| *n == name).unwrap();
            message.get_root().unwrap()
        }
        fn cs(&mut self) -> car_state::Builder<'_> {
            self.car.get_root().unwrap()
        }
        edit!(cc, "carControl", CarControl, car_control);
        edit!(pose, "livePose", LivePose, live_pose);
        edit!(
            plan,
            "longitudinalPlan",
            LongitudinalPlan,
            longitudinal_plan
        );
        edit!(nav, "carrotMan", CarrotMan, carrot_man);
        edit!(radar, "radarState", RadarState, radar_state);
        edit!(model, "modelV2", ModelV2, model_data_v2);

        fn distance(&mut self, metres: i32) {
            self.nav(|mut n| n.set_x_dist_to_turn(metres));
        }
        fn yaw(&mut self, degrees: f32) {
            self.pose(|p| {
                p.get_angular_velocity_device()
                    .unwrap()
                    .set_z(degrees.to_radians());
            });
        }
        fn lane_change(&mut self, state: LaneChangeState, direction: LaneChangeDirection) {
            self.model(|m| {
                let mut meta = m.get_meta().unwrap();
                meta.set_lane_change_state(state);
                meta.set_lane_change_direction(direction);
            });
        }
        /// (trafficState, xState, observed colour, assist action)
        fn signal(&mut self, traffic: i32, state: i32, color: u8, action: u8) {
            self.plan(|mut p| {
                p.set_traffic_state(traffic);
                p.set_x_state(state);
                p.set_signal_observation_color(color);
                p.set_signal_assist_action(action);
            });
        }
        fn forecast(&mut self, t: &[f32], x: &[f32]) {
            self.model(|m| {
                let mut velocity = m.get_velocity().unwrap();
                velocity.set_t(t).unwrap();
                velocity.set_x(x).unwrap();
            });
        }

        fn update(&mut self) -> u8 {
            let cs = self.car.get_root_as_reader().unwrap();
            self.auto
                .update(cs, &self.sm, self.now, true, self.held)
                .unwrap()
        }
        fn step_stale(&mut self, stale: &str) -> u8 {
            self.now += 0.05;
            let now = self.now;
            let messages: Vec<_> = self
                .topics
                .iter_mut()
                .map(|(name, message)| {
                    let stamp = if *name == stale { now - 1. } else { now };
                    let mut event = message.get_root::<event::Builder<'_>>().unwrap();
                    event.set_log_mono_time((stamp * 1e9) as u64);
                    capnp::serialize::write_message_to_words(message)
                })
                .collect();
            self.sm.update(now, &messages).unwrap();
            self.update()
        }
        fn step(&mut self) -> u8 {
            self.step_stale("")
        }
        fn enter(&mut self) {
            assert_eq!(self.step(), 0);
            for _ in 0..5 {
                self.step();
            }
            assert!(self.auto.active);
        }
        fn idle(&mut self, steps: usize) -> bool {
            (0..steps).all(|_| self.step() == 0)
        }
        /// A selected maneuver that has just reached its TBT point.
        fn at_point(kind: i32) -> Self {
            let mut s = Self::new();
            s.nav(|mut n| {
                n.set_x_turn_info(kind);
                n.set_x_dist_to_turn(8);
                n.set_atc_type(match kind {
                    1 => "turn left",
                    2 => "turn right",
                    3 => "fork left",
                    _ => "fork right",
                });
            });
            s.cs().set_v_ego(6.);
            s.enter();
            s.distance(0);
            s
        }
        /// Stopped at a light which turned green, then driven off.
        fn departed(red: bool, confirmed: bool) -> Self {
            let mut s = Self::new();
            s.cs().set_v_ego(-0.00001);
            s.cs().set_standstill(true);
            let seen = u8::from(red);
            s.signal(1, 5, seen, seen);
            s.plan(|mut p| p.set_should_stop(true));
            s.enter();
            s.signal(2, 2, 2, if confirmed { 3 } else { 0 });
            assert_eq!(s.step(), 0);
            s.plan(|mut p| p.set_should_stop(false));
            assert!(s.idle(12));
            s.cs().set_standstill(false);
            s.cs().set_v_ego(1.);
            assert_eq!(s.step(), 0);
            s.plan(|mut p| p.set_signal_assist_action(0));
            s.cs().set_v_ego(6.);
            s
        }
        /// A predicted slowdown for a curve or a stationary radar lead.
        fn approach(stationary: bool) -> Self {
            let mut s = Self::new();
            s.forecast(&[0., 2., 4., 6.], &[15., 14., 13., 11.]);
            s.nav(|mut n| n.set_v_turn_speed(-50));
            if stationary {
                s.radar(|r| {
                    let mut lead = r.init_lead_one();
                    lead.set_status(true);
                    lead.set_radar(true);
                    lead.set_v_lead(0.2);
                    lead.set_v_rel(-14.8);
                    lead.set_radar_track_id(42);
                    lead.set_d_rel(70.);
                });
            }
            s
        }
        fn lead(&mut self, change: impl FnOnce(radar_state::lead_data::Builder<'_>)) {
            self.radar(|r| change(r.get_lead_one().unwrap()));
        }
    }
    fn subscriptions() -> State {
        State::new(&crate::core::SERVICES, Default::default()).unwrap()
    }

    #[test]
    fn a_route_maneuver_is_selected_on_approach_and_left_at_its_point() {
        for (turn, kind) in [
            (1, "turn left"),
            (2, "turn right"),
            (3, "fork left"),
            (4, "fork right"),
            (1, "atc left"),
            (2, "atc right"),
        ] {
            for stock in [true, false] {
                let mut s = Scene::new();
                s.nav(|mut n| {
                    n.set_vehicle_navi_atc_active(stock);
                    n.set_external_route_active(!stock);
                    n.set_x_turn_info(turn);
                    n.set_atc_type(kind);
                });
                assert!(s.idle(10));
                s.distance(90);
                s.enter();
                s.distance(93);
                assert_eq!(s.step(), SECTION);
                s.distance(0);
                assert_eq!(s.step(), 0, "{kind} {stock}");
                s.distance(-5);
                assert_eq!(s.step(), 0);
            }
        }
    }

    #[test]
    fn tbt_without_turn_control_survives_braking_but_not_a_new_distant_point() {
        let mut s = Scene::new();
        s.nav(|mut n| n.set_atc_type("none"));
        s.distance(88);
        s.enter();
        s.cs().set_v_ego(6.);
        s.distance(77);
        assert_eq!(s.step(), SECTION);
        s.distance(95);
        assert_eq!(s.step(), 0);
    }

    #[test]
    fn a_turn_continues_past_its_point_until_heading_and_wheel_settle() {
        for (kind, sign) in [(1, 1.), (2, -1.)] {
            let mut s = Scene::at_point(kind);
            assert_eq!(s.step(), SECTION);
            s.distance(-2);
            let section = |s: &mut Scene, steps: usize| {
                for _ in 0..steps {
                    assert_eq!(s.step(), SECTION);
                }
            };
            section(&mut s, 9);
            s.cs().set_steering_angle_deg(sign * 80.);
            s.yaw(-sign * 25.);
            s.nav(|mut n| {
                n.set_x_turn_info(2);
                n.set_x_dist_to_turn(300);
                n.set_atc_type("turn right prepare");
            });
            section(&mut s, 55);
            s.cs().set_steering_angle_deg(0.);
            section(&mut s, 12);
            s.yaw(0.);
            section(&mut s, 8);
            s.cs().set_steering_angle_deg(sign * 25.);
            section(&mut s, 1);
            s.cs().set_steering_angle_deg(0.);
            section(&mut s, 10);
            s.step();
            assert_eq!(s.step(), 0);
        }
    }

    #[test]
    fn a_turn_exit_is_bounded_in_time_and_distance() {
        for (speed, turning, limit) in [
            (6., false, 1.5),
            (15., false, 0.8),
            (4., true, 8.),
            (13., true, 5.),
        ] {
            let mut s = Scene::at_point(1);
            s.cs().set_v_ego(speed);
            if turning {
                s.cs().set_steering_angle_deg(65.);
                s.yaw(-14.3);
            }
            let start = s.now + 0.05;
            for _ in 0..180 {
                if s.step() == 0 {
                    break;
                }
            }
            let elapsed = s.now - start;
            assert!(limit - 0.001 <= elapsed && elapsed <= limit + 0.051);
            assert_eq!(s.step(), 0);
        }
    }

    #[test]
    fn zero_crossing_jitter_cannot_restart_the_turn_timer() {
        let mut s = Scene::at_point(1);
        for i in 0..34 {
            s.distance(i % 2);
            s.step();
        }
        assert!(!s.auto.active);
    }

    #[test]
    fn a_turn_extension_has_no_priority_over_vetoes() {
        for condition in [
            "livePose",
            "invalid",
            "brake",
            "cancel",
            "stopped",
            "opposite",
            "nan",
            "off_route",
            "lfa",
        ] {
            let mut s = Scene::at_point(1);
            s.cs().set_steering_angle_deg(80.);
            s.yaw(-11.5);
            assert_eq!(s.step(), SECTION);
            match condition {
                "invalid" => s.pose(|mut p| p.set_sensors_o_k(false)),
                "brake" => s.cs().set_brake_pressed(true),
                "cancel" => s.nav(|mut n| n.set_atc_type("turn left canceled")),
                "stopped" => s.cs().set_standstill(true),
                "opposite" => s.cs().set_steering_angle_deg(-60.),
                "nan" => s.yaw(f32::NAN),
                "off_route" => s.nav(|mut n| n.set_external_route_active(false)),
                "lfa" => s.auto.toggle_pause(),
                _ => (),
            }
            assert_ne!(s.step_stale(condition), SECTION, "{condition}");
            assert_ne!(s.step(), SECTION, "{condition}");
        }
    }

    #[test]
    fn a_fork_exit_only_follows_a_matching_lane_change() {
        use LaneChangeDirection::{Left, None, Right};
        use LaneChangeState::{LaneChangeFinishing, LaneChangeStarting, Off, PreLaneChange};
        for (kind, direction) in [(3, Left), (4, Right)] {
            let mut s = Scene::at_point(kind);
            for (phase, expected) in [
                (LaneChangeStarting, SECTION),
                (LaneChangeFinishing, SECTION),
                (Off, 0),
            ] {
                s.lane_change(phase, direction);
                assert_eq!(s.step(), expected);
            }
            for (phase, side, stale) in [
                (PreLaneChange, direction, ""),
                (LaneChangeStarting, None, ""),
                (LaneChangeFinishing, direction, "modelV2"),
            ] {
                let mut s = Scene::at_point(kind);
                s.lane_change(phase, side);
                assert_eq!(s.step_stale(stale), 0);
            }
        }
    }

    #[test]
    fn an_interrupted_approach_needs_a_new_confirmation() {
        let mut s = Scene::new();
        s.distance(40);
        s.enter();
        s.now += 0.5;
        assert_eq!(s.step(), 0);
        s.enter();
    }

    #[test]
    fn a_signal_section_needs_a_red_light_stop_plan() {
        let mut s = Scene::new();
        for (traffic, state) in [(2, 2), (1, 1), (0, 3), (1, 0)] {
            s.signal(traffic, state, 0, 0);
            assert!(s.idle(8));
        }
        s.signal(1, 3, 0, 0);
        s.enter();
        s.signal(1, 5, 0, 0);
        assert_eq!(s.step(), SECTION);
        s.signal(2, 5, 0, 0);
        assert_eq!(s.step(), 0);
    }

    #[test]
    fn every_veto_ends_the_section_at_once_and_blocks_reentry() {
        for condition in [
            "longitudinalPlan",
            "carControl",
            "carrotMan",
            "invalid",
            "unseen",
            "unavailable",
            "turn left prepare",
            "turn left canceled",
            "straight",
            "off_route",
            "cruise_off",
            "long_off",
            "cancel",
            "gas",
            "brake",
            "steering",
            "brake_hold",
            "parking",
            "held",
            "can",
            "park",
            "lfa",
        ] {
            let mut s = Scene::new();
            s.distance(45);
            s.enter();
            match condition {
                "invalid" => s.topic("carrotMan").set_valid(false),
                "unseen" | "unavailable" => {
                    let missing = if condition == "unseen" {
                        "carrotMan"
                    } else {
                        "longitudinalPlan"
                    };
                    s.topics.retain(|(name, _)| *name != missing);
                    s.sm = subscriptions();
                }
                "turn left prepare" | "turn left canceled" => {
                    s.nav(|mut n| n.set_atc_type(condition));
                }
                "straight" => s.nav(|mut n| {
                    n.set_x_turn_info(5);
                    n.set_atc_type("straight");
                }),
                "off_route" => s.nav(|mut n| n.set_external_route_active(false)),
                "cruise_off" => s.cc(|mut c| c.set_enabled(false)),
                "long_off" => s.cc(|mut c| c.set_long_active(false)),
                "cancel" => s.cs().init_button_events(1).get(0).set_type(Button::Cancel),
                "gas" => s.cs().set_gas_pressed(true),
                "brake" => s.cs().set_brake_pressed(true),
                "steering" => s.cs().set_steering_pressed(true),
                "brake_hold" => s.cs().set_brake_hold_active(true),
                "parking" => s.cs().set_parking_brake(true),
                "held" => s.held = true,
                "can" => s.cs().set_can_valid(false),
                "park" => s.cs().set_gear_shifter(GearShifter::Park),
                "lfa" => s.auto.toggle_pause(),
                _ => (),
            }
            let expected = if condition == "lfa" { OFF } else { 0 };
            for _ in 0..10 {
                assert_eq!(s.step_stale(condition), expected, "{condition}");
            }
        }
    }

    #[test]
    fn it_boots_off_and_is_ready_only_after_the_lfa_button() {
        let state = |s: &mut Scene| {
            let cs = s.car.get_root_as_reader().unwrap();
            s.auto.state(cs, &s.sm, s.now, true, false).unwrap()
        };
        let mut s = Scene::new();
        s.auto = ParallaxAuto::default();
        s.distance(30);
        for _ in 0..20 {
            assert_eq!(s.step(), OFF);
        }
        s.auto.toggle_pause();
        s.cc(|mut c| c.set_enabled(false));
        assert_eq!(state(&mut s), READY);
        s.cc(|mut c| c.set_enabled(true));
        s.enter();
        s.auto.toggle_pause();
        assert_eq!(s.step(), OFF);
        s.auto.toggle_pause();
        s.distance(500);
        s.step();
        assert_eq!(state(&mut s), READY);
    }

    #[test]
    fn green_or_motion_alone_never_select_a_crossing() {
        for (red, confirmed) in [(false, false), (false, true), (true, false)] {
            assert!(Scene::departed(red, confirmed).idle(50));
        }
    }

    #[test]
    fn a_crossing_is_bounded_and_not_reentered() {
        for (speed, angle, expected) in [
            (6., 0., 35. / 6. + 0.5),
            (2., 0., 9.),
            (12., 17., 65. / 12.),
        ] {
            let mut s = Scene::departed(true, true);
            s.cs().set_v_ego(speed);
            s.cs().set_steering_angle_deg(angle);
            let start = s.now + 0.05;
            for _ in 0..6 {
                s.step();
            }
            assert_eq!(s.step(), CROSSING);
            for _ in 0..190 {
                if s.step() == 0 {
                    break;
                }
            }
            let elapsed = s.now - start;
            assert!(expected - 0.01 <= elapsed && elapsed < expected + 0.11);
            assert!(s.idle(10));
        }
    }

    #[test]
    fn every_block_ends_a_crossing() {
        for block in [
            "gas",
            "brake",
            "blinker",
            "steering",
            "held",
            "lat",
            "fcw",
            "lead",
            "stop",
            "suspended",
            "action",
            "radarState",
            "livePose",
            "modelV2",
            "lfa",
            "gap",
        ] {
            let mut s = Scene::departed(true, true);
            for _ in 0..6 {
                s.step();
            }
            assert_eq!(s.step(), CROSSING);
            match block {
                "gas" => s.cs().set_gas_pressed(true),
                "brake" => s.cs().set_brake_pressed(true),
                "blinker" => s.cs().set_left_blinker(true),
                "steering" => s.cs().set_steering_pressed(true),
                "held" => s.held = true,
                "lat" => s.cc(|mut c| c.set_lat_active(false)),
                "fcw" => s.plan(|mut p| p.set_fcw(true)),
                "lead" => s.plan(|mut p| p.set_has_lead(true)),
                "stop" => s.plan(|mut p| p.set_should_stop(true)),
                "suspended" => s.plan(|mut p| p.set_signal_detection_suspended(true)),
                "action" => s.plan(|mut p| p.set_signal_assist_action(1)),
                "lfa" => s.auto.toggle_pause(),
                "gap" => s.now += 0.3,
                _ => (),
            }
            assert_ne!(s.step_stale(block), CROSSING, "{block}");
            assert_ne!(s.step(), CROSSING, "{block}");
        }
    }

    #[test]
    fn braking_needs_a_sustained_forecast_and_a_confirmed_target() {
        for stationary in [true, false] {
            let mut s = Scene::approach(stationary);
            assert!(s.idle(10));
            s.step();
            assert_eq!(s.step(), if stationary { STOPPED_LEAD } else { CURVE });
            if stationary {
                s.lead(|mut l| l.set_radar_track_id(43));
            } else {
                s.nav(|mut n| n.set_v_turn_speed(250));
            }
            assert_eq!(s.step(), 0);
            assert_eq!(s.step_stale("modelV2"), 0);
        }
    }

    #[test]
    fn bad_approach_inputs_never_select_a_section() {
        let (t, x) = ([0., 2., 4., 6.], [15., 14., 13., 11.]);
        for block in [
            "speed",
            "far",
            "radar",
            "radarState",
            "mixed",
            "nan",
            "time",
            "missing",
            "moving",
            "blinker",
        ] {
            let mut s = Scene::approach(true);
            match block {
                "speed" => s.forecast(&t, &[15.; 4]),
                "far" => s.lead(|mut l| l.set_d_rel(81.)),
                "radar" => s.lead(|mut l| l.set_radar(false)),
                "mixed" => s.plan(|mut p| p.set_signal_observation_color(3)),
                "nan" => s.forecast(&t, &[15., 14., f32::NAN, 11.]),
                "time" => s.forecast(&[0., 2., 2., 6.], &x),
                "missing" => s.forecast(&[], &x),
                "moving" => s.lead(|mut l| l.set_v_lead(5.)),
                "blinker" => s.cs().set_left_blinker(true),
                _ => (),
            }
            for _ in 0..22 {
                assert_eq!(s.step_stale(block), 0, "{block}");
            }
        }
    }

    /// `make_cruise_helper`, engaged at 70 km/h with LfaButtonMode 2.
    fn helper(mode: i32, button_mode: i32) -> CruiseCarrot {
        let mut c = cruise();
        c.s.auto_cruise_control = 1.;
        c.s._cruise_available = true;
        c.s._pause_auto_speed_up = true;
        c.s._cruise_speed_initialized = true;
        c.s._cruise_button_mode = button_mode;
        c.s._lfa_button_mode = 2;
        c.s.v_ego_kph_set = 70.;
        c.s._brake_pressed_count = -2;
        c.s._gas_pressed_count = -2;
        c.s.x_state = 2;
        c.s.parallax.mode = mode;
        c
    }
    fn frame(
        c: &mut CruiseCarrot,
        events: &[(Button, bool)],
        enabled: bool,
        standstill: bool,
        speed: f64,
    ) -> f64 {
        let mut message = Message::new_default();
        let mut cs = message.init_root::<car_state::Builder<'_>>();
        cs.set_v_ego(20.);
        cs.reborrow().init_cruise_state().set_standstill(standstill);
        let mut list = cs.reborrow().init_button_events(events.len() as u32);
        for (index, (kind, pressed)) in events.iter().enumerate() {
            let mut event = list.reborrow().get(index as u32);
            event.set_type(*kind);
            event.set_pressed(*pressed);
        }
        c.update_buttons(cs.into_reader(), enabled, Number::int(speed), 1.)
            .unwrap()
            .value
    }
    fn press(c: &mut CruiseCarrot, button: Button, speed: f64) -> f64 {
        frame(c, &[(button, true), (button, false)], true, false, speed)
    }

    #[test]
    fn the_lfa_button_toggles_carrot_cruise_only_in_modes_1_and_2() {
        for mode in [0, 1, 2] {
            for enabled in [false, true] {
                let mut c = helper(mode, 0);
                for expected in [true, mode == 0, true] {
                    let before = c.s.carrot_cruise_active;
                    let events = [(Button::LfaButton, true), (Button::LfaButton, false)];
                    for (events, active) in [
                        (&events[..1], before),
                        (&[], before),
                        (&events[1..], expected),
                        (&events[1..], expected),
                    ] {
                        assert_eq!(frame(&mut c, events, enabled, false, 80.), 80.);
                        assert_eq!(c.s.carrot_cruise_active, active, "{mode} {enabled}");
                        assert_eq!(c.s._activate_cruise, 0);
                        assert!(!c.s._lat_enabled);
                    }
                }
            }
        }
    }

    #[test]
    fn speed_steps_leave_the_lfa_selection_alone_in_modes_1_and_2() {
        use Button::{AccelCruise, DecelCruise, LfaButton};
        for mode in [1, 2] {
            let mut c = helper(mode, 0);
            let mut speed = 80.;
            for (button, target, active) in [
                (LfaButton, 80., true),
                (AccelCruise, 81., true),
                (DecelCruise, 80., true),
                (LfaButton, 80., false),
                (AccelCruise, 81., false),
                (DecelCruise, 80., false),
            ] {
                speed = press(&mut c, button, speed);
                assert_eq!((speed, c.s.carrot_cruise_active), (target, active));
                assert_eq!(c.s._activate_cruise, 0);
            }
        }
    }

    #[test]
    fn a_long_lfa_press_keeps_the_selection() {
        for mode in [1, 2] {
            let mut c = helper(mode, 0);
            c.s.carrot_cruise_active = true;
            c.s._cruise_button_long_delay = 40;
            c.s.use_lane_line_speed = 50.;
            for i in 0..87 {
                let event = [(Button::LfaButton, i == 0)];
                let events = if i == 0 || i == 86 { &event[..] } else { &[] };
                assert_eq!(frame(&mut c, events, true, false, 80.), 80.);
                assert!(c.s.carrot_cruise_active);
            }
            assert_eq!(c.s.use_lane_line_speed_apply, 50.);
        }
    }

    #[test]
    fn legacy_down_selects_carrot_cruise_and_up_exits_at_the_same_speed() {
        for button_mode in [2, 3] {
            let mut c = helper(0, button_mode);
            assert_eq!(press(&mut c, Button::DecelCruise, 70.), 70.);
            assert!(c.s.carrot_cruise_active);
            assert_eq!(press(&mut c, Button::AccelCruise, 70.), 70.);
            assert!(!c.s.carrot_cruise_active);
        }
    }

    #[test]
    fn mode_3_pauses_and_resumes_without_engagement_or_fixed_deceleration() {
        let mut c = helper(3, 2);
        let mut speed = 70.;
        assert!(c.s.parallax.auto.paused);
        for (button, target, paused) in [
            (Button::LfaButton, 70., false),
            (Button::DecelCruise, 60., false),
            (Button::AccelCruise, 70., false),
            (Button::LfaButton, 70., true),
        ] {
            speed = press(&mut c, button, speed);
            assert_eq!((speed, c.s.parallax.auto.paused), (target, paused));
            assert!(!c.s.carrot_cruise_active);
            assert_eq!(c.s._activate_cruise, 0);
        }
    }

    #[test]
    fn a_speed_adjustment_keeps_carrot_cruise_in_modes_1_and_2_only() {
        use Button::{AccelCruise, DecelCruise, ResumeCruise, SetCruise};
        for (button_mode, button, target) in [
            (0, AccelCruise, 81.),
            (2, AccelCruise, 90.),
            (0, DecelCruise, 79.),
            (2, DecelCruise, 70.),
            (2, ResumeCruise, 95.),
            (2, SetCruise, 70.),
        ] {
            for mode in [1, 2] {
                let mut c = helper(mode, button_mode);
                c.s.carrot_cruise_active = true;
                c.s._v_cruise_kph_at_brake = Number::int(95.);
                assert_eq!(press(&mut c, button, 80.), target);
                assert!(c.s.carrot_cruise_active);
                assert_eq!(c.s._v_cruise_kph_at_brake.value, 0.);
            }
        }
        // Mode 0: RES+ leaves Carrot Cruise at the set speed, as before.
        let mut c = helper(0, 0);
        c.s.carrot_cruise_active = true;
        assert_eq!(press(&mut c, AccelCruise, 80.), 80.);
        assert!(!c.s.carrot_cruise_active);
    }

    #[test]
    fn plus_does_not_engage_carrot_cruise_or_skip_a_standstill() {
        for mode in [1, 2] {
            for (enabled, active, standstill, expected) in [
                (false, true, false, 80.),
                (true, false, false, 81.),
                (true, true, true, 80.),
            ] {
                let mut c = helper(mode, 0);
                c.s.carrot_cruise_active = active;
                let events = [(Button::AccelCruise, true), (Button::AccelCruise, false)];
                assert_eq!(frame(&mut c, &events, enabled, standstill, 80.), expected);
                assert_eq!(c.s.carrot_cruise_active, active && enabled);
            }
        }
    }

    #[test]
    fn a_settings_change_resets_the_selection() {
        let root = tempfile::tempdir().unwrap();
        let mut c = CruiseCarrot {
            params: openpilot_params::Params::open(root.path(), "d").unwrap(),
            ..helper(0, 0)
        };
        let set = |c: &mut CruiseCarrot, mode: &[u8], turn_speed: &[u8]| {
            c.params.put("CarrotCruiseMode", mode).unwrap();
            c.params.put("TurnSpeedControlMode", turn_speed).unwrap();
            c.update_carrot_mode().unwrap();
            (c.s.carrot_cruise_active, c.s.parallax.auto.paused)
        };
        c.s.carrot_cruise_active = true;
        assert_eq!(set(&mut c, b"1", b"1"), (true, true));
        assert!(!c.s.parallax.curves);
        assert_eq!(set(&mut c, b"3", b"1"), (false, true));
        assert!(c.s.parallax.curves);
        c.lfa_carrot();
        assert_eq!(set(&mut c, b"3", b"3"), (false, false), "kept");
        assert!(!c.s.parallax.curves);
        c.s._lfa_button_mode = 0;
        assert_eq!(set(&mut c, b"3", b"2"), (false, true), "no button for it");
        c.s._lfa_button_mode = 2;
        c.lfa_carrot();
        c.s.carrot_cruise_active = true;
        assert_eq!(set(&mut c, b"0", b"1"), (false, true));
    }

    #[test]
    fn only_mode_3_publishes_a_section() {
        let mut s = Scene::new();
        s.distance(45);
        s.enter();
        for (mode, expected) in [(0, 0), (1, 0), (2, 0), (3, SECTION)] {
            let mut c = helper(mode, 0);
            c.s.parallax.auto = std::mem::take(&mut s.auto);
            let mut state = Message::new_default();
            state
                .set_root(s.car.get_root_as_reader::<car_state::Reader<'_>>().unwrap())
                .unwrap();
            let mut cs = state.get_root::<car_state::Builder<'_>>().unwrap();
            c.update_parallax_state(cs.reborrow_as_reader(), &s.sm, s.now)
                .unwrap();
            c.project(cs.reborrow()).unwrap();
            assert_eq!(cs.get_parallax_auto_state(), expected);
            s.auto = std::mem::take(&mut c.s.parallax.auto);
        }
    }
}
