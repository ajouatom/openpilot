use crate::{
    car_state::CarState,
    driving_mode::{DrivingMode, DrivingModeDetector},
    following::{FollowingTime, GapParameters},
    lane_change_gap::Leaving,
    model::Model,
    parameters::Parameters,
    radar::Radar,
    traffic_stop::TrafficStopModelLeadMatcher,
    types::{Personality, PlannerMode},
    window::Window,
    Error,
};
use openpilot_cereal::log_capnp::onroad_event::EventName;
use serde::{Deserialize, Serialize};

mod config;
mod desire;
mod navigation;
mod paddle;
mod signal;
mod traffic;
mod update;
pub use config::Config;
pub use signal::{PrepareRead, SignalSource, Signals, StartRead};

#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq, Eq)]
#[serde(rename_all = "camelCase")]
pub enum XState {
    Lead,
    Cruise,
    E2eCruise,
    E2eStop,
    E2eStopped,
    E2eStopPrepare,
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum TrafficState {
    Off,
    Red,
    Green,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(rename_all = "camelCase", default, deny_unknown_fields)]
pub struct Navigation {
    pub atc_type: String,
    pub traffic_state: i32,
    pub active_carrot: i32,
    pub x_dist_to_turn: f64,
    pub x_turn_info: i32,
    pub vehicle_navi_atc_active: bool,
    pub desired_speed: f64,
    pub vehicle_navi_junction_type: u8,
    pub vehicle_navi_junction_distance: i32,
    pub external_navigation_connected: bool,
    /// The posted limit, km/h. The last one while nobody gives one.
    pub road_limit: f64,
}

pub struct Input<'a> {
    pub car: &'a CarState,
    pub model: &'a Model,
    pub radar: &'a Radar,
    pub personality: Personality,
    pub navigation: Option<&'a Navigation>,
    pub navigation_receive_time: Option<f64>,
    pub mode_checks: bool,
    pub lane_valid: bool,
    pub model_ns: u64,
    pub radar_ns: u64,
    pub pose_ns: u64,
    pub pose_valid: bool,
    pub yaw_rate: f64,
}

#[derive(Debug)]
pub struct CarrotPlanner {
    pub config: Config,
    pub frame: u64,
    params_count: u32,
    pub driving_mode: DrivingMode,
    driving_mode_last: DrivingMode,
    disable_auto: bool,
    detector: DrivingModeDetector,
    pub safe_factor: f64,
    pub follow_factor: f64,
    pub lead_response: i32,
    pub following: FollowingTime,
    pub traffic_state: TrafficState,
    pub x_state: XState,
    last_model_ns: Option<u64>,
    model_updated: bool,
    stop_filter: Window<3>,
    stop_filter2: Window<15>,
    velocity_filter: Window<10>,
    planned_stop: traffic::PlannedStop,
    pub fake_cruise_distance: f64,
    pub x_stop: f64,
    pub actual_stop_distance: f64,
    stopping_count: u32,
    pub(crate) traffic_starting_count: u32,
    /// The cruise is on (`selfdriveState.enabled`).
    pub engaged: bool,
    /// Set while the count above comes from a first pedal in a signal stop: the frames
    /// for which the stop has gone on since its release (below 0: not looked at yet), and
    /// the braking, m/s2, up to which it is taken up again.
    red_after_gas: Option<(i32, f64)>,
    /// The pedal in the last cycle.
    gas_pressed: bool,
    /// The rest of the 10 s of a pedal that ended a stop with the cruise off, while it
    /// is down.
    gas_by_hand: u32,
    /// Metres to the stop line that this pedal passes, below 0 once it is behind.
    passed_line: Option<f64>,
    start_sign_count: u64,
    stop_sign_count: u64,
    /// Camera frames since the model last read a red stop (u64::MAX: none yet).
    frames_since_red: u64,
    /// The camera helper looks now, also while the driver's gas suspends control.
    camera_looks: bool,
    lever_lamp: traffic::LeverLamp,
    frames_since_camera_red: u64,
    frames_since_camera_green: u64,
    /// Frames for which the camera's last green was on without a break.
    camera_green_frames: u64,
    pub comfort_brake: f64,
    pub soft_hold_active: i32,
    pub lane_change_active: bool,
    pub(crate) leaving: Leaving,
    pub desire_state: f64,
    pub desire_state_count: u64,
    traffic_state_carrot: i32,
    pub(crate) carrot_stay_stop: bool,
    pub eco_target_speed: f64,
    pub active_carrot: i32,
    pub distance_to_turn: f64,
    pub atc_type: String,
    pub atc_active: bool,
    stop_x_rate_limited: Option<f64>,
    matcher: TrafficStopModelLeadMatcher,
    pub traffic_stop_model_lead_offset: f64,
    pub(crate) signal_gap: Option<f64>,
    last_event_time: f64,
    last_arrow_time: f64,
    pub events: Vec<EventName>,
    pub cruise_speed: f64,
    pub stop_distance: f64,
    pub mode: PlannerMode,
    pub signal_detection_suspended: bool,
    pub signal_observation_color: u8,
    /// `signal_observation_color` comes from a current camera observation; 0 is
    /// otherwise also "no observation".
    pub signal_observed: bool,
    pub signal_green_active: bool,
    pub signal_lead_present: bool,
    pub start_decision: Option<crate::signal::start::Decision>,
    pub prepare_decision: Option<crate::signal::prepare::Decision>,
    pub prepare_control_active: bool,
    /// carrot `_prepare_runtime` course data (`ModelVSignalDecel`).
    pub course_frame: Option<crate::signal::course::Frame>,
    start_guard: crate::signal::start::Guard,
    signal_stop_owned: bool,
    last_signal_tap: f64,
    stop_prepare: crate::signal::prepare::Prepare,
    pub vehicle_navi_junction_accel_limited: bool,
    paddle: paddle::PaddleStop,
}

impl CarrotPlanner {
    pub fn new(parameters: &mut impl Parameters) -> Result<Self, Error> {
        let driving_mode = DrivingMode::from_setting(parameters.integer("MyDrivingMode")?);
        let config = Config {
            automatic_mode: parameters.integer("MyDrivingModeAuto")?,
            ..Config::default()
        };
        Ok(Self {
            config,
            frame: 0,
            params_count: 0,
            driving_mode,
            driving_mode_last: driving_mode,
            disable_auto: false,
            detector: DrivingModeDetector::default(),
            safe_factor: 1.,
            follow_factor: 1.,
            lead_response: 0,
            following: FollowingTime::default(),
            traffic_state: TrafficState::Off,
            x_state: XState::Cruise,
            last_model_ns: None,
            model_updated: false,
            stop_filter: Window::default(),
            stop_filter2: Window::default(),
            velocity_filter: Window::default(),
            planned_stop: traffic::PlannedStop::default(),
            fake_cruise_distance: 0.,
            x_stop: 0.,
            actual_stop_distance: 0.,
            stopping_count: 0,
            traffic_starting_count: 0,
            engaged: false,
            red_after_gas: None,
            gas_pressed: false,
            gas_by_hand: 0,
            passed_line: None,
            start_sign_count: 0,
            stop_sign_count: 0,
            frames_since_red: u64::MAX,
            camera_looks: false,
            lever_lamp: traffic::LeverLamp::default(),
            frames_since_camera_red: u64::MAX,
            frames_since_camera_green: u64::MAX,
            camera_green_frames: 0,
            comfort_brake: 2.4,
            soft_hold_active: 0,
            lane_change_active: false,
            leaving: Leaving::default(),
            desire_state: 0.,
            desire_state_count: 0,
            traffic_state_carrot: 0,
            carrot_stay_stop: false,
            eco_target_speed: 0.,
            active_carrot: 0,
            distance_to_turn: 0.,
            atc_type: String::new(),
            atc_active: false,
            stop_x_rate_limited: None,
            matcher: TrafficStopModelLeadMatcher::default(),
            traffic_stop_model_lead_offset: 0.,
            signal_gap: None,
            last_event_time: 0.,
            last_arrow_time: 0.,
            events: Vec::new(),
            cruise_speed: 0.,
            stop_distance: 0.,
            mode: PlannerMode::Acc,
            signal_detection_suspended: false,
            signal_observation_color: 0,
            signal_observed: false,
            signal_green_active: false,
            signal_lead_present: false,
            start_decision: None,
            prepare_decision: None,
            prepare_control_active: false,
            course_frame: None,
            start_guard: crate::signal::start::Guard::default(),
            signal_stop_owned: false,
            last_signal_tap: 0.,
            stop_prepare: crate::signal::prepare::Prepare::default(),
            vehicle_navi_junction_accel_limited: false,
            paddle: paddle::PaddleStop::default(),
        })
    }

    // Camera loss breaks consecutive observations. Keep stops already
    // owned by the driver or the signal guard.
    pub(crate) fn interrupt_model(&mut self) {
        self.last_model_ns = None;
        self.model_updated = false;
        self.start_sign_count = 0;
        self.stop_sign_count = 0;
        self.traffic_state_carrot = 0;
        self.velocity_filter.clear();
        self.planned_stop.clear();
        self.stop_filter.clear();
        self.stop_filter2.clear();
        self.matcher.clear_pending();
        self.detector.reset_evidence();
        self.desire_state_count = 0;
    }

    // Several liveTracks ticks may use the same camera result. Only a newer
    // model advances sample windows and frame-based confirmations.
    fn observe_model(&mut self, stamp: u64) {
        // No process tick is guaranteed during a gap of ten model periods.
        if let Some(last) = self.last_model_ns {
            if stamp.saturating_sub(last) >= 500_000_000 {
                self.interrupt_model();
            }
        }
        self.model_updated = self.last_model_ns.is_none_or(|last| stamp > last);
        if self.model_updated {
            self.last_model_ns = Some(stamp);
        } else if self.last_model_ns.is_some_and(|last| stamp < last) {
            self.start_sign_count = 0;
        }
    }

    /// `teslaTrafficStopTakeover` / `teslaTrafficStopWarning`, added every
    /// cycle as carrot's `events.add` does.
    pub fn add_tesla_event(&mut self, takeover: bool, _clock: &mut impl FnMut() -> f64) {
        let event = if takeover {
            EventName::TeslaTrafficStopTakeover
        } else {
            EventName::TeslaTrafficStopWarning
        };
        if !self.events.contains(&event) {
            self.insert_event(event);
        }
    }

    /// carrot `longitudinalPlan.events = carrot.events`: the signal events and
    /// the Tesla CAN stop's. Any other event fails the whole publication.
    pub fn publishable_event(name: EventName) -> bool {
        matches!(
            name,
            EventName::AudioRefuse
                | EventName::TrafficStopping
                | EventName::TrafficSignGreen
                | EventName::TrafficSignChanged
                | EventName::TeslaTrafficStopTakeover
                | EventName::TeslaTrafficStopWarning
        )
    }

    fn add_event(&mut self, event: EventName, clock: &mut impl FnMut() -> f64) {
        let now = clock();
        let mut last = self.last_event_time;
        if event == EventName::TrafficSignGreen {
            // The arrow has the sound of the start, not that of a stop or a change.
            last = last.max(self.last_arrow_time);
        }
        if now - last > 5. {
            self.insert_event(event);
            self.last_event_time = now;
        }
    }

    fn insert_event(&mut self, event: EventName) {
        let index = self
            .events
            .partition_point(|value| u16::from(*value) <= u16::from(event));
        self.events.insert(index, event);
    }
    fn add_signal_event(&mut self, event: EventName, clock: &mut impl FnMut() -> f64) {
        if !self.signal_lead_present {
            self.add_event(event, clock);
        }
    }
    fn insert_signal_event(&mut self, event: EventName) {
        if !self.signal_lead_present {
            self.insert_event(event);
        }
    }
}

impl<'a> Input<'a> {
    // A cached lead can still be a physical obstacle, but a missing or
    // invalid radar observation cannot release a traffic stop.
    fn traffic_lead(&self) -> bool {
        let lead = &self.radar.lead_one;
        self.mode_checks
            && self.radar_ns != 0
            && lead.status
            && lead.d_rel.is_finite()
            && lead.d_rel > 0.
    }

    fn lead_in_stop_range(&self, stop: f64) -> bool {
        signal::lead_in_stop_range(self.traffic_lead(), self.radar.lead_one.d_rel, stop)
    }

    pub fn current_navigation(&self, clock: &mut impl FnMut() -> f64) -> Option<&'a Navigation> {
        let navigation = self.navigation?;
        if let Some(received) = self.navigation_receive_time {
            let age = clock() - received;
            if !(0. ..=1.).contains(&age) {
                return None;
            }
        }
        (0. < navigation.desired_speed && navigation.desired_speed <= 250.).then_some(navigation)
    }
}

#[cfg(test)]
mod signal_refresh_tests {
    use super::*;
    struct Settings;
    impl Parameters for Settings {
        fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
            Ok(if key == "MyDrivingMode" { 3 } else { 0 })
        }
        fn float(&mut self, _: &'static str) -> Result<f64, Error> {
            Ok(0.)
        }
    }
    #[test]
    fn lead_mutes_only_signal_notices_without_consuming_cooldown() {
        let mut planner = CarrotPlanner::new(&mut Settings).unwrap();
        planner.signal_lead_present = true;
        let mut calls = 0;
        planner.add_signal_event(EventName::TrafficSignGreen, &mut || {
            calls += 1;
            10.
        });
        planner.insert_signal_event(EventName::AudioRefuse);
        assert!(planner.events.is_empty());
        assert_eq!(calls, 0);
        planner.signal_lead_present = false;
        planner.add_signal_event(EventName::TrafficSignGreen, &mut || 10.);
        planner.insert_signal_event(EventName::AudioRefuse);
        assert!(planner.events.contains(&EventName::TrafficSignGreen));
        assert!(planner.events.contains(&EventName::AudioRefuse));
    }
    #[test]
    fn lead_handover_requires_positive_finite_range_and_strict_stop_boundary() {
        for (present, distance, stop, expected) in [
            (true, 11.999, 10., true),
            (true, 12., 10., false),
            (true, 0., 10., false),
            (true, -1., 10., false),
            (false, 5., 10., false),
            (true, f64::NAN, 10., false),
            (true, 5., f64::INFINITY, false),
            (true, f64::INFINITY, 10., false),
        ] {
            assert_eq!(
                super::signal::lead_in_stop_range(present, distance, stop),
                expected
            );
        }
    }
    #[test]
    fn following_lead_temporarily_removes_veto_without_erasing_red_memory() {
        use crate::signal::transport::Context;
        let mut planner = CarrotPlanner::new(&mut Settings).unwrap();
        planner.x_state = XState::E2eStopped;
        let car = CarState::default();
        let model = Model::default();
        let radar = Radar::default();
        let input = Input {
            car: &car,
            model: &model,
            radar: &radar,
            personality: Personality::Standard,
            navigation: None,
            navigation_receive_time: None,
            mode_checks: false,
            lane_valid: false,
            model_ns: 0,
            radar_ns: 0,
            pose_ns: 0,
            pose_valid: false,
            yaw_rate: 0.,
        };
        for i in 0..=4 {
            let t = f64::from(i) * 0.2;
            let read = StartRead {
                context: Context {
                    now: t,
                    selfdrive_enabled: true,
                    enabled: true,
                    valid: true,
                    drive: true,
                },
                observation: Some(
                    serde_json::json!({"timestamp":t,"frame_id":i,"session":"camera","tracks":[{"box":[640,250,680,270],"raw":"red"}]}),
                ),
            };
            planner.signal_start(&input, Some(&read), false, &mut || t);
        }
        assert!(planner.start_decision.as_ref().unwrap().hold);
        for (t, following) in [(1., true), (1.2, true), (1.4, false)] {
            let read = StartRead {
                context: Context {
                    now: t,
                    selfdrive_enabled: true,
                    enabled: true,
                    valid: true,
                    drive: true,
                },
                observation: Some(
                    serde_json::json!({"timestamp":t,"frame_id":t*1000.,"session":"camera","tracks":[{"box":[640,250,680,270],"raw":"unknown"}]}),
                ),
            };
            planner.signal_start(&input, Some(&read), following, &mut || t);
            let decision = planner.start_decision.as_ref().unwrap();
            assert_eq!(decision.hold, !following);
            assert!(!decision.released && !decision.green_confirmed);
            assert_eq!(planner.start_guard.snapshot()["hold"], true);
            if following {
                assert!(!decision.warn);
                assert_eq!(planner.start_guard.snapshot()["warned"], false);
            }
        }
    }
}

#[cfg(test)]
mod stop_release_tests {
    use super::*;
    use openpilot_control_policy::math::maximum;
    struct Settings;
    impl Parameters for Settings {
        fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
            Ok(match key {
                "MyDrivingMode" => 3,
                "TrafficLightDetectMode" => 2,
                _ => 0,
            })
        }
        fn float(&mut self, _: &'static str) -> Result<f64, Error> {
            Ok(0.)
        }
    }

    fn observation<'a>(car: &'a CarState, model: &'a Model, radar: &'a Radar) -> Input<'a> {
        Input {
            car,
            model,
            radar,
            personality: Personality::Standard,
            navigation: None,
            navigation_receive_time: None,
            mode_checks: false,
            lane_valid: false,
            model_ns: 0,
            radar_ns: 0,
            pose_ns: 0,
            pose_valid: false,
            yaw_rate: 0.,
        }
    }

    fn slower_lead(d_rel: f64) -> crate::lead::Lead {
        crate::lead::Lead {
            status: true,
            radar: true,
            d_rel,
            v_lead: 18.,
            v_rel: -2.,
            ..Default::default()
        }
    }

    fn step(planner: &mut CarrotPlanner, input: &Input<'_>) -> Result<(), Error> {
        planner.update(
            input,
            80.,
            PlannerMode::Acc,
            &mut Settings,
            &mut || 100.,
            &mut || 100.,
        )?;
        Ok(())
    }

    #[test]
    fn a_plan_begins_a_stop_only_where_the_car_will_stand() -> Result<(), Error> {
        // The frame of 15 in which a stop begins, or `None`, for a plan by its end: how far, m,
        // the speed now and there, m/s, the acceleration there, m/s2, and m to the side.
        let begins = |[end, first, last, acceleration, side]: [f64; 5],
                      change: &dyn Fn(&mut CarrotPlanner, &mut CarState)| {
            let mut planner = CarrotPlanner::new(&mut Settings)?;
            (planner.camera_looks, planner.x_state) = (true, XState::E2eCruise);
            let mut car = CarState {
                v_ego: first,
                ..CarState::default()
            };
            change(&mut planner, &mut car);
            planner.model_updated = true;
            let mut model = Model::default();
            model.position.y = vec![side; 33];
            model.velocity.x = vec![first, last];
            model.acceleration.x = vec![acceleration; 33];
            let radar = Radar::default();
            for frame in 0..15 {
                model.position.x = vec![end - first * 0.05 * f64::from(frame); 33];
                planner.check_stopping(&observation(&car, &model, &radar), 20., false)?;
                if planner.traffic_state == TrafficState::Red {
                    return Ok::<_, Error>(Some(frame));
                }
            }
            Ok(None)
        };
        let nothing = |_: &mut CarrotPlanner, _: &mut CarState| {};
        let red = |p: &mut CarrotPlanner, _: &mut CarState| p.frames_since_camera_red = 0;
        let blind = |p: &mut CarrotPlanner, _: &mut CarState| p.camera_looks = false;
        // 58 km/h: one path still brakes at its end, one speeds up again after a hump.
        let (stand, hump) = ([90., 16., 4., -1.2, 0.], [90., 16., 6., 0.3, 0.]);
        assert_eq!(begins(stand, &nothing)?, Some(10));
        assert_eq!(begins(hump, &nothing)?, None);
        assert_eq!(begins(stand, &blind)?, Some(0));
        assert_eq!(begins(hump, &blind)?, None);
        // With a red in view, after the driver's paddle and at a yellow any plan counts.
        assert_eq!(begins(hump, &red)?, Some(0));
        assert_eq!(begins(hump, &|p, _| p.paddle.stop = true)?, Some(0));
        let yellow = |p: &mut CarrotPlanner, _: &mut CarState| {
            (p.frames_since_camera_green, p.camera_green_frames) = (20, 10);
        };
        assert_eq!(begins(hump, &yellow)?, Some(0));
        // At 36 km/h the car must be about to stand at the red.
        let line = [90., 10., 2., -0.8, 0.];
        assert_eq!(begins([90., 10., 6., 0.3, 0.], &red)?, None);
        assert_eq!(begins(line, &red)?, Some(0));
        // The right turn signal alone, set by the driver or by the car, says nothing about it.
        let right = |p: &mut CarrotPlanner, c: &mut CarState| {
            (p.frames_since_camera_red, c.right_blinker) = (0, true);
        };
        assert_eq!(begins(line, &right)?, Some(0));
        for kph in [15., 20., 25., 30., 35., 39.9] {
            let creep = [30., kph / 3.6, 0., 0., 0.];
            assert_eq!(begins(creep, &red)?, Some(0), "{kph}");
            assert_eq!(begins(creep, &right)?, Some(0), "{kph}");
        }
        // At 16 km/h the plan already stands, with no braking left at its end (12-17, route
        // 52 segment 9).
        assert_eq!(begins([25., 4.5, 1.1, 0., 0.], &red)?, Some(0));
        // Without a red from 35 km/h on.
        assert_eq!(begins(line, &nothing)?, Some(10));
        assert_eq!(begins([90., 9.7, 2., -1., 0.], &nothing)?, None);
        // 20 m to the side at 90 m: the end of a bend with a red, else a turn.
        let bend = [90., 16., 4., -1.2, 20.];
        assert_eq!(begins(bend, &red)?, Some(0));
        assert_eq!(begins(bend, &nothing)?, None);
        assert_eq!(begins([90., 16., 4., -1.2, 25.], &red)?, None);
        Ok(())
    }

    /// Places of 12-22 and 12-23, by the model's end speed when carrot saw a red.
    #[test]
    fn a_model_that_only_slows_down_begins_no_stop_unless_the_camera_sees_red() -> Result<(), Error>
    {
        // (speed, end speed) in m/s: a green with a hump, a green, a real red.
        let (hump, green, red) = ([11.2, 7.4], [16.2, 9.8], [15.4, 7.3]);
        // `ahead`: the planned stop runs ahead of the car instead of staying on the road.
        let begins =
            |at: [f64; 2], ahead: bool, change: &dyn Fn(&mut CarrotPlanner, &mut CarState)| {
                let mut planner = CarrotPlanner::new(&mut Settings)?;
                planner.camera_looks = true;
                planner.x_state = XState::E2eCruise;
                let mut model = Model::default();
                model.position.y = vec![0.; 33];
                model.velocity.x = at.to_vec();
                model.acceleration.x = vec![-1.5; 33];
                let mut car = CarState {
                    v_ego: at[0],
                    ..CarState::default()
                };
                change(&mut planner, &mut car);
                planner.model_updated = true;
                let radar = Radar::default();
                for frame in 0..15 {
                    let driven = if ahead {
                        0.
                    } else {
                        at[0] * 0.05 * f64::from(frame)
                    };
                    model.position.x = vec![90. - driven; 33];
                    planner.check_stopping(&observation(&car, &model, &radar), 20., false)?;
                    if planner.traffic_state == TrafficState::Red {
                        return Ok::<_, Error>(Some(frame));
                    }
                }
                Ok(None)
            };
        let look = |at: [f64; 2], change: &dyn Fn(&mut CarrotPlanner, &mut CarState)| {
            Ok::<_, Error>(begins(at, false, change)?.is_some())
        };
        let nothing = |_: &mut CarrotPlanner, _: &mut CarState| {};
        assert!(!look(hump, &nothing)?);
        assert!(!look(green, &nothing)?);
        // Half a second of the same plan, or at once with a red in view.
        assert_eq!(begins(red, false, &nothing)?, Some(10));
        assert_eq!(
            begins(red, false, &|p, _| p.frames_since_camera_red = 0)?,
            Some(0)
        );
        assert_eq!(begins(red, true, &nothing)?, None);
        // A yellow: the camera's green went out 0.2 to 3 s ago, after half a second.
        for (frames, lit, first) in [
            (3, 10, 10),
            (4, 10, 0),
            (60, 10, 0),
            (61, 10, 10),
            (4, 9, 10),
        ] {
            let change = |p: &mut CarrotPlanner, _: &mut CarState| {
                (p.frames_since_camera_green, p.camera_green_frames) = (frames, lit);
            };
            assert_eq!(begins(red, false, &change)?, Some(first));
            assert!(!look(hump, &change)?);
        }
        for at in [hump, green] {
            // The camera sees a red, saw one within the last second, or does not look.
            assert!(look(at, &|p, _| p.frames_since_camera_red = 20)?);
            assert!(!look(at, &|p, _| p.frames_since_camera_red = 21)?);
            assert!(look(at, &|p, _| p.camera_looks = false)?);
            // A stop that has begun, and the driver's paddle, keep carrot's 0.7.
            assert!(look(at, &|p, _| p.x_state = XState::E2eStop)?);
            assert!(look(at, &|p, _| p.paddle.stop = true)?);
        }
        // An alley at 23 km/h and a road without a limit at 36 km/h: the model wants to stop.
        let (alley, estate) = ([6.2, 2.5], [10., 2.5]);
        for car in [alley, estate] {
            let no_limit = |p: &mut CarrotPlanner, c: &mut CarState| {
                p.frames_since_camera_red = 0;
                c.navi_without_limit = true;
            };
            assert!(look(car, &no_limit)?);
            assert!(look(car, &|p, _| p.camera_looks = false)?);
        }
        assert!(!look(alley, &nothing)?);
        assert!(!look(alley, &|_, c| c.left_blinker = true)?);
        assert!(look(estate, &nothing)?);
        assert!(!look(estate, &|_, c| c.navi_without_limit = true)?);
        assert!(look(estate, &|_, c| {
            c.navi_without_limit = true;
            c.left_blinker = true;
        })?);
        // With the cruise cancelled a lamp counts while the lever lights it, not while
        // card keeps it on up to the line; hazards always do.
        for (lever, frames, both, counts) in [
            (0, 0, false, false),
            (0, 0, true, true),
            (0, 16, false, true),
            (2, 0, false, true),
        ] {
            let change = |p: &mut CarrotPlanner, c: &mut CarState| {
                p.lever_lamp = traffic::LeverLamp::after(c.stalk_counts, frames);
                c.navi_without_limit = true;
                (c.left_blinker, c.right_blinker) = (both, true);
                c.cruise_cancel_state = true;
                c.blinker_lever = lever;
            };
            assert_eq!(look(estate, &change)?, counts, "{lever} {frames} {both}");
            assert!(look(estate, &|p, c| {
                change(p, c);
                c.cruise_cancel_state = false;
            })?);
        }
        // At walking pace as well: at a light, not in a car park.
        let creep = [2.4, 1.6];
        assert!(!look(creep, &nothing)?);
        assert!(look(creep, &|p, _| p.frames_since_camera_red = 20)?);
        assert!(look(creep, &|p, _| p.camera_looks = false)?);
        Ok(())
    }

    #[test]
    fn an_arrow_and_the_start_behind_it_sound_once() {
        use crate::signal::transport::Context;
        let (car, mut model, radar) = (CarState::default(), Model::default(), Radar::default());
        // The model expects to turn left.
        model.meta.desire_state = vec![0., 1.];
        let input = observation(&car, &model, &radar);
        let green = [EventName::TrafficSignGreen];
        for lead in [false, true] {
            let mut planner = CarrotPlanner::new(&mut Settings).unwrap();
            planner.signal_lead_present = lead;
            // The device has been on for 100 s: not the time of the day.
            let wall = 1_800_000_000.;
            let mut began = false;
            for i in 0..=50 {
                let now = 100. + f64::from(i) / 10.;
                let read = StartRead {
                    context: Context {
                        now,
                        selfdrive_enabled: true,
                        enabled: true,
                        valid: true,
                        drive: true,
                    },
                    observation: Some(serde_json::json!({
                        "timestamp": now, "frame_id": i, "session": "road",
                        "tracks": [{"box": [773,217,813,237], "raw": "red", "id": 7,
                            "seen_red": true, "arrow": true}]
                    })),
                };
                planner.signal_start(&input, Some(&read), false, &mut || wall);
                began |= planner.start_decision.as_ref().unwrap().arrow_began;
            }
            assert!(began);
            // Behind a car it is silent, and then the start is not.
            assert_eq!(planner.events == green, !lead);
            planner.events.clear();
            planner.signal_lead_present = false;
            planner.add_signal_event(green[0], &mut || wall + 0.5);
            assert_eq!(planner.events == green, lead);
            planner.events.clear();
            // Another notice right behind the arrow is not held back.
            planner.add_signal_event(EventName::TrafficStopping, &mut || wall + 1.);
            assert_eq!(planner.events == [EventName::TrafficStopping], !lead);
            planner.events.clear();
            planner.add_signal_event(green[0], &mut || wall + 7.);
            assert_eq!(planner.events, green);
        }
    }

    #[test]
    fn a_green_alone_ends_what_an_earlier_red_says() {
        use crate::signal::transport::Context;
        let (car, model, radar) = (CarState::default(), Model::default(), Radar::default());
        let input = observation(&car, &model, &radar);
        let mut planner = CarrotPlanner::new(&mut Settings).unwrap();
        // 12-23, route 71 segment 10: a red, a green beside it, the green alone, nothing.
        for (i, (colors, red, green, lit)) in [
            (&["red"][..], 0, u64::MAX, 0),
            (&["red", "green"], 1, 0, 1),
            (&["green"], u64::MAX, 0, 2),
            (&[], u64::MAX, 1, 2),
            (&["red"], 0, 2, 2),
            (&[], 1, 3, 2),
            (&["green"], u64::MAX, 0, 1),
        ]
        .into_iter()
        .enumerate()
        {
            let now = 10. + i as f64 * 0.05;
            let tracks: Vec<_> = colors
                .iter()
                .map(|color| serde_json::json!({"box":[640,250,680,270],"raw":color}))
                .collect();
            let read = StartRead {
                context: Context {
                    now,
                    selfdrive_enabled: true,
                    enabled: true,
                    valid: true,
                    drive: true,
                },
                observation: Some(
                    serde_json::json!({"timestamp":now,"frame_id":i,"session":"road","tracks":tracks}),
                ),
            };
            planner.signal_start(&input, Some(&read), false, &mut || now);
            assert_eq!(planner.frames_since_camera_red, red, "{i}");
            assert_eq!(planner.frames_since_camera_green, green, "{i}");
            assert_eq!(planner.camera_green_frames, lit, "{i}");
        }
    }

    #[test]
    fn standstill_tap_rejoins_cruise_only_after_valid_loss_of_color() -> Result<(), Error> {
        use crate::signal::{prepare::Geometry, priority::Candidate, transport::Context};
        struct NoGeometry;
        impl Geometry for NoGeometry {
            fn range(&mut self, _: [f64; 4], _: bool) -> Option<[f64; 2]> {
                None
            }
            fn alignment(&mut self, _: &Candidate) -> Option<[f64; 2]> {
                None
            }
            fn night(&self) -> bool {
                false
            }
        }

        for scenario in [
            "tap",
            "active_edge",
            "delayed_frame",
            "red",
            "red_returns",
            "bad_box",
            "camera_restart",
            "expired",
            "brief_loss",
            "missing",
            "no_tap",
            "lead",
            "model_stop",
            "brake",
        ] {
            let mut planner = CarrotPlanner::new(&mut Settings)?;
            let mut model = Model::default();
            model.position.x = vec![90.; 33];
            model.position.y = vec![0.; 33];
            model.velocity.x = vec![0., 12.];
            let mut starts = 0;
            for i in 0..=34 {
                let now = 10. + f64::from(i) * 0.05;
                let mut radar = Radar::default();
                radar.lead_two.status = scenario == "lead" && i == 29;
                if scenario == "model_stop" && i >= 10 {
                    model.position.x.fill(2.);
                    model.velocity.x.fill(0.);
                }
                let car = CarState {
                    standstill: true,
                    // A short tap may fit in one model frame and still
                    // carry the previous carControl.longActive value.
                    gas_pressed: if scenario == "active_edge" {
                        i == 27
                    } else {
                        (25..28).contains(&i)
                    },
                    standstill_gas_tap_time: if i >= 28 && scenario != "no_tap" {
                        11.4
                    } else {
                        0.
                    },
                    brake_pressed: scenario == "brake" && i == 29,
                    ..CarState::default()
                };
                let mut input = observation(&car, &model, &radar);
                input.model_ns = (now * 1e9) as u64;
                let context = Context {
                    now,
                    selfdrive_enabled: true,
                    enabled: scenario == "active_edge" || !(25..29).contains(&i),
                    valid: true,
                    drive: true,
                };
                let red = i < 9
                    || scenario == "red"
                    || (scenario == "brief_loss" && i < 24)
                    || (scenario == "red_returns" && i >= 29);
                let ts = match scenario {
                    "delayed_frame" => now - 0.11,
                    "expired" => now - 0.35,
                    _ => now,
                };
                let session = if scenario == "camera_restart" && i >= 29 {
                    "new"
                } else {
                    "road"
                };
                let tracks = if red {
                    serde_json::json!([{"box":[640,250,680,270],"raw":"red"}])
                } else if scenario == "bad_box" {
                    serde_json::json!([{"box":[0,0,0,0],"raw":"unknown"}])
                } else {
                    serde_json::json!([])
                };
                let mut signals = Signals {
                    suspended: false, start: context.clone(), prepare: context,
                    start_observation: (!(scenario == "missing" && !red)).then(|| {
                        serde_json::json!({"timestamp":ts,"frame_id":i,"session":session,"tracks":tracks})
                    }),
                    prepare_observation: None, prepare_actuate: false, turning: false,
                    geometry: &mut NoGeometry,
                };
                planner.update_with_signals(
                    &input,
                    70.,
                    PlannerMode::Acc,
                    &mut Settings,
                    &mut || now,
                    &mut || now,
                    Some(&mut signals),
                )?;
                let d = planner.start_decision.as_ref().unwrap();
                assert!(!d.green_confirmed && !planner.signal_green_active);
                starts += usize::from(d.driver_start);
                if d.driver_start {
                    assert!(!planner.signal_stop_owned, "{scenario} {i}");
                }
                if scenario == "active_edge" && i == 27 {
                    assert!(!d.hold);
                    assert!(planner.signal_stop_owned);
                    assert_eq!(planner.x_state, XState::E2eStopped);
                } else if (9..=28).contains(&i) && !(scenario == "active_edge" && i == 28) {
                    assert!(
                        d.hold && planner.x_state == XState::E2eStopped,
                        "{scenario} {i}"
                    );
                    assert_eq!(planner.cruise_speed, 0.);
                }
            }
            let allowed = matches!(scenario, "tap" | "delayed_frame" | "active_edge");
            assert_eq!(
                starts,
                usize::from(allowed || scenario == "model_stop"),
                "{scenario}"
            );
            assert_eq!(planner.x_state == XState::E2eCruise, allowed, "{scenario}");
            assert_eq!(planner.cruise_speed > 0., allowed, "{scenario}");
            assert_eq!(planner.traffic_starting_count, 0);
        }
        Ok(())
    }

    /// 24 km/h toward a red 30 m ahead that stays red, the stop under way.
    struct Approach {
        planner: CarrotPlanner,
        car: CarState,
        model: Model,
        stamp: u64,
        /// Planner steps on one camera frame: the radar brings a second one.
        steps: usize,
        /// The camera sees the red.
        red: bool,
    }
    impl Approach {
        fn new(steps: usize) -> Self {
            Self::at(steps, 24. / 3.6, [30., 0.], false)
        }
        /// 43 km/h, as before the red of 12-24 (route 77 segment 292).
        fn fast() -> Self {
            Self::at(2, 12., [90., 7.], true)
        }
        fn at(steps: usize, v_ego: f64, plan: [f64; 2], red: bool) -> Self {
            let mut model = Model::default();
            model.position.y = vec![0.; 33];
            model.acceleration.x = vec![-1.; 33];
            let mut approach = Self {
                planner: CarrotPlanner::new(&mut Settings).unwrap(),
                car: CarState {
                    v_ego,
                    ..CarState::default()
                },
                model,
                stamp: 0,
                steps,
                red,
            };
            approach.plan(plan);
            assert!((0..36).any(|_| approach.frame(true, false)));
            approach
        }
        /// Where the model's path ends, m, and its speed there, m/s.
        fn plan(&mut self, [end, speed]: [f64; 2]) {
            self.model.position.x = vec![end; 33];
            self.model.velocity.x = vec![self.car.v_ego, speed];
        }
        /// One camera frame; is the car in a stop for the light after it?
        fn frame(&mut self, engaged: bool, gas: bool) -> bool {
            self.stamp += 50_000_000;
            self.planner.frames_since_camera_red = if self.red { 0 } else { u64::MAX };
            self.planner.engaged = engaged;
            self.car.gas_pressed = gas;
            for _ in 0..self.steps {
                let radar = Radar::default();
                let mut input = observation(&self.car, &self.model, &radar);
                (input.model_ns, input.radar_ns) = (self.stamp, self.stamp);
                input.mode_checks = true;
                step(&mut self.planner, &input).unwrap();
            }
            self.planner.x_state == XState::E2eStop
        }
        /// Frames with the cruise on and the foot off until the stop is back.
        fn stop_begins(&mut self, frames: usize) -> Option<usize> {
            (1..=frames).find(|_| self.frame(true, false))
        }
        fn pedal(&mut self, frames: usize) {
            assert!((0..frames).all(|_| !self.frame(true, true)));
        }
    }

    #[test]
    fn a_pedal_with_the_cruise_off_does_not_pass_a_red() {
        const OFF: bool = false;
        const ON: bool = true;
        // ((cruise, pedal) per frame, frames until the stop is back)
        let cases: [(&[(bool, bool)], usize); 7] = [
            // The cruise comes on as the pedal is let go.
            (&[(OFF, true)], 1),
            (&[(OFF, false), (OFF, false), (OFF, true)], 1),
            (&[(OFF, true), (OFF, false)], 1),
            // 12-24, route 77 segment 292.
            (&[(OFF, true); 8], 1),
            // The cruise on: half a second after one press, 10 s after a second one.
            (&[(ON, true)], 10),
            (
                &[
                    (ON, true),
                    (ON, false),
                    (ON, false),
                    (ON, false),
                    (ON, true),
                ],
                196,
            ),
            // The cruise goes off after it.
            (&[(ON, true), (OFF, false)], 1),
        ];
        for (steps, right_blinker) in [(1, false), (1, true), (2, false), (2, true)] {
            for (frames, back) in cases {
                let mut a = Approach::new(steps);
                a.car.right_blinker = right_blinker;
                for &(engaged, gas) in frames {
                    a.frame(engaged, gas);
                }
                assert_eq!(a.stop_begins(300), Some(back), "{steps} {frames:?}");
            }
        }
    }

    /// Every order of the pedal and the cruise over five frames.
    #[test]
    fn only_a_pedal_since_the_cruise_is_on_passes_a_red() {
        for order in 0..1 << 11 {
            let mut a = Approach::new(1 + (order >> 10));
            let mut stopping = a.frame(true, false);
            let mut passed = false;
            for i in 0..7 {
                // Two frames with the cruise on and the foot off end every order.
                let (engaged, gas) = if i < 5 {
                    (order >> (2 * i) & 1 == 0, order >> (2 * i) & 2 != 0)
                } else {
                    (true, false)
                };
                passed = engaged && (passed || gas && stopping);
                stopping = a.frame(engaged, gas);
                if gas {
                    assert!(!stopping, "{order:011b} {i}");
                } else if engaged {
                    assert_eq!(stopping, !passed, "{order:011b} {i}");
                }
            }
        }
    }

    /// A brake ends the cruise and the driver accelerates to pass the red; the engine
    /// mode switches the cruise on under the pedal.
    #[test]
    fn a_pedal_under_which_the_car_switches_the_cruise_on_passes_the_red() {
        const NO: [usize; 2] = [0, 0];
        let run = |a: &mut Approach, frames: usize, engaged: bool, gas: bool| {
            for _ in 0..frames {
                a.frame(engaged, gas);
            }
        };
        // Frames of (foot off, pedal) with the cruise off, then with it on; does the
        // car switch it on; frames until the stop is back.
        let cases = [
            (NO, [0, 0], true, 1),
            // Down before it: 5 s from the release, at most the rest of the 10 s from the
            // press. For 0.5 s or less it is a brush, and the red counts as if it had not been.
            ([4, 1], [0, 1], true, 1),
            ([4, 6], [0, 4], true, 1),
            ([4, 6], [0, 5], true, 100),
            ([4, 10], [0, 1], true, 100),
            ([4, 6], [0, 12], true, 100),
            ([4, 60], [0, 30], true, 100),
            ([4, 150], [0, 40], true, 11),
            ([4, 150], [0, 60], true, 1),
            // Let go before it, or down with it or after it: as with the cruise on.
            ([4, 6], NO, true, 1),
            ([4, 0], [0, 6], true, 10),
            ([4, 0], [1, 6], true, 10),
            ([4, 0], [9, 6], true, 10),
            // The driver switches it on.
            ([4, 6], [0, 12], false, 1),
        ];
        for steps in [1, 2] {
            for ([wait, by_hand], [pause, held], by_itself, back) in cases {
                let mut a = Approach::at(steps, 12., [90., 7.], true);
                a.car.brake_pressed = true;
                run(&mut a, 8, false, false);
                a.car.brake_pressed = false;
                run(&mut a, wait, false, false);
                run(&mut a, by_hand, false, true);
                a.car.engine_cruise_returns = by_itself;
                run(&mut a, pause, true, false);
                run(&mut a, held, true, true);
                let name = format!("{steps} {wait} {by_hand} {pause} {held} {by_itself}");
                assert_eq!(a.stop_begins(300), Some(back), "{name}");
                // The next pedal is a first one, unless the last one is less than 10 s old.
                a.pedal(7);
                let next = if matches!(back, 10 | 100) { 194 } else { 10 };
                assert_eq!(a.stop_begins(300), Some(next), "{name}");
            }
        }
        // After the 5 s a red that needs more than 2 m/s2 is the one being passed. A second
        // press means the rest of the 10 s whatever the red needs.
        for (end, again, back) in [(37., 0, 100), (35., 0, 183), (37., 2, 180)] {
            let mut a = Approach::at(1, 12., [90., 7.], true);
            run(&mut a, 4, false, false);
            run(&mut a, 6, false, true);
            a.car.engine_cruise_returns = true;
            run(&mut a, 12, true, true);
            a.plan([end, 0.]);
            run(&mut a, usize::from(again > 0), true, false);
            run(&mut a, again, true, true);
            assert_eq!(a.stop_begins(300), Some(back), "{end} {again}");
        }
        // The card tells for 3 s that the engine mode did it: a longer pedal counts the same.
        for more in [0, 10, 20, 30] {
            let mut a = Approach::at(1, 12., [90., 7.], true);
            run(&mut a, 4, false, false);
            run(&mut a, 6, false, true);
            a.car.engine_cruise_returns = true;
            run(&mut a, 60, true, true);
            a.car.engine_cruise_returns = false;
            run(&mut a, more, true, true);
            assert_eq!(a.stop_begins(300), Some(100), "{more}");
        }
        // Frames without the red do not shorten the 5 s.
        let mut a = Approach::at(1, 12., [90., 7.], true);
        run(&mut a, 4, false, false);
        run(&mut a, 6, false, true);
        a.car.engine_cruise_returns = true;
        run(&mut a, 12, true, true);
        a.plan([140., 12.]);
        a.red = false;
        assert_eq!(a.stop_begins(50), None);
        a.plan([90., 7.]);
        a.red = true;
        assert_eq!(a.stop_begins(300), Some(50));
        // Only a pedal that ended a stop by hand: not one for a light that turns red under
        // it, however lately the driver passed another one with the cruise on.
        let mut a = Approach::fast();
        a.pedal(7);
        a.stop_begins(5);
        a.pedal(7);
        a.plan([140., 12.]);
        a.red = false;
        run(&mut a, 20, false, false);
        a.frame(false, true);
        a.plan([90., 7.]);
        a.red = true;
        run(&mut a, 20, false, true);
        a.car.engine_cruise_returns = true;
        a.frame(true, true);
        assert!(a.stop_begins(20).is_some());
        // Nor one that comes after the pedal that ended a stop was let go.
        let mut a = Approach::fast();
        run(&mut a, 2, false, false);
        run(&mut a, 12, false, true);
        a.plan([140., 12.]);
        a.red = false;
        run(&mut a, 20, false, false);
        run(&mut a, 12, false, true);
        a.plan([90., 7.]);
        a.red = true;
        run(&mut a, 12, false, true);
        a.car.engine_cruise_returns = true;
        a.frame(true, true);
        assert!(a.stop_begins(20).is_some());
    }

    /// A road with stop lines, all of them red, on which the car keeps its speed.
    struct Road {
        a: Approach,
        /// Metres driven.
        place: f64,
        lines: Vec<f64>,
    }
    impl Road {
        /// The engine mode switches the cruise on under a pedal that is let go at `release` m.
        fn passing(speed: f64, lines: &[f64], release: f64) -> Self {
            let mut a = Approach::at(1, speed, [lines[0], 0.], true);
            a.car.engine_cruise_returns = true;
            let lines = lines.to_vec();
            let mut road = Self {
                a,
                place: 0.,
                lines,
            };
            for i in 0..10 {
                road.frame(false, i >= 4);
            }
            while road.place < release {
                road.frame(true, true);
            }
            road
        }
        fn frame(&mut self, engaged: bool, gas: bool) -> bool {
            self.place += self.a.car.v_ego * 0.05;
            let ahead = self.lines.iter().find(|line| **line > self.place + 0.5);
            self.a.red = ahead.is_some();
            self.a
                .plan(ahead.map_or([140., 12.], |line| [line - self.place, 0.]));
            self.a.frame(engaged, gas)
        }
        /// Where the stop begins with the foot off.
        fn stops_at(&mut self) -> Option<f64> {
            while self.place < 250. {
                if self.frame(true, false) {
                    return Some(self.place.round());
                }
            }
            None
        }
    }

    #[test]
    fn the_pedal_that_passes_a_line_says_nothing_about_the_next_one() {
        // The first red 50 m ahead at 43 km/h; the line is read 1 m too far.
        for next in [90., 110., 150.] {
            let mut road = Road::passing(12., &[50., next], 24.);
            assert_eq!(road.stops_at(), Some(51.), "{next}");
            // The pedal is let go only after the line.
            let mut road = Road::passing(12., &[50., next], 60.);
            assert_eq!(road.stops_at(), Some(61.), "{next}");
            // Pressed once more before it.
            let mut road = Road::passing(12., &[50., next], 24.);
            road.frame(true, false);
            road.frame(true, true);
            assert_eq!(road.stops_at(), Some(51.), "{next}");
        }
        // The same line read again 20 m farther on, twice: the car does not stop beyond it.
        let mut road = Road::passing(12., &[50.], 12.);
        for line in [70., 90.] {
            road.lines = vec![line];
            road.frame(true, true);
        }
        assert_eq!(road.stops_at(), None);
        // Also when no red is read in between.
        let mut road = Road::passing(12., &[50.], 24.);
        while road.place < 56. {
            assert!(!road.frame(true, false));
        }
        road.lines = vec![75.];
        assert_eq!(road.stops_at(), None);
        // One that jumps on before the car is there may be the same.
        let mut road = Road::passing(12., &[50.], 24.);
        road.lines = vec![110.];
        assert_eq!(road.stops_at(), Some(51.));
        // A stop taken up again before the line, and passed with two presses: 10 s.
        let mut road = Road::passing(6., &[80., 140.], 8.);
        let place = road.stops_at().unwrap();
        assert!(place < 40., "{place}");
        for gas in [true, false, true] {
            road.frame(true, gas);
        }
        let ten = 200. * 0.3;
        assert!(road.stops_at().unwrap() > place + ten - 1.);
    }

    /// 01-01 review; route 77 at 1698 s: the average read 100 m for a line 54 m ahead.
    #[test]
    fn a_pedal_just_after_the_red_begins_writes_down_the_line_and_not_the_way_on() {
        // 45 km/h, a yellow 45 m before the line, the next red 60 m after it.
        for after in [1, 2, 4, 6, 8, 10, 12, 20] {
            let mut a = Approach::at(1, 12.5, [45., 0.], true);
            a.red = false;
            a.plan([131., 12.5]);
            for _ in 0..60 {
                a.frame(false, false);
            }
            assert_eq!(a.planner.x_state, XState::E2eCruise);
            a.red = true;
            a.car.engine_cruise_returns = true;
            let mut road = Road {
                a,
                place: 0.,
                lines: vec![45., 105.],
            };
            while !road.frame(false, false) {}
            for _ in 1..after {
                assert!(road.frame(false, false));
            }
            road.frame(false, true);
            let line = road.a.planner.passed_line.unwrap() + road.place;
            assert!((40. ..52.).contains(&line), "{after}: {line}");
            for _ in 0..3 {
                road.frame(false, true);
            }
            for _ in 0..12 {
                road.frame(true, true);
            }
            let stop = road.stops_at().unwrap();
            // Past the first line, and early enough for the second one.
            assert!((45. ..65.).contains(&stop), "{after}: {stop}");
        }
    }

    /// While the red is not read the lines stand still, and on the drives the nearer one is
    /// then too near.
    #[test]
    fn a_pedal_while_the_red_is_not_read_keeps_the_average() {
        let mut a = Approach::at(1, 12., [60., 0.], false);
        a.plan([40., 12.]);
        while a.planner.traffic_state == TrafficState::Red {
            assert!(a.frame(false, false));
        }
        let average = a.planner.x_stop;
        assert!(average > 45. && a.planner.stop_filter.median().unwrap() < 41.);
        a.frame(false, true);
        assert_eq!(a.planner.passed_line, Some(average - 0.6));
    }

    /// The pictures come back after a gap, the red is not read on the first one, and the
    /// radar's second step on it reads it while the pedal goes down.
    #[test]
    fn a_pedal_right_after_a_gap_of_the_model_does_not_end_the_planner() {
        let mut a = Approach::at(1, 12., [60., 0.], false);
        assert!(a.frame(false, false));
        a.planner.interrupt_model();
        // To the side it is a turn, unless the camera sees a red at the end of it.
        a.model.position.y = vec![6.; 33];
        assert!(a.frame(false, false));
        assert_ne!(a.planner.traffic_state, TrafficState::Red);
        assert!(a.planner.stop_filter.median().is_err());
        a.planner.frames_since_camera_red = 0;
        a.car.gas_pressed = true;
        let radar = Radar::default();
        let mut input = observation(&a.car, &a.model, &radar);
        (input.model_ns, input.radar_ns) = (a.stamp, a.stamp);
        input.mode_checks = true;
        step(&mut a.planner, &input).unwrap();
        assert_eq!(a.planner.passed_line, Some(a.planner.x_stop));
    }

    #[test]
    fn a_stop_that_goes_on_after_the_pedal_is_taken_up_again() {
        // The camera's red and the model; however long the pedal was held.
        for pedal in [1, 7, 150] {
            // A turn signal, set by the driver or by the car, changes nothing.
            for right_blinker in [false, true] {
                let mut a = Approach::fast();
                a.car.right_blinker = right_blinker;
                a.pedal(pedal);
                assert_eq!(a.stop_begins(300), Some(10), "{pedal} {right_blinker}");
            }
        }
        // One frame without the red begins the half second again.
        let mut a = Approach::fast();
        a.pedal(7);
        assert_eq!(a.stop_begins(9), None);
        a.red = false;
        assert_eq!(a.stop_begins(1), None);
        a.red = true;
        assert_eq!(a.stop_begins(300), Some(10));
        // A left turn lane: the camera sees no red, the model plans to stand.
        let mut a = Approach::fast();
        a.red = false;
        a.plan([90., 0.]);
        a.pedal(10);
        assert_eq!(a.stop_begins(300), Some(10));
    }

    #[test]
    fn the_pedal_passes_a_red_that_is_no_longer_ours() {
        // The rest of the 10 s from the first of 7 frames.
        let rest = Some(194);
        // The model only slows down and the camera sees no red.
        let mut a = Approach::fast();
        a.red = false;
        a.pedal(7);
        assert_eq!(a.stop_begins(300), rest);
        // 12 m/s and 15 m to go: 5 m/s2.
        let mut a = Approach::fast();
        a.plan([15., 0.]);
        a.pedal(7);
        assert_eq!(a.stop_begins(300), rest);
        // The second pedal of the same approach means it.
        let mut a = Approach::fast();
        a.pedal(7);
        assert_eq!(a.stop_begins(300), Some(10));
        a.pedal(7);
        assert_eq!(a.stop_begins(300), rest);
        // Also when it comes before the stop is taken up again.
        for pause in [1, 9] {
            let mut a = Approach::fast();
            a.pedal(7);
            assert_eq!(a.stop_begins(pause), None);
            a.pedal(7);
            assert_eq!(a.stop_begins(300), Some(187 - pause));
        }
        // The cruise goes off: what the pedal said is gone.
        let mut a = Approach::fast();
        a.pedal(7);
        assert_eq!(a.stop_begins(5), None);
        a.pedal(7);
        assert_eq!(a.stop_begins(20), None);
        a.frame(false, false);
        assert_eq!(a.stop_begins(300), Some(1));
        // Standing at a light ends it, although the count does not run there.
        let mut a = Approach::fast();
        a.pedal(7);
        assert_eq!(a.stop_begins(300), Some(10));
        a.car.v_ego = 0.;
        assert_eq!(a.stop_begins(40), None);
        a.car.v_ego = 12.;
        assert!(a.stop_begins(20).is_some());
        a.pedal(7);
        assert_eq!(a.stop_begins(300), Some(10));
        // After 10 s on the road the next light begins anew.
        let mut a = Approach::fast();
        a.pedal(7);
        assert_eq!(a.stop_begins(300), Some(10));
        a.plan([140., 12.]);
        while a.planner.x_state == XState::E2eStop {
            a.stop_begins(1);
        }
        assert_eq!(a.stop_begins(200), None);
        a.plan([90., 7.]);
        assert!(a.stop_begins(20).is_some());
        a.pedal(7);
        assert_eq!(a.stop_begins(300), Some(10));
    }

    #[test]
    fn a_navigation_green_keeps_its_ten_seconds() {
        let mut a = Approach::fast();
        a.pedal(7);
        assert_eq!(a.stop_begins(300), Some(10));
        let mut navigation = Navigation {
            traffic_state: 1,
            desired_speed: 80.,
            ..Navigation::default()
        };
        let (car, model, radar) = (a.car.clone(), Model::default(), Radar::default());
        let input = observation(&car, &model, &radar);
        for state in [1, 2] {
            navigation.traffic_state = state;
            a.planner
                .navigation(&input, Some(&navigation), 80., &mut || 0.);
        }
        assert_eq!(a.planner.x_state, XState::E2eCruise);
        assert_eq!(a.stop_begins(300), Some(200));
    }

    /// A stopped car behind a leaving lead while the model plans under 20 m.
    #[test]
    fn a_camera_without_red_overrules_the_model_red_at_a_departure() -> Result<(), Error> {
        use crate::signal::transport::Context;
        let track = |color: &str| serde_json::json!([{"box":[640,250,680,270],"raw":color}]);
        // (last observation, detector on, its age, an earlier confirmed red, vetoed)
        for (tracks, enabled, age, latched, vetoed) in [
            (Some(track("red")), true, 0., false, true),
            (Some(track("green")), true, 0., false, false),
            (Some(track("unknown")), true, 0., false, false),
            (Some(serde_json::json!([])), true, 0., false, false),
            // The lead hides the red lamp the car stopped at.
            (Some(serde_json::json!([])), true, 0., true, true),
            (Some(track("unknown")), true, 0., true, true),
            // No current observation: SignalAssistMode 0, stale, absent, malformed.
            (Some(track("green")), false, 0., false, true),
            (Some(track("green")), true, 1., false, true),
            (None, true, 0., false, true),
            (
                Some(serde_json::json!([{"raw":"green"}])),
                true,
                0.,
                false,
                true,
            ),
        ] {
            let name = format!("{tracks:?} {enabled} {age} {latched}");
            let car = CarState::default();
            let radar = Radar::default();
            let model = Model::default();
            let input = observation(&car, &model, &radar);
            let mut planner = CarrotPlanner::new(&mut Settings)?;
            let mut read = |now: f64, tracks: Option<serde_json::Value>, age: f64| {
                let read = StartRead {
                    context: Context {
                        now,
                        selfdrive_enabled: true,
                        enabled,
                        valid: true,
                        drive: true,
                    },
                    observation: tracks.map(|tracks| {
                        serde_json::json!({"timestamp":now-age,"frame_id":(now*1000.) as i64,"session":"camera","tracks":tracks})
                    }),
                };
                // The lead is ahead of the line: following, not held.
                assert!(!planner.signal_start(&input, Some(&read), true, &mut || now));
                planner.traffic_state = TrafficState::Red;
                let red = planner.departure_red();
                planner.traffic_state = TrafficState::Off;
                assert!(!planner.departure_red());
                red
            };
            if latched {
                for i in 0..4 {
                    read(9. + f64::from(i) * 0.2, Some(track("red")), 0.);
                }
            }
            assert_eq!(read(10., tracks, age), vetoed, "{name}");
        }
        let mut planner = CarrotPlanner::new(&mut Settings)?;
        planner.traffic_state = TrafficState::Red;
        assert!(planner.departure_red(), "no signal source at all");
        Ok(())
    }

    /// The model red that no longer blocks the departure must not stop the car
    /// again: with a lead ahead the state stays `Lead` and no stop line reaches
    /// the MPC, from standstill through the 3 s, 3 m/s of the departure.
    #[test]
    fn a_model_red_does_not_stop_a_departure_behind_a_lead() -> Result<(), Error> {
        let mut planner = CarrotPlanner::new(&mut Settings)?;
        let mut short = Model::default();
        short.position.x = vec![2.; 33];
        short.position.y = vec![0.; 33];
        short.velocity.x = vec![0.; 33];
        let mut radar = Radar::default();
        radar.lead_one.status = true;
        radar.lead_one.radar = true;
        let mut reds = 0;
        for frame in 1_u32..=80 {
            let since = maximum(0., f64::from(frame) * 0.05 - 1.);
            radar.lead_one.d_rel = 4. + since;
            let car = CarState {
                v_ego: since,
                standstill: since == 0.,
                ..CarState::default()
            };
            let mut input = observation(&car, &short, &radar);
            input.mode_checks = true;
            input.model_ns = u64::from(frame) * 50_000_000;
            input.radar_ns = input.model_ns;
            step(&mut planner, &input)?;
            reds += usize::from(planner.traffic_state == TrafficState::Red);
            assert_eq!(planner.x_state, XState::Lead, "{frame}");
            assert_eq!(planner.stop_distance, 1000., "{frame}");
            assert!(planner.cruise_speed > 0., "{frame}");
        }
        assert!(reds > 20, "the model never read red");
        Ok(())
    }

    #[test]
    fn separate_gap_only_applies_to_unassisted_red_approaches() -> Result<(), Error> {
        let mut car = CarState {
            v_ego: 11.,
            ..CarState::default()
        };
        let mut radar = Radar::default();
        let mut red = Model::default();
        red.position.x = vec![25.; 33];
        red.position.y = vec![0.; 33];
        red.velocity.x = vec![11., 0.];
        let mut planner = CarrotPlanner::new(&mut Settings)?;
        let mut input = observation(&car, &red, &radar);
        for _ in 0..10 {
            input.model_ns += 50_000_000;
            step(&mut planner, &input)?;
        }
        assert_eq!(planner.signal_gap, None);
        planner.config.traffic_stop_gap = Some(3.);
        input.model_ns += 50_000_000;
        step(&mut planner, &input)?;
        assert_eq!(planner.signal_gap, Some(3.));
        planner.paddle.stop = true;
        car.paddle_stop_active = true;
        step(&mut planner, &observation(&car, &red, &radar))?;
        assert!(planner.paddle.stop);
        assert_eq!(planner.signal_gap, None);
        car.paddle_stop_active = false;
        step(&mut planner, &observation(&car, &red, &radar))?;
        assert_eq!(planner.signal_gap, Some(3.));
        radar.lead_two.status = true;
        step(&mut planner, &observation(&car, &red, &radar))?;
        assert_eq!(planner.signal_gap, None);
        radar.lead_two.status = false;
        car.soft_hold_active = 1;
        step(&mut planner, &observation(&car, &red, &radar))?;
        assert_eq!(planner.signal_gap, None);
        car.soft_hold_active = 0;
        radar.lead_one.status = true;
        step(&mut planner, &observation(&car, &red, &radar))?;
        assert_eq!(planner.signal_gap, None);
        radar.lead_one.status = false;
        car.gas_pressed = true;
        step(&mut planner, &observation(&car, &red, &radar))?;
        assert_eq!(planner.signal_gap, None);
        Ok(())
    }

    #[test]
    fn red_target_survives_off_and_green_candidates_until_release() -> Result<(), Error> {
        let car = CarState {
            v_ego: 11.,
            ..CarState::default()
        };
        let radar = Radar::default();
        let mut red = Model::default();
        red.position.x = vec![25.; 33];
        red.position.y = vec![0.; 33];
        red.velocity.x = vec![11., 0.];
        let mut go = red.clone();
        go.position.x.fill(140.);
        go.velocity.x[1] = 12.;
        let mut planner = CarrotPlanner::new(&mut Settings)?;
        let mut input = observation(&car, &red, &radar);
        for _ in 0..10 {
            input.model_ns += 50_000_000;
            step(&mut planner, &input)?;
        }
        assert_eq!(planner.traffic_state, TrafficState::Red);
        assert_eq!(planner.x_state, XState::E2eStop);
        let mut remaining = planner.stop_distance;
        assert!((20. ..25.).contains(&remaining));
        input.model = &go;
        // Four frames for the ten-sample speed average to reach 4.8 m/s,
        // then twenty distinct start observations above 5 m/s.
        for frame in 1_u64..=24 {
            input.model_ns += 50_000_000;
            remaining -= 11. * 0.05;
            for _ in 0..2 {
                input.radar_ns += 25_000_000;
                step(&mut planner, &input)?;
                let count = frame.saturating_sub(4);
                assert_eq!(planner.start_sign_count, count);
                if count < 20 {
                    assert_eq!(planner.x_state, XState::E2eStop);
                    assert_eq!(planner.stop_distance, remaining);
                    assert_eq!(planner.x_stop, 25.);
                    assert!(planner.cruise_speed < 11.);
                } else {
                    assert_eq!(planner.x_state, XState::E2eCruise);
                    assert_eq!(planner.stop_distance, 1000.);
                }
            }
        }
        Ok(())
    }

    #[test]
    fn gap_relief_needs_matching_model_and_lamp_directions() -> Result<(), Error> {
        use openpilot_cereal::log_capnp::{LaneChangeDirection as D, LaneChangeState};
        let mut planner = CarrotPlanner::new(&mut Settings)?;
        let mut model = Model::default();
        model.meta.lane_change_state = LaneChangeState::LaneChangeStarting;
        model.meta.desire_state = vec![0., 0., 0., 0.7, 0.3];
        let radar = Radar {
            lead_one: slower_lead(60.),
            ..Radar::default()
        };
        let mut stamp = 0;
        for (direction, left, right, expected) in [
            (D::Left, true, false, 0.7),
            (D::Left, false, true, 0.),
            (D::Right, true, true, 0.),
            (D::Right, false, false, 0.),
            (D::None, false, true, 0.),
            (D::Right, false, true, 0.3),
            (D::Left, true, false, 0.7),
        ] {
            let car = CarState {
                left_blinker: left,
                right_blinker: right,
                v_ego: 20.,
                ..CarState::default()
            };
            model.meta.lane_change_direction = direction;
            stamp += 50_000_000;
            let mut input = observation(&car, &model, &radar);
            input.model_ns = stamp;
            input.radar_ns = stamp;
            input.lane_valid = true;
            planner.observe_model(stamp);
            planner.update_desire(&input)?;
            assert!(planner.lane_change_active);
            assert_eq!(planner.desire_state, expected);
            assert_eq!(planner.desire_state_count, u64::from(expected > 0.));
            assert_eq!(planner.leaving.active, expected > 0.);
        }
        Ok(())
    }

    #[test]
    fn a_broken_frame_stops_the_relief_and_keeps_the_lead_of_the_start() -> Result<(), Error> {
        use openpilot_cereal::log_capnp::LaneChangeState;
        let mut planner = CarrotPlanner::new(&mut Settings)?;
        let car = CarState {
            left_blinker: true,
            v_ego: 20.,
            ..CarState::default()
        };
        let mut model = Model::default();
        model.meta.lane_change_direction = openpilot_cereal::log_capnp::LaneChangeDirection::Left;
        let mut stamp = 0;
        for (desire, distance, count, active) in [
            (Some(0.7), 60., 1, true),
            (None, 60., 0, false),
            (Some(f64::NAN), 60., 0, false),
            (Some(1.1), 60., 0, false),
            // Back, but behind the car ahead in the other lane.
            (Some(0.6), 90., 1, false),
            (Some(0.6), 60., 2, true),
            // Between two changes: the next one has its own lead.
            (None, 60., 0, false),
            (Some(0.6), 90., 1, true),
        ] {
            let between = stamp == 6 * 50_000_000;
            model.meta.lane_change_state = if between {
                LaneChangeState::PreLaneChange
            } else {
                LaneChangeState::LaneChangeStarting
            };
            model.meta.desire_state = vec![0.; 3];
            model.meta.desire_state.extend(desire);
            let radar = Radar {
                lead_one: slower_lead(distance),
                ..Radar::default()
            };
            let mut input = observation(&car, &model, &radar);
            stamp += 50_000_000;
            input.model_ns = stamp;
            input.radar_ns = stamp;
            input.lane_valid = true;
            planner.observe_model(stamp);
            planner.update_desire(&input)?;
            assert_eq!(planner.lane_change_active, !between);
            assert_eq!(planner.desire_state_count, count);
            assert_eq!(
                planner.desire_state,
                desire.filter(|_| count > 0).unwrap_or(0.)
            );
            assert_eq!(planner.leaving.active, active, "{stamp}");
        }
        Ok(())
    }

    #[test]
    fn an_inconclusive_frame_cannot_move_or_erase_an_active_stop() -> Result<(), Error> {
        let radar = Radar::default();
        for speed in [2., 11.] {
            let car = CarState {
                v_ego: speed,
                ..CarState::default()
            };
            let mut red = Model::default();
            red.position.x = vec![40.; 33];
            red.position.y = vec![0.; 33];
            red.velocity.x = vec![speed, 0.];
            let mut uncertain = red.clone();
            uncertain.position.x.fill(140.);
            let mut go = uncertain.clone();
            go.velocity.x[1] = 12.;
            let mut planner = CarrotPlanner::new(&mut Settings)?;
            let mut input = observation(&car, &red, &radar);
            for _ in 0..10 {
                input.model_ns += 50_000_000;
                step(&mut planner, &input)?;
            }
            assert_eq!(planner.traffic_state, TrafficState::Red);
            assert_eq!(planner.x_state, XState::E2eStop);
            let mut remaining = planner.stop_distance;
            for frame in 0..=25 {
                input.model = if frame == 0 { &uncertain } else { &go };
                input.model_ns += 50_000_000;
                remaining -= speed * 0.05;
                for _ in 0..2 {
                    input.radar_ns += 25_000_000;
                    step(&mut planner, &input)?;
                    if frame == 0 {
                        assert_eq!(planner.traffic_state, TrafficState::Off);
                        assert_eq!(planner.start_sign_count, 0);
                    }
                    if speed < 3. || planner.start_sign_count < 20 {
                        assert_eq!(planner.x_state, XState::E2eStop);
                        assert_eq!(planner.stop_distance, remaining);
                        assert_eq!(planner.x_stop, 40.);
                    } else {
                        assert_eq!(planner.x_state, XState::E2eCruise);
                        assert_eq!(planner.stop_distance, 1000.);
                    }
                }
            }
            assert!(planner.start_sign_count >= 20);
        }
        Ok(())
    }

    #[test]
    fn a_stop_without_fresh_red_is_released_and_a_crawl_can_go_on_green() -> Result<(), Error> {
        // Route 0000001b seg 8: a crawl read red for a moment, then neither
        // red nor green for 10 s, then green below 3 m/s.
        let speed = 2.;
        let car = CarState {
            v_ego: speed,
            ..CarState::default()
        };
        let radar = Radar::default();
        let mut red = Model::default();
        red.position.x = vec![40.; 33];
        red.position.y = vec![0.; 33];
        red.velocity.x = vec![speed, 0.];
        let mut crawl = red.clone();
        crawl.position.x.fill(140.);
        crawl.velocity.x[1] = 3.5;
        let mut go = crawl.clone();
        go.velocity.x[1] = 12.;
        let mut planner = CarrotPlanner::new(&mut Settings)?;
        let mut input = observation(&car, &red, &radar);
        for _ in 0..10 {
            input.model_ns += 50_000_000;
            step(&mut planner, &input)?;
        }
        assert_eq!(planner.x_state, XState::E2eStop);
        input.model = &crawl;
        let mut since_red = 0_u64;
        let mut released = false;
        for _ in 0..80 {
            input.model_ns += 50_000_000;
            for _ in 0..2 {
                input.radar_ns += 25_000_000;
                step(&mut planner, &input)?;
            }
            since_red = if planner.traffic_state == TrafficState::Red {
                0
            } else {
                since_red + 1
            };
            assert_ne!(planner.traffic_state, TrafficState::Green);
            assert_eq!(planner.x_state, XState::E2eStop);
            if since_red <= update::RED_EVIDENCE_FRAMES {
                assert!(planner.stop_distance < 300., "{since_red}");
            } else {
                assert_eq!(planner.stop_distance, 1000., "{since_red}");
                released = true;
            }
        }
        assert!(released);
        input.model = &go;
        for _ in 0..40 {
            input.model_ns += 50_000_000;
            for _ in 0..2 {
                input.radar_ns += 25_000_000;
                step(&mut planner, &input)?;
            }
            assert_eq!(planner.stop_distance, 1000.);
        }
        assert_eq!(planner.x_state, XState::E2eCruise);
        Ok(())
    }

    #[test]
    fn a_slow_roll_next_to_the_line_still_holds_without_fresh_red() -> Result<(), Error> {
        // carrot 00d9cae3b: the model planned "go" 2 m before a red line.
        let speed = 0.5;
        let car = CarState {
            v_ego: speed,
            ..CarState::default()
        };
        let radar = Radar::default();
        let mut red = Model::default();
        red.position.x = vec![4.; 33];
        red.position.y = vec![0.; 33];
        red.velocity.x = vec![speed, 0.];
        let mut go = red.clone();
        go.position.x.fill(140.);
        go.velocity.x[1] = 12.;
        let mut planner = CarrotPlanner::new(&mut Settings)?;
        let mut input = observation(&car, &red, &radar);
        for _ in 0..10 {
            input.model_ns += 50_000_000;
            step(&mut planner, &input)?;
        }
        assert_eq!(planner.x_state, XState::E2eStop);
        assert!(planner.stop_distance <= update::SLOW_ROLL_LINE);
        input.model = &go;
        for _ in 0..80 {
            input.model_ns += 50_000_000;
            for _ in 0..2 {
                input.radar_ns += 25_000_000;
                step(&mut planner, &input)?;
            }
            assert_eq!(planner.x_state, XState::E2eStop);
            assert!(planner.stop_distance <= update::SLOW_ROLL_LINE);
        }
        assert!(planner.frames_since_red > update::RED_EVIDENCE_FRAMES);
        assert!(planner.start_sign_count >= 20);
        Ok(())
    }

    #[test]
    fn a_pedal_or_near_lead_still_overrides_a_pending_green() -> Result<(), Error> {
        let car = CarState {
            v_ego: 11.,
            ..CarState::default()
        };
        let gas = CarState {
            gas_pressed: true,
            ..car.clone()
        };
        let radar = Radar::default();
        let mut near = radar;
        near.lead_one.status = true;
        near.lead_one.d_rel = 12.;
        let mut go = Model::default();
        go.position.x = vec![140.; 33];
        go.position.y = vec![0.; 33];
        go.velocity.x = vec![11., 12.];
        for (driver, leads, expected) in [
            (&gas, &radar, XState::E2eCruise),
            (&car, &near, XState::Lead),
        ] {
            let mut planner = CarrotPlanner::new(&mut Settings)?;
            planner.x_state = XState::E2eStop;
            // E2eStop is entered from a red frame (pin's red-evidence rule).
            planner.frames_since_red = 0;
            planner.actual_stop_distance = 25.;
            planner.stop_distance = 25.;
            planner.x_stop = 25.;
            let mut input = observation(&car, &go, &radar);
            input.model_ns = 50_000_000;
            step(&mut planner, &input)?;
            assert_eq!(planner.start_sign_count, 1);
            assert_eq!(planner.x_state, XState::E2eStop);
            assert!(planner.stop_distance < 25.);
            input.car = driver;
            input.radar = leads;
            input.radar_ns += 25_000_000;
            input.mode_checks = true;
            step(&mut planner, &input)?;
            assert_eq!(planner.x_state, expected);
            assert_eq!(planner.stop_distance, 1000.);
            assert_eq!(planner.start_sign_count, 1);
        }
        Ok(())
    }

    #[test]
    fn a_stale_lead_cannot_hide_red_or_take_over_a_stop() -> Result<(), Error> {
        let car = CarState {
            v_ego: 11.,
            ..CarState::default()
        };
        let mut red = Model::default();
        red.position.x = vec![25.; 33];
        red.position.y = vec![0.; 33];
        red.velocity.x = vec![11., 0.];
        let mut radar = Radar::default();
        radar.lead_one.status = true;
        radar.lead_one.d_rel = 12.;
        let mut planner = CarrotPlanner::new(&mut Settings)?;
        let mut input = observation(&car, &red, &radar);
        input.radar_ns = 25_000_000;
        for _ in 0..3 {
            input.model_ns += 50_000_000;
            step(&mut planner, &input)?;
            assert_eq!(planner.traffic_state, TrafficState::Red);
            assert_eq!(planner.x_state, XState::E2eStop);
            assert!(planner.stop_distance < 25.);
        }
        input.mode_checks = true;
        input.radar_ns = input.model_ns;
        step(&mut planner, &input)?;
        assert_eq!(planner.x_state, XState::Lead);
        assert_eq!(planner.stop_distance, 1000.);
        Ok(())
    }

    #[test]
    fn camera_loss_restarts_green_confirmation_and_keeps_the_line() -> Result<(), Error> {
        let car = CarState {
            v_ego: 11.,
            ..CarState::default()
        };
        let mut go = Model::default();
        go.position.x = vec![140.; 33];
        go.position.y = vec![0.; 33];
        go.velocity.x = vec![11., 12.];
        let radar = Radar::default();
        for explicit_loss in [false, true] {
            let mut planner = CarrotPlanner::new(&mut Settings)?;
            planner.x_state = XState::E2eStop;
            // E2eStop is entered from a red frame (pin's red-evidence rule).
            planner.frames_since_red = 0;
            planner.actual_stop_distance = 40.;
            planner.stop_distance = 40.;
            planner.x_stop = 40.;
            let mut input = observation(&car, &go, &radar);
            for _ in 0..19 {
                input.model_ns += 50_000_000;
                step(&mut planner, &input)?;
            }
            assert_eq!(planner.start_sign_count, 19);
            let distance = planner.stop_distance;
            if explicit_loss {
                planner.interrupt_model();
                input.model_ns += 50_000_000;
            } else {
                input.model_ns += 500_000_000;
            }
            step(&mut planner, &input)?;
            assert_eq!(planner.start_sign_count, 1);
            assert_eq!(planner.x_state, XState::E2eStop);
            assert_eq!(planner.stop_distance, distance - 11. * 0.05);
            assert_eq!(planner.x_stop, 40.);
        }
        Ok(())
    }

    #[test]
    fn radar_refresh_does_not_double_congestion_time_or_stop_travel() -> Result<(), Error> {
        let car = CarState {
            v_ego: 2.,
            ..CarState::default()
        };
        let mut model = Model::default();
        model.position.x = vec![8.; 33];
        model.position.y = vec![0.; 33];
        model.velocity.x = vec![2., 0.];
        let mut radar = Radar::default();
        radar.lead_one.status = true;
        radar.lead_one.d_rel = 12.;
        let mut planner = CarrotPlanner::new(&mut Settings)?;
        let mut input = observation(&car, &model, &radar);
        input.mode_checks = true;
        planner.x_state = XState::E2eStop;
        planner.actual_stop_distance = 5.;
        let mut remaining = 5.;
        for frame in 1..=6 {
            input.model_ns += 50_000_000;
            remaining -= 2. * 0.05;
            for _ in 0..2 {
                input.radar_ns += 25_000_000;
                step(&mut planner, &input)?;
                let safe = planner.detector.mode(1) == DrivingMode::Safe;
                assert_eq!(safe, frame == 6);
                assert_eq!(planner.stop_distance, remaining);
            }
        }
        Ok(())
    }

    #[test]
    fn two_planner_ticks_per_camera_frame_still_require_twenty_greens() -> Result<(), Error> {
        let mut planner = CarrotPlanner::new(&mut Settings)?;
        planner.x_state = XState::E2eStop;
        planner.stop_distance = 1000.;
        let car = CarState {
            v_ego: 11.,
            ..CarState::default()
        };
        let mut model = Model::default();
        model.position.x = vec![140.; 33];
        model.position.y = vec![0.; 33];
        model.velocity.x = vec![11., 12.];
        let mut shorter = model.clone();
        shorter.position.x[31] = 100.;
        shorter.velocity.x[1] = 10.;
        let radar = Radar::default();
        let mut input = observation(&car, &model, &radar);
        for frame in 1..=20 {
            input.model = if frame == 2 { &shorter } else { &model };
            input.model_ns = frame * 50_000_000;
            for _ in 0..2 {
                input.radar_ns += 25_000_000;
                step(&mut planner, &input)?;
                if frame == 2 {
                    // Stop medians are 140 and 120. A second tick adds no weight.
                    assert_eq!(planner.x_stop, 130.);
                    assert_eq!(planner.velocity_filter.mean()?, 11.);
                }
                assert_eq!(planner.start_sign_count, frame);
                assert_eq!(planner.x_state == XState::E2eCruise, frame == 20);
            }
        }
        planner.observe_model(input.model_ns - 50_000_000);
        assert!(!planner.model_updated);
        assert_eq!(planner.start_sign_count, 0);
        Ok(())
    }

    #[test]
    fn a_brief_green_does_not_release_a_stop_being_approached() {
        let mut planner = CarrotPlanner::new(&mut Settings).unwrap();
        let car = CarState {
            v_ego: 11.,
            ..CarState::default()
        };
        let (model, radar) = (Model::default(), Radar::default());
        let input = observation(&car, &model, &radar);
        // carrot 00d9cae3b: rolling to a red line below 3 m/s, even a steady
        // green does not release the stop.
        for (count, hold, released) in [
            (5, false, false),
            (19, false, false),
            (20, false, true),
            (40, true, false),
        ] {
            planner.x_state = XState::E2eStop;
            planner.traffic_state = TrafficState::Green;
            planner.start_sign_count = count;
            let (mut cruise, mut stop_model) = (20., 50.);
            planner
                .transition(
                    &input,
                    &mut cruise,
                    [50., 50.],
                    &mut stop_model,
                    (TrafficState::Red, hold),
                    &mut || 100.,
                )
                .unwrap();
            assert_eq!(planner.x_state == XState::E2eCruise, released, "{count}");
        }
    }
}

#[cfg(test)]
mod tesla_event_tests {
    use super::*;
    struct Settings;
    impl Parameters for Settings {
        fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
            Ok(if key == "MyDrivingMode" { 3 } else { 0 })
        }
        fn float(&mut self, _: &'static str) -> Result<f64, Error> {
            Ok(0.)
        }
    }

    /// Every event the planner adds must pass the publication check, or the
    /// whole longitudinalPlan fails, as a Tesla stop warning used to.
    #[test]
    fn tesla_stop_events_publish_with_the_signal_events() {
        let mut planner = CarrotPlanner::new(&mut Settings).unwrap();
        planner.add_tesla_event(true, &mut || 0.);
        planner.add_tesla_event(false, &mut || 0.);
        assert_eq!(planner.events.len(), 2);
        let signal = [
            EventName::AudioRefuse,
            EventName::TrafficStopping,
            EventName::TrafficSignGreen,
            EventName::TrafficSignChanged,
        ];
        for name in planner.events.iter().copied().chain(signal) {
            assert!(CarrotPlanner::publishable_event(name), "{name:?}");
        }
        assert!(!CarrotPlanner::publishable_event(EventName::PandaCanFault));
    }
}
