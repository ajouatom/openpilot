//! Preview a closing lead (carrot-wip bb2e1232b `lead_entry.py`). Only the
//! low-speed path can request an earlier engagement.
use crate::math::{maximum, minimum};
use openpilot_cereal::{
    car_capnp::car_state::{self, GearShifter},
    log_capnp::{event, longitudinal_plan::LongitudinalPlanSource},
};
use openpilot_messaging::state::{State, Topic};

/// m/s. Below it card may engage for the lead.
pub const CRAWL_LIMIT: f64 = 3.;
/// m/s^2. Applies only to the extra handover term.
pub const MAX_ENTRY_BRAKE: f64 = 0.35;

#[derive(Clone, Copy, Debug, Default)]
pub struct Lead {
    /// Tracked by the radar itself, not by the model alone.
    pub tracked: bool,
    pub track: i32,
    pub distance: f64,
    pub relative_speed: f64,
    pub lateral: f64,
    pub speed: f64,
    pub accel: f64,
    pub probability: f64,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Source {
    Lead,
    Cruise,
    #[default]
    Other,
}
/// carState, radarState and longitudinalPlan as one reading.
#[derive(Clone, Copy, Debug, Default)]
pub struct Sample {
    pub now: f64,
    /// radarState and longitudinalPlan are `current`.
    pub current: bool,
    /// radarState logMonoTime (ns).
    pub radar_time: u64,
    pub speed: f64,
    pub accel: f64,
    pub steer_angle: f64,
    /// Valid CAN in Drive, with cruise available and not at a standstill.
    pub ready: bool,
    pub gas: bool,
    /// The driver, a hold, a stock intervention, a fault, a planned stop, a
    /// signal, a second lead, a cut-in or a radar error rules a preview out.
    pub blocked: bool,
    /// carState.activateCruise
    pub activate: i16,
    pub source: Source,
    pub desired_distance: f64,
    pub lead: Lead,
}

/// Recent by delivery and by the publisher's own clock.
pub fn current(topic: &Topic, now: f64) -> bool {
    topic.fresh(now, 0.12) && (0. ..=0.12).contains(&(now - topic.log_mono_time as f64 * 1e-9))
}

impl Sample {
    /// `None` if a message cannot be read, which rules a preview out.
    pub fn read(state: &State, car: car_state::Reader<'_>, now: f64) -> Option<Self> {
        let radar_topic = state.topic("radarState").ok()?;
        let plan_topic = state.topic("longitudinalPlan").ok()?;
        let event::RadarState(radar) = radar_topic.event().ok()?.which().ok()? else {
            return None;
        };
        let event::LongitudinalPlan(plan) = plan_topic.event().ok()?.which().ok()? else {
            return None;
        };
        let (radar, plan) = (radar.ok()?, plan.ok()?);
        let cruise = car.get_cruise_state().ok()?;
        let errors = radar.get_radar_errors().ok()?;
        let lead = radar.get_lead_one().ok()?;
        Some(Self {
            now,
            current: current(radar_topic, now) && current(plan_topic, now),
            radar_time: radar_topic.log_mono_time,
            speed: f64::from(car.get_v_ego()),
            accel: f64::from(car.get_a_ego()),
            steer_angle: f64::from(car.get_steering_angle_deg()),
            ready: car.get_can_valid()
                && car.get_gear_shifter() == Ok(GearShifter::Drive)
                && cruise.get_available()
                && !cruise.get_standstill(),
            gas: car.get_gas_pressed(),
            blocked: car.get_brake_pressed()
                || car.get_standstill()
                || car.get_brake_hold_active()
                || car.get_parking_brake()
                || car.get_soft_hold_active() != 0
                || car.get_stock_aeb()
                || car.get_stock_fcw()
                || car.get_acc_faulted()
                || car.get_door_open()
                || car.get_seatbelt_unlatched()
                || car.get_carrot_cruise() != 0
                || car.get_left_blinker()
                || car.get_right_blinker()
                || car.get_steering_pressed()
                || !car.get_button_events().ok()?.is_empty()
                || plan.get_x_state() != 0
                || plan.get_signal_assist_action() != 0
                || matches!(plan.get_signal_observation_color(), 1 | 3)
                || plan.get_should_stop()
                || plan.get_fcw()
                || errors.get_can_error()
                || errors.get_radar_fault()
                || errors.get_wrong_config()
                || errors.get_radar_unavailable_temporary()
                || radar.get_lead_two().ok()?.get_status()
                || radar.get_lead_cut_in_risk().ok()?.get_status()
                || !radar.get_leads_cut_in().ok()?.is_empty(),
            activate: car.get_activate_cruise(),
            source: match plan.get_longitudinal_plan_source() {
                Ok(LongitudinalPlanSource::Lead0) => Source::Lead,
                Ok(LongitudinalPlanSource::Cruise) => Source::Cruise,
                _ => Source::Other,
            },
            desired_distance: f64::from(plan.get_desired_distance()),
            lead: Lead {
                tracked: lead.get_status() && lead.get_radar() && lead.get_radar_track_id() >= 0,
                track: lead.get_radar_track_id(),
                distance: f64::from(lead.get_d_rel()),
                relative_speed: f64::from(lead.get_v_rel()),
                lateral: f64::from(lead.get_y_rel()),
                speed: f64::from(lead.get_v_lead()),
                accel: f64::from(lead.get_a_lead_k()),
                probability: f64::from(lead.get_model_prob()),
            },
        })
    }
}

/// The demand at a stable lead. Observing a pedal override never permits
/// actuation.
fn entry_accel(s: &Sample, moving: bool, observing: bool) -> Option<f64> {
    let lead = &s.lead;
    // While moving, the planner already accounts for speed, TF and relative
    // braking distance: do not extend the low-speed threshold to highways.
    let in_range = if moving {
        (CRAWL_LIMIT..=40.).contains(&s.speed)
            && -0.4 < s.accel
            && s.accel < 1.5
            && 4. < lead.distance
            && lead.distance <= 120.
            && -12. < lead.relative_speed
            && lead.relative_speed < -0.45
            && 4. < s.desired_distance
            && s.desired_distance <= 150.
            && s.source != Source::Other
    } else {
        0.8 < s.speed
            && s.speed < CRAWL_LIMIT
            && -0.4 < s.accel
            && s.accel < 0.8
            && 4. < lead.distance
            && lead.distance < 8.
            && -3. < lead.relative_speed
            && lead.relative_speed < -0.45
            && s.source == Source::Lead
    };
    let steady = s.ready
        && !s.blocked
        && (!s.gas || (moving && observing))
        && s.steer_angle.abs() < 15.
        && lead.tracked
        && (0.9..=1.).contains(&lead.probability)
        && lead.lateral.abs() < 0.6
        && -3. < lead.accel
        && lead.accel < -0.25
        && 0. <= lead.speed
        && lead.speed < s.speed
        && (lead.speed - s.speed - lead.relative_speed).abs() < 0.5;
    if !(in_range && steady) {
        return None;
    }
    // Project the gap and closing speed over the handover. Stop integrating a
    // decelerating lead at zero speed: never extrapolate a reversing lead.
    let horizon = 0.45;
    let closing = -lead.relative_speed;
    let travel = minimum(horizon, lead.speed / -lead.accel);
    let lost = closing * horizon - lead.accel * travel * (horizon - 0.5 * travel);
    let predicted = minimum(s.speed, closing - lead.accel * travel);
    let boundary = if moving {
        s.desired_distance
    } else {
        4. + (s.speed.powi(2) + predicted.powi(2)) / 3.
    };
    if lead.distance - lost >= boundary {
        return None;
    }
    let demand = closing.powi(2) / (2. * (lead.distance - 4.));
    Some(-minimum(MAX_ENTRY_BRAKE, demand))
}

struct Track {
    id: i32,
    moving: bool,
    first: u64,
    last: u64,
    distance: f64,
    accel: Option<f64>,
    request: Option<f64>,
    start: Option<f64>,
}

/// One observer per process. card requests the engagement, controlsd never
/// does.
#[derive(Default)]
pub struct LeadEntry {
    controller: bool,
    track: Option<Track>,
}
impl LeadEntry {
    pub fn controller() -> Self {
        Self {
            controller: true,
            track: None,
        }
    }

    pub fn update(&mut self, s: &Sample, allowed: bool, active: bool) -> Option<f64> {
        // Every early return leaves no track: evidence must be stable again.
        let previous = self.track.take();
        if !allowed || !s.current || s.radar_time == 0 {
            return None;
        }
        let (now, stamp) = (s.now, s.radar_time);
        let moving = self.controller && s.speed >= CRAWL_LIMIT;
        let accel = entry_accel(s, moving, !active)?;
        if previous.as_ref().is_some_and(|track| stamp < track.last) {
            return None;
        }
        let same = previous.filter(|track| {
            let dt = (stamp - track.last) as f64 * 1e-9;
            let jump = s.lead.distance - track.distance - s.lead.relative_speed * dt;
            track.id == s.lead.track && track.moving == moving && dt <= 0.12 && jump.abs() <= 0.6
        });
        let mut track = match same {
            Some(track) => track,
            None if active => return None,
            None => Track {
                id: s.lead.track,
                moving,
                first: stamp,
                last: stamp,
                distance: 0.,
                accel: None,
                request: None,
                start: None,
            },
        };
        track.last = stamp;
        track.distance = s.lead.distance;
        if !active {
            if track.start.is_some() {
                return None;
            }
            // A repeated radar packet cannot establish a track.
            track.accel = (stamp - track.first >= 90_000_000).then_some(accel);
            if track.accel.is_some() && s.activate > 0 {
                track.request = Some(now);
            }
            // The controller can only consume a preview on an actual off to on
            // edge.
            let preview = track.accel.filter(|_| !self.controller);
            self.track = Some(track);
            return preview;
        }
        // Bridge only the initial reset samples following an actual request.
        if (moving || s.activate > 0) && track.start.is_none() {
            track.request = Some(now);
        }
        let (measured, request) = (track.accel?, track.request?);
        if track.start.is_none() && !(0. ..=0.10).contains(&(now - request)) {
            return None;
        }
        let elapsed = now - *track.start.get_or_insert(now);
        if !(0. ..0.30).contains(&elapsed) {
            return None;
        }
        self.track = Some(track);
        // Only the preview ramps in and out. A stronger normal command always
        // wins.
        let ramp_in = -2. * (elapsed + 0.01);
        let ramp_out = -3.5 * (0.30 - elapsed);
        Some(maximum(
            maximum(maximum(measured, accel), ramp_in),
            ramp_out,
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn crawl() -> Sample {
        Sample {
            speed: 1.9,
            accel: 0.15,
            ready: true,
            source: Source::Lead,
            lead: Lead {
                tracked: true,
                track: 38,
                distance: 6.05,
                relative_speed: -1.,
                speed: 0.9,
                accel: -0.58,
                probability: 0.99,
                ..Lead::default()
            },
            ..Sample::default()
        }
        .at(1.)
    }
    impl Sample {
        fn at(mut self, now: f64) -> Self {
            self.now = now;
            self.current = true;
            self.radar_time = (now * 1e9).round() as u64 - 1_000_000;
            self
        }
    }
    fn arm(controller: bool) -> LeadEntry {
        let mut entry = LeadEntry {
            controller,
            track: None,
        };
        for now in [1., 1.05] {
            assert_eq!(entry.update(&crawl().at(now), true, false), None);
        }
        let ready = entry.update(&crawl().at(1.1), true, false);
        assert_eq!(ready, (!controller).then_some(-1. / (2. * (6.05 - 4.))));
        entry
    }

    #[test]
    fn a_preview_needs_every_condition() {
        assert!(entry_accel(&crawl(), false, true).is_some());
        let cases: [fn(&mut Sample); 14] = [
            |s| s.gas = true,
            |s| s.ready = false,
            |s| s.blocked = true,
            |s| s.speed = 3.,
            |s| s.steer_angle = 15.,
            |s| s.source = Source::Cruise,
            |s| s.lead.distance = f64::NAN,
            |s| s.lead.distance = 7.9,
            |s| s.lead.accel = 0.,
            |s| s.lead.tracked = false,
            |s| s.lead.relative_speed = 0.,
            |s| s.lead.speed = -0.2,
            |s| s.lead.probability = 0.6,
            |s| s.lead.lateral = 0.8,
        ];
        for (index, change) in cases.into_iter().enumerate() {
            let mut sample = crawl();
            change(&mut sample);
            assert_eq!(entry_accel(&sample, false, true), None, "case {index}");
        }
    }

    #[test]
    fn the_handover_needs_a_request_and_expires() {
        assert_eq!(arm(true).update(&crawl().at(1.11), true, true), None);
        let mut entry = arm(true);
        let mut sample = crawl().at(1.11);
        sample.activate = 1;
        let first = entry.update(&sample, true, true).unwrap();
        assert!((first + 0.02).abs() < 1e-12);
        for i in 1..32 {
            let value = entry.update(&crawl().at(1.11 + f64::from(i) * 0.01), true, true);
            if i < 30 {
                assert!((-MAX_ENTRY_BRAKE..0.).contains(&value.unwrap()));
            } else if i > 30 {
                assert_eq!(value, None);
            }
        }
    }

    #[test]
    fn an_abort_cannot_reuse_the_old_demand() {
        let cases: [fn(&mut Sample); 5] = [
            |s| s.current = false,
            |s| s.lead.track += 1,
            |s| s.blocked = true,
            |s| s.radar_time = 1_070_000_000,
            |s| s.lead.distance -= 0.7,
        ];
        for (index, change) in cases.into_iter().enumerate() {
            let mut entry = arm(true);
            let mut sample = crawl().at(1.11);
            sample.activate = 1;
            assert!(entry.update(&sample, true, true).is_some());
            let mut sample = crawl().at(1.12);
            change(&mut sample);
            assert_eq!(entry.update(&sample, true, true), None, "case {index}");
            assert_eq!(entry.update(&crawl().at(1.13), true, true), None);
        }
        let mut entry = arm(true);
        assert_eq!(entry.update(&crawl().at(1.11), false, false), None);
        assert_eq!(entry.update(&crawl().at(1.12), true, false), None);
    }

    #[test]
    fn a_repeated_radar_packet_is_not_a_track() {
        let mut entry = LeadEntry::default();
        for i in 0..15 {
            let mut sample = crawl();
            sample.now += f64::from(i) * 0.01;
            assert_eq!(entry.update(&sample, true, false), None);
        }
    }

    #[test]
    fn a_moving_preview_waits_for_active_control_and_never_requests() {
        for speed in [3., 6., 13.89, 22.22, 30., 36.11, 40.] {
            for gas in [true, false] {
                let mut sample = crawl();
                sample.speed = speed;
                sample.desired_distance = 5. + 1.5 * speed;
                sample.lead.distance = sample.desired_distance;
                sample.lead.speed = speed - 2.;
                sample.lead.relative_speed = -2.;
                let (mut card, mut controls) = (LeadEntry::default(), LeadEntry::controller());
                for k in 0..4 {
                    let mut seen = sample.at(1. + f64::from(k) * 0.05);
                    seen.gas = gas;
                    sample.lead.distance -= 0.1;
                    seen.lead.distance = sample.lead.distance;
                    assert_eq!(card.update(&seen, true, false), None);
                    assert_eq!(controls.update(&seen, true, false), None);
                }
                let first = controls.update(&sample.at(1.16), true, true).unwrap();
                assert!((-0.02 - 1e-12..0.).contains(&first));
                for k in 1..37 {
                    sample.lead.distance -= 0.02;
                    let seen = sample.at(1.16 + f64::from(k) * 0.01);
                    let value = controls.update(&seen, true, true);
                    if k < 30 {
                        assert!((-MAX_ENTRY_BRAKE..0.).contains(&value.unwrap()));
                    } else if k > 30 {
                        assert_eq!(value, None);
                    }
                }
            }
        }
    }

    fn state(now: f64, change: impl Fn(&mut Messages<'_>)) -> (State, Sample) {
        let mut car = capnp::message::Builder::new_default();
        let mut radar = capnp::message::Builder::new_default();
        let mut plan = capnp::message::Builder::new_default();
        let mut parts = Messages {
            car: car.init_root(),
            radar: radar.init_root(),
            plan: plan.init_root(),
        };
        parts.fill(now);
        change(&mut parts);
        let mut state =
            State::new(&["radarState", "longitudinalPlan"], Default::default()).unwrap();
        let packets = [&radar, &plan].map(capnp::serialize::write_message_to_words);
        state.update(now, &packets).unwrap();
        let sample = Sample::read(&state, car.get_root_as_reader().unwrap(), now).unwrap();
        (state, sample)
    }
    struct Messages<'a> {
        car: car_state::Builder<'a>,
        radar: event::Builder<'a>,
        plan: event::Builder<'a>,
    }
    impl Messages<'_> {
        fn fill(&mut self, now: f64) {
            let logged = (now * 1e9) as u64 - 1_000_000;
            self.car.set_can_valid(true);
            self.car.set_v_ego(1.9);
            self.car.set_a_ego(0.15);
            self.car.set_gear_shifter(GearShifter::Drive);
            self.car.reborrow().init_cruise_state().set_available(true);
            self.radar.set_valid(true);
            self.radar.set_log_mono_time(logged);
            let mut lead = self.radar.reborrow().init_radar_state().init_lead_one();
            lead.set_status(true);
            lead.set_radar(true);
            lead.set_radar_track_id(38);
            lead.set_model_prob(0.99);
            lead.set_d_rel(6.05);
            lead.set_v_rel(-1.);
            lead.set_v_lead(0.9);
            lead.set_a_lead_k(-0.58);
            self.plan.set_valid(true);
            self.plan.set_log_mono_time(logged);
            self.plan
                .reborrow()
                .init_longitudinal_plan()
                .set_longitudinal_plan_source(LongitudinalPlanSource::Lead0);
        }
        fn radar(&mut self) -> openpilot_cereal::log_capnp::radar_state::Builder<'_> {
            let event::RadarState(radar) = self.radar.reborrow().which().unwrap() else {
                unreachable!()
            };
            radar.unwrap()
        }
        fn plan(&mut self) -> openpilot_cereal::log_capnp::longitudinal_plan::Builder<'_> {
            let event::LongitudinalPlan(plan) = self.plan.reborrow().which().unwrap() else {
                unreachable!()
            };
            plan.unwrap()
        }
    }

    #[test]
    fn every_message_field_can_rule_a_preview_out() {
        let allowed = |change: &dyn Fn(&mut Messages<'_>)| {
            entry_accel(&state(1., change).1, false, true).is_some()
        };
        assert!(allowed(&|_| {}));
        let cases: [&dyn Fn(&mut Messages<'_>); 36] = [
            &|m| m.car.set_can_valid(false),
            &|m| m.car.set_gear_shifter(GearShifter::Reverse),
            &|m| {
                m.car
                    .reborrow()
                    .get_cruise_state()
                    .unwrap()
                    .set_available(false)
            },
            &|m| {
                m.car
                    .reborrow()
                    .get_cruise_state()
                    .unwrap()
                    .set_standstill(true)
            },
            &|m| m.car.set_gas_pressed(true),
            &|m| m.car.set_brake_pressed(true),
            &|m| m.car.set_standstill(true),
            &|m| m.car.set_brake_hold_active(true),
            &|m| m.car.set_parking_brake(true),
            &|m| m.car.set_soft_hold_active(1),
            &|m| m.car.set_stock_aeb(true),
            &|m| m.car.set_stock_fcw(true),
            &|m| m.car.set_acc_faulted(true),
            &|m| m.car.set_door_open(true),
            &|m| m.car.set_seatbelt_unlatched(true),
            &|m| m.car.set_carrot_cruise(1),
            &|m| m.car.set_left_blinker(true),
            &|m| m.car.set_right_blinker(true),
            &|m| m.car.set_steering_pressed(true),
            &|m| _ = m.car.reborrow().init_button_events(1),
            &|m| m.car.set_steering_angle_deg(-15.),
            &|m| m.plan().set_x_state(5),
            &|m| m.plan().set_signal_assist_action(1),
            &|m| m.plan().set_signal_observation_color(1),
            &|m| m.plan().set_signal_observation_color(3),
            &|m| m.plan().set_should_stop(true),
            &|m| m.plan().set_fcw(true),
            &|m| {
                m.plan()
                    .set_longitudinal_plan_source(LongitudinalPlanSource::Cruise)
            },
            &|m| m.radar().init_radar_errors().set_can_error(true),
            &|m| m.radar().init_radar_errors().set_radar_fault(true),
            &|m| m.radar().init_radar_errors().set_wrong_config(true),
            &|m| {
                m.radar()
                    .init_radar_errors()
                    .set_radar_unavailable_temporary(true)
            },
            &|m| m.radar().init_lead_two().set_status(true),
            &|m| m.radar().init_lead_cut_in_risk().set_status(true),
            &|m| _ = m.radar().init_leads_cut_in(1),
            &|m| m.radar().get_lead_one().unwrap().set_radar_track_id(-1),
        ];
        for (index, change) in cases.into_iter().enumerate() {
            assert!(!allowed(change), "case {index}");
        }
        assert!(allowed(&|m| m.plan().set_signal_observation_color(2)));
    }

    #[test]
    fn both_clocks_bound_the_age() {
        let (state, sample) = state(1., |_| {});
        assert!(sample.current && sample.radar_time == 999_000_000);
        let topic = state.topic("radarState").unwrap();
        assert!(current(topic, 1.) && current(topic, 1.118));
        assert!(!current(topic, 1.1195), "0.1205 s since it was logged");
        assert!(!current(topic, 0.9995), "before it arrived");
    }
}
