//! carrot-wip `lead_entry.py`: preview a closing, slowing lead for the moment
//! control takes over. card may request an earlier engagement with it at a
//! crawl; controlsd only bridges the first samples after an engagement with a
//! small, capped brake. Neither ever softens a stronger command.
use crate::state::State;
use openpilot_cereal::{
    car_capnp::car_state::{self, GearShifter},
    log_capnp::{event, longitudinal_plan, radar_state},
};

/// m/s: the auto-engage path works below this, the moving handover above.
pub const CRAWL_LIMIT: f64 = 3.;
/// m/s², applies only to the extra handover term.
pub const MAX_ENTRY_BRAKE: f64 = 0.35;
const MAX_AGE: f64 = 0.12;

/// Valid, alive, and both received and published within the last 0.12 s.
pub fn fresh(state: &State, name: &str, now: f64) -> bool {
    state.topic(name).is_ok_and(|t| {
        t.valid
            && t.alive
            && (0. ..=MAX_AGE).contains(&(now - t.receive_time))
            && (0. ..=MAX_AGE).contains(&(now - t.log_mono_time as f64 * 1e-9))
    })
}

/// Everything one cycle needs to know about the lead ahead.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Sample {
    /// radarState and longitudinalPlan are fresh.
    pub fresh: bool,
    /// The speed is above the crawl limit and this is the controller.
    pub moving: bool,
    /// radarState time, ns.
    pub stamp: u64,
    pub track: i32,
    pub distance: f64,
    pub relative_speed: f64,
    /// Demanded acceleration; a pedal override may observe, never actuate.
    pub accel: Option<f64>,
    pub gas: bool,
    pub activate: i16,
}

impl Sample {
    pub fn read(
        state: &State,
        cs: car_state::Reader<'_>,
        now: f64,
        controller: bool,
    ) -> Result<Self, capnp::Error> {
        let mut sample = Self {
            fresh: fresh(state, "radarState", now) && fresh(state, "longitudinalPlan", now),
            moving: controller && f64::from(cs.get_v_ego()) >= CRAWL_LIMIT,
            gas: cs.get_gas_pressed(),
            activate: cs.get_activate_cruise(),
            ..Self::default()
        };
        if !sample.fresh {
            return Ok(sample);
        }
        let (Ok(radar_topic), Ok(plan_topic)) =
            (state.topic("radarState"), state.topic("longitudinalPlan"))
        else {
            sample.fresh = false;
            return Ok(sample);
        };
        let (event::RadarState(radar), event::LongitudinalPlan(plan)) =
            (root(radar_topic)?.which()?, root(plan_topic)?.which()?)
        else {
            sample.fresh = false;
            return Ok(sample);
        };
        let radar = radar?;
        let lead = radar.get_lead_one()?;
        sample.stamp = radar_topic.log_mono_time;
        sample.track = lead.get_radar_track_id();
        sample.distance = f64::from(lead.get_d_rel());
        sample.relative_speed = f64::from(lead.get_v_rel());
        sample.accel = entry_accel(cs, radar, plan?, sample.moving)?;
        Ok(sample)
    }
}

fn root(topic: &crate::state::Topic) -> Result<event::Reader<'_>, capnp::Error> {
    topic
        .event()
        .map_err(|error| capnp::Error::failed(error.to_string()))
}

/// Estimated demand at a stable lead. `moving` also accepts a pressed gas
/// pedal: the caller must not actuate on it.
pub fn entry_accel(
    cs: car_state::Reader<'_>,
    radar: radar_state::Reader<'_>,
    plan: longitudinal_plan::Reader<'_>,
    moving: bool,
) -> Result<Option<f64>, capnp::Error> {
    use longitudinal_plan::LongitudinalPlanSource as Source;
    let lead = radar.get_lead_one()?;
    let errors = radar.get_radar_errors()?;
    let ego = f64::from(cs.get_v_ego());
    let accel = f64::from(cs.get_a_ego());
    let distance = f64::from(lead.get_d_rel());
    let relative = f64::from(lead.get_v_rel());
    let desired = f64::from(plan.get_desired_distance());
    let source = plan.get_longitudinal_plan_source();
    let inside = |value: f64, low: f64, high: f64| low < value && value < high;
    let range = if moving {
        // The planner already accounts for speed, gap time and braking
        // distance. The low-speed engage threshold must not reach the highway.
        (CRAWL_LIMIT..=40.).contains(&ego)
            && inside(accel, -0.4, 1.5)
            && distance > 4.
            && distance <= 120.
            && inside(relative, -12., -0.45)
            && desired > 4.
            && desired <= 150.
            && matches!(source, Ok(Source::Lead0 | Source::Cruise))
    } else {
        inside(ego, 0.8, CRAWL_LIMIT)
            && inside(accel, -0.4, 0.8)
            && inside(distance, 4., 8.)
            && inside(relative, -3., -0.45)
            && source == Ok(Source::Lead0)
    };
    let cruise = cs.get_cruise_state()?;
    let car = cs.get_can_valid()
        && cs.get_gear_shifter() == Ok(GearShifter::Drive)
        && cruise.get_available()
        && !cruise.get_standstill()
        && (moving || !cs.get_gas_pressed())
        && !(cs.get_brake_pressed()
            || cs.get_standstill()
            || cs.get_brake_hold_active()
            || cs.get_parking_brake()
            || cs.get_soft_hold_active() != 0
            || cs.get_stock_aeb()
            || cs.get_stock_fcw()
            || cs.get_acc_faulted()
            || cs.get_door_open()
            || cs.get_seatbelt_unlatched()
            || cs.get_carrot_cruise() != 0
            || cs.get_left_blinker()
            || cs.get_right_blinker()
            || cs.get_steering_pressed()
            || !cs.get_button_events()?.is_empty())
        && cs.get_steering_angle_deg().abs() < 15.;
    let quiet = plan.get_x_state() == 0
        && plan.get_signal_assist_action() == 0
        && !matches!(plan.get_signal_observation_color(), 1 | 3)
        && !plan.get_should_stop()
        && !plan.get_fcw();
    let speed = f64::from(lead.get_v_lead());
    let lead_accel = f64::from(lead.get_a_lead_k());
    let track = !(errors.get_can_error()
        || errors.get_radar_fault()
        || errors.get_wrong_config()
        || errors.get_radar_unavailable_temporary())
        && !(radar.get_lead_two()?.get_status()
            || radar.get_lead_cut_in_risk()?.get_status()
            || !radar.get_leads_cut_in()?.is_empty())
        && lead.get_status()
        && lead.get_radar()
        && lead.get_radar_track_id() >= 0
        && (0.9..=1.).contains(&lead.get_model_prob())
        && lead.get_y_rel().abs() < 0.6
        && inside(lead_accel, -3., -0.25)
        && speed >= 0.
        && speed < ego
        && (speed - ego - relative).abs() < 0.5;
    if !(range && car && quiet && track) {
        return Ok(None);
    }
    // Project the gap and closing speed over the handover. A slowing lead
    // stops at zero speed; it never reverses.
    let horizon = 0.45_f64;
    let closing = -relative;
    let travel = horizon.min(speed / -lead_accel);
    let lost = closing * horizon - lead_accel * travel * (horizon - 0.5 * travel);
    let predicted = ego.min(closing - lead_accel * travel);
    let boundary = if moving {
        desired
    } else {
        4. + (ego.powi(2) + predicted.powi(2)) / 3.
    };
    Ok((distance - lost < boundary)
        .then(|| -MAX_ENTRY_BRAKE.min(closing.powi(2) / (2. * (distance - 4.)))))
}

/// One observer per process. card requests engagement, controlsd never does.
#[derive(Debug, Default)]
pub struct LeadEntryPreview {
    controller: bool,
    track: Track,
}

#[derive(Debug, Default)]
struct Track {
    id: Option<i32>,
    moving: bool,
    distance: f64,
    first: u64,
    last: u64,
    request: Option<f64>,
    start: Option<f64>,
    accel: Option<f64>,
}

impl LeadEntryPreview {
    pub fn new(controller: bool) -> Self {
        Self {
            controller,
            track: Track::default(),
        }
    }

    fn clear(&mut self) -> Option<f64> {
        self.track = Track::default();
        None
    }

    /// `active`: openpilot already commands the acceleration.
    pub fn update(
        &mut self,
        sample: &Sample,
        now: f64,
        allowed: bool,
        active: bool,
    ) -> Option<f64> {
        let accel = sample.accel.filter(|_| !(active && sample.gas));
        let Some(accel) = accel.filter(|_| allowed && sample.fresh && sample.stamp > 0) else {
            return self.clear();
        };
        if self.track.id.is_some() && sample.stamp < self.track.last {
            return self.clear();
        }
        let dt = if self.track.id.is_some() {
            (sample.stamp - self.track.last) as f64 * 1e-9
        } else {
            0.
        };
        let jump = sample.distance - self.track.distance - sample.relative_speed * dt;
        if self.track.id != Some(sample.track)
            || self.track.moving != sample.moving
            || dt > 0.12
            || jump.abs() > 0.6
        {
            self.clear();
            if active {
                return None;
            }
            self.track.id = Some(sample.track);
            self.track.first = sample.stamp;
            self.track.moving = sample.moving;
        }
        let track = &mut self.track;
        track.last = sample.stamp;
        track.distance = sample.distance;
        if !active {
            if track.start.is_some() {
                return self.clear();
            }
            // A repeated radar packet cannot establish a track.
            track.accel = (sample.stamp - track.first >= 90_000_000).then_some(accel);
            if track.accel.is_some() && sample.activate > 0 {
                track.request = Some(now);
            }
            // The controller only consumes a preview on an OFF -> ON edge.
            return track.accel.filter(|_| !self.controller);
        }
        // Bridge only the first samples after an actual request.
        if (sample.moving || sample.activate > 0) && track.start.is_none() {
            track.request = Some(now);
        }
        let (Some(seen), Some(request)) = (track.accel, track.request) else {
            return self.clear();
        };
        if track.start.is_none() && !(0. ..=0.10).contains(&(now - request)) {
            return self.clear();
        }
        let elapsed = now - *track.start.get_or_insert(now);
        if !(0. ..0.30).contains(&elapsed) {
            return self.clear();
        }
        // Only the preview ramps in and out. A stronger command always wins.
        Some(
            seen.max(accel)
                .max(-2. * (elapsed + 0.01))
                .max(-3.5 * (0.30 - elapsed)),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use capnp::message::{Builder, HeapAllocator};
    use openpilot_cereal::log_capnp::longitudinal_plan::LongitudinalPlanSource;

    struct Scene {
        car: Builder<HeapAllocator>,
        radar: Builder<HeapAllocator>,
        plan: Builder<HeapAllocator>,
    }
    impl Scene {
        fn new() -> Self {
            let mut scene = Self {
                car: Builder::new_default(),
                radar: Builder::new_default(),
                plan: Builder::new_default(),
            };
            let mut cs = scene.car.init_root::<car_state::Builder<'_>>();
            cs.set_can_valid(true);
            cs.set_v_ego(1.9);
            cs.set_a_ego(0.15);
            cs.set_gear_shifter(GearShifter::Drive);
            cs.init_cruise_state().set_available(true);
            let mut lead = scene
                .radar
                .init_root::<radar_state::Builder<'_>>()
                .init_lead_one();
            lead.set_status(true);
            lead.set_radar(true);
            lead.set_radar_track_id(38);
            lead.set_model_prob(0.99);
            lead.set_d_rel(6.05);
            lead.set_v_rel(-1.);
            lead.set_v_lead(0.9);
            lead.set_a_lead_k(-0.58);
            scene
                .plan
                .init_root::<longitudinal_plan::Builder<'_>>()
                .set_longitudinal_plan_source(LongitudinalPlanSource::Lead0);
            scene
        }
        fn cs(&mut self) -> car_state::Builder<'_> {
            self.car.get_root().unwrap()
        }
        fn radar(&mut self) -> radar_state::Builder<'_> {
            self.radar.get_root().unwrap()
        }
        fn lead(&mut self) -> radar_state::lead_data::Builder<'_> {
            self.radar().get_lead_one().unwrap()
        }
        fn plan(&mut self) -> longitudinal_plan::Builder<'_> {
            self.plan.get_root().unwrap()
        }
        fn accel(&self, moving: bool) -> Option<f64> {
            entry_accel(
                self.car.get_root_as_reader().unwrap(),
                self.radar.get_root_as_reader().unwrap(),
                self.plan.get_root_as_reader().unwrap(),
                moving,
            )
            .unwrap()
        }
    }

    #[test]
    fn a_doubtful_scene_gives_no_preview() {
        type Change = fn(&mut Scene);
        assert!((Scene::new().accel(false).unwrap() + 1. / 4.1).abs() < 1e-6);
        let changes: [Change; 27] = [
            |s| s.cs().set_gas_pressed(true),
            |s| s.cs().set_brake_pressed(true),
            |s| s.cs().set_can_valid(false),
            |s| s.cs().set_brake_hold_active(true),
            |s| s.cs().set_parking_brake(true),
            |s| s.cs().set_left_blinker(true),
            |s| s.cs().set_steering_pressed(true),
            |s| s.cs().set_standstill(true),
            |s| s.cs().set_v_ego(3.),
            |s| s.cs().set_gear_shifter(GearShifter::Reverse),
            |s| s.cs().set_stock_aeb(true),
            |s| s.cs().set_steering_angle_deg(15.),
            |s| s.lead().set_d_rel(f32::NAN),
            |s| s.lead().set_d_rel(7.9),
            |s| s.lead().set_a_lead_k(0.),
            |s| s.lead().set_radar(false),
            |s| s.lead().set_v_rel(0.),
            |s| s.lead().set_v_lead(-0.2),
            |s| s.lead().set_model_prob(0.6),
            |s| s.lead().set_y_rel(0.8),
            |s| s.plan().set_x_state(5),
            |s| s.plan().set_fcw(true),
            |s| s.plan().set_should_stop(true),
            |s| s.plan().set_signal_observation_color(1),
            |s| {
                s.plan()
                    .set_longitudinal_plan_source(LongitudinalPlanSource::Cruise)
            },
            |s| s.radar().get_lead_two().unwrap().set_status(true),
            |s| s.radar().get_radar_errors().unwrap().set_can_error(true),
        ];
        for (i, change) in changes.into_iter().enumerate() {
            let mut scene = Scene::new();
            change(&mut scene);
            assert_eq!(scene.accel(false), None, "change {i}");
        }
    }

    fn sample(ms: u64) -> Sample {
        Sample {
            fresh: true,
            stamp: ms * 1_000_000,
            track: 38,
            distance: 6.05,
            accel: Some(-1. / 4.1),
            ..Sample::default()
        }
    }
    fn arm(preview: &mut LeadEntryPreview, moving: bool) {
        for ms in [1000, 1050, 1100] {
            let sample = Sample {
                moving,
                ..sample(ms)
            };
            let value = preview.update(&sample, ms as f64 * 1e-3, true, false);
            assert_eq!(value.is_some(), ms == 1100 && !preview.controller);
        }
    }

    #[test]
    fn a_handover_needs_a_request_and_expires() {
        let mut preview = LeadEntryPreview::new(false);
        arm(&mut preview, false);
        assert_eq!(preview.update(&sample(1100), 1.11, true, true), None);
        arm(&mut preview, false);
        let request = Sample {
            activate: 1,
            ..sample(1100)
        };
        let first = preview.update(&request, 1.11, true, true).unwrap();
        assert!((first + 0.02).abs() < 1e-9);
        for i in 1..32 {
            let value = preview.update(&sample(1110 + i * 10), 1.11 + i as f64 * 0.01, true, true);
            if i < 30 {
                assert!((-MAX_ENTRY_BRAKE..0.).contains(&value.unwrap()));
            } else if i > 30 {
                assert_eq!(value, None);
            }
        }
    }

    #[test]
    fn repeated_packets_and_changed_tracks_cannot_arm_it() {
        let mut preview = LeadEntryPreview::new(false);
        for i in 0..15 {
            assert_eq!(
                preview.update(&sample(1000), 1. + f64::from(i) * 0.01, true, false),
                None
            );
        }
        for change in 0..5 {
            arm(&mut preview, false);
            let mut next = Sample {
                activate: 1,
                ..sample(1110)
            };
            match change {
                0 => next.track += 1,
                1 => next.distance -= 3.,
                2 => next.stamp = 1_070_000_000,
                3 => next.fresh = false,
                _ => next.accel = None,
            }
            assert_eq!(preview.update(&next, 1.11, true, true), None);
            assert_eq!(preview.update(&sample(1120), 1.12, true, true), None);
        }
    }

    #[test]
    fn a_moving_pedal_override_only_observes() {
        let mut preview = LeadEntryPreview::new(true);
        arm(&mut preview, true);
        let pressed = Sample {
            moving: true,
            gas: true,
            ..sample(1110)
        };
        assert_eq!(preview.update(&pressed, 1.11, true, false), None);
        let released = Sample {
            gas: false,
            ..pressed
        };
        assert!(preview.update(&released, 1.12, true, true).unwrap() < 0.);
        arm(&mut preview, true);
        assert_eq!(preview.update(&pressed, 1.11, true, true), None);
    }
}
