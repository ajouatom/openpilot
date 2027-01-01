use super::{
    inputs::{usable_trajectories, Decoded},
    views::Views,
    Output, Planner,
};
use crate::{platform::Clock, radar_decode, types::PlannerMode, Error};
use openpilot_cereal::log_capnp::longitudinal_plan::PlanningTrigger;
use openpilot_logging::{Fields, Number, Value};
use openpilot_messaging::state::{State, Topic};
use std::time::Duration;
mod lateral;
mod longitudinal;

pub struct Tick {
    pub trigger: PlanningTrigger,
    pub model_frame_id: u32,
    pub model_updated: bool,
    pub longitudinal_run: bool,
    pub timings: Vec<(String, Number)>,
}

impl Tick {
    pub fn context(&self) -> Fields {
        [
            (
                "planning_trigger".into(),
                Value::Text(
                    match self.trigger {
                        PlanningTrigger::ModelV2 => "modelV2",
                        PlanningTrigger::LiveTracks => "liveTracks",
                    }
                    .into(),
                ),
            ),
            (
                "model_frame_id".into(),
                Value::Integer(i128::from(self.model_frame_id)),
            ),
        ]
        .into_iter()
        .collect()
    }
}

// All three producers stamp events with CLOCK_MONOTONIC. A future trigger
// must never become the lower bound for every following planning cycle.
fn valid_stamp(stamp: u64, now: u64) -> bool {
    stamp != 0 && stamp <= now
}

// Match the subscriber's ten-period liveness window at the producer as well.
// Backlogged messages can otherwise look new for ten more periods on receipt.
fn current_stamp(stamp: u64, now: u64, frequency: f64) -> bool {
    valid_stamp(stamp, now)
        && frequency.is_finite()
        && frequency > 0.
        && Duration::from_nanos(now - stamp).as_secs_f64() < 10. / frequency
}

fn current_sample(topic: &Topic, now: u64) -> bool {
    topic.seen
        && topic.valid
        && topic.alive
        && current_stamp(topic.log_mono_time, now, topic.service.frequency)
}

/// The speed is known. Before the first carState it reads 0, and a process that restarts
/// at speed would plan from there.
fn speed_known(state: &State) -> Result<bool, Error> {
    Ok(state.topic("carState")?.seen)
}

const LIVE_MAX_AGE: Duration = Duration::from_millis(100);

fn live_stamp_recent(stamp: u64, now: u64) -> bool {
    valid_stamp(stamp, now) && Duration::from_nanos(now - stamp) <= LIVE_MAX_AGE
}

fn interval_ready(previous: u64, stamp: u64) -> bool {
    previous == 0 || stamp.saturating_sub(previous) >= 25_000_000
}

impl Planner {
    pub fn process(
        &mut self,
        state: &State,
        parameters: &mut impl crate::parameters::Parameters,
        clock: &impl Clock,
        output: &mut impl Output,
    ) -> Result<Tick, Error> {
        let views = Views(state);
        // From the messages of this very cycle: out of Park the solvers run at once.
        let parked = openpilot_messaging::parked(state);
        self.longitudinal.mpc.parked = parked;
        self.lateral.mpc.parked = parked;
        let radar_state = views.radar()?;
        let radar = radar_decode::radar(radar_state)?;
        let radar_topic = state.topic("radarState")?;
        let now = clock.monotonic();
        let now_ns = (now * 1e9).round() as u64;
        let radar_valid = current_sample(radar_topic, now_ns)
            && radar_decode::healthy(radar_state.get_radar_errors()?);
        if radar_topic.updated {
            self.fast
                .observe(&radar, radar_topic.log_mono_time, radar_valid);
            // A handoff or fault may occur between longitudinal solves. The
            // solve also checks its selected input against this same stamp.
            let car = views.car()?;
            let usable = radar_valid
                && car.get_can_valid()
                && !car.get_can_timeout()
                && !car.get_vehicle_sensors_invalid()
                && state.all_checks(&["carState", "radarState"])?;
            self.longitudinal
                .observe_tracks(&radar, radar_topic.log_mono_time, usable);
        }
        let model_topic = state.topic("modelV2")?;
        let model_ns = model_topic.log_mono_time;
        let previous = self.last_model_ns;
        let model_ready = model_ns >= previous && current_sample(model_topic, now_ns);
        let lateral_due = model_ready && model_topic.updated && model_ns > previous;
        let gap = lateral_due
            && previous != 0
            && !current_stamp(previous, model_ns, model_topic.service.frequency);
        if !model_ready || gap {
            self.carrot.interrupt_model();
            self.lateral.interrupt_model();
        }
        let live = state.topic("liveTracks")?;
        // A delayed frame can have a recent receive time and an old source stamp.
        let recent = live.fresh(now, LIVE_MAX_AGE.as_secs_f64())
            && live_stamp_recent(live.log_mono_time, now_ns);
        let experimental = views.selfdrive()?.get_experimental_mode();
        let use_live = self.live_tracks
            && model_ready
            && !experimental
            && self.carrot.mode == PlannerMode::Acc
            && recent
            && radar_valid
            && self.fast.lead_one_ready(&radar)
            && crate::fast_radar::selection_fresh(radar_topic.log_mono_time, live.log_mono_time)
            && radar_decode::healthy(views.tracks()?.get_errors()?);
        let topic = if use_live { live } else { model_topic };
        let trigger = if use_live {
            PlanningTrigger::LiveTracks
        } else {
            PlanningTrigger::ModelV2
        };
        let run = topic.updated
            && model_ready
            && speed_known(state)?
            && interval_ready(self.last_longitudinal_ns, topic.log_mono_time);
        let mut tick = Tick {
            trigger,
            model_frame_id: views.model()?.get_frame_id(),
            model_updated: model_topic.updated,
            longitudinal_run: run,
            timings: Vec::new(),
        };
        if !run && !lateral_due {
            return Ok(tick);
        }
        // Decode once even on simultaneous model and liveTracks updates.
        let started = clock.monotonic();
        let decoded = Decoded::read(&views)?;
        let (longitudinal, lateral) = usable_trajectories(&decoded.model);
        if !longitudinal {
            self.carrot.interrupt_model();
        }
        if !lateral {
            self.lateral.interrupt_model();
        }
        tick.longitudinal_run = run && longitudinal;
        if tick.longitudinal_run {
            let elapsed = self.longitudinal_step(
                &views,
                &decoded,
                &radar,
                radar_valid,
                trigger,
                started,
                parameters,
                clock,
                output,
            )?;
            self.last_longitudinal_ns = topic.log_mono_time;
            tick.timings
                .push(("longitudinal_ms".into(), Number::Float(elapsed)));
        }
        if lateral_due {
            // A malformed lateral axis must not look like an interruption of
            // otherwise continuous longitudinal camera evidence.
            self.last_model_ns = model_ns;
            if lateral {
                let started = if tick.longitudinal_run {
                    clock.monotonic()
                } else {
                    started
                };
                let [age, elapsed] =
                    self.lateral_step(&views, &decoded, started, parameters, clock, output)?;
                tick.timings
                    .push(("model_age_at_lateral_ms".into(), Number::Float(age)));
                tick.timings
                    .push(("lateral_and_assistance_ms".into(), Number::Float(elapsed)));
            }
        }
        Ok(tick)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recent_invalid_model_is_unavailable_to_both_trigger_paths() {
        use openpilot_cereal::log_capnp::event;

        let mut state = State::new(&["modelV2"], Default::default()).unwrap();
        let mut stamp = 1_000_000_000;
        for (received, valid) in [(1.02, true), (1.07, false), (1.12, true)] {
            let mut message = capnp::message::Builder::new_default();
            let mut root = message.init_root::<event::Builder>();
            root.set_valid(valid);
            root.set_log_mono_time(stamp);
            let _ = root.init_model_v2();
            let bytes = capnp::serialize::write_message_to_words(&message);
            state.update(received, &[bytes]).unwrap();
            let model = state.topic("modelV2").unwrap();
            assert!(model.updated && model.alive);
            assert_eq!(current_sample(model, stamp + 20_000_000), valid);
            stamp += 50_000_000;
        }
    }

    #[test]
    fn no_plan_before_the_speed_is_known() {
        use openpilot_cereal::log_capnp::event;

        let mut state = State::new(&["modelV2", "carState"], Default::default()).unwrap();
        let mut message = capnp::message::Builder::new_default();
        let _ = message.init_root::<event::Builder>().init_model_v2();
        let model = capnp::serialize::write_message_to_words(&message);
        state.update(1., &[model]).unwrap();
        assert!(!speed_known(&state).unwrap());
        let _ = message.init_root::<event::Builder>().init_car_state();
        let car = capnp::serialize::write_message_to_words(&message);
        state.update(1.05, &[car]).unwrap();
        assert!(speed_known(&state).unwrap());
    }

    #[test]
    fn live_radar_cannot_extend_the_lifetime_of_an_old_model() {
        let stamp = 1_000_000_000;
        assert!(current_stamp(stamp, stamp + 499_999_999, 20.));
        assert!(!current_stamp(stamp, stamp + 500_000_000, 20.));
        assert!(!current_stamp(stamp, stamp - 1, 20.));
        assert!(!current_stamp(0, stamp, 20.));
        assert!(!current_stamp(stamp, stamp, 0.));
    }

    #[test]
    fn queued_live_tracks_do_not_gain_a_new_lifetime_on_delivery() {
        assert!(!live_stamp_recent(0, 10));
        assert!(live_stamp_recent(1_000_000_000, 1_100_000_000));
        assert!(!live_stamp_recent(1_000_000_000, 1_100_000_001));
        assert!(!live_stamp_recent(1_000_000_001, 1_000_000_000));
    }

    #[test]
    fn an_invalid_trigger_cannot_lock_out_following_plans() {
        let mut previous = 0;
        for (stamp, now, due) in [
            (0, 1, false),
            (100_000_000, 100_000_000, true),
            (u64::MAX, 130_000_000, false),
            (99_000_000, 130_000_000, false),
            (124_999_999, 130_000_000, false),
            (125_000_000, 130_000_000, true),
            (125_000_000, 150_000_000, false),
            (150_000_000, 150_000_000, true),
        ] {
            let ready = valid_stamp(stamp, now) && interval_ready(previous, stamp);
            assert_eq!(ready, due);
            if ready {
                previous = stamp;
            }
        }
    }
}
