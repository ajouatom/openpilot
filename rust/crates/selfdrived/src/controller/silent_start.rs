use super::{alert_snapshot::MODEL_SILENT, effects::Effects, views::Views, Controller, Error};
use crate::state::EventType;
use openpilot_cereal::car_capnp::car_state;
use openpilot_messaging::{driving_gear, state::State};

impl Controller {
    /// The car drives off with steering alone while the model is silent: controlsd does not
    /// begin to steer, and the alert for steering under way asks for `latActive`. True once
    /// for every time the model falls silent, and not if that alert has come already.
    pub(super) fn starts_without_model(
        &mut self,
        cs: car_state::Reader<'_>,
        state: &State,
        effects: &mut impl Effects,
    ) -> Result<bool, Error> {
        let silent = state
            .topic("modelV2")
            .is_ok_and(|t| t.receive_frame > 0 && state.frame() - t.receive_frame > MODEL_SILENT);
        if !silent {
            self.model_silence_told = false;
            return Ok(false);
        }
        // As in `update_alerts`: a Tesla that stands steers too, and is not called there.
        let steering = cs.get_lat_enabled()
            && !cs.get_standstill()
            && (Views { state })
                .control()
                .is_ok_and(|c| c.get_lat_active());
        if self.enabled || steering {
            self.model_silence_told = true;
        }
        let steers = cs.get_lat_enabled()
            && driving_gear(cs.get_gear_shifter())
            && f64::from(cs.get_v_ego()).abs() > self.config.car.min_steer_speed.max(0.3)
            && !cs.get_steer_fault_temporary()
            && !cs.get_steer_fault_permanent();
        if self.model_silence_told || !steers || !self.events.contains(EventType::SoftDisable) {
            return Ok(false);
        }
        self.model_silence_told = true;
        Ok(effects.get_bool("AlwaysLateral")?)
    }
}

#[cfg(test)]
mod tests {
    use super::super::{user_events::dm_tests::fixture, BASE_TOPICS};
    use super::*;
    use openpilot_cereal::{car_capnp::car_state::GearShifter, log_capnp};
    use openpilot_messaging::state::Options;

    #[derive(Clone, Copy)]
    struct Tick {
        model: bool,
        moving: bool,
        steering: bool,
        enabled: bool,
        /// No event with this alert, for another reason.
        quiet: bool,
    }
    const STANDS: Tick = Tick {
        model: true,
        moving: false,
        steering: false,
        enabled: false,
        quiet: false,
    };
    const SILENT: Tick = Tick {
        model: false,
        ..STANDS
    };
    const DRIVES_OFF: Tick = Tick {
        moving: true,
        ..SILENT
    };

    /// The first tick and the length of every alert.
    fn alerts(
        always: bool,
        phases: &[(Tick, usize)],
        scene: impl Fn(car_state::Builder<'_>),
    ) -> Vec<(usize, usize)> {
        let mut names = BASE_TOPICS.to_vec();
        names.push("roadCameraState");
        let others: Vec<_> = names
            .iter()
            .filter(|name| **name != "modelV2")
            .map(ToString::to_string)
            .collect();
        let options = Options {
            ignore_alive: others.clone(),
            ignore_valid: others.clone(),
            ignore_frequency: others,
            ..Options::default()
        };
        let (mut c, mut effects, _) = fixture();
        effects.always_lateral = always;
        (c.initialized, c.model_startup_complete) = (true, true);
        let mut state = State::new(&names, options).unwrap();
        let packet = |fill: &dyn Fn(log_capnp::event::Builder)| {
            let mut message = capnp::message::Builder::new_default();
            let mut event = message.init_root::<log_capnp::event::Builder>();
            event.set_valid(true);
            fill(event);
            capnp::serialize::write_message_to_words(&message)
        };
        let model = packet(&|event| drop(event.init_model_v2()));
        let panda = packet(&|event| drop(event.init_panda_states(0)));
        let radar = packet(&|event| drop(event.init_radar_state()));
        let (mut seen, mut tick) = (Vec::new(), 0);
        let mut shown = false;
        for &(now, ticks) in phases {
            for _ in 0..ticks {
                let control =
                    packet(&|event| event.init_car_control().set_lat_active(now.steering));
                let mut messages = vec![control, panda.clone(), radar.clone()];
                if now.model {
                    messages.push(model.clone());
                }
                state.update(1. + 0.01 * tick as f64, &messages).unwrap();
                let mut car = capnp::message::Builder::new_default();
                let mut cs = car.init_root::<car_state::Builder>();
                cs.set_can_valid(true);
                cs.set_lat_enabled(true);
                cs.set_gear_shifter(GearShifter::Drive);
                cs.set_standstill(!now.moving);
                cs.set_v_ego(if now.moving { 5. } else { 0. });
                scene(cs);
                let cs = car.get_root_as_reader().unwrap();
                c.enabled = now.enabled;
                c.events.clear();
                if !now.quiet {
                    c.health_events(cs, &state, false, &mut effects).unwrap();
                }
                c.state_machine.current_alert_types = vec![EventType::Permanent];
                c.update_alerts(cs, &state, &mut effects).unwrap();
                let kind = &c.alerts.current().alert_type;
                assert!(kind.is_empty() || kind == "commIssue/softDisable", "{kind}");
                if !kind.is_empty() {
                    if !shown {
                        seen.push((tick, 0));
                    }
                    seen.last_mut().unwrap().1 += 1;
                }
                shown = !kind.is_empty();
                tick += 1;
            }
        }
        seen
    }

    #[test]
    fn a_start_on_a_silent_model_calls_the_driver_once() {
        let started = [
            (STANDS, 50),
            (SILENT, 200),
            (DRIVES_OFF, 1000),
            (SILENT, 300),
            (DRIVES_OFF, 1000),
        ];
        // At once, for the 4 s of the alert, and not again after a red light.
        let once = alerts(true, &started, |_| {});
        assert!(matches!(once[..], [(250, 400..=401)]), "{once:?}");
        // The start before the second is over: then. A new silence: again.
        let mut again = vec![(STANDS, 50), (SILENT, 60), (DRIVES_OFF, 1000), (STANDS, 50)];
        again.extend(again.clone());
        let again = alerts(true, &again, |_| {});
        assert!(
            matches!(again[..], [(150, 400..=401), (1310, 400..=401)]),
            "{again:?}"
        );

        // Steering under way has its own call; no second one when controlsd lets go.
        let steering = Tick {
            moving: true,
            steering: true,
            ..STANDS
        };
        let lost = Tick {
            model: false,
            ..steering
        };
        let own = [
            (steering, 50),
            (lost, 300),
            (SILENT, 600),
            (DRIVES_OFF, 1000),
        ];
        let own = alerts(true, &own, |_| {});
        assert!(matches!(own[..], [(150, 400..=401)]), "{own:?}");
        // A Tesla steers while it stands, without a call: then when it drives off.
        let (held, still) = (
            Tick {
                moving: false,
                ..steering
            },
            Tick {
                moving: false,
                ..lost
            },
        );
        let stood = [(held, 50), (still, 400), (SILENT, 100), (DRIVES_OFF, 1000)];
        let stood = alerts(true, &stood, |_| {});
        assert!(matches!(stood[..], [(550, 400..=401)]), "{stood:?}");
        // Nor after the cruise, whose soft disable has spoken.
        let cruise = Tick {
            enabled: true,
            ..SILENT
        };
        let cruise = [(STANDS, 50), (cruise, 400), (DRIVES_OFF, 1000)];
        assert_eq!(alerts(true, &cruise, |_| {}), []);
        // It waits for the event that it tells of.
        let quiet = Tick {
            quiet: true,
            ..DRIVES_OFF
        };
        let late = [(STANDS, 50), (SILENT, 200), (quiet, 30), (DRIVES_OFF, 1000)];
        let late = alerts(true, &late, |_| {});
        assert!(matches!(late[..], [(280, 400..=401)]), "{late:?}");

        // No steering to miss, or no model yet.
        assert_eq!(alerts(false, &started, |_| {}), []);
        assert_eq!(
            alerts(true, &[(SILENT, 300), (DRIVES_OFF, 1000)], |_| {}),
            []
        );
        assert_eq!(
            alerts(
                true,
                &[(STANDS, 50), (DRIVES_OFF, 99), (STANDS, 50)],
                |_| {}
            ),
            []
        );
        let scenes: [fn(car_state::Builder<'_>); 5] = [
            |mut cs| cs.set_lat_enabled(false),
            |mut cs| cs.set_gear_shifter(GearShifter::Reverse),
            |mut cs| cs.set_steer_fault_temporary(true),
            |mut cs| cs.set_steer_fault_permanent(true),
            |mut cs| cs.set_v_ego(0.2),
        ];
        for scene in scenes {
            assert_eq!(alerts(true, &started, scene), []);
        }
    }
}
