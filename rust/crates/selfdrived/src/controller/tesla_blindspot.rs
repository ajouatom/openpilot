//! carrot `tesla_blindspot.py`: a car beside the side the driver signals, told apart from the
//! lane change and also without steering assist (`TeslaBlindspotAlert`).
use super::{effects::Effects, views::Views, Controller, Error};
use crate::alerts::{Alert, Priority};
use openpilot_cereal::{
    car_capnp::{
        car_control::h_u_d_control::AudibleAlert,
        car_state::{self, GearShifter},
    },
    log_capnp::selfdrive_state::{AlertSize, AlertStatus},
};
use openpilot_messaging::state::State;

const TYPE: &str = "teslaBlindspot/advisory";

#[derive(Clone, Copy)]
pub(super) enum Mode {
    /// Only while openpilot steers.
    Steering,
    Always,
}

/// Mode, and whether it is quiet while the car stands. `None` on every other car.
pub(super) fn settings(
    tesla: bool,
    effects: &mut impl Effects,
) -> Result<Option<(Mode, bool)>, Error> {
    if !tesla {
        return Ok(None);
    }
    let mode = match effects.integer("TeslaBlindspotAlert")? {
        1 => Mode::Steering,
        2 => Mode::Always,
        _ => return Ok(None),
    };
    Ok(Some((mode, effects.boolean("TeslaBlindspotMuteStopped")?)))
}

impl Controller {
    /// Adds the advisory to this frame's alerts, or ends it.
    pub(super) fn tesla_blindspot_alert(
        &mut self,
        cs: car_state::Reader<'_>,
        state: &State,
        effects: &mut impl Effects,
        alerts: &mut Vec<Alert>,
    ) -> Result<(), Error> {
        let Some((mode, quiet_at_rest)) = self.tesla_blindspot else {
            return Ok(());
        };
        let now = if self.mode.replay {
            self.car_state_time_s
        } else {
            effects.monotonic()
        };
        let beside = cs.get_left_blinker() && cs.get_left_blindspot()
            || cs.get_right_blinker() && cs.get_right_blindspot();
        let shown = self.initialized
            // The lane change says so itself.
            && !alerts.iter().any(|a| a.alert_type.starts_with("laneChangeBlocked/"))
            && beside
            && cs.get_left_blinker() != cs.get_right_blinker()
            && (0. ..=0.2).contains(&(now - self.car_state_time_s))
            && cs.get_can_valid()
            && !cs.get_can_timeout()
            && !cs.get_vehicle_sensors_invalid()
            && cs.get_gear_shifter() == Ok(GearShifter::Drive)
            && !(quiet_at_rest && (cs.get_standstill() || cs.get_v_ego() < 0.5))
            && state.all_checks(&["deviceState", "carControl"])?
            && [("deviceState", 2.), ("carControl", 0.2)].iter().all(|(name, limit)| {
                state.topic(name).is_ok_and(|t| {
                    (0. ..=*limit).contains(&(now - t.log_mono_time as f64 * 1e-9))
                })
            })
            && {
                let views = Views { state };
                views.device()?.get_started()
                    && (matches!(mode, Mode::Always) || views.control()?.get_lat_active())
            };
        if shown {
            alerts.push(Alert {
                alert_text_1: self.language.tr("Car Detected in Blindspot").to_owned(),
                alert_status: AlertStatus::UserPrompt,
                alert_size: AlertSize::Small,
                priority: Priority::Lower,
                audible_alert: AudibleAlert::Prompt,
                duration: 10,
                alert_type: TYPE.to_owned(),
                ..Alert::default()
            });
        } else {
            self.alerts.remove(TYPE);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::controller::user_events::dm_tests::fixture;
    use openpilot_cereal::log_capnp::event;
    use openpilot_messaging::state::Options;

    /// The alert with this carState, `late` seconds old, steered by openpilot or not.
    fn shown(
        setting: Option<(Mode, bool)>,
        steers: bool,
        late: f64,
        change: impl FnOnce(car_state::Builder<'_>),
    ) -> String {
        let (mut c, mut effects, _) = fixture();
        (c.tesla_blindspot, c.initialized, c.car_state_time_s) = (setting, true, 1. - late);
        let names = ["deviceState", "carControl"];
        let options = Options {
            ignore_frequency: names.map(str::to_owned).to_vec(),
            ..Options::default()
        };
        let mut state = State::new(&names, options).unwrap();
        let packet = |fill: &dyn Fn(event::Builder<'_>)| {
            let mut message = capnp::message::Builder::new_default();
            let mut event = message.init_root::<event::Builder<'_>>();
            event.set_valid(true);
            event.set_log_mono_time(1_000_000_000);
            fill(event);
            capnp::serialize::write_message_to_words(&message)
        };
        let device = packet(&|event| event.init_device_state().set_started(true));
        let control = packet(&|event| event.init_car_control().set_lat_active(steers));
        state.update(1., &[device, control]).unwrap();
        let mut message = capnp::message::Builder::new_default();
        let mut cs = message.init_root::<car_state::Builder<'_>>();
        cs.set_can_valid(true);
        cs.set_gear_shifter(GearShifter::Drive);
        cs.set_v_ego(20.);
        cs.set_left_blinker(true);
        cs.set_left_blindspot(true);
        change(cs);
        let cs = message
            .get_root_as_reader::<car_state::Reader<'_>>()
            .unwrap();
        let mut alerts = Vec::new();
        c.tesla_blindspot_alert(cs, &state, &mut effects, &mut alerts)
            .unwrap();
        c.alerts.add_many(1, alerts);
        c.alerts.process_alerts(1, &[]).alert_type.clone()
    }

    #[test]
    fn the_signalled_side_is_told_and_nothing_else() {
        let (steering, always) = (Some((Mode::Steering, false)), Some((Mode::Always, false)));
        let quiet = Some((Mode::Always, true));
        assert_eq!(shown(steering, true, 0.1, |_| ()), TYPE);
        assert_eq!(shown(always, false, 0.1, |_| ()), TYPE);
        assert_eq!(shown(steering, false, 0.1, |_| ()), "");
        assert_eq!(shown(None, true, 0.1, |_| ()), "");
        assert_eq!(shown(always, true, 0.3, |_| ()), "");
        type Change = fn(car_state::Builder<'_>);
        for (change, loud, muted) in [
            ((|mut cs| cs.set_v_ego(0.)) as Change, TYPE, ""),
            (|mut cs| cs.set_standstill(true), TYPE, ""),
            (|mut cs| cs.set_right_blinker(true), "", ""),
            (|mut cs| cs.set_left_blindspot(false), "", ""),
            (|mut cs| cs.set_can_valid(false), "", ""),
            (|mut cs| cs.set_gear_shifter(GearShifter::Park), "", ""),
        ] {
            assert_eq!(shown(always, true, 0.1, change), loud);
            assert_eq!(shown(quiet, true, 0.1, change), muted);
        }
    }
}
