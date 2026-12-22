//! IONIQ 5 PE steering-assist advisory. Uses existing subscriptions and the
//! unused selfdriveState alert slot only. Does not create a driving event.
mod detector;

use super::{car_frame::CarFrame, effects::Effects, views::Views, Controller, Error};
use crate::alerts::Alert;
pub(super) use detector::LIMIT_DEG;
use detector::{predicts_limit, Detector, Sample, Stage, MAX_GAP_S};
use openpilot_cereal::{
    car_capnp::{
        car_control::h_u_d_control::{AudibleAlert, VisualAlert},
        car_state,
    },
    log_capnp::{
        controls_state::lateral_control_state,
        event,
        selfdrive_state::{self, AlertSize, AlertStatus},
        Desire,
    },
};
use openpilot_messaging::state::State;
use openpilot_ui_framework::multilang::Multilang;

#[derive(Default)]
pub(super) struct Notice {
    detector: Detector,
    now: f64,
    last_capture_ns: u64,
}

impl Controller {
    pub(super) fn update_steering_notice(
        &mut self,
        car: &CarFrame,
        cs: car_state::Reader<'_>,
        state: &State,
        effects: &mut impl Effects,
    ) {
        if !self.config.ioniq5_pe_angle || self.config.passive || self.config.not_car {
            return;
        }
        let now = if self.mode.replay {
            self.car_state_time_s
        } else {
            effects.monotonic()
        };
        let notice = &mut self.steering_notice;
        notice.now = now;
        if cs.get_steering_pressed() {
            notice.detector.pressed(now);
        }
        let speed = cs.get_v_ego();
        // A missed carState tick reuses the previous CarFrame in the main loop.
        // A reused frame must not advance or retain an advisory.
        if !self.initialized
            || !car.event_valid
            || !(0.0..=0.060).contains(&(now - self.car_state_time_s))
            || !cs.get_can_valid()
            || cs.get_can_timeout()
            || cs.get_vehicle_sensors_invalid()
            || !cs.get_lat_enabled()
            || cs.get_gear_shifter() != Ok(car_state::GearShifter::Drive)
            || !speed.is_finite()
            || speed * 3.6 < 5.0
            || cs.get_steer_fault_temporary()
            || cs.get_steer_fault_permanent()
            || !cs.get_steering_angle_deg().is_finite()
        {
            notice.detector.clear();
            return;
        }
        // AlwaysLateral can be active with cruise off. Read actual lateral
        // activation, independent of navigation, blinkers and cruise CANCEL.
        match notice.read_sample(state, cs, self.mode.replay) {
            Ok(Some(sample)) => notice.detector.update(sample),
            Ok(None) => (),
            Err(_) => notice.detector.clear(), // Optional data must never fail selfdrived.
        }
    }
}

impl Notice {
    fn fresh_frame(&mut self, capture_ns: u64, camera_now: f64) -> bool {
        let age = camera_now - capture_ns as f64 * 1e-9;
        if capture_ns <= self.last_capture_ns || !(0.0..=0.25).contains(&age) {
            return false;
        }
        self.last_capture_ns = capture_ns;
        true
    }

    fn read_sample(
        &mut self,
        state: &State,
        cs: car_state::Reader<'_>,
        replay: bool,
    ) -> Result<Option<Sample>, Error> {
        let now = self.now;
        let views = Views { state };
        for (name, limit) in [
            ("carControl", 0.060),
            ("carOutput", 0.060),
            ("controlsState", 0.060),
            ("modelV2", MAX_GAP_S),
        ] {
            let topic = state.topic(name)?;
            if !topic.seen
                || !topic.valid
                || !(0.0..=limit).contains(&(now - topic.log_mono_time as f64 * 1e-9))
            {
                return Err(Error::Contract("stale steering advisory input"));
            }
        }
        let control = views.control()?;
        if !control.get_lat_active() {
            return Err(Error::Contract("lateral control inactive"));
        }
        let lateral_control_state::Which::AngleState(angle) =
            views.controls()?.get_lateral_control_state().which()?
        else {
            return Err(Error::Contract("angle control unavailable"));
        };
        if !angle?.get_active() {
            return Err(Error::Contract("angle control inactive"));
        }
        let event::Which::CarOutput(out) = state.topic("carOutput")?.event()?.which()? else {
            return Err(Error::Contract("carOutput topic/event mismatch"));
        };
        let request = control.get_actuators()?.get_steering_angle_deg();
        let output = out?.get_actuators_output()?.get_steering_angle_deg();
        if !request.is_finite() || !output.is_finite() {
            return Err(Error::Contract("invalid steering angle"));
        }
        let model_topic = state.topic("modelV2")?;
        if !model_topic.updated {
            return Ok(None);
        }
        let model = views.model()?;
        // Camera timestamps include suspend time. Message timestamps do not.
        let camera_now = if replay {
            now
        } else {
            let ts = rustix::time::clock_gettime(rustix::time::ClockId::Boottime);
            ts.tv_sec as f64 + ts.tv_nsec as f64 * 1e-9
        };
        if !self.fresh_frame(model.get_timestamp_eof(), camera_now) {
            return Err(Error::Contract("stale steering forecast frame"));
        }
        let yaw = model.get_orientation_rate()?.get_z()?;
        let speed = model.get_velocity()?.get_x()?;
        if yaw.len() <= 16 || speed.len() <= 16 {
            return Err(Error::Contract("incomplete steering forecast"));
        }
        // The turn the model was asked for. Lane changes are not turns.
        let turn = match model.get_meta()?.get_desire() {
            Ok(Desire::TurnLeft) => 1.0,
            Ok(Desire::TurnRight) => -1.0,
            _ => 0.0,
        };
        let points = [10, 12, 14, 16].map(|i| (yaw.get(i), speed.get(i)));
        Ok(Some(Sample {
            stamp: model_topic.log_mono_time as f64 * 1e-9,
            request,
            output,
            wheel: cs.get_steering_angle_deg(),
            forecast: predicts_limit(request, points),
            turn,
            kph: cs.get_v_ego() * 3.6,
            pressed: cs.get_steering_pressed(),
        }))
    }

    pub(super) fn publish(
        &mut self,
        output: &mut selfdrive_state::Builder<'_>,
        selected: &Alert,
        language: &Multilang,
    ) {
        let Some(stage) = self.detector.stage else {
            return;
        };
        // Never replace another event, even a sound-only or HUD-only alert.
        if !selected.alert_type.is_empty()
            || selected.alert_size != AlertSize::None
            || selected.audible_alert != AudibleAlert::None
            || selected.visual_alert != VisualAlert::None
            || selected.alert_status != AlertStatus::Normal
        {
            // "Take Control" already says it: do not say it again afterwards.
            if selected.alert_type.starts_with("steerSaturated/") {
                self.detector.publish_prompt(self.now);
            }
            self.detector.mute();
            return;
        }
        let (kind, title) = match stage {
            Stage::Expected => (
                "steeringLimitExpected/warning",
                "Steering assist near limit",
            ),
            Stage::Reached => ("steeringLimitReached/warning", "Steering assist at limit"),
            Stage::Needed => ("steeringAssistNeeded/warning", "Steer manually"),
        };
        output.set_alert_type(kind);
        output.set_alert_text1(language.tr(title));
        output.set_alert_size(AlertSize::Small);
        output.set_alert_status(AlertStatus::UserPrompt);
        if self.detector.publish_prompt(self.now) {
            output.set_alert_sound(AudibleAlert::Prompt);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::controller::config::Config;
    use openpilot_cereal::car_capnp::car_params;

    fn korean() -> Multilang {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../openpilot/selfdrive/ui/translations");
        Multilang::new(&root, Some("ko")).unwrap()
    }

    #[test]
    fn only_the_measured_angle_platform_is_eligible() {
        let mut msg = capnp::message::Builder::new_default();
        let mut p = msg.init_root::<car_params::Builder<'_>>();
        p.set_steer_control_type(car_params::SteerControlType::Angle);
        p.set_car_fingerprint("HYUNDAI_IONIQ_5");
        assert!(
            !Config::read(p.reborrow_as_reader())
                .unwrap()
                .ioniq5_pe_angle
        );
        p.set_car_fingerprint("HYUNDAI_IONIQ_5_PE");
        assert!(
            Config::read(p.reborrow_as_reader())
                .unwrap()
                .ioniq5_pe_angle
        );
        p.set_steer_control_type(car_params::SteerControlType::Torque);
        assert!(
            !Config::read(p.reborrow_as_reader())
                .unwrap()
                .ioniq5_pe_angle
        );
    }

    fn forecast() -> Notice {
        let mut n = Notice::default();
        for i in 0..=4 {
            n.now = 10. + f64::from(i) * 0.05;
            n.detector.update(Sample {
                stamp: n.now,
                request: -100.,
                output: -84.,
                wheel: -80.,
                forecast: true,
                ..Sample::default()
            });
        }
        n
    }

    #[test]
    fn korean_cue_uses_single_prompt_and_no_car_hud_request() {
        let mut msg = capnp::message::Builder::new_default();
        let mut out = msg.init_root::<selfdrive_state::Builder<'_>>();
        forecast().publish(&mut out, &Alert::default(), &korean());
        let r = out.into_reader();
        assert_eq!(
            r.get_alert_text1().unwrap().to_str().unwrap(),
            "조향 보조 한계 예상"
        );
        assert_eq!(r.get_alert_size(), Ok(AlertSize::Small));
        assert_eq!(r.get_alert_sound(), Ok(AudibleAlert::Prompt));
        assert_eq!(r.get_alert_hud_visual(), Ok(VisualAlert::None));
    }

    #[test]
    fn existing_alert_wins_and_interrupted_chime_does_not_restart() {
        let language = korean();
        let mut n = forecast();
        let mut msg = capnp::message::Builder::new_default();
        let mut out = msg.init_root::<selfdrive_state::Builder<'_>>();
        out.set_alert_type("fcw/permanent");
        out.set_alert_sound(AudibleAlert::WarningImmediate);
        let urgent = Alert {
            alert_type: "fcw/permanent".into(),
            audible_alert: AudibleAlert::WarningImmediate,
            ..Alert::default()
        };
        n.publish(&mut out, &urgent, &language);
        let r = out.into_reader();
        assert_eq!(
            r.get_alert_type().unwrap().to_str().unwrap(),
            "fcw/permanent"
        );
        assert_eq!(r.get_alert_sound(), Ok(AudibleAlert::WarningImmediate));
        let mut out = msg.init_root::<selfdrive_state::Builder<'_>>();
        n.publish(&mut out, &Alert::default(), &language);
        assert_eq!(out.into_reader().get_alert_sound(), Ok(AudibleAlert::None));
    }

    #[test]
    fn blocked_forecast_cannot_consume_the_only_manual_prompt() {
        let mut n = forecast();
        let language = korean();
        let mut msg = capnp::message::Builder::new_default();
        let other = Alert {
            alert_type: "gasPressedOverride/overrideLongitudinal".into(),
            ..Alert::default()
        };
        let mut blocked = msg.init_root::<selfdrive_state::Builder<'_>>();
        n.publish(&mut blocked, &other, &language);
        assert_eq!(
            blocked.into_reader().get_alert_sound(),
            Ok(AudibleAlert::None)
        );
        for i in 5..=165 {
            n.now = 10. + f64::from(i) * 0.05;
            n.detector.update(Sample {
                stamp: n.now,
                request: -220.,
                output: -175.,
                wheel: -160.,
                forecast: false,
                ..Sample::default()
            });
            let mut out = msg.init_root::<selfdrive_state::Builder<'_>>();
            n.publish(&mut out, &Alert::default(), &language);
            let r = out.into_reader();
            if i == 13 {
                assert_eq!(
                    r.get_alert_type().unwrap().to_str().unwrap(),
                    "steeringAssistNeeded/warning"
                );
                assert_eq!(r.get_alert_sound(), Ok(AudibleAlert::Prompt));
            } else if !(13..=17).contains(&i) {
                assert_eq!(r.get_alert_sound(), Ok(AudibleAlert::None));
            }
        }
    }

    #[test]
    fn a_take_control_alert_at_the_cap_also_answers_for_the_manual_prompt() {
        let language = korean();
        let mut msg = capnp::message::Builder::new_default();
        for (kind, prompts) in [("steerSaturated/warning", 0), ("fcw/permanent", 1)] {
            let other = Alert {
                alert_type: kind.into(),
                audible_alert: AudibleAlert::PromptRepeat,
                ..Alert::default()
            };
            let mut n = Notice::default();
            let mut heard = 0;
            for i in 0..=60 {
                n.now = 10. + f64::from(i) * 0.05;
                n.detector.update(Sample {
                    stamp: n.now,
                    request: -220.,
                    output: -175.,
                    wheel: -160.,
                    ..Sample::default()
                });
                let mut out = msg.init_root::<selfdrive_state::Builder<'_>>();
                let selected = if (5..20).contains(&i) {
                    &other
                } else {
                    &Alert::default()
                };
                n.publish(&mut out, selected, &language);
                let sound = out.into_reader().get_alert_sound();
                heard += i32::from(sound == Ok(AudibleAlert::Prompt) && i == 20);
            }
            assert_eq!(heard, prompts, "{kind}");
        }
    }

    #[test]
    fn stale_and_republished_camera_frames_cannot_advance_dwell() {
        let mut n = Notice {
            now: 2.,
            ..Notice::default()
        };
        // Three seconds in suspend separate the camera and process clocks.
        let boot = n.now + 3.;
        assert!(!n.fresh_frame(4_700_000_000, boot));
        assert!(!n.fresh_frame(5_050_000_000, boot));
        assert!(n.fresh_frame(4_950_000_000, boot));
        assert!(!n.fresh_frame(4_950_000_000, boot + 0.05));
        assert!(n.fresh_frame(5_000_000_000, boot + 0.05));
    }
}
