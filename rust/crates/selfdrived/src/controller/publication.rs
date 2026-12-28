use super::{
    effects::{Effects, Publications},
    Controller, Error,
};
use crate::state::{EventType, State as ControlState};
use openpilot_cereal::log_capnp::{event, selfdrive_state::OpenpilotState};
use openpilot_messaging::state::State;

impl Controller {
    pub fn publish(
        &mut self,
        state: &State,
        effects: &mut impl Effects,
        publications: &mut impl Publications,
    ) -> Result<(), Error> {
        self.refresh_runtime_settings()?;
        let mut message = capnp::message::Builder::new_default();
        let mut root: event::Builder<'_> = message.init_root();
        let now = effects.timestamp()?;
        root.set_log_mono_time(now);
        root.set_valid(true);
        let mut output = root.init_selfdrive_state();
        output.set_enabled(self.enabled);
        output.set_active(self.active);
        output.set_state(match self.state_machine.state {
            ControlState::Disabled => OpenpilotState::Disabled,
            ControlState::PreEnabled => OpenpilotState::PreEnabled,
            ControlState::Enabled => OpenpilotState::Enabled,
            ControlState::SoftDisabling => OpenpilotState::SoftDisabling,
            ControlState::Overriding => OpenpilotState::Overriding,
        });
        output.set_engageable(!self.events.contains(EventType::NoEntry));
        output.set_experimental_mode(self.experimental_mode);
        output.set_personality(self.personality.wire()?);
        let alert = self.alerts.current();
        output.set_alert_text1(alert.alert_text_1.as_str());
        output.set_alert_text2(alert.wire_text_2()?);
        output.set_alert_size(alert.alert_size);
        output.set_alert_status(alert.alert_status);
        output.set_alert_type(alert.alert_type.as_str());
        output.set_alert_sound(alert.audible_alert);
        output.set_alert_hud_visual(alert.visual_alert);
        // This optional observer never participates in activation or safety decisions.
        // Preserve other high-priority alerts, including takeover and collision alerts.
        if self.active && alert.priority < crate::alerts::Priority::High {
            if let Some(text) = response_warning(state, now) {
                use openpilot_cereal::car_capnp::car_control::h_u_d_control::AudibleAlert;
                use openpilot_cereal::log_capnp::selfdrive_state::{AlertSize, AlertStatus};
                output.set_alert_text1("직접 운전하세요");
                output.set_alert_text2(text);
                output.set_alert_size(AlertSize::Mid);
                output.set_alert_status(AlertStatus::Critical);
                output.set_alert_type("worldViewCanWatchdog/warning");
                output.set_alert_sound(AudibleAlert::WarningImmediate);
            }
        }
        output.set_distance_traveled(self.distance_traveled as f32);
        output.set_atc_turn_start_mono_time(self.atc_turn_start);
        output.set_atc_turn_direction(self.atc_turn_direction);
        publications.send(
            "selfdriveState",
            &capnp::serialize::write_message_to_words(&message),
        )?;
        if state.frame() % 100 == 0 || self.events.names() != self.events_previous {
            let mut message = capnp::message::Builder::new_default();
            let mut root: event::Builder<'_> = message.init_root();
            root.set_log_mono_time(effects.timestamp()?);
            root.set_valid(true);
            let mut events = root.init_onroad_events(
                u32::try_from(self.events.names().len())
                    .map_err(|_| Error::Contract("too many events"))?,
            );
            for (index, event) in self.events.names().iter().enumerate() {
                let mut output = events
                    .reborrow()
                    .get(u32::try_from(index).map_err(|_| Error::Contract("too many events"))?);
                output.set_name(*event);
                for category in self.events.categories(*event) {
                    match category.category {
                        EventType::Enable => output.set_enable(true),
                        EventType::PreEnable => output.set_pre_enable(true),
                        EventType::OverrideLateral => output.set_override_lateral(true),
                        EventType::OverrideLongitudinal => output.set_override_longitudinal(true),
                        EventType::NoEntry => output.set_no_entry(true),
                        EventType::Warning => output.set_warning(true),
                        EventType::UserDisable => output.set_user_disable(true),
                        EventType::SoftDisable => output.set_soft_disable(true),
                        EventType::ImmediateDisable => output.set_immediate_disable(true),
                        EventType::Permanent => output.set_permanent(true),
                    }
                }
            }
            publications.send(
                "onroadEvents",
                &capnp::serialize::write_message_to_words(&message),
            )?;
        }
        self.events_previous = self.events.names().to_vec();
        Ok(())
    }
}

fn response_warning(state: &State, now: u64) -> Option<&'static str> {
    let t = state.topic("worldViewCanWatchdog").ok()?;
    if !t.seen || !t.valid || now.checked_sub(t.log_mono_time)? > 100_000_000 {
        return None;
    }
    let event::Which::WorldViewCanWatchdog(Ok(w)) = t.event().ok()?.which().ok()? else {
        return None;
    };
    if w.get_steer_opposite() && w.get_lat_active() {
        Some("조향 방향 불일치")
    } else if w.get_brake_ignored() && w.get_long_active() && w.get_fresh() {
        Some("제동 요청 후 감속 미확인")
    } else {
        None
    }
}

#[test]
fn warning_requires_a_fresh_watchdog_event() {
    let mut state = State::new(&["worldViewCanWatchdog"], Default::default()).unwrap();
    let mut message = capnp::message::Builder::new_default();
    let mut e = message.init_root::<event::Builder>();
    e.set_log_mono_time(1_000_000_000);
    e.set_valid(true);
    let mut w = e.init_world_view_can_watchdog();
    w.set_brake_ignored(true);
    w.set_long_active(true);
    w.set_fresh(true);
    state
        .update(1., &[capnp::serialize::write_message_to_words(&message)])
        .unwrap();
    assert_eq!(
        response_warning(&state, 1_010_000_000),
        Some("제동 요청 후 감속 미확인")
    );
    assert_eq!(response_warning(&state, 1_101_000_000), None);
}
