use super::{projection::Data, Error, Input};
use crate::models::{ClusterUiState, CruiseDisplayState, EnergyGaugeLabel, SteeringOutputKind};
use num_traits::ToPrimitive;
use openpilot_ui_core::{cruise_display, presentation};

#[derive(Default)]
struct Steering {
    actual: Option<f64>,
    normalized: Option<f64>,
    kind: Option<SteeringOutputKind>,
}

impl Input {
    pub(super) fn hud(&mut self, state: &mut ClusterUiState, now: f64) -> Result<(), Error> {
        state.onroad = self.onroad_state()?.unwrap_or(false);
        let car = self.data("carState")?;
        let controls = self.data("controlsState")?;
        let output = self.data("carOutput")?.field("actuatorsOutput");
        state.fuel_gauge = car
            .field("fuelGauge")
            .float()
            .filter(|value| *value > 0.0 && *value <= 1.0);
        state.urea_gauge = car
            .field("ureaGauge")
            .float()
            .filter(|value| *value > 0.0 && *value <= 1.0);
        state.energy_gauge_label = if car.flag("charging", false) {
            EnergyGaugeLabel::Battery
        } else {
            self.energy_label
        };
        let steering = self.steering(car, controls, output)?;
        state.steering_output = steering.actual;
        state.steering_output_normalized = steering.normalized;
        state.steering_output_kind = steering.kind;
        let topic = self.subscriber.state.topic("carrotMan")?;
        let man = Data(topic.data()?);
        let navi = self.subscriber.state.topic("carrotNavi")?;
        let connected = navi.alive && navi.valid && Data(navi.data()?).flag("connected", false);
        let media_connected = state
            .navi_dashboard
            .as_ref()
            .is_some_and(|dashboard| dashboard.connected);
        state.external_nav_active = presentation::external_connected(
            &man.field("remote").text().unwrap_or_default(),
            connected || media_connected,
        );
        state.navi_owner = man.field("naviOwner").text().unwrap_or_default();
        state.navi_lifecycle = man.field("naviLifecycle").text().unwrap_or_default();
        state.vehicle_navi_available = man.flag("vehicleNaviAvailable", false);
        state.weather_position = man
            .field("xPosLat")
            .float()
            .zip(man.field("xPosLon").float())
            .filter(|(lat, lon)| *lat != 0.0 || *lon != 0.0);
        // carrot `VEHICLE_NAVI_CURVE_SPEED_MAX_KPH`.
        state.vehicle_navi_curve_speed_kph = man
            .field("vehicleNaviCurveCurrentSpeed")
            .float()
            .filter(|speed| *speed > 0.0 && *speed < 250.0 && !state.external_nav_active);
        state.vehicle_navi_curve_is_ramp = state.vehicle_navi_curve_speed_kph.is_some()
            && man.flag("vehicleNaviCurveIsRamp", false);
        // carrot-man clears the junction during external guidance; an idle
        // app still permits the badge.
        state.vehicle_navi_junction_badge = presentation::vehicle_navi_junction(
            man.field("vehicleNaviJunctionType").uint().unwrap_or(0),
            man.field("vehicleNaviJunctionSide").uint().unwrap_or(0),
            man.field("vehicleNaviJunctionDistance")
                .float()
                .unwrap_or(0.0),
        );
        let plan = self.subscriber.state.topic("longitudinalPlan")?;
        state.driving_mode = state
            .driving_mode
            .filter(|mode| (1..=4).contains(mode) && plan.alive && plan.valid);
        state.carrot_cruise_color = self.carrot_cruise_color(car)?;
        state.cruise_override_kph = None;
        state.cruise_override_label = None;
        state.cruise_override_color_mode = 0;
        if let Some(cruise) = state
            .cruise_kph
            .filter(|_| state.cruise_display_state != CruiseDisplayState::Off)
        {
            let source = man.field("desiredSource").text().unwrap_or_default();
            let maneuver = presentation::maneuver(
                &source,
                man.field("xTurnInfo").int(),
                &man.field("atcType").text().unwrap_or_default(),
            );
            // A mirrored event can lack a receive timestamp.
            let received = (topic.receive_time.is_finite() && topic.receive_time > 0.)
                .then_some(topic.receive_time);
            let fresh = received.is_none_or(|time| (0.0..1.0).contains(&(now - time)));
            let result = presentation::SetSpeed {
                cruise_target: Data(plan.data()?).field("cruiseTarget").float(),
                desired_speed: man
                    .field("desiredSpeed")
                    .float()
                    .filter(|_| maneuver.is_none() || fresh),
                source: &source,
                // carrot cluster_live.py labels the reason alone ("cam", not "HDA cam").
                provider: "",
                set_speed_kph: cruise.to_f64().ok_or(Error::Clock)?,
                max_label: "",
                vehicle_navi_active: state.vehicle_navi_available && !state.external_nav_active,
            }
            .compute_with_maneuver(maneuver);
            if result.active {
                state.cruise_override_kph = Some(result.speed_kph);
                state.cruise_override_label = Some(result.label);
                state.cruise_override_color_mode = i64::from(result.speed_color_mode);
            }
        }
        state.corner_blocked = if state.onroad {
            self.corner_blocked(now)?
        } else {
            [false; 2]
        };
        self.usb_drive_inputs(state, now, connected)
    }
    /// Only in D, from messages that are all current.
    fn corner_blocked(&self, now: f64) -> Result<[bool; 2], Error> {
        for name in ["carState", "radarState", "modelV2"] {
            let topic = self.subscriber.state.topic(name)?;
            let stamp = topic.log_mono_time.to_f64().unwrap_or(0.) / 1e9;
            let recent = |time: f64| (0.0..0.35).contains(&(now - time));
            if !(topic.alive && topic.valid && recent(topic.receive_time) && recent(stamp)) {
                return Ok([false; 2]);
            }
        }
        if self
            .data("carState")?
            .field("gearShifter")
            .text()
            .as_deref()
            != Some("drive")
        {
            return Ok([false; 2]);
        }
        let meta = self.data("modelV2")?.field("meta");
        Ok(["cornerBlockedLeft", "cornerBlockedRight"].map(|name| meta.flag(name, false)))
    }
    fn carrot_cruise_color(&self, car: Data<'_>) -> Result<Option<[u8; 4]>, Error> {
        let live = |name| {
            let topic = self.subscriber.state.topic(name)?;
            Ok::<_, Error>(topic.alive && topic.valid)
        };
        let number = |name| car.field(name).uint().unwrap_or(0);
        let status = live("carState")?.then(|| cruise_display::Car {
            hold: car.flag("brakeHoldActive", false) || number("softHoldActive") != 0,
            section: u8::try_from(number("parallaxAutoState")).unwrap_or(0),
            carrot_cruise: number("carrotCruise") != 0,
        });
        let applied = live("carControl")?
            && self
                .data("carControl")?
                .field("actuators")
                .flag("parallaxActive", false);
        Ok(cruise_display::carrot_cruise_color(status, applied))
    }
    fn steering(
        &self,
        car: Data<'_>,
        controls: Data<'_>,
        output: Data<'_>,
    ) -> Result<Steering, Error> {
        let kind = controls
            .field("lateralControlState")
            .variant()
            .unwrap_or_default();
        if kind == "angleState" {
            let normalized = if self.data("carControl")?.flag("latActive", false) {
                let speed = car.number("vEgo", 0.0).max(0.0);
                let curvature = controls.number("curvature", 0.0);
                let desired = controls
                    .field("desiredCurvature")
                    .float()
                    .filter(|value| *value != 0.0)
                    .unwrap_or(curvature);
                let roll = self.data("liveParameters")?.number("roll", 0.0);
                let compensation = roll * 9.80665 * ((speed - 5.0) / 10.0).clamp(0.0, 1.0);
                ((desired * speed * speed - compensation) / self.max_lateral_accel).clamp(-1.0, 1.0)
            } else {
                0.0
            };
            return Ok(Steering {
                actual: Some(normalized * 100.0),
                normalized: Some(normalized),
                kind: Some(SteeringOutputKind::Angle),
            });
        }
        if matches!(kind.as_str(), "torqueState" | "pidState") {
            let normalized = output
                .field("torque")
                .float()
                .map(|value| value.clamp(-1.0, 1.0));
            let actual = output
                .field("torqueOutputCan")
                .float()
                .filter(|value| value.abs() <= 999.0)
                .or_else(|| normalized.map(|value| value * 100.0));
            return Ok(Steering {
                actual,
                normalized,
                kind: Some(SteeringOutputKind::Torque),
            });
        }
        Ok(Steering::default())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::log_capnp::event;

    /// `test_usb_carrot_status_uses_live_controls_even_without_plan`.
    #[test]
    fn carrot_status_uses_live_controls_even_without_plan() {
        use openpilot_messaging::state::Mirror;
        let color = |section, cruise, soft_hold, applied, car_live, control_live| {
            let mut input = Input::detached(0.).unwrap();
            let mut car = capnp::message::Builder::new_default();
            let mut state = car.init_root::<event::Builder>().init_car_state();
            state.set_parallax_auto_state(section);
            state.set_carrot_cruise(cruise);
            state.set_soft_hold_active(soft_hold);
            let mut control = capnp::message::Builder::new_default();
            control
                .init_root::<event::Builder>()
                .init_car_control()
                .init_actuators()
                .set_parallax_active(applied);
            let events = [car, control].map(|m| capnp::serialize::write_message_to_words(&m));
            let entry = |name, event, (valid, alive)| Mirror {
                name,
                event: Some(event),
                valid,
                alive,
                receive_time: 1.,
                log_mono_time: 1,
            };
            input
                .subscriber
                .state
                .mirror(&[
                    entry("carState", &events[0], car_live),
                    entry("carControl", &events[1], control_live),
                ])
                .unwrap();
            let mut state = ClusterUiState::default();
            input.hud(&mut state, 1.).unwrap();
            state.carrot_cruise_color
        };
        let live = (true, true);
        let (gray, green) = (Some([180, 180, 180, 230]), Some([0, 255, 0, 230]));
        assert_eq!(color(6, 0, 0, true, live, live), gray);
        for section in [1, 3, 4, 5] {
            assert_eq!(color(section, 0, 0, true, live, live), green);
            assert_eq!(color(section, 0, 0, false, live, live), gray);
            for down in [(false, true), (true, false)] {
                assert_eq!(color(section, 0, 0, true, live, down), gray);
                assert_eq!(color(section, 0, 0, true, down, live), None);
            }
        }
        assert_eq!(color(2, 1, 0, true, live, live), None);
        assert_eq!(color(0, 1, 0, false, live, live), green);
        assert_eq!(color(0, 1, 1, false, live, live), None);
        assert_eq!(color(0, 0, 0, false, live, live), None);
    }

    /// `test_corner_warning_requires_fresh_drive_inputs_and_supports_old_messages`.
    #[test]
    fn the_corner_warning_needs_fresh_messages_and_gear_d() {
        use openpilot_cereal::car_capnp::car_state::GearShifter;
        use openpilot_messaging::state::Mirror;
        let names = ["carState", "radarState", "modelV2"];
        // `broken` is the service with (valid, alive, received, logged) of its own.
        let blocked = |gear, right, broken: Option<(usize, (bool, bool, f64, u64))>| {
            let mut input = Input::detached(0.).unwrap();
            let mut messages = [(); 3].map(|()| capnp::message::Builder::new_default());
            let [car, radar, model] = &mut messages;
            car.init_root::<event::Builder>()
                .init_car_state()
                .set_gear_shifter(gear);
            radar.init_root::<event::Builder>().init_radar_state();
            model
                .init_root::<event::Builder>()
                .init_model_v2()
                .init_meta()
                .set_corner_blocked_right(right);
            let events = messages.map(|m| capnp::serialize::write_message_to_words(&m));
            let entries: Vec<_> = (0..3)
                .map(|i| {
                    let (valid, alive, receive_time, log_mono_time) = broken
                        .filter(|(index, _)| *index == i)
                        .map_or((true, true, 10., 10_000_000_000), |(_, state)| state);
                    Mirror {
                        name: names[i],
                        event: Some(&events[i]),
                        valid,
                        alive,
                        receive_time,
                        log_mono_time,
                    }
                })
                .collect();
            input.subscriber.state.mirror(&entries).unwrap();
            input.corner_blocked(10.1).unwrap()
        };
        let drive = GearShifter::Drive;
        assert_eq!(blocked(drive, false, None), [false, false]);
        assert_eq!(blocked(drive, true, None), [false, true]);
        for service in 0..3 {
            for broken in [
                (false, true, 10., 10_000_000_000),
                (true, false, 10., 10_000_000_000),
                (true, true, 9., 10_000_000_000),
                (true, true, 10., 9_000_000_000),
            ] {
                assert_eq!(blocked(drive, true, Some((service, broken))), [false; 2]);
            }
        }
        for gear in [
            GearShifter::Park,
            GearShifter::Reverse,
            GearShifter::Neutral,
        ] {
            assert_eq!(blocked(gear, true, None), [false; 2]);
        }
    }

    #[test]
    fn only_maneuvers_expire_at_one_second() {
        let mut input = Input::detached(0.).unwrap();
        let mut state = ClusterUiState {
            cruise_kph: Some(80),
            cruise_display_state: CruiseDisplayState::Engaged,
            ..Default::default()
        };
        for source in ["hda_atc", "cam"] {
            let mut message = capnp::message::Builder::new_default();
            let mut man = message.init_root::<event::Builder>().init_carrot_man();
            man.set_desired_source(source);
            man.set_desired_speed(42);
            man.set_x_turn_info(4);
            man.set_atc_type("none");
            let bytes = capnp::serialize::write_message_to_words(&message);
            input
                .subscriber
                .state
                .update(0., std::slice::from_ref(&bytes))
                .unwrap();
            input.hud(&mut state, 10.).unwrap();
            assert_eq!(state.cruise_override_kph, Some(42.));
            input.subscriber.state.update(10., &[bytes]).unwrap();
            input.hud(&mut state, 10.999).unwrap();
            assert_eq!(state.cruise_override_kph, Some(42.));
            if source == "hda_atc" {
                assert_eq!(state.cruise_override_label.as_deref(), Some("fork"));
                assert_eq!(state.cruise_override_color_mode, 3);
                input.hud(&mut state, 11.).unwrap();
                assert!(state.cruise_override_label.is_none());
                assert!(state.cruise_override_kph.is_none());
            } else {
                input.hud(&mut state, 11.).unwrap();
                assert_eq!(state.cruise_override_label.as_deref(), Some("cam"));
            }
        }
    }
}
