//! Inputs of the USB driving screen (carrot `cluster_live.py`, `usb_dm.py`).
use super::{projection::Data, Error, Input};
use crate::models::ClusterUiState;
use num_traits::ToPrimitive;

/// Services only a comma with the HUD on its own USB port reads.
pub(super) const GPS: &str = "gpsLocationExternal";
#[cfg(feature = "device")]
pub(super) const DRIVER: [&str; 2] = ["driverMonitoringState", "driverStateV2"];

/// Fixed or mobile camera, signal camera, box and rear camera SDI types.
const SPEED_CAMERA_TYPES: [i64; 6] = [0, 1, 7, 8, 75, 76];

/// One source for both the camera and its distance; never a limit guessed
/// from the desired speed.
fn speed_camera(
    car: Option<Data<'_>>,
    link: Option<Data<'_>>,
    navi: Option<&crate::models::NaviLiveState>,
    external: bool,
) -> Option<(Option<i64>, i64)> {
    if let Some(navi) = navi {
        let speed = navi.speed.as_ref().filter(|speed| !speed.section_active)?;
        return [
            (
                speed.sdi_type,
                speed.sdi_distance_m,
                speed.sdi_speed_limit_kph,
            ),
            (
                speed.secondary_sdi_type,
                speed.secondary_sdi_distance_m,
                speed.secondary_sdi_speed_limit_kph,
            ),
        ]
        .into_iter()
        .filter_map(|(kind, distance, limit)| {
            let distance = distance.filter(|distance| *distance > 0)?;
            let limit = limit.filter(|limit| (1..=300).contains(limit))?;
            kind.filter(|kind| SPEED_CAMERA_TYPES.contains(kind))?;
            Some((Some(limit), distance))
        })
        .min_by_key(|camera| camera.1);
    }
    if external {
        let link = link?;
        let kind = link.field("xSpdType").int()?;
        let distance = link.field("xSpdDist").int().unwrap_or(0);
        if !SPEED_CAMERA_TYPES.contains(&kind)
            || distance <= 0
            || link.field("activeCarrot").int().unwrap_or(0) < 2
        {
            return None;
        }
        let limit = link.field("xSpdPostedKph").int().unwrap_or(0);
        return Some(((1..=300).contains(&limit).then_some(limit), distance));
    }
    let car = car?;
    if car.flag("schoolZoneActive", false) || car.flag("vehicleNaviSectionActive", false) {
        return None;
    }
    let limit = car
        .field("speedLimit")
        .float()
        .filter(|limit| (1.0..=250.).contains(limit))?;
    let distance = car
        .field("speedLimitDistance")
        .float()
        .filter(|distance| *distance > 0.)?;
    Some((
        limit.round_ties_even().to_i64(),
        distance.round_ties_even().to_i64()?.max(1),
    ))
}

impl Input {
    fn live(&self, name: &str) -> bool {
        self.subscriber
            .state
            .topic(name)
            .is_ok_and(|topic| topic.alive && topic.valid)
    }

    /// `external` is an app connected for guidance, `navi` a live carrotNavi.
    pub(super) fn usb_drive_inputs(
        &mut self,
        state: &mut ClusterUiState,
        now: f64,
        navi: bool,
    ) -> Result<(), Error> {
        let car = self.data("carState")?;
        let link = if self.live("carrotMan") {
            Some(self.data("carrotMan")?)
        } else {
            None
        };
        // A live transport may still hold an old event.
        let man = self.subscriber.state.topic("carrotMan")?;
        let recent = |time: f64| (0.0..1.0).contains(&(now - time));
        let stamp = man.log_mono_time.to_f64().unwrap_or(0.) / 1e9;
        let turn_guide = link
            .filter(|_| recent(man.receive_time) && recent(stamp))
            .and_then(|link| {
                let turn = link.field("xTurnInfo").int()?;
                let distance = link.field("xDistToTurn").int()?;
                ((1..=8).contains(&turn) && distance > 0).then_some((turn, distance))
            });
        let speed_camera = speed_camera(
            self.live("carState").then_some(car),
            link.filter(|_| !navi),
            state.navi_live.as_ref().filter(|_| navi),
            state.external_nav_active
                || link.is_some_and(|link| link.field("activeCarrot").int().unwrap_or(0) != 0),
        );
        let drive_alive = self.subscriber.state.topic("selfdriveState")?.alive;
        let drive = self.data("selfdriveState")?;
        let pedal_override = drive_alive
            && matches!(
                drive.field("state").text().as_deref(),
                Some("preEnabled" | "overriding")
            );
        let engaged = drive_alive && drive.flag("enabled", false);
        let device = if self.live("deviceState") {
            Some(self.data("deviceState")?)
        } else {
            None
        };
        let network = |name| device.and_then(|device| device.field(name).text());
        let gps = self.live(GPS) && self.data(GPS)?.flag("hasFix", false);
        let carrot_plus = ["carState", "carControl", "controlsState"]
            .iter()
            .all(|name| self.live(name))
            // SECTION or CROSSING, and controlsd accepts the lateral channel.
            && matches!(car.field("parallaxAutoState").int(), Some(1 | 3))
            && self.data("carControl")?.flag("latActive", false)
            && self
                .data("carControl")?
                .field("actuators")
                .flag("parallaxActive", false)
            && self
                .data("controlsState")?
                .flag("parallaxSteeringActive", false);
        let usb = &mut state.usb;
        usb.blindspot_confirmed = ["left", "right"].map(|side| {
            car.flag("blindspotSplitSourcesValid", false)
                && car.flag(&format!("{side}BlindspotOem"), false)
                && car.flag(&format!("{side}BlindspotOnnx"), false)
        });
        usb.driver_override = car.flag("steeringPressed", false) || pedal_override;
        usb.pedal_override = pedal_override;
        usb.brake_lights = car.flag("brakeLights", false);
        usb.path_engaged = Some(engaged || pedal_override);
        usb.cpu_temp_current &= device.is_some() && state.cpu_temp_c.is_some();
        usb.network_type = match network("networkType").as_deref() {
            Some("none") => "OFF",
            Some("wifi") => "Wi-Fi",
            Some("ethernet") => "LAN",
            Some("cell2G") => "2G",
            Some("cell3G") => "3G",
            Some("cell4G") => "4G",
            Some("cell5G") => "5G",
            _ => "?",
        }
        .into();
        usb.network_strength = match network("networkStrength").as_deref() {
            Some("poor") => 2,
            Some("moderate") => 3,
            Some("good") => 4,
            Some("great") => 5,
            _ => 0,
        };
        usb.gps_fix = gps;
        usb.external_route_active =
            link.is_some_and(|link| link.flag("externalRouteActive", false));
        usb.active_carrot = link
            .and_then(|link| link.field("activeCarrot").int())
            .unwrap_or(0);
        usb.speed_camera = speed_camera;
        usb.turn_guide = turn_guide;
        usb.carrot_plus = carrot_plus;
        let slowdown = if state.onroad {
            self.path_slowdown(car, now)?
        } else {
            None
        };
        state.usb.path_slowdown_kph = slowdown;
        #[cfg(feature = "device")]
        {
            state.usb.eyes = self.driver_eyes(now)?;
        }
        Ok(())
    }

    /// km/h the plan gives up within 2.5 s (C4 uses vEgo, not the set speed).
    fn path_slowdown(&self, car: Data<'_>, now: f64) -> Result<Option<f64>, Error> {
        for name in ["carControl", "carState", "longitudinalPlan"] {
            let topic = self.subscriber.state.topic(name)?;
            if !(topic.alive && topic.valid && (0.0..0.5).contains(&(now - topic.receive_time))) {
                return Ok(None);
            }
        }
        if !self.data("carControl")?.flag("longActive", false) {
            return Ok(None);
        }
        let speed = car.field("vEgo").float().filter(|speed| *speed > 2.5);
        let ahead = self
            .data("longitudinalPlan")?
            .field("speeds")
            .index(16)
            .float()
            .filter(|ahead| *ahead >= 0.);
        Ok(speed
            .zip(ahead)
            .map(|(speed, ahead)| ((speed - ahead) * 3.6).max(0.)))
    }
}

#[cfg(feature = "device")]
mod driver {
    use super::{Error, Input, DRIVER};
    use crate::models::DriverEyes;
    use num_traits::ToPrimitive;
    use openpilot_cereal::log_capnp::{driver_monitoring_state::MonitoringPolicy, event};
    use openpilot_ui_application::onroad::driver_preview::{eyes, policy};

    #[derive(Default)]
    pub(in crate::live) struct Watch {
        eyes: eyes::Eyes,
        started: f64,
        updated: f64,
    }

    impl Input {
        /// The DM character, shown while engaged or with `AlwaysOnDM`. Display
        /// only: nothing here feeds monitoring.
        pub(super) fn driver_eyes(&mut self, now: f64) -> Result<Option<DriverEyes>, Error> {
            if self.subscriber.state.topic(DRIVER[0]).is_err() {
                return Ok(None);
            }
            // After a pause, older messages are not a live face.
            if now - self.driver.updated >= eyes::MAX_AGE {
                self.driver.eyes = eyes::Eyes::default();
                self.driver.started = now;
            }
            self.driver.updated = now;
            let started = self.driver.started;
            let fresh = |name| -> Result<bool, Error> {
                let topic = self.subscriber.state.topic(name)?;
                let stamp = topic.log_mono_time.to_f64().unwrap_or(0.) / 1e9;
                Ok(topic.valid
                    && topic.alive
                    && stamp > started
                    && policy::sample_fresh(now, stamp))
            };
            let monitoring_fresh = fresh(DRIVER[0])?;
            let driver_fresh = fresh(DRIVER[1])?;
            let engaged =
                fresh("selfdriveState")? && self.data("selfdriveState")?.flag("enabled", false);
            // The engine mode (`VirtualShiftTest`) runs without dmonitoringd.
            let engine = fresh("carState")?
                && self
                    .data("carState")?
                    .field("virtualGear")
                    .uint()
                    .is_some_and(|gear| gear > 0);
            let always = self
                .params
                .as_ref()
                .is_some_and(|params| params.always_on_dm);
            let monitoring = self.subscriber.state.topic(DRIVER[0])?.event()?;
            let camera = self.subscriber.state.topic(DRIVER[1])?.event()?;
            let (event::DriverMonitoringState(dm), event::DriverStateV2(model)) =
                (monitoring.which()?, camera.which()?)
            else {
                return Ok(None);
            };
            let (dm, model) = (dm?, model?);
            if !(always || engaged) || engine || monitoring_fresh && dm.get_dm2_disabled() {
                self.driver.eyes = eyes::Eyes::default();
                return Ok(None);
            }
            let vision = dm.get_vision_policy_state()?;
            let rhd = dm.get_is_r_h_d();
            let driver = if rhd {
                model.get_right_driver_data()?
            } else {
                model.get_left_driver_data()?
            };
            let orientation: Vec<_> = driver
                .get_face_orientation()?
                .iter()
                .map(f64::from)
                .collect();
            let orientation_std: Vec<_> = driver
                .get_face_orientation_std()?
                .iter()
                .map(f64::from)
                .collect();
            let frame = self.driver.eyes.update(eyes::Sample {
                now,
                monitoring_fresh,
                driver_fresh,
                frame_id: model.get_frame_id(),
                camera_unavailable: dm.get_camera_unavailable(),
                face_detected: vision.get_face_detected(),
                distracted: vision.get_is_distracted(),
                lockout: dm.get_lockout() || dm.get_always_on_lockout(),
                wheel_policy: dm.get_active_policy()? == MonitoringPolicy::Wheeltouch,
                rhd,
                driver: eyes::Driver {
                    orientation: &orientation,
                    orientation_std: &orientation_std,
                    left_eye: f64::from(driver.get_left_eye_prob()),
                    right_eye: f64::from(driver.get_right_eye_prob()),
                    left_blink: f64::from(driver.get_left_blink_prob()),
                    right_blink: f64::from(driver.get_right_blink_prob()),
                    sunglasses: f64::from(driver.get_sunglasses_prob()),
                },
            });
            let round = |value: f64| (value * 100.).round_ties_even() / 100.;
            let expression = frame.expression;
            Ok(Some(DriverEyes {
                label: frame.label.into(),
                x: expression.map_or(0., |e| round(e.x)),
                y: expression.map_or(0., |e| round(e.y)),
                left: expression
                    .filter(|e| e.left_known)
                    .map(|e| round(e.left_open)),
                right: expression
                    .filter(|e| e.right_known)
                    .map(|e| round(e.right_open)),
            }))
        }
    }
}
#[cfg(feature = "device")]
pub(super) use driver::Watch;

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::log_capnp::event;

    /// `test_cluster_live.py` speed camera cases: one source, no guessed limit.
    #[test]
    fn camera_and_distance_come_from_one_source() {
        let mut message = capnp::message::Builder::new_default();
        let mut man = message.init_root::<event::Builder>().init_carrot_man();
        man.set_x_spd_type(1);
        man.set_x_spd_dist(320);
        man.set_active_carrot(2);
        man.set_x_spd_limit(55);
        let bytes = capnp::serialize::write_message_to_words(&message);
        let mut input = Input::detached(0.).unwrap();
        input
            .subscriber
            .state
            .update(0., std::slice::from_ref(&bytes))
            .unwrap();
        let link = input.data("carrotMan").unwrap();
        let camera = |external| speed_camera(None, Some(link), None, external);
        // The margin-adjusted xSpdLimit is never shown as the posted limit.
        assert_eq!(camera(true), Some((None, 320)));
        assert_eq!(camera(false), None);

        let navi = crate::models::NaviLiveState::default();
        assert_eq!(speed_camera(None, Some(link), Some(&navi), true), None);
    }
}
