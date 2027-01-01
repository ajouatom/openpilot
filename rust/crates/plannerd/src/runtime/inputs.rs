use super::views::Views;
use crate::{
    car_state::CarState,
    car_state_decode,
    carrot::{self, Navigation},
    longitudinal_planner,
    model::Model,
    model_decode,
    radar::Radar,
    types::Personality,
    Error,
};

pub struct Decoded {
    pub car: CarState,
    pub model: Model,
    navigation: Option<Navigation>,
    pub curve_speed: f64,
}

// A valid event can still contain a short or nonfinite trajectory. The two
// planners use different axes. A missing steering input must not suppress a
// usable stop prediction, and a missing acceleration must not disable steering.
pub(super) fn usable_trajectories(model: &Model) -> (bool, bool) {
    let valid = |v: &[f64]| v.len() == 33 && v.iter().all(|x| x.is_finite());
    let shared = valid(&model.position.x) && valid(&model.position.y) && valid(&model.velocity.x);
    let longitudinal = shared
        && valid(&model.acceleration.x)
        && model.action.desired_acceleration.is_finite()
        && model.action.desired_velocity.is_finite();
    let lateral = shared
        && valid(&model.position.t)
        && model.position.t.windows(2).all(|pair| pair[0] < pair[1])
        && valid(&model.position.z)
        && valid(&model.velocity.y)
        && valid(&model.velocity.z)
        && model.orientation.x.len() == 33
        && valid(&model.orientation.z)
        && valid(&model.orientation_rate.z);
    (longitudinal, lateral)
}

impl Decoded {
    pub fn read(views: &Views<'_>) -> Result<Self, Error> {
        let navigation = views.navigation()?;
        let topic = views.0.topic("carrotMan")?;
        Ok(Self {
            car: car_state_decode::state(views.car()?),
            model: model_decode::model(views.model()?)?,
            curve_speed: f64::from(navigation.get_v_turn_speed()),
            navigation: if topic.seen && topic.valid && topic.alive {
                Some(Navigation {
                    atc_type: navigation.get_atc_type()?.to_str()?.into(),
                    traffic_state: navigation.get_traffic_state(),
                    active_carrot: navigation.get_active_carrot(),
                    x_dist_to_turn: f64::from(navigation.get_x_dist_to_turn()),
                    x_turn_info: navigation.get_x_turn_info(),
                    vehicle_navi_atc_active: navigation.get_vehicle_navi_atc_active(),
                    desired_speed: f64::from(navigation.get_desired_speed()),
                    vehicle_navi_junction_type: navigation.get_vehicle_navi_junction_type(),
                    vehicle_navi_junction_distance: navigation.get_vehicle_navi_junction_distance(),
                    external_navigation_connected: navigation.get_external_navigation_connected(),
                    road_limit: f64::from(navigation.get_n_road_limit_speed()),
                })
            } else {
                None
            },
        })
    }

    pub fn longitudinal<'a>(
        &'a self,
        views: &Views<'_>,
        radar: &'a Radar,
        radar_valid: bool,
    ) -> Result<longitudinal_planner::Input<'a>, Error> {
        let control = views.controls()?;
        let selfdrive = views.selfdrive()?;
        let pose = views.pose()?;
        let angular = pose.get_angular_velocity_device()?;
        let car = views.car()?;
        let topic = views.0.topic("carState")?;
        let tesla = crate::tesla_traffic_stop::Car {
            updated: topic.updated && topic.valid,
            ..tesla_car(car)?
        };
        let orientation = views.control()?.get_orientation_n_e_d()?;
        let radar_on_time = views
            .0
            .topic("radarState")?
            .log_mono_time
            .abs_diff(views.0.topic("carState")?.log_mono_time)
            <= 150_000_000;
        Ok(longitudinal_planner::Input {
            carrot: carrot::Input {
                car: &self.car,
                model: &self.model,
                radar,
                personality: Personality::try_from(i32::from(u16::from(
                    selfdrive.get_personality()?,
                )))?,
                navigation: self.navigation.as_ref(),
                navigation_receive_time: Some(views.0.topic("carrotMan")?.receive_time),
                mode_checks: radar_valid && views.0.all_checks(&["carState", "radarState"])?,
                lane_valid: openpilot_messaging::driving_gear(car.get_gear_shifter())
                    && tesla.can_valid
                    && !tesla.sensors_invalid
                    && radar_valid
                    && views.available(&["carState", "modelV2"])?,
                model_ns: views.0.topic("modelV2")?.log_mono_time,
                radar_ns: views.0.topic("radarState")?.log_mono_time,
                pose_ns: views.0.topic("livePose")?.log_mono_time,
                pose_valid: views.available(&["livePose"])?
                    && pose.get_inputs_o_k()
                    && pose.get_sensors_o_k()
                    && pose.get_posenet_o_k()
                    && angular.get_valid(),
                yaw_rate: f64::from(angular.get_z()),
            },
            enabled: selfdrive.get_enabled(),
            experimental: selfdrive.get_experimental_mode(),
            control_state: control.get_long_control_state()?,
            force_deceleration: control.get_force_decel(),
            desired_curvature: f64::from(control.get_desired_curvature()),
            curvature: f64::from(control.get_curvature()),
            coasting_checks: radar_valid
                && views.0.all_checks(&[
                    "carState",
                    "controlsState",
                    "selfdriveState",
                    "radarState",
                    "modelV2",
                ])?,
            pitch: (orientation.len() == 3 && views.0.all_checks(&["carControl"])?)
                .then(|| f64::from(orientation.get(1))),
            navigation_seen: views.0.topic("carrotMan")?.seen,
            noo: noo_car(views, &tesla)?,
            tesla,
            long_active_checks: views.control()?.get_long_active()
                && views.0.all_checks(&[
                    "carState",
                    "carControl",
                    "selfdriveState",
                    "controlsState",
                    "modelV2",
                ])?,
            queue_radar_ok: views.radar()?.get_leads_cut_in()?.is_empty() && radar_on_time,
            moving_lead_checks: views.control()?.get_long_active()
                && radar_valid
                && views
                    .0
                    .all_checks(&["carControl", "carState", "radarState"])?
                && radar_on_time,
            boot_ns: boot_ns(),
        })
    }
}

/// carrot `CLOCK_BOOTTIME` ns, the domain of CAN sample times.
fn boot_ns() -> u64 {
    let now = rustix::time::clock_gettime(rustix::time::ClockId::Boottime);
    u64::try_from(now.tv_sec)
        .unwrap_or(0)
        .saturating_mul(1_000_000_000)
        .saturating_add(u64::try_from(now.tv_nsec).unwrap_or(0))
}

/// The carState fields the Tesla stop-line constraint reads.
fn tesla_car(
    cs: openpilot_cereal::car_capnp::car_state::Reader<'_>,
) -> Result<crate::tesla_traffic_stop::Car, Error> {
    use openpilot_cereal::car_capnp::car_state::{tesla_traffic_control::Light, GearShifter};
    let traffic = cs.get_tesla_traffic_control()?;
    Ok(crate::tesla_traffic_stop::Car {
        updated: false,
        v_ego: f64::from(cs.get_v_ego()),
        gas_pressed: cs.get_gas_pressed(),
        brake_pressed: cs.get_brake_pressed(),
        drive: cs.get_gear_shifter() == Ok(GearShifter::Drive),
        can_valid: cs.get_can_valid() && !cs.get_can_timeout(),
        sensors_invalid: cs.get_vehicle_sensors_invalid(),
        door_open: cs.get_door_open(),
        seatbelt_unlatched: cs.get_seatbelt_unlatched(),
        parking_brake: cs.get_parking_brake(),
        acc_faulted: cs.get_acc_faulted(),
        esp_disabled: cs.get_esp_disabled(),
        valid: traffic.get_valid(),
        sample: traffic.get_sample_mono_time(),
        stop_line_distance: f64::from(traffic.get_stop_line_distance()),
        light: match traffic.get_light() {
            Ok(Light::Red) => 1,
            Ok(Light::Green) => 2,
            Ok(Light::Yellow) => 3,
            _ => 0,
        },
        light_held: false,
        status: traffic.get_status()?.to_str()?.to_owned(),
    })
}

/// The NOO model's stop-line sample (`nooAux`, drivingd `noo_aux.rs`): its light
/// and filtered stop line, with this carState's checks.
fn noo_car(
    views: &Views<'_>,
    vehicle: &crate::tesla_traffic_stop::Car,
) -> Result<Option<crate::tesla_traffic_stop::Car>, Error> {
    let topic = views.0.topic("nooAux")?;
    if !topic.seen {
        return Ok(None);
    }
    let openpilot_cereal::log_capnp::event::NooAux(aux) = topic.event()?.which()? else {
        return Ok(None);
    };
    let aux = aux?;
    let light = aux.get_light();
    Ok(Some(crate::tesla_traffic_stop::Car {
        valid: topic.valid && topic.alive,
        sample: aux.get_sample_boot_time(),
        stop_line_distance: f64::from(aux.get_stop_line_distance()),
        light,
        light_held: crate::noo_signal_stop::held_light(
            light,
            aux.get_model_light(),
            aux.get_turn(),
            aux.get_left_arrow_prob(),
        ),
        status: String::new(),
        ..*vehicle
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn full_model() -> Model {
        let axis = crate::model::Trajectory {
            x: vec![0.; 33],
            y: vec![0.; 33],
            z: vec![0.; 33],
            t: (0..33).map(f64::from).collect(),
        };
        Model {
            position: axis.clone(),
            velocity: axis.clone(),
            acceleration: axis.clone(),
            orientation: axis.clone(),
            orientation_rate: axis,
            ..Model::default()
        }
    }

    #[test]
    fn incomplete_motion_inputs_only_block_the_affected_plan() {
        let mut model = full_model();
        assert_eq!(usable_trajectories(&model), (true, true));
        model.acceleration.x.truncate(32);
        assert_eq!(usable_trajectories(&model), (false, true));
        model.acceleration.x.push(0.);
        model.action.desired_velocity = f64::NAN;
        assert_eq!(usable_trajectories(&model), (false, true));
        model.action.desired_velocity = 0.;
        model.velocity.y.truncate(32);
        assert_eq!(usable_trajectories(&model), (true, false));
        model.velocity.y.push(0.);
        model.orientation_rate.z[32] = f64::INFINITY;
        assert_eq!(usable_trajectories(&model), (true, false));
        model.orientation_rate.z[32] = 0.;
        model.position.x[31] = f64::NAN;
        assert_eq!(usable_trajectories(&model), (false, false));
        model.position.x[31] = 0.;
        model.position.y.clear();
        assert_eq!(usable_trajectories(&model), (false, false));
    }

    #[test]
    fn a_bad_time_axis_cannot_reapply_offsets_to_the_previous_path() {
        let mut model = full_model();
        for time in [9., 8., f64::NAN, f64::INFINITY] {
            model.position.t[10] = time;
            assert_eq!(usable_trajectories(&model), (true, false));
        }
        model.position.t[10] = 10.;
        model.position.t.truncate(32);
        assert_eq!(usable_trajectories(&model), (true, false));
        model.position.t.push(32.);
        assert_eq!(usable_trajectories(&model), (true, true));
    }

    #[test]
    fn the_rolling_car_reads_the_slope_and_who_gives_the_posted_limit() -> Result<(), Error> {
        use openpilot_cereal::log_capnp::event;
        use openpilot_messaging::state::{Options, State};

        let message = |valid: bool, fill: &dyn Fn(event::Builder<'_>)| {
            let mut message = capnp::message::Builder::new_default();
            let mut root = message.init_root::<event::Builder>();
            root.set_valid(valid);
            fill(root);
            capnp::serialize::write_message_to_words(&message)
        };
        let options = Options {
            simulation: true,
            ..Options::default()
        };
        let mut state = State::new(&crate::runtime::SERVICES, options)?;
        let navigation = message(true, &|root| {
            let mut navigation = root.init_carrot_man();
            navigation.set_desired_speed(107);
            navigation.set_n_road_limit_speed(100);
        });
        let car = message(true, &|root| root.init_car_state().set_speed_limit(80.));
        state.update(1., &[navigation, car])?;
        // Roll, pitch and yaw; downhill is negative.
        for (now, angles, valid, pitch) in [
            (1.01, &[0.1, -0.05, 0.2][..], true, Some(-0.05_f32)),
            (1.02, &[0.1, -0.05, 0.2], false, None),
            (1.03, &[], true, None),
        ] {
            let control = message(valid, &|root| {
                root.init_car_control()
                    .set_orientation_n_e_d(angles)
                    .unwrap();
            });
            state.update(now, &[control])?;
            let views = Views(&state);
            let decoded = Decoded::read(&views)?;
            let radar = Radar::default();
            let input = decoded.longitudinal(&views, &radar, true)?;
            assert_eq!(input.pitch, pitch.map(f64::from));
            let navigation = input.carrot.navigation.unwrap();
            assert_eq!(
                (navigation.desired_speed, navigation.road_limit),
                (107., 100.)
            );
            assert_eq!(input.carrot.car.speed_limit, 80.);
        }
        Ok(())
    }

    #[test]
    fn the_moving_lead_needs_an_active_car_and_fresh_valid_inputs() -> Result<(), Error> {
        use openpilot_cereal::log_capnp::event;
        use openpilot_messaging::state::{Options, State};

        let check = |active: bool, valid: [bool; 3], radar_valid: bool, age: u64| {
            let message = |valid: bool, stamp: u64, fill: &dyn Fn(event::Builder<'_>)| {
                let mut message = capnp::message::Builder::new_default();
                let mut root = message.init_root::<event::Builder>();
                root.set_valid(valid);
                root.set_log_mono_time(stamp);
                fill(root);
                capnp::serialize::write_message_to_words(&message)
            };
            let options = Options {
                simulation: true,
                ..Options::default()
            };
            let mut state = State::new(&crate::runtime::SERVICES, options)?;
            let stamp = 10_000_000_000;
            let messages = [
                message(valid[0], stamp, &|root| {
                    root.init_car_control().set_long_active(active);
                }),
                message(valid[1], stamp, &|root| {
                    root.init_car_state();
                }),
                message(valid[2], stamp - age, &|root| {
                    root.init_radar_state();
                }),
            ];
            state.update(10., &messages)?;
            let views = Views(&state);
            let radar = Radar::default();
            Decoded::read(&views)?
                .longitudinal(&views, &radar, radar_valid)
                .map(|input| input.moving_lead_checks)
        };
        assert!(check(true, [true; 3], true, 150_000_000)?);
        assert!(!check(true, [true; 3], true, 150_000_001)?);
        assert!(!check(true, [true; 3], false, 0)?);
        assert!(!check(false, [true; 3], true, 0)?);
        for i in 0..3 {
            let mut valid = [true; 3];
            valid[i] = false;
            assert!(!check(true, valid, true, 0)?, "input {i}");
        }
        Ok(())
    }

    #[test]
    fn a_can_timeout_invalidates_even_a_nominally_valid_vehicle() -> Result<(), Error> {
        use openpilot_cereal::car_capnp::car_state;

        for timeout in [false, true] {
            let mut message = capnp::message::Builder::new_default();
            let mut state = message.init_root::<car_state::Builder>();
            state.set_gear_shifter(car_state::GearShifter::Drive);
            state.set_can_valid(true);
            state.set_can_timeout(timeout);
            let car = tesla_car(message.get_root_as_reader()?)?;
            assert_eq!(car.can_valid, !timeout);
        }
        Ok(())
    }
}
