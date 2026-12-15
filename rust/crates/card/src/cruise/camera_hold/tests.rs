use super::super::CruiseCarrot;
use capnp::{message, serialize};
use openpilot_cereal::{
    car_capnp::{car_params, car_state, car_state::button_event::Type as Button},
    custom_capnp::carrot_man,
    log_capnp::event,
};
use openpilot_messaging::state::State;
use openpilot_params::Params;
use tempfile::TempDir;

fn event_bytes(valid: bool, fill: impl FnOnce(event::Builder<'_>)) -> Vec<u8> {
    let mut message = message::Builder::new_default();
    let mut event = message.init_root::<event::Builder<'_>>();
    event.set_valid(valid);
    fill(event);
    serialize::write_message_to_words(&message)
}

fn external_camera(mut nav: carrot_man::Builder<'_>, limit: i32) {
    nav.set_decel_reason("cam");
    nav.set_active_carrot(3);
    nav.set_x_spd_type(8);
    nav.set_x_spd_dist(40);
    nav.set_x_spd_limit(limit);
    nav.set_desired_speed(limit);
}

fn vehicle_camera(mut nav: carrot_man::Builder<'_>, limit: i32) {
    nav.set_decel_reason("hda");
    nav.set_vehicle_navi_active(true);
    nav.set_vehicle_navi_speed(limit);
    nav.set_desired_speed(limit);
}

#[derive(Default)]
struct Driver {
    button: Option<(Button, bool)>,
    gas: bool,
    brake: bool,
    disengaged: bool,
    override_long: bool,
    no_control: bool,
    bad_can: bool,
    model: Option<f32>,
    no_model: bool,
    lead: Option<(f32, f32)>,
    no_radar: bool,
}

struct Drive {
    _root: TempDir,
    cruise: CruiseCarrot,
    state: State,
    now: f64,
}

impl Drive {
    fn new(fingerprint: &str, openpilot_longitudinal: bool) -> Self {
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(root.path(), "d").unwrap();
        for (key, value) in [
            ("ApplyModelSpeed", "105"),
            ("AutoSpeedUptoRoadSpeedLimit", "100"),
            ("CruiseSpeedUnitBasic", "1"),
            ("CruiseSpeedUnit", "10"),
            ("CruiseButtonLongDelay", "40"),
        ] {
            params.put(key, value.as_bytes()).unwrap();
        }
        let mut message = message::Builder::new_default();
        let mut cp = message.init_root::<car_params::Builder<'_>>();
        cp.set_brand("hyundai");
        cp.set_car_fingerprint(fingerprint);
        cp.set_openpilot_longitudinal_control(openpilot_longitudinal);
        Self {
            cruise: CruiseCarrot::new(cp.into_reader(), params, root.path(), 0.).unwrap(),
            _root: root,
            state: State::new(
                &[
                    "carControl",
                    "carrotMan",
                    "longitudinalPlan",
                    "radarState",
                    "drivingModelData",
                ],
                Default::default(),
            )
            .unwrap(),
            now: 1.,
        }
    }

    fn nav(&mut self, ego: f32, driver: Driver, fill: impl FnOnce(carrot_man::Builder<'_>)) -> f64 {
        self.step(
            ego,
            driver,
            Some(event_bytes(true, |e| {
                let mut nav = e.init_carrot_man();
                nav.set_n_road_limit_speed(120);
                nav.set_desired_speed(200);
                nav.set_decel_reason("road");
                fill(nav);
            })),
        )
    }

    fn step(&mut self, ego: f32, driver: Driver, nav: Option<Vec<u8>>) -> f64 {
        let mut inputs = Vec::new();
        if !driver.no_control {
            inputs.push(event_bytes(true, |e| {
                let mut controls = e.init_car_control();
                controls.set_enabled(!driver.disengaged);
                controls.set_long_active(!driver.disengaged && !driver.override_long);
            }));
        }
        if !driver.no_model {
            inputs.push(event_bytes(true, |e| {
                e.init_driving_model_data()
                    .init_action()
                    .set_desired_velocity(driver.model.unwrap_or(120.894) / 3.6);
            }));
        }
        if !driver.no_radar {
            inputs.push(event_bytes(true, |e| {
                let mut lead = e.init_radar_state().init_lead_one();
                if let Some((distance, speed)) = driver.lead {
                    lead.set_status(true);
                    lead.set_d_rel(distance);
                    lead.set_v_lead_k(speed / 3.6);
                }
            }));
        }
        inputs.extend(nav);
        self.state.update(self.now, &inputs).unwrap();
        let mut message = message::Builder::new_default();
        let mut cs = message.init_root::<car_state::Builder<'_>>();
        cs.set_can_valid(!driver.bad_can);
        cs.set_v_ego_cluster(ego / 3.6);
        cs.set_v_ego(ego / 3.6);
        cs.set_gear_shifter(car_state::GearShifter::Drive);
        cs.set_gas_pressed(driver.gas);
        cs.set_brake_pressed(driver.brake);
        cs.reborrow().init_cruise_state().set_available(true);
        if let Some((button, pressed)) = driver.button {
            let mut event = cs.reborrow().init_button_events(1).get(0);
            event.set_type(button);
            event.set_pressed(pressed);
        }
        self.cruise
            .update_at(cs.reborrow_as_reader(), &self.state, true, self.now)
            .unwrap();
        self.cruise.project(cs.reborrow()).unwrap();
        self.now += 0.01;
        f64::from(cs.get_v_cruise())
    }

    fn tucson() -> Self {
        Self::new("HYUNDAI_TUCSON_4TH_GEN", true)
    }

    fn tick(&mut self) {
        // Feed separate 10 Hz messages during the recovery windows.
        self.now += 0.09;
    }

    fn hold(&mut self, speed: f32, limit: i32) {
        self.nav(speed, Driver::default(), |_| {});
        self.nav(speed, Driver::default(), |nav| external_camera(nav, limit));
        self.nav(speed, Driver::default(), |_| {});
        assert!(matches!(
            self.cruise.s.camera_speed_hold,
            super::CameraSpeedHold::Holding { .. }
        ));
    }
}

fn button(button: Button, pressed: bool) -> Driver {
    Driver {
        button: Some((button, pressed)),
        ..Default::default()
    }
}

#[test]
fn a_pedal_tap_without_a_speed_request_keeps_the_camera_limit() {
    for tap_frame in 0..3 {
        let mut drive = Drive::tucson();
        drive.cruise.params.put("AutoGasSyncSpeed", b"0").unwrap();
        drive.cruise.params.put("AutoGasTokSpeed", b"160").unwrap();
        drive.nav(135., Driver::default(), |_| {});
        for frame in 0..5 {
            let speed = drive.nav(
                125.,
                Driver {
                    gas: frame == tap_frame,
                    ..Default::default()
                },
                |nav| {
                    if frame == 0 || frame == 3 {
                        external_camera(nav, 126);
                    }
                },
            );
            assert_eq!(speed, if frame == 0 { 135. } else { 126. });
            assert!(matches!(
                drive.cruise.s.camera_speed_hold,
                super::CameraSpeedHold::Tracking {
                    adjusted: false,
                    ..
                } | super::CameraSpeedHold::Holding {
                    adjusted: false,
                    ..
                }
            ));
        }
    }
}

#[test]
fn pedal_sync_on_and_after_passage_compares_ego_speed_to_the_previous_setting() {
    for (ego, after_passage) in [(130., false), (140., false), (130., true)] {
        let mut drive = Drive::tucson();
        drive.cruise.params.put("AutoGasSyncSpeed", b"1").unwrap();
        drive.nav(135., Driver::default(), |_| {});
        for frame in 0..40 {
            assert_eq!(
                drive.nav(
                    ego,
                    Driver {
                        gas: true,
                        override_long: frame != 0 && !(after_passage && frame == 39),
                        ..Default::default()
                    },
                    |nav| {
                        if !(after_passage && frame == 39) {
                            external_camera(nav, 126);
                        }
                    }
                ),
                if after_passage && frame == 39 {
                    126.
                } else {
                    135.
                }
            );
        }
        let synced = after_passage || ego > 135.;
        let expected = if synced { ego as f64 } else { 126. };
        assert_eq!(
            drive.nav(
                ego,
                Driver {
                    gas: true,
                    ..Default::default()
                },
                |_| {}
            ),
            expected
        );
        assert!(matches!(
            drive.cruise.s.camera_speed_hold,
            super::CameraSpeedHold::Holding { adjusted, .. } if adjusted == synced
        ));
        drive.nav(124., Driver::default(), |nav| external_camera(nav, 126));
        assert_eq!(drive.nav(124., Driver::default(), |_| {}), expected);
    }
}

#[test]
fn driver_increment_survives_external_to_vehicle_camera_handoff_and_passage() {
    let mut drive = Drive::tucson();
    assert_eq!(drive.nav(125., Driver::default(), |_| {}), 125.);
    assert_eq!(
        drive.nav(125., button(Button::AccelCruise, true), |mut nav| {
            external_camera(nav.reborrow(), 126);
            nav.set_decel_reason("road");
            nav.set_desired_speed(200);
        }),
        125.
    );
    assert_eq!(
        drive.step(125., button(Button::AccelCruise, false), None),
        126.
    );
    assert_eq!(
        drive.nav(124., Driver::default(), |mut nav| {
            nav.set_decel_reason("hda");
            nav.set_desired_speed(126);
        }),
        126.
    );
    assert_eq!(
        drive.nav(124., Driver::default(), |nav| vehicle_camera(nav, 126)),
        126.
    );
    assert_eq!(
        drive.nav(124., Driver::default(), |mut nav| {
            nav.set_decel_reason("route");
            nav.set_desired_speed(95);
        }),
        126.
    );
    assert_eq!(drive.cruise.s.desired_speed, 95.);
    assert_eq!(
        drive.step(124., button(Button::DecelCruise, true), None),
        126.
    );
    assert_eq!(
        drive.step(124., button(Button::DecelCruise, false), None),
        125.
    );
    assert_eq!(drive.nav(124., Driver::default(), |_| {}), 125.);
}

#[test]
fn a_driver_selected_speed_is_preserved_when_the_camera_limit_ends() {
    let mut drive = Drive::tucson();
    drive.nav(126., Driver::default(), |_| {});
    drive.nav(125., button(Button::AccelCruise, true), |nav| {
        external_camera(nav, 126);
    });
    assert_eq!(
        drive.step(125., button(Button::AccelCruise, false), None),
        127.
    );
    assert_eq!(drive.nav(125., Driver::default(), |_| {}), 127.);
    assert_eq!(
        drive.nav(124., Driver::default(), |nav| vehicle_camera(nav, 126)),
        127.
    );
    assert_eq!(drive.nav(124., Driver::default(), |_| {}), 127.);
}

#[test]
fn stale_navigation_preserves_the_last_camera_limit_and_a_second_camera_can_reduce_it() {
    let mut drive = Drive::tucson();
    assert_eq!(drive.nav(135., Driver::default(), |_| {}), 135.);
    assert_eq!(
        drive.nav(130., Driver::default(), |nav| external_camera(nav, 126)),
        135.
    );
    drive.now += 1.01;
    assert_eq!(drive.step(124., Driver::default(), None), 126.);
    assert_eq!(
        drive.nav(124., Driver::default(), |nav| vehicle_camera(nav, 126)),
        126.
    );
    assert_eq!(drive.nav(124., Driver::default(), |_| {}), 126.);
    assert_eq!(
        drive.nav(110., Driver::default(), |nav| external_camera(nav, 100)),
        126.
    );
    assert_eq!(
        drive.nav(100., Driver::default(), |nav| external_camera(nav, 110)),
        100.
    );
    assert_eq!(drive.nav(100., Driver::default(), |_| {}), 100.);
}

#[test]
fn a_speed_change_on_pedal_release_survives_camera_passage_until_braking() {
    let mut drive = Drive::tucson();
    drive.cruise.params.put("AutoGasSyncSpeed", b"0").unwrap();
    drive.cruise.params.put("AutoGasTokSpeed", b"80").unwrap();
    assert_eq!(drive.nav(105., Driver::default(), |_| {}), 105.);
    assert_eq!(
        drive.nav(105., Driver::default(), |nav| external_camera(nav, 100)),
        105.
    );
    assert_eq!(
        drive.step(
            105.,
            Driver {
                gas: true,
                override_long: true,
                ..Default::default()
            },
            None
        ),
        105.
    );
    assert!(drive.cruise.s.camera_speed_hold.active());
    assert_eq!(drive.nav(105., Driver::default(), |_| {}), 110.);
    assert_eq!(
        drive.nav(104., Driver::default(), |nav| external_camera(nav, 100)),
        110.
    );
    assert_eq!(drive.nav(104., Driver::default(), |_| {}), 110.);
    assert_eq!(
        drive.step(
            104.,
            Driver {
                brake: true,
                ..Default::default()
            },
            None,
        ),
        110.
    );
    assert!(!drive.cruise.s.camera_speed_hold.active());
}

#[test]
fn invalid_can_and_stale_controls_preserve_a_driver_increment() {
    let mut drive = Drive::tucson();
    drive.nav(125., Driver::default(), |_| {});
    drive.nav(124., button(Button::AccelCruise, true), |nav| {
        external_camera(nav, 126)
    });
    assert_eq!(
        drive.step(124., button(Button::AccelCruise, false), None),
        126.
    );
    assert_eq!(
        drive.nav(
            124.,
            Driver {
                bad_can: true,
                ..Default::default()
            },
            |_| {}
        ),
        126.
    );
    drive.now += 0.36;
    assert_eq!(
        drive.nav(
            124.,
            Driver {
                no_control: true,
                ..Default::default()
            },
            |_| {}
        ),
        126.
    );
    assert_eq!(
        drive.nav(124., Driver::default(), |nav| vehicle_camera(nav, 126)),
        126.
    );
    assert_eq!(drive.nav(124., Driver::default(), |_| {}), 126.);
    assert_eq!(drive.step(124., button(Button::Cancel, true), None), 126.);
    assert!(!drive.cruise.s.camera_speed_hold.active());

    drive.nav(124., Driver::default(), |nav| vehicle_camera(nav, 126));
    drive.nav(
        124.,
        Driver {
            disengaged: true,
            ..Default::default()
        },
        |_| {},
    );
    assert!(!drive.cruise.s.camera_speed_hold.active());
}

#[test]
fn camera_recognition_does_not_adopt_the_speed_of_a_slow_lead() {
    let mut drive = Drive::tucson();
    drive.nav(124., Driver::default(), |_| {});
    assert_eq!(
        drive.nav(
            82.,
            Driver {
                lead: Some((45., 81.)),
                ..Default::default()
            },
            |nav| {
                external_camera(nav, 100);
            }
        ),
        124.
    );
    assert_eq!(drive.nav(82., Driver::default(), |_| {}), 100.);
}

#[test]
fn the_same_automatic_request_stays_blocked_and_a_new_model_request_can_increase_speed() {
    let mut drive = Drive::tucson();
    drive.hold(126., 126);
    for _ in 0..600 {
        drive.tick();
        assert_eq!(drive.nav(124., Driver::default(), |_| {}), 126.);
    }
    // The model briefly dips when the planner releases the cap.
    for _ in 0..20 {
        drive.tick();
        assert_eq!(
            drive.nav(
                124.,
                Driver {
                    model: Some(114.),
                    ..Default::default()
                },
                |_| {}
            ),
            126.
        );
    }
    for _ in 0..50 {
        drive.tick();
        assert_eq!(drive.nav(124., Driver::default(), |_| {}), 126.);
    }
    for _ in 0..35 {
        drive.tick();
        assert_eq!(
            drive.nav(
                124.,
                Driver {
                    model: Some(105.),
                    ..Default::default()
                },
                |_| {}
            ),
            126.
        );
    }
    drive.tick();
    assert_eq!(
        drive.nav(
            124.,
            Driver {
                model: Some(124.),
                ..Default::default()
            },
            |_| {}
        ),
        126.
    );
    let mut speed = 126.;
    for _ in 0..5 {
        drive.tick();
        speed = drive.nav(
            124.,
            Driver {
                model: Some(124.),
                ..Default::default()
            },
            |_| {},
        );
    }
    assert!((speed - 130.2).abs() < 1e-4);
}

#[test]
fn the_negative_model_mode_can_raise_speed_after_its_target_fell_and_rose() {
    for road in [0, 120] {
        let mut drive = Drive::tucson();
        drive.cruise.params.put("ApplyModelSpeed", b"-100").unwrap();
        drive.hold(126., 126);
        let set_road = |mut nav: carrot_man::Builder<'_>| nav.set_n_road_limit_speed(road);
        for _ in 0..35 {
            drive.tick();
            let speed = drive.nav(
                95.,
                Driver {
                    model: Some(95.),
                    ..Default::default()
                },
                set_road,
            );
            assert!((speed - 95.).abs() < 1e-4);
        }
        let mut speed = 95.;
        for _ in 0..5 {
            drive.tick();
            speed = drive.nav(
                95.,
                Driver {
                    model: Some(105.),
                    ..Default::default()
                },
                set_road,
            );
        }
        assert!((speed - 105.).abs() < 1e-4);
    }
}

#[test]
fn a_fresh_new_lead_request_rearms_independently_of_the_model() {
    let mut drive = Drive::tucson();
    drive.hold(105., 126);
    for _ in 0..50 {
        drive.tick();
        let speed = drive.nav(
            105.,
            Driver {
                lead: Some((40., 118.)),
                ..Default::default()
            },
            |_| {},
        );
        assert_eq!(speed, 105.);
    }
    for _ in 0..35 {
        drive.tick();
        assert_eq!(drive.nav(105., Driver::default(), |_| {}), 105.);
    }
    let mut speed = 105.;
    for _ in 0..8 {
        drive.tick();
        speed = drive.nav(
            105.,
            Driver {
                lead: Some((40., 118.)),
                ..Default::default()
            },
            |_| {},
        );
    }
    assert_eq!(speed, 120.);
}

#[test]
fn a_new_road_limit_requires_fresh_consistent_messages_and_replays_its_edge() {
    let mut drive = Drive::tucson();
    drive
        .cruise
        .params
        .put("AutoRoadSpeedAdjust", b"-100")
        .unwrap();
    drive.hold(105., 100);
    // Source changes, malformed limits and repeated copies of one message
    // cannot stand in for a new road limit.
    for road in [130, 0, 999, 120] {
        drive.tick();
        assert_eq!(
            drive.nav(100., Driver::default(), |mut nav| nav
                .set_n_road_limit_speed(road)),
            100.
        );
    }
    drive.nav(100., Driver::default(), |mut nav| {
        nav.set_n_road_limit_speed(130)
    });
    for _ in 0..45 {
        drive.tick();
        assert_eq!(drive.step(100., Driver::default(), None), 100.);
    }
    for _ in 0..40 {
        drive.tick();
        assert_eq!(
            drive.nav(100., Driver::default(), |mut nav| {
                nav.set_n_road_limit_speed(130);
                nav.set_navi_owner("naver_v1");
                nav.set_navi_control_allowed(false);
            }),
            100.
        );
    }
    for frame in 0..40 {
        drive.tick();
        assert_eq!(
            drive.nav(100., Driver::default(), |mut nav| {
                nav.set_n_road_limit_speed(130);
                nav.set_navi_owner("naver_v1");
                nav.set_navi_control_allowed(true);
                nav.set_navi_session_id(if frame % 2 == 0 { "one" } else { "two" });
            }),
            100.
        );
    }
    for _ in 0..40 {
        drive.tick();
        assert_eq!(
            drive.nav(100., Driver::default(), |mut nav| {
                nav.set_n_road_limit_speed(130);
                nav.set_navi_owner("naver_v1");
                nav.set_navi_control_allowed(true);
                nav.set_navi_owner_age_ms(1200);
            }),
            100.
        );
    }
    let mut speed = 100.;
    for frame in 0..35 {
        drive.tick();
        speed = drive.nav(100., Driver::default(), |mut nav| {
            nav.set_n_road_limit_speed(130)
        });
        if frame < 29 {
            assert_eq!(speed, 100.);
        }
    }
    assert_eq!(speed, 130.);
}

#[test]
fn a_nav_handoff_only_sets_a_baseline_and_a_road_increase_rebases_model_recovery() {
    let mut drive = Drive::tucson();
    for (key, value) in [
        ("AutoRoadSpeedAdjust", "-100"),
        ("AutoRoadSpeedLimitOffset", "3"),
        ("AutoSpeedUptoRoadSpeedLimit", "110"),
        ("ApplyModelSpeed", "-100"),
    ] {
        drive.cruise.params.put(key, value.as_bytes()).unwrap();
    }
    let source = |mut nav: carrot_man::Builder<'_>, owner, session, road| {
        nav.set_navi_owner(owner);
        nav.set_navi_session_id(session);
        nav.set_navi_control_allowed(true);
        nav.set_n_road_limit_speed(road);
    };
    let driver = |model| Driver {
        model: Some(model),
        lead: Some((40., 150.)),
        ..Default::default()
    };
    drive.nav(105., driver(150.), |nav| {
        source(nav, "naver_v1", "one", 120)
    });
    drive.nav(105., driver(150.), |mut nav| {
        source(nav.reborrow(), "naver_v1", "one", 120);
        external_camera(nav, 100);
    });
    // The first change replaces only the session. The second changes only the owner.
    for (owner, road) in [("naver_v1", 138), ("external", 140)] {
        for _ in 0..40 {
            drive.tick();
            assert_eq!(
                drive.nav(100., driver(150.), |nav| source(nav, owner, "two", road)),
                100.
            );
        }
    }

    let new_limit = |nav: carrot_man::Builder<'_>| source(nav, "external", "two", 145);
    let mut speed = 100.;
    for frame in 0..35 {
        drive.tick();
        speed = drive.nav(100., driver(150.), new_limit);
        if frame < 30 {
            assert_eq!(speed, 100.);
        }
    }
    assert_eq!(speed, 148.);
    for _ in 0..40 {
        drive.tick();
        assert_eq!(drive.nav(148., driver(150.), new_limit), 148.);
    }
    // This quiet request is below the applied speed, above both the road
    // limit and the camera limit, and still requires a new increase to rearm.
    for _ in 0..35 {
        drive.tick();
        assert!((drive.nav(147., driver(147.), new_limit) - 147.).abs() < 1e-4);
    }
    for _ in 0..5 {
        drive.tick();
        speed = drive.nav(147., driver(153.), new_limit);
    }
    assert!((speed - 153.).abs() < 1e-4);
}

#[test]
fn invalid_and_stale_model_and_radar_samples_do_not_rearm_requests() {
    let mut drive = Drive::tucson();
    drive.hold(105., 126);
    drive.nav(
        105.,
        Driver {
            model: Some(96.),
            ..Default::default()
        },
        |_| {},
    );
    for _ in 0..40 {
        drive.tick();
        assert_eq!(
            drive.nav(
                105.,
                Driver {
                    no_model: true,
                    no_radar: true,
                    ..Default::default()
                },
                |_| {}
            ),
            105.
        );
    }
    for _ in 0..35 {
        drive.tick();
        assert_eq!(
            drive.nav(
                105.,
                Driver {
                    model: Some(f32::NAN),
                    lead: Some((f32::NAN, 80.)),
                    ..Default::default()
                },
                |_| {}
            ),
            105.
        );
    }
    for _ in 0..20 {
        drive.tick();
        assert_eq!(
            drive.nav(
                105.,
                Driver {
                    lead: Some((40., 118.)),
                    ..Default::default()
                },
                |_| {}
            ),
            105.
        );
    }
}

#[test]
fn explicit_speed_commands_apply_during_camera_tracking_and_hold() {
    let mut drive = Drive::tucson();
    drive.nav(105., Driver::default(), |_| {});
    let command = |mut nav: carrot_man::Builder<'_>, index, arg| {
        nav.set_carrot_cmd_index(index);
        nav.set_carrot_cmd("SPEED");
        nav.set_carrot_arg(arg);
    };
    assert!(
        (drive.nav(105., Driver::default(), |mut nav| {
            external_camera(nav.reborrow(), 126);
            command(nav, 1, "UP");
        }) - 126.9387)
            .abs()
            < 1e-4
    );
    assert!(
        (drive.nav(105., Driver::default(), |nav| command(nav, 2, "DOWN")) - 116.9387).abs() < 1e-4
    );
    assert_eq!(
        drive.nav(105., Driver::default(), |nav| command(nav, 3, "111")),
        111.
    );
    assert_eq!(
        drive.nav(105., Driver::default(), |nav| command(nav, 3, "120")),
        111.
    );
    assert_eq!(
        drive.nav(105., Driver::default(), |nav| command(nav, 4, "NaN")),
        111.
    );
    assert_eq!(
        drive.nav(105., Driver::default(), |nav| command(nav, 5, "250")),
        111.
    );
    assert_eq!(
        drive.nav(
            105.,
            Driver {
                bad_can: true,
                ..Default::default()
            },
            |nav| command(nav, 6, "UP")
        ),
        111.
    );
    assert_eq!(
        drive.nav(105., Driver::default(), |nav| command(nav, 7, "199")),
        161.
    );
}

#[test]
fn the_hold_ignores_other_vehicles_and_untrusted_or_non_camera_navigation() {
    for (fingerprint, openpilot_longitudinal) in
        [("KIA_EV4", true), ("HYUNDAI_TUCSON_4TH_GEN", false)]
    {
        let mut drive = Drive::new(fingerprint, openpilot_longitudinal);
        drive.nav(105., Driver::default(), |_| {});
        assert!(drive.nav(105., Driver::default(), |nav| external_camera(nav, 126)) > 126.);
    }

    let mut drive = Drive::tucson();
    drive.nav(105., Driver::default(), |_| {});
    assert!(
        drive.nav(105., Driver::default(), |mut nav| {
            vehicle_camera(nav.reborrow(), 120);
            nav.set_active_carrot(4);
            nav.set_vehicle_navi_section_active(true);
        }) > 126.
    );
    assert!(
        drive.nav(105., Driver::default(), |mut nav| {
            external_camera(nav.reborrow(), 126);
            nav.set_x_spd_type(22);
        }) > 126.
    );
    assert!(
        drive.nav(105., Driver::default(), |mut nav| {
            external_camera(nav.reborrow(), 126);
            nav.set_desired_speed(251);
        }) > 126.
    );
    drive.step(
        105.,
        Driver::default(),
        Some(event_bytes(false, |e| {
            external_camera(e.init_carrot_man(), 100)
        })),
    );
    assert!(!drive.cruise.s.camera_speed_hold.active());
}
