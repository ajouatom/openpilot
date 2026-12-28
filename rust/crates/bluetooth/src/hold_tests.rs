//! joongyu01/carrot-wip-dev `bluetooth/tests/test_input.py`: holds while the
//! daemon blocks long presses (P, a pedal, a car button), and the BVM
//! toggles.
use crate::fast_tests::{feed, flush, mapping, OFF};
use crate::{
    types::Gestures, Action, CommandWriter, Config, Decoder, Engine, Event, Intent, Profile,
    Seconds, VehicleSnapshot,
};

/// Like the daemon while hold_blocked: `cancel_holds` after every event.
fn blocked(d: &mut Decoder, events: &[(u16, u16, i32)], at: f64) -> Vec<String> {
    let mut result = Vec::new();
    for &(kind, code, value) in events.iter().chain(&[(0, 0, 0)]) {
        result.extend(feed(d, kind, code, value, at));
        d.cancel_holds();
    }
    result
}

#[test]
fn a_short_swipe_still_fires_while_holds_are_cancelled() {
    // Tucson 11-16 (generic touch remote, P): the touch hold starts at
    // touch-down, so cancelling holds every loop used to drop every swipe and
    // tap before its direction was known.
    let m = mapping(&[("swipe:x+", Action::BlinkerLeft)]);
    let mut d = Decoder::new(Profile::Generic, m, false, OFF);
    assert!(blocked(&mut d, &[(3, 0, 100), (3, 1, 500), (1, 330, 1)], 1.0).is_empty());
    // direction confirmed: fires at once
    assert_eq!(blocked(&mut d, &[(3, 0, 400)], 1.1), ["swipe:x+"]);
    // no second token on release
    assert!(blocked(&mut d, &[(1, 330, 0)], 1.2).is_empty());
}

#[test]
fn cancelled_holds_allow_short_presses_but_never_long() {
    let m = mapping(&[
        ("key:115", Action::LaneLeft),
        ("key:115@long", Action::AccelCruise),
    ]);
    let mut d = Decoder::new(Profile::Generic, m, false, None);
    blocked(&mut d, &[(1, 115, 1)], 1.0);
    // short: still a press
    assert_eq!(blocked(&mut d, &[(1, 115, 0)], 1.2), ["key:115"]);
    blocked(&mut d, &[(1, 115, 1)], 2.0);
    // cancelled: no long while held
    assert!(flush(&mut d, 3.0).is_empty() && d.active_longs().is_empty());
    // a long press released while blocked: nothing
    assert!(blocked(&mut d, &[(1, 115, 0)], 3.0).is_empty());
}

#[test]
fn a_bvm_long_press_still_fires_in_r_and_p() {
    // user 12-10: the BVM toggle must work in any gear (seeing the other side
    // while reversing); other long presses stay D-only.
    let m = mapping(&[
        ("key:115", Action::LaneLeft),
        ("key:115@long", Action::BvmRight),
        ("key:114@long", Action::AccelCruise),
    ]);
    let long = Some(Gestures {
        double: false,
        long: true,
    });
    let mut d = Decoder::new(Profile::Generic, m, false, long);
    blocked(&mut d, &[(1, 115, 1)], 1.0);
    assert_eq!(flush(&mut d, 2.0), ["key:115@long"]);
    let held: Vec<String> = d.active_longs().into_iter().map(|t| t.0).collect();
    assert_eq!(held, ["key:115@long"]);
    // released: no extra short press
    assert!(blocked(&mut d, &[(1, 115, 0)], 2.1).is_empty());
    blocked(&mut d, &[(1, 114, 1)], 3.0);
    // a cruise long press is still blocked
    assert!(flush(&mut d, 4.0).is_empty());
}

#[test]
fn hazard_is_a_remote_action_on_the_blinker_journal() {
    // test_hazard_is_a_remote_action_on_the_blinker_journal: a mapping saved
    // with hazard keeps every other button of the file.
    let mac = "00:11:22:33:44:55";
    let config = format!(
        r#"{{"devices":{{"{mac}":{{"profile":"generic","enabled":true,"mapping":{{"key:115":"hazard","key:116":"hazardFast","key:117":"accelCruise"}}}}}}}}"#
    );
    let address = crate::Address::parse(mac).unwrap();
    let parsed = Config::parse(&config).unwrap();
    let mapping = &parsed.devices[&address].mapping.0;
    assert_eq!(
        mapping.values().copied().collect::<Vec<_>>(),
        [Action::Hazard, Action::HazardFast, Action::AccelCruise]
    );
    let unknown = config.replace("hazardFast", "honk");
    assert!(Config::parse(&unknown).is_err()); // like validate_config: an action outside ACTIONS
    let dir = std::env::temp_dir().join(format!("bt-hazard-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let mut writer = CommandWriter::new(&dir);
    writer
        .send(Intent {
            address,
            action: Action::Hazard,
            at: Seconds(1.),
            hold: None,
            repeat: false,
        })
        .unwrap();
    let text = std::fs::read_to_string(dir.join("blinker.json")).unwrap();
    assert!(text.contains("\"hazard\""));
    let cruise = std::fs::read_to_string(dir.join("cruise.json")).unwrap_or_default();
    assert!(!cruise.contains("hazard"));
    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn bvm_is_a_remote_action_on_the_blinker_journal() {
    // card reads it from the 'blinker' journal (-> remote_bvm); a mapping
    // may use it like any other action.
    let mac = "00:11:22:33:44:55";
    let config = format!(
        r#"{{"devices":{{"{mac}":{{"profile":"generic","enabled":true,"mapping":{{"key:115":"bvmLeft","key:116":"bvmRight"}}}}}}}}"#
    );
    assert!(Config::parse(&config).is_ok());
    let dir = std::env::temp_dir().join(format!("bt-bvm-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let mut writer = CommandWriter::new(&dir);
    let address = crate::Address::parse(mac).unwrap();
    for action in [Action::BvmLeft, Action::BvmRight] {
        writer
            .send(Intent {
                address: address.clone(),
                action,
                at: Seconds(11.),
                hold: None,
                repeat: false,
            })
            .unwrap();
    }
    let text = std::fs::read_to_string(dir.join("blinker.json")).unwrap();
    assert!(text.contains("bvmLeft") && text.contains("bvmRight"));
    let cruise = std::fs::read_to_string(dir.join("cruise.json")).unwrap_or_default();
    assert!(!cruise.contains("bvm"));
    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn the_daemon_sends_a_held_bvm_toggle_in_reverse_but_no_other_long_press() {
    // daemon.py emit: `token in held and hold_blocked and action not in
    // LONG_ANY_GEAR` is the only long press that is dropped.
    let mac = "00:11:22:33:44:55";
    let config = format!(
        r#"{{"devices":{{"{mac}":{{"profile":"generic","enabled":true,"mapping":{{"key:115@long":"bvmRight","key:114@long":"carrotCruise"}}}}}}}}"#
    );
    let dir = std::env::temp_dir().join(format!("bt-bvm-gear-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let mut engine = Engine::new(&dir, Config::parse(&config).unwrap()).unwrap();
    // R with the car running: every hold is blocked.
    engine.update(VehicleSnapshot {
        device_alive: true,
        started: true,
        car_alive: true,
        car_valid: true,
        can_valid: true,
        controls_alive: true,
        ..VehicleSnapshot::default()
    });
    assert!(engine.gates().hold_blocked);
    let address = crate::Address::parse(mac).unwrap();
    engine
        .connect("remote", &address, &Default::default(), Seconds(0.9))
        .unwrap();
    let mut press = |code: u16, at: f64| {
        for (kind, code, value) in [(1, code, 1), (0, 0, 0)] {
            let event = Event {
                kind,
                code,
                value,
                at: Seconds(at),
            };
            engine.event("remote", event, Seconds(at)).unwrap();
        }
        engine
            .flush("remote", Seconds(at + 1.), Seconds(at + 1.))
            .unwrap();
    };
    press(114, 1.0);
    let journal = |name: &str| std::fs::read_to_string(dir.join(name)).unwrap_or_default();
    assert!(!journal("cruise.json").contains("carrotCruise"));
    press(115, 3.0);
    assert!(journal("blinker.json").contains("bvmRight"));
    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn a_key_learned_on_the_road_does_not_drive_the_car() {
    // Setup has no speed, gear or cruise condition, so the learn session itself has to keep the press away.
    let mac = "00:11:22:33:44:55";
    let config = format!(
        r#"{{"devices":{{"{mac}":{{"profile":"generic","enabled":true,"mapping":{{"key:115":"accelCruise"}}}}}}}}"#
    );
    let config = Config::parse(&config).unwrap();
    let dir = tempfile::tempdir().unwrap();
    let mut engine = Engine::new(dir.path(), config.clone()).unwrap();
    engine.update(VehicleSnapshot {
        device_alive: true,
        started: true,
        car_alive: true,
        car_valid: true,
        can_valid: true,
        controls_alive: true,
        enabled: true,
        gear_drive: true,
        v_ego: 30.,
        ..VehicleSnapshot::default()
    });
    assert!(!engine.gates().hold_blocked && !engine.gates().stationary);
    let address = crate::Address::parse(mac).unwrap();
    let inputs = indexmap::IndexMap::from([("remote".to_owned(), address.clone())]);
    // The daemon opens the input again when a session starts or ends, with the keys held at that moment.
    let session = |engine: &mut Engine, until: Option<f64>, held: &[u16], at: f64| {
        let learn = until.map(|until| {
            let text = format!(r#"{{"address": "{mac}", "until": {until}}}"#);
            openpilot_logmessaged::JsonValue::parse(&text).unwrap()
        });
        assert_eq!(
            engine
                .reload(config.clone(), learn, &inputs, Seconds(at))
                .open
                .len(),
            1
        );
        let held = held.iter().copied().collect();
        engine
            .connect("remote", &address, &held, Seconds(at))
            .unwrap();
    };
    let key = |engine: &mut Engine, down: i32, at: f64| {
        for (kind, code, value) in [(1, 115, down), (0, 0, 0)] {
            let at = Seconds(at);
            engine
                .event(
                    "remote",
                    Event {
                        kind,
                        code,
                        value,
                        at,
                    },
                    at,
                )
                .unwrap();
        }
        engine
            .flush("remote", Seconds(at + 0.36), Seconds(at + 0.36))
            .unwrap();
    };
    let commands = || {
        ["cruise.json", "attention.json", "lane.json", "blinker.json"]
            .map(|name| std::fs::read_to_string(dir.path().join(name)).unwrap())
            .concat()
            .matches("accelCruise")
            .count()
    };
    session(&mut engine, Some(121.), &[], 1.);
    key(&mut engine, 1, 2.);
    key(&mut engine, 0, 2.1);
    key(&mut engine, 1, 3.);
    engine.write_status(Seconds(3.4)).unwrap();
    let status = std::fs::read_to_string(dir.path().join("status.json")).unwrap();
    assert!(
        status.contains(r#""reason": "test""#) || status.contains(r#""reason":"test""#),
        "{status}"
    );
    assert_eq!(commands(), 0);
    session(&mut engine, None, &[115], 3.5); // the session ends with the key still down
    key(&mut engine, 0, 4.);
    assert_eq!(commands(), 0);
    key(&mut engine, 1, 5.); // a new press drives again: one command, and its answer to the driver monitor
    assert_eq!(commands(), 2);
}
