use super::*;
use car_state::GearShifter;
use openpilot_mapsd::stock_route::DisplayPath;

fn car_at(t: u64, distance: f32) -> capnp::message::Builder<capnp::message::HeapAllocator> {
    let mut message = capnp::message::Builder::new_default();
    let mut car = message.init_root::<car_state::Builder>();
    car.set_can_valid(true);
    car.set_gear_shifter(GearShifter::Drive);
    car.set_v_ego(10.);
    let mut route = car.reborrow().init_vehicle_navi_display_route();
    route.set_status(2);
    route.set_start_mono_time(SECOND);
    let mut hint = car.reborrow().init_vehicle_navi_approach();
    hint.set_first_mono_time(2 * SECOND);
    hint.set_last_mono_time(2 * SECOND + SECOND / 10);
    hint.set_selection_mono_time(40 * SECOND);
    hint.set_initial_distance(1000);
    hint.set_side(1);
    hint.set_distance(distance);
    let mut gps = car.init_vehicle_gps();
    gps.set_available(true);
    gps.set_valid(true);
    gps.set_sample_mono_time(t * SECOND);
    gps.set_latitude(35. + (100. - f64::from(distance)) / 111195.);
    gps.set_longitude(128.);
    gps.set_heading_valid(true);
    message
}

fn read(car: car_state::Reader<'_>, t: f64) -> Option<Observation> {
    let gps = car.get_vehicle_gps().unwrap();
    let pose = Position {
        latitude: gps.get_latitude(),
        longitude: gps.get_longitude(),
        bearing: 0.,
    };
    Observation::read(
        car,
        t,
        Motion { pose, speed: 10. },
        gps.get_sample_mono_time() as f64 / 1e9,
    )
}

fn observed(t: u64) -> Observation {
    let msg = car_at(t, 100. - (t - 65) as f32 * 10.);
    read(msg.get_root_as_reader().unwrap(), t as f64).unwrap()
}

fn geometry(shift: f64) -> DisplayPath {
    let junction = [128., 35. + (100. + shift) / 111195.];
    DisplayPath {
        points: vec![[128., 34.999], junction, [127.999, junction[1]]],
        turn: Some(junction),
    }
}

#[test]
fn requires_distinct_fixes_and_fresh_repeated_graph_match() {
    let mut matcher = Matcher::default();
    for (t, stamp, expected) in [
        (65., 65, false),
        (65.41, 65, false),
        (65.82, 65, false),
        (66., 66, false),
        (66.23, 66, true),
        (66.64, 66, true),
    ] {
        let sample = Some(observed(stamp));
        matcher
            .update(sample, t, |_, _| Ok(Some(geometry(0.))))
            .unwrap();
        assert_eq!(matcher.verified(sample, t).is_some(), expected, "{t}");
    }
    let next = Some(observed(67));
    matcher
        .update(next, 67.06, |_, _| Ok(Some(geometry(7.))))
        .unwrap();
    assert!(matcher.verified(next, 67.06).is_none());
    matcher.update(None, 67.08, |_, _| unreachable!()).unwrap();
    assert!(matcher.verified(next, 67.10).is_none());
}

#[test]
fn map_errors_withdraw_a_confirmed_approach() {
    for mode in 0..3 {
        let mut matcher = Matcher::default();
        for i in 0..4 {
            let t = 65. + i as f64 * 0.43;
            let sample = Some(observed(t as u64));
            matcher
                .update(sample, t, |_, _| Ok(Some(geometry(0.))))
                .unwrap();
        }
        let sample = Some(observed(66));
        assert!(matcher.verified(sample, 66.4).is_some());
        assert!(matcher.verified(sample, 66.83).is_none());
        let result = matcher.update(sample, 66.72, |_, _| match mode {
            0 => Err(Error::Format("bad tile")),
            1 => Ok(None),
            _ => Ok(Some(geometry(13.))),
        });
        assert_eq!(result.is_err(), mode == 0);
        assert!(matcher.verified(sample, 66.72).is_none());
        assert_eq!(
            matcher.waiting_reason(),
            if mode == 2 {
                "approach_distance"
            } else {
                "approach_unmatched"
            }
        );
        matcher.update(None, 66.73, |_, _| unreachable!()).unwrap();
        assert_eq!(matcher.waiting_reason(), "approach_pending");
    }
}

#[test]
fn age_intent_primary_guidance_and_vehicle_validity_are_mandatory() {
    for case in 0..20 {
        let mut msg = car_at(65, 100.);
        let mut car = msg.get_root::<car_state::Builder>().unwrap();
        assert!(read(car.reborrow_as_reader(), 65.).is_some());
        assert!(Candidate::read(car.reborrow_as_reader(), 65 * SECOND).is_none());
        match case {
            0 => car.set_can_valid(false),
            1 => car.set_can_timeout(true),
            2 => car.set_gear_shifter(GearShifter::Reverse),
            3 => car.set_brake_pressed(true),
            4 => car.set_gas_pressed(true),
            5 => car.set_right_blinker(true),
            6 => car.set_vehicle_navi_map_turn_side(1),
            7 => car.set_vehicle_navi_junction_type(1),
            8 => car
                .reborrow()
                .get_vehicle_navi_display_route()
                .set_status(3),
            9 => car
                .reborrow()
                .get_vehicle_navi_display_route()
                .set_turn_side(2),
            10 => car.reborrow().get_vehicle_navi_approach().set_side(0),
            11 => car
                .reborrow()
                .get_vehicle_navi_approach()
                .set_selection_mono_time(19 * SECOND),
            12 => car
                .reborrow()
                .get_vehicle_navi_approach()
                .set_last_mono_time(2 * SECOND),
            13 => car
                .reborrow()
                .get_vehicle_navi_approach()
                .set_distance(226.),
            14 => car
                .reborrow()
                .get_vehicle_navi_approach()
                .set_initial_distance(1998),
            15 => car.reborrow().get_vehicle_gps().unwrap().set_valid(false),
            16 => car
                .reborrow()
                .get_vehicle_gps()
                .unwrap()
                .set_heading_valid(false),
            17 => car
                .reborrow()
                .get_vehicle_gps()
                .unwrap()
                .set_sample_mono_time(62 * SECOND),
            18 => car
                .reborrow()
                .get_vehicle_navi_approach()
                .set_distance(f32::NAN),
            _ => car.set_standstill(true),
        }
        assert!(read(car.reborrow_as_reader(), 65.).is_none(), "case {case}");
    }
}

#[test]
fn a_new_route_is_checked_without_waiting_but_cannot_inherit_previous_fixes() {
    let mut matcher = Matcher::default();
    for t in [65., 65.5, 66.] {
        matcher
            .update(Some(observed(t as u64)), t, |_, _| Ok(Some(geometry(0.))))
            .unwrap();
    }
    assert!(matcher.verified(Some(observed(66)), 66.).is_some());
    let mut replacement = observed(66);
    replacement.candidate.turn.epoch += 1;
    replacement.candidate.turn.stamp += 1;
    let mut called = false;
    matcher
        .update(Some(replacement), 66.05, |_, _| {
            called = true;
            Ok(Some(geometry(0.)))
        })
        .unwrap();
    assert!(called);
    assert!(matcher.verified(Some(replacement), 66.05).is_none());
    assert!(matcher.verified(Some(observed(66)), 66.05).is_none());
    // A second lookup with the same GPS fix must still wait. A new
    // consistent fix may qualify the replacement on its own evidence.
    matcher
        .update(Some(replacement), 66.55, |_, _| Ok(Some(geometry(0.))))
        .unwrap();
    assert!(matcher.verified(Some(replacement), 66.55).is_none());
    let mut next = observed(67);
    next.candidate.turn = replacement.candidate.turn;
    matcher
        .update(Some(next), 67.05, |_, _| Ok(Some(geometry(0.))))
        .unwrap();
    assert!(matcher.verified(Some(next), 67.05).is_some());
    assert!(matcher.verified(Some(observed(67)), 67.05).is_none());
    matcher.update(None, 67.1, |_, _| panic!()).unwrap();
    assert!(matcher.verified(Some(next), 67.1).is_none());
}

#[test]
fn a_tile_retry_preserves_turn_identity_but_never_authorizes_a_map() {
    let mut matcher = Matcher::default();
    for t in [65., 65.5, 66.] {
        matcher
            .update(Some(observed(t as u64)), t, |_, _| Ok(Some(geometry(0.))))
            .unwrap();
    }
    let original = observed(66);
    assert!(matcher.verified(Some(original), 66.).is_some());
    let mut retry = openpilot_mapsd::policy::MapRetry::default();
    retry.fail(&Error::Remote("offline".into()), 66.);
    let (owner, request) = for_lookup(Some(original), retry.ready(66.1));
    assert_eq!(owner, Some(original.turn()));
    assert!(request.is_none());
    matcher
        .update(request, 66.1, |_, _| panic!("tile request during backoff"))
        .unwrap();
    assert!(matcher.verified(Some(original), 66.1).is_none());
    let mut changed = original;
    changed.candidate.turn.stamp += 1;
    assert_ne!(for_lookup(Some(changed), false).0, owner);
    assert!(for_lookup(None, false).0.is_none());
    assert!(for_lookup(Some(observed(68)), retry.ready(68.1))
        .1
        .is_some());
}
