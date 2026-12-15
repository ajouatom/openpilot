use super::*;
use crate::{
    mode0::{Input, LocalDisplay, PositionMode},
    radar::{lanes::Boundary, object::MapObjectData},
};

fn filled(y: f64) -> Slot {
    Slot {
        distance: Some(Number::Float(16.)),
        lateral: Some(Number::Float(y)),
        detect: Some(Number::Integer(2)),
    }
}

fn model(at: u64) -> Model {
    Model {
        stamp: at,
        geometry: crate::radar::lanes::GeometryInput {
            lines: [-4., -1., 2., 5.]
                .map(|y| (vec![0., 40.], vec![y; 2]))
                .to_vec(),
            probs: vec![1.; 4],
            edges: Vec::new(),
        },
        path: (vec![0., 40.], vec![0.; 2]),
        path_std: Vec::new(),
        road_edge_stds: Vec::new(),
        first_lead: None,
        yaw: 0.,
        lane_change_direction: None,
        lane_change_active: false,
        lane_change_pending: false,
        leads: Vec::new(),
    }
}

#[test]
fn mode0_ff_road_lock_releases_at_the_boundary() {
    let mut correction = PositionCorrection::default();
    let mut map = MapState::new();
    for (i, y) in [4.5, 1.5, -1.5, -4.5].into_iter().enumerate() {
        let points = vec![(0., y), (40., y + 0.8)];
        map.lane_cache.geometry.insert(i, points.clone());
        map.lane_cache.lines.insert(
            i,
            Boundary {
                points,
                probability: 1.,
                consistent: 10,
            },
        );
    }
    map.selected[0] = Some(1);
    map.objects
        .insert(1, MapObjectData::new(1, 32, 20., 0.7, 4., 0., 1., 1.));
    let mut lateral = 0.;
    for i in 0..=24 {
        let now = 1_000_000_000 + i * 50_000_000;
        let y = if i < 20 {
            0.7
        } else {
            2.0 + (i - 20) as f64 * 0.12
        };
        map.local.insert(1, (20., y));
        map.objects.get_mut(&1).unwrap().seen = crate::mode0::seconds(now);
        let mut slots = [Slot::default(); 5];
        slots[0] = filled(-y);
        correction.draw(
            &map,
            Some(&model(now)),
            Some(now),
            now,
            CarState::default(),
            false,
            &mut slots,
        );
        lateral = slots[0].lateral.unwrap().value();
        if i == 0 {
            assert!((lateral + 0.3).abs() < 1e-9);
        } else if i == 19 {
            assert!(lateral.abs() < 0.02);
        }
    }
    assert!(lateral < -0.2);
}

#[test]
fn mode0_side_handoff_debounces_fresh_reports_and_bypasses_when_stopped() {
    let mut c = PositionCorrection::default();
    let d = |stamp| {
        Some(Detection {
            key: 1,
            born: 1.,
            x: 20.,
            raw: 1.,
            stamp,
            fresh: true,
        })
    };
    let mut slots = [Slot::default(); 5];
    slots[0] = filled(-1.);
    c.stabilize(
        [Some(1), None, None],
        [d(100), None, None],
        100,
        false,
        false,
        &mut slots,
    );
    for (at, radar, expected) in [(105, 105, 0), (110, 105, 0), (115, 115, 0), (125, 125, 1)] {
        slots = [Slot::default(); 5];
        slots[1] = filled(1.);
        c.stabilize(
            [None, Some(1), None],
            [None, d(radar), None],
            at,
            false,
            false,
            &mut slots,
        );
        assert!(active(slots[expected]));
        assert!(!active(slots[1 - expected]));
    }
    slots = [Slot::default(); 5];
    slots[0] = filled(-1.);
    c.stabilize(
        [Some(1), None, None],
        [d(130), None, None],
        130,
        true,
        false,
        &mut slots,
    );
    assert!(active(slots[0]) && c.slots.is_empty());
    slots = [Slot::default(); 5];
    slots[1] = filled(1.);
    c.stabilize(
        [None, Some(1), None],
        [None, d(135), None],
        135,
        false,
        false,
        &mut slots,
    );
    assert!(active(slots[1]) && !active(slots[0]));
}

#[test]
fn mode0_uses_panel_positions_and_preserves_bsd_filter_on_map_reset() {
    let mut mode = LocalDisplay::default();
    let start = 1_000_000_000;
    let mut car = CarState {
        blind: [true, true],
        can_valid: true,
        ..CarState::default()
    };
    let first = mode.draw(
        Input {
            now: start,
            car,
            tracks: None,
            motion: Default::default(),
        },
        PositionMode::Precise,
        Some(&model(start)),
        [1., 2.],
        Default::default(),
    );
    assert!(first[3].lateral.unwrap().value() < 2.8);
    assert!(first[4].lateral.unwrap().value() > 2.8);

    car.blind = [false, false];
    let after_reset = mode.draw(
        Input {
            now: start + 50_000_000,
            car,
            tracks: None,
            motion: Default::default(),
        },
        PositionMode::Precise,
        None,
        [1., 2.],
        Default::default(),
    );
    for side in [3, 4] {
        assert_eq!(after_reset[side].lateral, first[side].lateral);
        assert_eq!(after_reset[side].detect, first[side].detect);
    }
}

#[test]
fn ccnc_sources_reset_local_pose_when_reversing_in_either_position_mode() {
    let start = 1_000_000_000;
    for mode in [PositionMode::A, PositionMode::B] {
        let mut local = LocalDisplay::default();
        let mut car = CarState {
            speed: 5.,
            can_valid: true,
            ..CarState::default()
        };
        for tick in 0..3 {
            let now = start + tick * 50_000_000;
            car.reverse = tick == 1;
            let slots = local.draw(
                Input {
                    now,
                    car,
                    tracks: None,
                    motion: Default::default(),
                },
                mode,
                Some(&model(now)),
                [1.5; 2],
                Default::default(),
            );
            assert_eq!(local.map.now.is_none(), car.reverse);
            assert!(slots[..3].iter().all(|slot| !active(*slot)));
        }
    }
}

#[test]
fn mode0_remembered_side_keeps_its_drawing_until_a_measurement_or_new_birth() {
    let mut correction = PositionCorrection::default();
    let mut map = MapState::new();
    let key = 1;
    let mut now = 1_000_000_000;
    for (i, y) in [4.5, 1.5, -1.5, -5.5].into_iter().enumerate() {
        let points = vec![(0., y), (40., y + 0.8)];
        map.lane_cache.geometry.insert(i, points.clone());
        map.lane_cache.lines.insert(
            i,
            Boundary {
                points,
                probability: 1.,
                consistent: 10,
            },
        );
    }
    map.selected[2] = Some(key);
    map.local.insert(key, (20., -3.));
    map.objects
        .insert(key, MapObjectData::new(key, 39, 20., -3., 4., 0., 1., 1.));
    let draw = |correction: &mut PositionCorrection, map: &mut MapState, now| {
        map.objects.get_mut(&key).unwrap().seen = crate::mode0::seconds(now);
        let mut slots = [Slot::default(); 5];
        slots[2] = filled(3.);
        correction.draw(
            map,
            Some(&model(now)),
            Some(now),
            now,
            CarState::default(),
            true,
            &mut slots,
        );
        slots[2].lateral.unwrap().value()
    };

    let initial = draw(&mut correction, &mut map, now);
    assert!((initial - 3.4).abs() < 1e-9);
    map.remembered[2] = true;
    map.local.insert(key, (10., -3.));
    for _ in 0..12 {
        now += 50_000_000;
        assert_eq!(draw(&mut correction, &mut map, now), initial);
    }
    map.remembered[2] = false;
    now += 50_000_000;
    assert!((draw(&mut correction, &mut map, now) - 3.2).abs() < 1e-9);
    map.remembered[2] = true;
    map.objects.get_mut(&key).unwrap().born = crate::mode0::seconds(now);
    now += 50_000_000;
    assert_eq!(draw(&mut correction, &mut map, now), 3.);
}
