use ccnc_map::{
    input::map_events::CarState,
    mode0::{Input, LocalDisplay, Model, Motion, PositionMode},
    radar::lanes::GeometryInput,
    rear::Slot,
};
use openpilot_cereal::log_capnp::event;

const TICK_NS: u64 = 50_000_000;

// Radar track ID, longitudinal/lateral position and absolute speed.
type Track = (u64, f64, f64, f64);
type Lead = (f64, f64, Option<f64>, f64);

fn draw(
    display: &mut LocalDisplay,
    tick: u64,
    car: CarState,
    tracks: &[Track],
    lead: Option<Lead>,
    model_age_ticks: u64,
) -> [Slot; 5] {
    let now = 50_000_000_000 + tick * TICK_NS;
    let mut message = capnp::message::Builder::new_default();
    let mut event = message.init_root::<event::Builder<'_>>();
    event.set_log_mono_time(now);
    event.set_valid(true);
    let mut points = event.init_live_tracks().init_points(tracks.len() as u32);
    for (i, &(id, x, y, speed)) in tracks.iter().enumerate() {
        let mut point = points.reborrow().get(i as u32);
        point.set_track_id(id);
        point.set_d_rel(x as f32);
        point.set_y_rel(y as f32);
        point.set_v_lead(speed as f32);
        point.set_v_rel((speed - car.speed) as f32);
        point.set_measured(true);
        point.set_track_state(2);
    }
    let bytes = capnp::serialize::write_message_to_words(&message);
    let model = Model {
        stamp: now - model_age_ticks * TICK_NS,
        geometry: GeometryInput {
            lines: [-5.1, -1.7, 1.7, 5.1]
                .map(|y| (vec![0., 80.], vec![y; 2]))
                .to_vec(),
            probs: vec![1.; 4],
            edges: Vec::new(),
        },
        path: (vec![0., 80.], vec![0.; 2]),
        path_std: Vec::new(),
        road_edge_stds: Vec::new(),
        first_lead: lead.map(|(x, y, _, _)| (x, y)),
        yaw: 0.,
        lane_change_direction: None,
        lane_change_active: false,
        lane_change_pending: false,
        leads: lead.into_iter().collect(),
    };
    display.draw(
        Input {
            now,
            car,
            tracks: Some(&bytes),
            motion: Motion::default(),
        },
        PositionMode::Precise,
        Some(&model),
        [1.7; 2],
        [Slot::default(); 5],
    )
}

fn distance(slot: Slot) -> Option<f64> {
    (slot.detect?.value() > 0.).then_some(slot.distance?.value())
}

#[test]
fn stationary_return_cannot_borrow_a_moving_leads_vehicle_evidence() {
    let mut display = LocalDisplay::default();
    let car = CarState {
        speed: 20.,
        can_valid: true,
        ..Default::default()
    };
    for tick in 0..=25 {
        let mut tracks = vec![(34, 28.5 - tick as f64, 0., 0.)];
        if tick > 0 {
            tracks.push((35, 30., 0., 20.));
        }
        let lead_x = if tick == 0 { 28.5 } else { 30. };
        let slots = draw(
            &mut display,
            tick,
            car,
            &tracks,
            Some((lead_x, 0., Some(20.), 1.)),
            0,
        );
        if tick >= 5 {
            assert!(
                (23. ..=25.).contains(&distance(slots[0]).unwrap()),
                "tick {tick}"
            );
        }
    }
}

#[test]
fn stopped_lead_remains_visible_at_close_range() {
    let mut display = LocalDisplay::default();
    let mut x = 11.;
    let mut previous_speed = 6.;
    for tick in 0..=30 {
        let speed = (6. - 0.3 * tick as f64).max(0.);
        x -= 0.025 * (speed + previous_speed);
        previous_speed = speed;
        let car = CarState {
            speed,
            accel: if speed > 0. { -6. } else { 0. },
            can_valid: true,
            standstill: speed == 0.,
            ..Default::default()
        };
        let lead = (tick < 25).then_some((x, 0., Some(0.), 1.));
        let slots = draw(&mut display, tick, car, &[(35, x, 0., 0.)], lead, 0);
        if tick >= 5 {
            let displayed = distance(slots[0]).unwrap();
            assert!(
                (displayed - x * 0.8).abs() < 0.5,
                "tick {tick}: {displayed}"
            );
        }
    }
}

#[test]
fn unconfirmed_returns_keep_the_five_meters_per_second_gate_at_road_speed() {
    for (model_speed, visible) in [(4.99, true), (5., true), (5.01, false)] {
        let mut display = LocalDisplay::default();
        let car = CarState {
            speed: 20.,
            can_valid: true,
            ..Default::default()
        };
        for tick in 0..=20 {
            let x = 32. - tick as f64;
            let slots = draw(
                &mut display,
                tick,
                car,
                &[(35, x, 0., 0.)],
                Some((x, 0., Some(model_speed), 1.)),
                0,
            );
            if tick >= 5 {
                assert_eq!(
                    distance(slots[0]).is_some(),
                    visible,
                    "speed {model_speed}, tick {tick}"
                );
            }
        }
    }
}

#[test]
fn new_stopped_lead_uses_real_tracks_and_plausible_model_speed_at_low_speed() {
    for (radar_track, model_speed, visible) in [
        (true, Some(5.01), true),
        (true, Some(5.8), true),
        (true, Some(6.01), false),
        (true, None, false),
        (false, Some(5.8), false),
    ] {
        let mut display = LocalDisplay::default();
        let car = CarState {
            speed: 3.,
            can_valid: true,
            ..Default::default()
        };
        for tick in 0..=20 {
            let x = 12. - 0.15 * tick as f64;
            let lead = model_speed.map(|speed| (x, 0., Some(speed), 1.));
            let tracks = radar_track.then_some((35, x, 0., 0.));
            let slots = draw(&mut display, tick, car, tracks.as_slice(), lead, 0);
            if tick >= 5 {
                let displayed = distance(slots[0]);
                assert_eq!(
                    displayed.is_some(),
                    visible,
                    "speed {model_speed:?}, tick {tick}"
                );
                if let Some(displayed) = displayed {
                    assert!(
                        (displayed - x * 0.8).abs() < 0.5,
                        "tick {tick}: {displayed}"
                    );
                }
            }
        }
    }
}

#[test]
fn stopped_lead_remains_visible_with_delayed_biased_model_speed() {
    const MODEL_DELAY: u64 = 4;
    const SPEED_CORRECTED: u64 = 8;
    let mut display = LocalDisplay::default();
    let car = CarState {
        speed: 3.,
        can_valid: true,
        ..Default::default()
    };
    for tick in 0_u64..=30 {
        let x = 12. - 0.15 * tick as f64;
        let model_tick = tick.saturating_sub(MODEL_DELAY);
        // Model distance is 1.2 m high and uses the ego position from its sample time.
        let model_x = 12. - 0.15 * model_tick as f64 + 1.2;
        // Include a two-sample speed spike after the track has gained vehicle evidence.
        let model_speed = match model_tick {
            0..SPEED_CORRECTED | 17..=18 => 5.8,
            _ => 4.7,
        };
        let slots = draw(
            &mut display,
            tick,
            car,
            &[(35, x, 0., 0.)],
            Some((model_x, 0.55, Some(model_speed), 1.)),
            tick - model_tick,
        );
        if tick >= 5 {
            let displayed = distance(slots[0]);
            assert!(
                displayed.is_some_and(|range| (range - x * 0.8).abs() < 0.5),
                "tick {tick}: {displayed:?}"
            );
        }
    }
}

#[test]
fn measured_adjacent_vehicle_can_cut_in_ahead_of_the_model_lead() {
    let mut display = LocalDisplay::default();
    let car = CarState {
        speed: 12.,
        can_valid: true,
        ..Default::default()
    };
    for tick in 0_u64..=35 {
        let y = (3.4 - 0.2 * tick.saturating_sub(10) as f64).max(0.);
        let tracks = [(35, 30., 0., 12.), (36, 9., y, 12.)];
        let slots = draw(
            &mut display,
            tick,
            car,
            &tracks,
            Some((30., 0., Some(12.), 1.)),
            0,
        );
        if tick == 10 {
            assert!((23. ..=25.).contains(&distance(slots[0]).unwrap()));
            assert!((6. ..=8.).contains(&distance(slots[1]).unwrap()));
        }
        if tick >= 30 {
            assert!((6. ..=8.).contains(&distance(slots[0]).unwrap()));
            assert!(distance(slots[1]).is_none());
        }
    }
}
