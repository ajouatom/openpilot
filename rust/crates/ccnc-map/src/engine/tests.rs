use super::*;

const STEP: f64 = 0.05;

fn radar(id: u64, x: f32, y: f32, speed: f32) -> RawPoint {
    RawPoint {
        track_id: id,
        d_rel: x,
        y_rel: -y,
        v_rel: speed,
        a_rel: 0.,
        yv_rel: 0.,
        measured: true,
        v_lead: 0.,
        a_lead: 0.,
        j_lead: 0.,
        source: 0,
        track_state: 2,
        motion_state: 2,
    }
}

fn ps(pts: &[(f64, f64)]) -> Vec<PathSample> {
    pts.iter().copied().map(PathSample::from).collect()
}

fn input(tick: u32, radar: &[RawPoint]) -> EngineInput<'_> {
    EngineInput {
        time: f64::from(tick) * STEP,
        speed: 0.,
        yaw: None,
        road: None,
        radar,
        lead: None,
        vision: &[],
        blind: [false; 2],
        blinkers: [false; 2],
        steering_pressed: false,
    }
}

fn confirm<'a>(engine: &'a mut MapEngine, points: &[RawPoint]) -> EngineOutput<'a> {
    for tick in 0..7 {
        engine.step(input(tick, points));
    }
    engine.step(input(7, points))
}

#[test]
fn curved_position_keeps_car_ahead_with_low_confidence_straight_boundaries() {
    use crate::input::model_v2::Line;

    let mut engine = MapEngine::default();
    let sample = ps(&[
        (0., 0.),
        (5., 0.5),
        (10., 2.),
        (15., 4.5),
        (20., 8.),
        (30., 18.),
    ]);
    let model = Model {
        lane_lines: [-5.25, -1.75, 1.75, 5.25]
            .map(|y| Line {
                x: vec![0., 30.],
                y: vec![y, y],
            })
            .into(),
        lane_line_probs: vec![0.1; 4],
        road_edges: Vec::new(),
    };
    for tick in 0..8 {
        let point = [radar(40, 15., 4.5, 0.)];
        let mut entry = input(tick, &point);
        entry.road = Some(RoadObservation {
            time: entry.time,
            path: &sample,
            lines: Some(&model),
            road_edge_stds: [f32::INFINITY; 2],
            changing_lanes: false,
            meta: ModelMeta::default(),
        });
        let out = engine.step(entry);
        if tick >= 3 {
            let ff = out.slots[0].unwrap();
            assert!((15.7..16.).contains(&ff.s) && ff.d.abs() < 0.05);
            assert!(out.slots[1..].iter().all(Option::is_none));
        }
    }
}

#[test]
fn trusted_lane_pair_corrects_width_and_small_centre_offset() {
    use crate::input::model_v2::Line;
    let model = Model {
        lane_lines: [-5.5, -1.5, 2.3, 6.1]
            .map(|y| Line {
                x: vec![0., 30.],
                y: vec![y, y],
            })
            .into(),
        lane_line_probs: vec![0.99; 4],
        road_edges: Vec::new(),
    };
    let frame = RoadFrame::new(
        &[(0., 0.), (30., 0.)],
        Some(&model),
        PoseAt::default(),
        PoseAt::default(),
        std::iter::empty(),
        false,
    );
    assert!((frame.lane_u(12., 4.2) - 1.).abs() < 1e-6);
}

#[test]
fn stopping_path_extrapolates_from_its_last_forward_segment() {
    let frame = RoadFrame::new(
        &[(0., 0.), (6., 0.), (12., 0.), (11.5, 0.), (11., 0.)],
        None,
        PoseAt::default(),
        PoseAt::default(),
        std::iter::empty(),
        false,
    );
    assert_eq!(frame.project(35., 1.), (35., 1.));
    assert_eq!(frame.cartesian(35., 1.), (35., 1.));
}

#[test]
fn refreshed_road_preserves_ego_compensated_cartesian_position() {
    let past = PoseAt::default();
    let ego = PoseAt {
        x: 0.4,
        y: 0.08,
        heading: 0.015,
        ..past
    };
    let old = RoadFrame::new(&[], None, past, past, std::iter::empty(), false);
    let new = RoadFrame::new(
        &[(0., 0.), (5., 0.), (10., 4.)],
        None,
        ego,
        ego,
        std::iter::empty(),
        false,
    );
    let mut tracker = Tracker::default();
    tracker.radar(
        0.,
        0.,
        &old,
        &BarrierMap::default(),
        past,
        None,
        past,
        true,
        &[radar(40, 23., -2., 0.)],
        &[],
        |_, _, _| false,
    );
    tracker.predict(0.05, 0.05, 0., 0., &old, &new, past, ego);
    let object = &tracker.objects[0];
    let (x, y) = object.cartesian(&new);
    let (ex, ey) = ego.to_ego(23., 2.);
    assert!((x - ex).hypot(y + ey) < 1e-9);
    assert!((object.d + 2.).abs() <= 0.40);
    assert!(new.beyond_forecast(object.s));
    assert!(new.max_abs_tangent_rad() <= road_frame::MAX_TANGENT_RAD + 1e-6);
    assert!(new.cartesian(object.s + 30., 0.).0 > 15.);
}

#[test]
fn corner_rejects_same_lane_far_car_and_preserves_a_real_side_car() {
    let path = ps(&[(0., 0.), (15., 1.131), (35., 1.131)]);
    let curve_y = (1. - (1. - (0.01_f64 * 28.).powi(2)).sqrt()) / 0.01;
    let model = Model {
        lane_lines: [-5., -2., 2.8]
            .map(|y| crate::input::model_v2::Line {
                x: vec![0., 50.],
                y: vec![y; 2],
            })
            .into(),
        lane_line_probs: vec![0., 0., 0.62],
        road_edges: Vec::new(),
    };
    for (yaw, offset, lines, expected_side) in [
        (-0.12, 0., None, None),
        (-0.12, 2.3, None, Some(41)),
        (0., 0., None, Some(41)),
        (-0.12, 0., Some(&model), Some(41)),
    ] {
        let mut engine = MapEngine::default();
        let points = [
            radar(40, 15., 1.131, 0.),
            radar(41, 28., (curve_y + offset) as f32, 0.),
        ];
        for tick in 0..24 {
            let mut entry = input(tick, &points);
            entry.yaw = Some(yaw);
            entry.speed = 12.;
            entry.road = Some(RoadObservation {
                time: entry.time,
                path: &path,
                lines,
                road_edge_stds: [f32::INFINITY; 2],
                changing_lanes: false,
                meta: ModelMeta::default(),
            });
            let out = engine.step(entry);
            if tick >= 8 {
                let far = out
                    .objects
                    .iter()
                    .find(|o| o.evidence.last_track_id == Some(41))
                    .unwrap();
                assert!(far.lane_u > 0.59);
                assert_eq!(out.slots[0].unwrap().last_track_id, Some(40));
                assert_eq!(
                    out.slots[2].and_then(|slot| slot.last_track_id),
                    expected_side
                );
            }
        }
    }
}

#[test]
fn left_curve_draws_the_lead_relative_to_the_road() {
    let mut engine = MapEngine::default();
    let path_raw = [(0., 0.), (10., -0.4), (20., -1.6), (30., -3.5), (40., -6.2)];
    let path = ps(&path_raw);
    let points = [radar(42, 26.55, -3.75, 0.)];
    let mut model = Model {
        lane_lines: [-5.05, -1.55, 1.95, 5.45]
            .map(|offset| crate::input::model_v2::Line {
                x: path_raw.iter().map(|(x, _)| *x as f32).collect(),
                y: path_raw.iter().map(|(_, y)| (y + offset) as f32).collect(),
            })
            .into(),
        lane_line_probs: vec![0.; 4],
        road_edges: Vec::new(),
    };
    for tick in 0..8 {
        model
            .lane_line_probs
            .fill(if tick % 2 == 0 { 0.96 } else { 0.1 });
        let mut entry = input(tick, &points);
        entry.road = Some(RoadObservation {
            time: entry.time,
            path: &path,
            lines: Some(&model),
            road_edge_stds: [f32::INFINITY; 2],
            changing_lanes: false,
            meta: ModelMeta::default(),
        });
        let out = engine.step(entry);
        if tick >= 3 {
            let ff = out.slots[0].unwrap();
            assert_eq!(ff.last_track_id, Some(42));
            assert!((ff.y + 3.75).abs() < 1e-6);
            assert!((ff.display_d + 1.).abs() < 0.15);
            assert!(out.slots[1].is_none());
        }
    }
}

#[test]
fn brief_forecast_jump_keeps_the_measured_side_vehicle() {
    let mut engine = MapEngine::default();
    let points = [radar(49, 30., -3.5, 0.)];
    let good = ps(&[(0., 0.), (50., 0.)]);
    let jump = ps(&[(0., 0.), (12., 3.), (24., 8.), (50., 18.)]);
    let mut incumbent = None;
    for tick in 0..11 {
        let mut entry = input(tick, &points);
        entry.road = Some(RoadObservation {
            time: entry.time,
            path: if (8..10).contains(&tick) {
                &jump
            } else {
                &good
            },
            lines: None,
            road_edge_stds: [f32::INFINITY; 2],
            changing_lanes: false,
            meta: ModelMeta::default(),
        });
        let out = engine.step(entry);
        if tick >= 7 {
            let lf = out.slots[1].unwrap();
            assert_eq!(lf.last_track_id, Some(49));
            assert_eq!(lf.obj_id, *incumbent.get_or_insert(lf.obj_id));
            assert!((lf.display_d + 3.5).abs() < 0.05);
        }
    }
}

#[test]
fn one_tick_range_spike_and_radar_id_change_keep_the_same_object() {
    let mut engine = MapEngine::default();
    let start = confirm(&mut engine, &[radar(40, 11.4, 0., 0.)]).slots[0].unwrap();
    let spike = engine.step(input(8, &[radar(40, 13.25, 0., 0.)])).slots[0].unwrap();
    let after = engine.step(input(9, &[radar(52, 10.8, 0., 0.)])).slots[0].unwrap();
    assert_eq!([spike.obj_id, after.obj_id], [start.obj_id; 2]);
    assert_eq!(after.last_track_id, Some(52));
    assert!((spike.s - start.s).abs().max((after.s - spike.s).abs()) <= 0.6);
}

#[test]
fn two_observed_vehicles_get_distinct_slots_over_an_unverified_coast() {
    for (side, sign) in [(0, -1.), (1, 1.)] {
        let mut engine = MapEngine::default();
        let mut out = EngineOutput::default();
        for tick in 0..13 {
            let x = 2.4 - 0.35 * tick as f32;
            let points = if tick < 6 {
                vec![radar(50, x, 3.5 * sign, -7.)]
            } else {
                vec![
                    radar(40, 5.5, 3.5 * sign, 0.),
                    radar(41, 20., 3.5 * sign, 0.),
                ]
            };
            let mut entry = input(tick, &points);
            entry.speed = 7.;
            out = engine.step(entry);
        }
        // Stage 3 pure selector: s = 0 m single boundary (no +6 m alongside split).
        // Nearest forward vehicle (40 at 5.5 m) occupies LF/RF; rear remains empty until s <= 0 m.
        assert_eq!(out.slots[side + 1].unwrap().last_track_id, Some(40));
        assert!((out.slots[side + 1].unwrap().s - 5.5).abs() < 0.05);
        assert!(out.slots[side + 3].is_none());
    }
}

#[test]
fn moving_side_vehicles_need_doppler_consistent_travel() {
    let mut engine = MapEngine::default();
    for tick in 0..35 {
        // The right echo stays at the same distance despite high closing/opening evidence.
        let points = [radar(41, 21., 3.5, 13.), radar(42, 24., -3.5, 0.)];
        let mut entry = input(tick, &points);
        entry.speed = 13.;
        let out = engine.step(entry);
        assert!(out.slots[2].is_none());
        if tick >= 6 {
            assert_eq!(out.slots[1].unwrap().last_track_id, Some(42));
        }
    }
}

#[test]
fn established_vehicle_can_stop_but_a_stationary_oblique_echo_cannot_promote() {
    let mut engine = MapEngine::default();
    let mut x = 24.;
    for tick in 0_u32..37 {
        let relative = -0.6 * tick.saturating_sub(13).min(17) as f32;
        x += relative * STEP as f32;
        let fixed_x = 24. - tick as f32 * 10. * STEP as f32;
        let radial = |x: f32, v: f32| v * x / x.hypot(3.5);
        let points = [
            radar(41, fixed_x, 3.5, radial(fixed_x, -10.)),
            radar(42, x, -3.5, radial(x, relative)),
        ];
        let mut entry = input(tick, &points);
        entry.speed = 10.;
        let out = engine.step(entry);
        assert!(out.slots[2].is_none());
        if tick >= 32 {
            assert_eq!(out.slots[1].unwrap().last_track_id, Some(42));
        }
    }
}

#[test]
fn observed_pass_holds_rear_when_a_front_echo_is_at_the_lane_edge() {
    let mut engine = MapEngine::default();
    for tick in 0..120 {
        let x = 13. - 6. * STEP as f32 * tick as f32;
        let mut points = vec![];
        if x > 1. {
            points.push(radar(40, x, 3.5, -6.));
        }
        if tick >= 49 {
            points.extend([radar(41, 5.8, 3.5, 0.), radar(42, 25., 5.1, 0.)]);
        }
        let mut entry = input(tick, &points);
        entry.speed = 10.;
        let out = engine.step(entry);
        if (56..=71).contains(&tick) {
            let rear = out.slots[4].unwrap();
            assert!((-20. ..0.).contains(&rear.s));
            assert_eq!(rear.last_track_id, Some(40));
        } else if tick == 116 {
            // Virtual rear (40) without BSD exits at -20.0 m; forward car 41 at 5.8 m stays in RF.
            assert_eq!(out.slots[2].unwrap().last_track_id, Some(41));
            assert!(out.slots[4].is_none());
        }
    }
}

#[test]
fn close_lead_stays_in_ff_through_path_transition_then_moves_to_side() {
    let mut engine = MapEngine::default();
    for tick in 0_u32..26 {
        let y = tick.saturating_sub(9).min(6) as f32 * 0.45;
        let points = [radar(40, 10., y, 0.)];
        let mut entry = input(tick, &points);
        entry.speed = 10.;
        let straight = ps(&[(0., 0.), (40., 0.)]);
        entry.road = Some(RoadObservation {
            time: entry.time,
            path: &straight,
            lines: None,
            road_edge_stds: [f32::INFINITY; 2],
            changing_lanes: (10..16).contains(&tick),
            meta: ModelMeta::default(),
        });
        let out = engine.step(entry);
        if (3..21).contains(&tick) {
            assert_eq!(out.slots[0].unwrap().last_track_id, Some(40));
        }
        if tick >= 23 {
            assert!(out.slots[0].is_none());
            assert_eq!(out.slots[2].unwrap().last_track_id, Some(40));
        }
    }
}

#[test]
fn front_to_rear_passes_through_zero_with_one_id_and_no_teleport() {
    let mut engine = MapEngine::default();
    let mut previous: Option<EngineSlot> = None;
    let (mut front, mut rear) = (false, false);
    for tick in 0..20 {
        let x = 2.8 - tick as f32 * 0.25;
        let points: Vec<_> = (x > 0.1)
            .then(|| radar(40, x, 3.5, -5.))
            .into_iter()
            .collect();
        let mut frame = input(tick, &points);
        frame.speed = 5.;
        frame.blind = [false, true];
        let out = engine.step(frame);
        let real_rear = out.slots[4].filter(|s| s.obj_id > 0);
        front |= out.slots[2].is_some();
        rear |= real_rear.is_some();
        if let Some(s) = out.slots[2].or(real_rear) {
            if let Some(before) = previous {
                assert_eq!(s.obj_id, before.obj_id);
                assert!((s.s - before.s).abs() < 0.6);
            }
            previous = Some(s);
        }
    }
    assert!(front && rear);
}

#[test]
fn fast_pass_crosses_the_origin_before_the_next_car_appears() {
    for (rear, y) in [(3, -3.5), (4, 3.5)] {
        let mut engine = MapEngine::default();
        let front = rear - 2;
        let mut last_front = None;
        let mut crossing = None;
        let mut last_rear = 0.;
        for tick in 0..150 {
            let x = 12. - tick as f32 * 0.175;
            let mut points = vec![radar(41, 20., y, 0.)];
            if x >= 1.2 {
                points.push(radar(40, x, y, -3.5));
            }
            let mut frame = input(tick, &points);
            frame.speed = 12.;
            let out = engine.step(frame);
            if let Some(first) = crossing {
                assert_eq!(out.slots[front].unwrap().last_track_id, Some(41));
                if let Some(slot) = out.slots[rear] {
                    assert_eq!(slot.last_track_id, Some(40));
                    assert!((slot.x - last_rear).abs() <= 0.25);
                    assert!(slot.x <= last_rear);
                    last_rear = slot.x;
                } else {
                    assert!(tick > first + 65);
                }
            } else if let Some(slot) = out.slots[rear] {
                let previous: EngineSlot = last_front.unwrap();
                assert!(previous.x <= 0.25);
                assert!(slot.s <= 0.);
                assert_eq!(slot.x, 0.);
                assert_eq!(slot.obj_id, previous.obj_id);
                assert!(out.slots[front].is_none());
                crossing = Some(tick);
            } else if x <= 6. {
                let slot = out.slots[front].unwrap();
                assert_eq!(slot.last_track_id, Some(40));
                last_front = Some(slot);
            }
        }
        assert!(crossing.is_some() && last_rear < -11.5 && last_rear >= -20.);
    }
}

#[test]
fn a_drawn_side_car_the_radar_lost_before_zero_moves_on_to_the_rear_slot() {
    // 497-4 13 s: the radar last measured the RF car 1.7 m ahead at -3.2 m/s, 0.55 s before it reached 0 m.
    for (rear, y) in [(3, -3.5), (4, 3.5)] {
        let front = rear - 2;
        let mut engine = MapEngine::default();
        let mut vid = None;
        let mut last_x = None;
        let mut rear_ticks = 0;
        for tick in 0..130 {
            let x = 12. - tick as f32 * 0.16;
            let points: Vec<_> = (x >= 1.75).then(|| radar(40, x, y, -3.2)).into_iter().collect();
            let mut frame = input(tick, &points);
            frame.speed = 13.5;
            let out = engine.step(frame);
            let shown = out.slots[front].or(out.slots[rear]);
            if x <= 6. && x > -5. {
                let slot = shown.unwrap();
                assert_eq!(slot.obj_id, *vid.get_or_insert(slot.obj_id));
                if let Some(last) = last_x {
                    assert!((-0.25..=0.).contains(&(slot.x - last)));
                }
                last_x = Some(slot.x);
            }
            rear_ticks += usize::from(out.slots[rear].is_some_and(|s| Some(s.obj_id) == vid));
        }
        assert!(rear_ticks >= 30);
    }
}

#[test]
fn adjacent_pass_keeps_its_settled_lateral_anchor_through_rear_coasting() {
    for (rear, center) in [(3, -3.5_f32), (4, 3.5)] {
        let front = rear - 2;
        let mut engine = MapEngine::default();
        let mut seen_front = None;
        let mut rear_ticks = 0;
        let mut last_x = 0.;
        for tick in 0..125 {
            let x = 12. - tick as f32 * 0.175;
            let y = if x >= 4.7 {
                center
            } else {
                2.1 * center.signum()
            };
            let point = [radar(40, x, y, -3.5)];
            let mut frame = input(tick, if x >= 1.2 { &point } else { &[] });
            frame.speed = 12.;
            let out = engine.step(frame);
            if let Some(slot) = out.slots[front] {
                assert_eq!(slot.display_d, f64::from(center));
                seen_front = Some(slot.obj_id);
            }
            if let Some(slot) = out.slots[rear] {
                assert_eq!(Some(slot.obj_id), seen_front);
                assert_eq!(slot.display_d, f64::from(center));
                assert!((slot.y - f64::from(center)).abs() > 0.5);
                assert!(!slot.radar_seen && slot.x <= last_x);
                last_x = slot.x;
                rear_ticks += 1;
            }
        }
        assert!(rear_ticks > 45 && last_x < -8.);
    }
}

#[test]
fn alongside_pair_stays_in_front_until_zero_metre_boundary() {
    // Stage 3: +6 m artificial alongside split removed; nearest car at 5.5..6.5 m stays in LF.
    let mut engine = MapEngine::default();
    for tick in 0..40 {
        let x = 6.5 - tick as f32 * 0.025;
        let points = [radar(40, x, -3.5, -0.5), radar(41, 20., -3.5, 0.)];
        let mut frame = input(tick, &points);
        frame.speed = 12.;
        let out = engine.step(frame);
        if tick >= 10 && x <= 6. {
            assert_eq!(out.slots[1].unwrap().last_track_id, Some(40));
            assert!(out.slots[3].is_none());
        }
    }
}

#[test]
fn rear_pass_converges_to_bsd_and_drifts_away_when_it_clears() {
    let mut engine = MapEngine::default();
    let mut last_x = 0.;
    let mut vid = None;
    for tick in 0..170 {
        let x = 12. - tick as f32 * 0.175;
        let points = [radar(40, x, 3.5, -3.5)];
        let mut frame = input(tick, if x >= 1.2 { &points } else { &[] });
        frame.speed = 12.;
        frame.blind[1] = (82..155).contains(&tick);
        let out = engine.step(frame);
        if (70..=169).contains(&tick) {
            let rear = out.slots[4].unwrap();
            assert_eq!(rear.obj_id, *vid.get_or_insert(rear.obj_id));
            assert!((-0.31..=0.).contains(&(rear.x - last_x)));
            if tick == 154 {
                assert_eq!(rear.x, -10.);
            }
            if tick == 169 {
                assert_eq!(rear.x, -12.5);
            }
            last_x = rear.x;
        }
    }
    let mut frame = input(170, &[]);
    frame.speed = 12.;
    assert!(engine.step(frame).slots[4].is_none());
}

#[test]
fn confirmed_rear_coast_survives_ego_speed_crossing_the_low_speed_threshold() {
    let mut engine = MapEngine::default();
    confirm(&mut engine, &[radar(40, 4., 3.5, 0.)]);
    let mut rear = engine.displayed[2].unwrap();
    rear.s = -5.;
    let previous = [None, None, None, None, Some(rear)];
    let frame = engine.previous.as_ref().unwrap();
    let object = &mut engine.tracker.objects[0];
    object.s = -5.2;
    object.v_s = -4.3;
    object.moved = false; // Confirmed by the low-speed motion evidence.
    object.in_rear_zone = true;
    object.effective_lane = 1;

    let slots = selector::select(frame, &engine.tracker.objects, previous, None, false);
    assert_eq!(slots[4].unwrap().obj_id, rear.obj_id);
    engine.tracker.objects[0].s = -10.5; // Still inside REAR_NO_BSD_EXIT_LIMIT (-20.0 m).
    let mid = selector::select(frame, &engine.tracker.objects, slots, None, false);
    assert_eq!(mid[4].unwrap().obj_id, rear.obj_id);
    engine.tracker.objects[0].s = -20.5; // Past REAR_NO_BSD_EXIT_LIMIT (-20.0 m).
    let expired = selector::select(frame, &engine.tracker.objects, mid, None, false);
    assert!(expired[4].is_none());
}

#[test]
fn bsd_overtake_draws_one_real_vid_from_rear_through_origin_to_front() {
    let mut engine = MapEngine::default();
    let mut samples = Vec::new();
    for tick in 0_u32..26 {
        let x = 3.5 + tick.saturating_sub(4) as f32 * 0.1;
        let points = [radar(40, x, 3.5, 2.)];
        let mut entry = input(tick, if tick >= 4 { &points } else { &[] });
        entry.speed = 8.;
        entry.blind = [false, true];
        let out = engine.step(entry);
        assert!(out.blind[1]);
        let real_rear = out.slots[4].filter(|s| s.obj_id > 0);
        assert!(out.slots[2].is_none() || real_rear.is_none());
        if let Some(slot) = out.slots[2].or(real_rear) {
            let object = out
                .objects
                .iter()
                .find(|o| o.obj_id == slot.obj_id)
                .unwrap();
            assert_eq!(slot.last_track_id, Some(40));
            assert!(object.s >= 3.4 && (slot.s - object.s).abs() < 1e-9);
            samples.push((slot.obj_id, slot.x));
        }
    }
    assert_eq!(samples.first().unwrap().1, -10.);
    assert!(samples.iter().any(|s| s.1 == 0.));
    assert!(samples.last().unwrap().1 > 5.);
    assert!(samples
        .windows(2)
        .all(|pair| pair[0].0 == pair[1].0 && pair[0].1 <= pair[1].1));
}

#[test]
fn prior_front_vehicle_does_not_consume_bsd_warning_on_return() {
    let mut engine = MapEngine::default();
    confirm(&mut engine, &[radar(40, 4., 3.5, 0.)]);
    let old = engine.displayed[2].unwrap();
    let mut display = rear_display::SideDisplay::default();
    let front = [None, None, Some(old), None, None];
    let mut shown = front;
    display.update(1., 1, true, front, &mut shown);
    let rear = [
        None,
        None,
        None,
        None,
        Some(EngineSlot {
            s: -0.8,
            x: -0.8,
            ..old
        }),
    ];
    shown = rear;
    display.update(1.1, 1, true, front, &mut shown);
    display.update(1.2, 1, true, rear, &mut [None; 5]);
    let mut returned = [None, None, Some(EngineSlot { v_s: 2., ..old }), None, None];
    display.update(1.3, 1, true, [None; 5], &mut returned);
    assert_eq!(returned[2].unwrap().x, old.x);
    assert!(returned[4].is_none_or(|s| s.obj_id == 0));
}

#[test]
fn remaining_measured_rear_vid_joins_front_at_exact_origin() {
    let mut engine = MapEngine::default();
    confirm(&mut engine, &[radar(40, 4., 3.5, 0.)]);
    let old = engine.displayed[2].unwrap();
    let rear = [
        None,
        None,
        None,
        None,
        Some(EngineSlot {
            s: -0.2,
            x: -0.2,
            ..old
        }),
    ];
    let selected = [
        None,
        None,
        Some(EngineSlot {
            s: 0.8,
            x: 0.8,
            v_s: 5.,
            ..old
        }),
        None,
        None,
    ];
    let mut display = rear_display::SideDisplay::default();
    for (now, previous, expect_front) in [
        (1., rear, None),
        (1.05, selected, Some(0.)),
        (1.30, selected, Some(0.8)),
    ] {
        let mut slots = selected;
        display.update(now, 1, false, previous, &mut slots);
        assert_eq!(slots[2].map(|slot| slot.x), expect_front);
        assert_eq!(slots[2].or(slots[4]).unwrap().obj_id, old.obj_id);
    }
}

#[test]
fn distant_new_vehicle_without_bsd_appears_directly_in_front() {
    let mut engine = MapEngine::default();
    for tick in 0..8 {
        let points = [radar(40, 15. + tick as f32 * 0.1, 3.5, 2.)];
        let mut entry = input(tick, &points);
        entry.speed = 8.;
        let out = engine.step(entry);
        assert!(out.slots[4].is_none());
        if tick >= 6 {
            assert!(out.slots[2].unwrap().x >= 15.);
        }
    }
}

#[test]
fn visible_object_decays_faster_than_blind_or_occluded_object() {
    let mut engine = MapEngine::default();
    let near = radar(40, 4., 3.5, 0.);
    let hidden = radar(42, 17., 0., 0.);
    let visible = radar(43, 20., -3.5, 0.);
    confirm(&mut engine, &[near, radar(41, 9., 0., 0.), hidden, visible]);
    let blocker = [radar(41, 9., 0., 0.)];
    for tick in 8..85 {
        let mut entry = input(tick, &blocker);
        entry.speed = 10.;
        let out = engine.step(entry);
        let has = |id| {
            out.objects
                .iter()
                .any(|o| o.evidence.last_track_id == Some(id))
        };
        if tick == 14 {
            assert!(has(40) && has(42) && !has(43));
        }
        if tick == 84 {
            assert!(!has(40) && !has(42));
        }
    }
}

#[test]
fn bsd_only_supports_an_existing_object_and_switch_off_reduces_probability() {
    let mut engine = MapEngine::default();
    let mut empty = input(0, &[]);
    empty.blind = [true; 2];
    assert!(engine.step(empty).objects.is_empty());
    let mut engine = MapEngine::default();
    let mut bsd = MapEngine::default();
    for tick in 0..25 {
        let x = 3. - 0.25 * tick as f32;
        let points: Vec<_> = (x > 0.1)
            .then(|| radar(40, x, 3.5, -5.))
            .into_iter()
            .collect();
        let mut entry = input(tick, &points);
        entry.speed = 5.;
        let no_bsd = engine.step(entry);
        let mut entry = input(tick, &points);
        entry.speed = 5.;
        entry.blind = [false, (..24).contains(&tick)];
        let with_bsd = bsd.step(entry);
        if tick == 23 {
            let real = with_bsd.slots[4].unwrap();
            assert_eq!(real.last_track_id, Some(40));
            assert!(real.existence_p > no_bsd.objects[0].existence_p());
            assert!(real.s < -1.);
        }
        if tick == 24 {
            assert!(with_bsd.objects[0].existence_log_odds < 4. - 12. * 0.30 * STEP);
        }
    }
}

#[test]
fn side_front_never_exceeds_fifty_metres() {
    let mut engine = MapEngine::default();
    let out = confirm(
        &mut engine,
        &[radar(40, 50.1, -3.5, 0.), radar(41, 49.9, 3.5, 0.)],
    );
    assert!(out.slots[1].is_none());
    assert!(out.slots[2].unwrap().s <= 50.);
}

#[test]
fn a_matched_lead_supplies_ff_evidence_but_cannot_create_a_ghost() {
    let mut engine = MapEngine::default();
    let existing = [radar(40, 10., 2.1, 0.)];
    for tick in 0..8 {
        let mut entry = input(tick, &existing);
        entry.lead = Some((
            entry.time,
            DisplayLead {
                motion: (10., -2.1, 0.),
                measured_track: Some(40),
                model_prob: 0.95,
            },
        ));
        let out = engine.step(entry);
        if tick >= 3 {
            assert_eq!(out.slots[0].unwrap().last_track_id, Some(40));
            assert!(out.slots[2].is_none());
        }
    }
    let mut entry = input(0, &[]);
    entry.lead = Some((
        0.,
        DisplayLead {
            motion: (10., 0., 0.),
            measured_track: Some(40),
            model_prob: 0.98,
        },
    ));
    assert!(MapEngine::default().step(entry).objects.is_empty());
}

#[test]
fn current_radar_agreement_outweighs_a_closer_road_frame_candidate() {
    let mut engine = MapEngine::default();
    let points = [radar(40, 7., 0., 0.), radar(41, 12., 3.5, 0.)];
    assert_eq!(
        confirm(&mut engine, &points).slots[0]
            .unwrap()
            .last_track_id,
        Some(40)
    );

    let mut entry = input(8, &points);
    entry.lead = Some((
        entry.time,
        DisplayLead {
            motion: (12., -3.5, 0.),
            measured_track: Some(41),
            model_prob: 0.95,
        },
    ));
    let out = engine.step(entry);
    assert_eq!(out.slots[0].unwrap().last_track_id, Some(41));
    assert!(out.slots[2].is_none());
}

#[test]
fn displaced_ff_moves_directly_to_the_matching_side_only_outside_the_center() {
    for (offset, side) in [(-1.4, Some(1)), (1.4, Some(2)), (-1., None), (1., None)] {
        let mut engine = MapEngine::default();
        let points = [radar(40, 14., offset, 0.), radar(41, 8., 0., 0.)];
        let old_ff = confirm(&mut engine, &points[..1]).slots[0].unwrap();
        assert_eq!(old_ff.last_track_id, Some(40));
        assert_eq!((0.35..0.60).contains(&old_ff.lane_u.abs()), side.is_some());

        for tick in 8..15 {
            let mut entry = input(tick, &points);
            entry.lead = Some((
                entry.time,
                DisplayLead {
                    motion: (8., 0., 0.),
                    measured_track: Some(41),
                    model_prob: 0.95,
                },
            ));
            let out = engine.step(entry);
            assert_eq!(out.slots[0].unwrap().last_track_id, Some(41));
            for (index, slot) in out.slots.iter().enumerate().skip(1) {
                assert_eq!(
                    slot.map(|o| o.obj_id),
                    (side == Some(index)).then_some(old_ff.obj_id),
                    "offset {offset}, tick {tick}, slot {index}",
                );
            }
        }
    }
}

#[test]
fn pure_selector_convoy_car1_car2_car3_natural_handoff() {
    // Stage 3: pure nearest-5-slot selector naturally hands off Car #1 -> Car #2 -> Car #3
    // across s = 0 m without +6 m PairLock splitting or sensor re-auditing.
    let mut engine = MapEngine::default();
    let base = confirm(&mut engine, &[radar(40, 20., 3.5, 0.)]);
    assert!(base.slots[2].is_some());
    let frame = engine.previous.as_ref().unwrap();
    let template = engine.tracker.objects[0].clone();

    let make_car = |id: u64, s: f64, in_rear: bool, just_crossed: bool| {
        let mut o = template.clone();
        o.obj_id = id;
        o.state = TrackState::Confirmed;
        o.s = s;
        o.d = 3.5;
        o.lane_u = 1.0;
        o.lane = 1;
        o.effective_lane = 1;
        o.v_s = -6.0;
        o.in_rear_zone = in_rear;
        o.just_crossed_origin = just_crossed;
        o
    };

    // Phase 1: Car #1 at +4m (RF), Car #2 at +14m, Car #3 at +26m -> RF=#1, RR=None.
    let objs = vec![
        make_car(1, 4.0, false, false),
        make_car(2, 14.0, false, false),
        make_car(3, 26.0, false, false),
    ];
    let s1 = selector::select(frame, &objs, [None; 5], None, false);
    assert_eq!(s1[2].unwrap().obj_id, 1);
    assert!(s1[4].is_none());

    // Phase 2a: Car #1 crosses 0m (in_rear_zone, just_crossed=true), Car #2 at +10m, Car #3 at +22m.
    // -> RR=#1 anchored at x=0.0, RF clears for the single origin-crossing tick.
    let objs = vec![
        make_car(1, 0.0, true, true),
        make_car(2, 10.0, false, false),
        make_car(3, 22.0, false, false),
    ];
    let s2a = selector::select(frame, &objs, s1, None, false);
    assert_eq!(s2a[4].unwrap().obj_id, 1);
    assert_eq!(s2a[4].unwrap().x, 0.0);
    assert!(s2a[4].unwrap().rear_animated);
    assert!(s2a[2].is_none());

    // Phase 2b: Next tick Car #1 moves to -0.5m -> RR=#1, RF=#2.
    let objs = vec![
        make_car(1, -0.5, true, false),
        make_car(2, 9.5, false, false),
        make_car(3, 21.5, false, false),
    ];
    let s2b = selector::select(frame, &objs, s2a, None, false);
    assert_eq!(s2b[4].unwrap().obj_id, 1);
    assert_eq!(s2b[2].unwrap().obj_id, 2);

    // Phase 3a: Car #1 retreats to -7m, Car #2 crosses 0m -> RR=#2 (min |s|, anchored at x=0.0).
    let objs = vec![
        make_car(1, -7.0, true, false),
        make_car(2, 0.0, true, true),
        make_car(3, 12.0, false, false),
    ];
    let s3a = selector::select(frame, &objs, s2b, None, false);
    assert_eq!(s3a[4].unwrap().obj_id, 2);
    assert_eq!(s3a[4].unwrap().x, 0.0);
    assert!(s3a[4].unwrap().rear_animated);
    assert!(s3a[2].is_none());

    // Phase 3b: Next tick Car #2 moves to -0.5m -> RR=#2, RF=#3.
    let objs = vec![
        make_car(1, -7.5, true, false),
        make_car(2, -0.5, true, false),
        make_car(3, 11.5, false, false),
    ];
    let s3b = selector::select(frame, &objs, s3a, None, false);
    assert_eq!(s3b[4].unwrap().obj_id, 2);
    assert_eq!(s3b[2].unwrap().obj_id, 3);
}

#[test]
fn the_displaced_ff_can_replace_a_farther_side_car_without_double_display() {
    let mut engine = MapEngine::default();
    let points = [radar(40, 14., 1.70, 0.), radar(41, 32., 3.5, 0.)];
    for tick in 0..23 {
        let mut entry = input(tick, &points);
        entry.speed = 12.;
        engine.step(entry);
    }
    let old = engine.displayed[0].unwrap();
    assert_eq!(old.last_track_id, Some(40));
    assert_eq!(engine.displayed[2].unwrap().last_track_id, Some(41));
    let [old_lead, side_car] = points;
    let next = [old_lead, side_car, radar(42, 24., 0., 0.)];
    for tick in 23..33 {
        let mut entry = input(tick, &next);
        entry.speed = 12.;
        entry.lead = Some((
            entry.time,
            DisplayLead {
                motion: (24., 0., 0.),
                measured_track: Some(42),
                model_prob: 0.95,
            },
        ));
        let out = engine.step(entry);
        if out.slots[0].is_some_and(|o| o.last_track_id == Some(42)) {
            let side = out.slots[2].unwrap();
            assert_eq!(side.obj_id, old.obj_id);
            assert_eq!(side.display_d, old.display_d);
            assert_eq!(
                out.slots
                    .iter()
                    .flatten()
                    .filter(|o| o.obj_id == old.obj_id)
                    .count(),
                1
            );
        }
    }
    assert_eq!(engine.displayed[0].unwrap().last_track_id, Some(42));
    assert_eq!(engine.displayed[2].unwrap().obj_id, old.obj_id);
}

#[test]
fn vision_birth_requires_repeated_nearfield_detections_and_carries_kind() {
    let mut engine = MapEngine::default();
    for tick in 0..10 {
        let mut entry = input(tick, &[]);
        let observations = [VisionObservation {
            time: entry.time,
            x: 4.,
            y: 3.5,
            kind: VehicleKind::Heavy,
            confidence: 0.9,
            side_camera: None,
            position: true,
        }];
        entry.vision = &observations;
        let out = engine.step(entry);
        if tick >= 3 {
            assert_eq!(out.slots[2].unwrap().kind, VehicleKind::Heavy);
        }
    }
}

#[test]
fn persistent_static_return_requires_independent_vehicle_evidence() {
    let mut engine = MapEngine::default();
    let mut reflector = radar(55, 15., 3.5, 0.);
    reflector.motion_state = 1;
    let points = [reflector];
    for tick in 0..30 {
        let out = engine.step(input(tick, &points));
        assert!(out.slots.iter().all(Option::is_none));
    }
}

#[test]
fn delayed_camera_confirms_a_stopped_side_vehicle_only_with_current_radar() {
    let mut engine = MapEngine::default();
    let mut reflector = radar(55, 12., 3.5, 0.);
    reflector.motion_state = 1;
    let points = [reflector];
    for tick in 0..250 {
        let mut entry = input(
            tick,
            if matches!(tick, 64 | 220) {
                &[]
            } else {
                &points
            },
        );
        let time = match tick {
            30 | 40 => Some(0.6), // A repeat of the same capture is one vote.
            60 => Some(2.),
            _ => None,
        };
        let observations = time.map(|time| VisionObservation {
            time,
            x: 12.,
            y: 3.5,
            kind: VehicleKind::Car,
            confidence: 0.9,
            side_camera: None,
            position: true,
        });
        entry.vision = observations.as_slice();
        let out = engine.step(entry);
        // Two independent stationary vision captures confirm at tick 60 (tick 30 & 40 share
        // capture time 0.6 s and count as one vote); zero-Doppler hold bridges 1-tick dropouts.
        let expected = tick >= 60;
        assert_eq!(out.slots[2].is_some(), expected, "tick {tick}");
    }
}

#[test]
fn confirmed_stopped_vehicle_outlives_camera_window_only_with_unbroken_radar() {
    for invalid_frame in [false, true] {
        let mut engine = MapEngine::default();
        let mut stopped = radar(55, 12., 3.5, 0.);
        stopped.motion_state = 1;
        let points = [stopped];
        for tick in 0..260 {
            if tick == 220 && invalid_frame {
                engine.break_radar_continuity();
                continue;
            }
            let mut entry = input(tick, if tick == 220 { &[] } else { &points });
            let observations = match tick {
                30 => Some(0.6),
                60 => Some(2.),
                _ => None,
            }
            .map(|time| VisionObservation {
                time,
                x: 12.,
                y: 3.5,
                kind: VehicleKind::Car,
                confidence: 0.9,
                side_camera: None,
                position: true,
            });
            entry.vision = observations.as_slice();
            let out = engine.step(entry);
            // Two independent stationary vision matches (tick 30 and tick 60) confirm at tick 60,
            // and Confirmed non-demotion + zero-Doppler hold maintains the stopped adjacent vehicle.
            assert_eq!(out.slots[2].is_some(), tick >= 60, "tick {tick}");
        }
    }
}

#[test]
fn a_delayed_box_beyond_the_outer_line_does_not_promote_a_stationary_echo() {
    use crate::input::model_v2::Line;

    for (edge, expected) in [(-4., false), (-5., true)] {
        let mut engine = MapEngine::default();
        let mut reflector = radar(40, 18., -4.5, 0.);
        reflector.motion_state = 1;
        let points = [reflector];
        let model = Model {
            lane_lines: vec![Line {
                x: vec![0., 30.],
                y: vec![edge; 2],
            }],
            lane_line_probs: vec![0.9],
            road_edges: Vec::new(),
        };
        for tick in 0..29 {
            let mut entry = input(tick, &points);
            entry.road = Some(RoadObservation {
                time: entry.time,
                path: &[],
                lines: Some(&model),
                road_edge_stds: [f32::INFINITY; 2],
                changing_lanes: false,
                meta: ModelMeta::default(),
            });
            let first = (tick == 20).then_some(VisionObservation {
                time: 0.4,
                x: 18.,
                y: -4.5,
                kind: VehicleKind::Car,
                confidence: 0.9,
                side_camera: None,
                position: true,
            });
            entry.vision = first.as_slice();
            assert!(engine.step(entry).slots[1].is_none());
        }
        let obs = [VisionObservation {
            time: 0.8,
            x: 18.,
            y: -4.5,
            kind: VehicleKind::Car,
            confidence: 0.9,
            side_camera: None,
            position: true,
        }];
        let mut entry = input(29, &points);
        entry.road = Some(RoadObservation {
            time: entry.time,
            path: &[],
            lines: Some(&model),
            road_edge_stds: [f32::INFINITY; 2],
            changing_lanes: false,
            meta: ModelMeta::default(),
        });
        entry.vision = &obs;
        assert_eq!(engine.step(entry).slots[1].is_some(), expected);
    }
}

#[test]
fn a_confirmed_near_car_stays_in_front_when_it_cannot_take_the_rear_slot() {
    let mut engine = MapEngine::default();
    let out = confirm(
        &mut engine,
        &[radar(1, 7.5, -3.5, 0.), radar(2, 17., -3.5, 0.)],
    );
    assert_eq!(out.slots[1].unwrap().last_track_id, Some(1));
    assert!(out.slots[3].is_none());
}

#[test]
fn steady_near_return_at_a_stop_does_not_split_above_zero_metres() {
    // Stage 3: unconfirmed stationary return at 4.5 m is not promoted into rear split;
    // confirmed moving car (2 at 12 m) occupies RF cleanly.
    let mut engine = MapEngine::default();
    let mut near = radar(1, 4.5, 3.5, 0.);
    near.motion_state = 0;
    let out = confirm(&mut engine, std::slice::from_ref(&near));
    assert!(out.slots[2].is_none() && out.slots[4].is_none());
    let points = [near, radar(2, 12., 3.5, 0.)];
    for tick in 8..15 {
        let out = engine.step(input(tick, &points));
        if tick >= 11 {
            assert_eq!(out.slots[2].unwrap().last_track_id, Some(2));
            assert!(out.slots[4].is_none());
        }
    }
}

fn front_kind(
    cam: &FrontCam,
    captured: u32,
    range: f64,
    lateral: f64,
    kind: u8,
    height: f64,
) -> KindResult {
    use crate::vision::kind::KindView;

    let (u, v) = cam.radar_ground(range, -lateral).unwrap();
    let scale = 1141.5 / (range + det_rules::CAM2B);
    KindResult {
        time_ns: u64::from(captured) * 50_000_000,
        view: KindView::Front,
        xyxy: [u - scale, v - height * scale, u + scale, v],
        kind,
        prob: 0.98,
    }
}

#[test]
fn delayed_tall_classifier_answer_follows_capture_object_into_rear() {
    use crate::vision::kind::KIND_BUS;

    let mut engine = MapEngine::default();
    let cam = FrontCam::new([0.; 3], 1.22).unwrap();
    let mut identity = None;
    for tick in 0..120 {
        let x = 31. - 6. * STEP * f64::from(tick);
        if tick == 58 {
            let capture = 20;
            let answer = front_kind(&cam, capture, 25., 3.5, KIND_BUS, 3.);
            // The answer arrives 1.9 seconds later, by which time the range has changed by 11.4 m.
            engine.observe_front_kinds(u64::from(tick) * 50_000_000, &cam, &[answer]);
        }
        let points = if x > 0.1 {
            [
                Some(radar(1, x as f32, 3.5, -6.)),
                Some(radar(2, 16., -3.5, 0.)),
            ]
        } else {
            [None, Some(radar(2, 16., -3.5, 0.))]
        };
        let points: Vec<_> = points.into_iter().flatten().collect();
        let mut entry = input(tick, &points);
        entry.speed = 10.;
        entry.blind[1] = x <= 0.1;
        let out = engine.step(entry);
        if tick == 57 {
            let rf = out.slots[2].unwrap();
            identity = Some(rf.obj_id);
            assert_eq!(rf.kind, VehicleKind::Unknown);
        }
        if tick == 58 || (106..110).contains(&tick) {
            let slot = out.slots[if tick == 58 { 2 } else { 4 }].unwrap();
            assert_eq!(Some(slot.obj_id), identity);
            assert_eq!(slot.kind, VehicleKind::Heavy);
            assert_ne!(out.slots[1].unwrap().kind, VehicleKind::Heavy);
        }
    }
}

#[test]
fn heavy_ignores_single_car_vote_then_returns_after_four_agreeing_answers() {
    use crate::vision::kind::{KIND_BUS, KIND_CAR};

    let mut engine = MapEngine::default();
    let cam = FrontCam::new([0.; 3], 1.22).unwrap();
    let points = [radar(1, 20., 3.5, 0.)];
    for tick in 0..125 {
        let answer = match tick {
            10 | 50 => Some((KIND_BUS, 3.)),
            30 | 70 | 87 | 104 | 121 => Some((KIND_CAR, 1.5)),
            _ => None,
        };
        if let Some((kind, height)) = answer {
            let answer = front_kind(&cam, tick - 1, 20., 3.5, kind, height);
            engine.observe_front_kinds(u64::from(tick) * 50_000_000, &cam, &[answer]);
        }
        let out = engine.step(input(tick, &points));
        let expected = match tick {
            10..=120 => Some(VehicleKind::Heavy),
            121.. => Some(VehicleKind::Car),
            _ => None,
        };
        if let Some(kind) = expected {
            assert_eq!(out.slots[2].unwrap().kind, kind, "tick {tick}");
        }
    }
}

#[test]
fn a_tall_box_does_not_classify_a_second_track_within_truck_length() {
    use crate::vision::kind::KIND_BUS;

    let mut engine = MapEngine::default();
    let cam = FrontCam::new([0.; 3], 1.22).unwrap();
    let points = [radar(1, 20., 3.5, 0.), radar(2, 30., 3.5, 0.)];
    confirm(&mut engine, &points);
    let answer = front_kind(&cam, 7, 20., 3.5, KIND_BUS, 3.);
    engine.observe_front_kinds(400_000_000, &cam, &[answer]);
    let out = engine.step(input(8, &points));
    assert_eq!(out.slots[2].unwrap().kind, VehicleKind::Heavy);
    let farther = out
        .objects
        .iter()
        .find(|o| o.evidence.last_track_id == Some(2))
        .unwrap();
    assert_eq!(farther.kind, VehicleKind::Unknown);
}

#[test]
fn stopping_road_frame_preserves_previous_curvature_and_lanes() {
    use crate::input::model_v2::Line;

    let curved = [
        (0., 0.),
        (5., 0.5),
        (10., 2.),
        (15., 4.5),
        (20., 8.),
        (30., 18.),
    ];
    let make_lines = || {
        [-5.5, -1.9, 2.1, 5.8]
            .map(|y| Line {
                x: vec![0., 30.],
                y: vec![y, y],
            })
            .into()
    };
    let model = Model {
        lane_lines: make_lines(),
        lane_line_probs: vec![0.95; 4],
        road_edges: Vec::new(),
    };
    let pose = PoseAt::default();
    let prev = RoadFrame::new(&curved, Some(&model), pose, pose, std::iter::empty(), false);
    // When stopping, modelV2.position collapses below 1 m and lane probabilities drop.
    let collapsed = [(0., 0.), (0.4, 0.02)];
    let low_prob = Model {
        lane_lines: make_lines(),
        lane_line_probs: vec![0.4; 4],
        road_edges: Vec::new(),
    };
    let next = RoadFrame::new_with_previous(
        &collapsed,
        Some(&low_prob),
        pose,
        pose,
        std::iter::empty(),
        false,
        Some((&prev, pose)),
    );
    // Point on the previous curve at (15, 4.5) must stay near d = 0 instead of snapping to (50, 0).
    let (_, d_curved) = next.project(15., 4.5);
    assert!(
        d_curved.abs() < 0.35,
        "expected continuous curve extension, got d={d_curved}"
    );
    // Carried-forward lane width (4.0 m) & offset (+0.1 m) must remain stable instead of jumping to 3.5 m.
    let prev_u = prev.lane_u(10., 4.1);
    let next_u = next.lane_u(10., 4.1);
    assert!(
        (prev_u - next_u).abs() < 0.05,
        "lane_u jumped: {prev_u} -> {next_u}"
    );
}

#[test]
fn pedestrian_requires_n2_confirmation_and_displays_dedicated_kind_without_creating_ghosts() {
    let mut engine = MapEngine::default();
    // Low-speed roadside walking radar track at (12 m, +3.2 m) with ground speed ~1.2 m/s.
    let mut ped_radar = radar(77, 12., 3.2, 1.2);
    ped_radar.motion_state = 2;
    let pts = [ped_radar];
    // Establish radar track first (no pedestrian observations yet -> Unknown).
    for tick in 0..8 {
        let mut entry = input(tick, &pts);
        entry.speed = 0.0;
        let out = engine.step(entry);
        if let Some(rf) = out.slots[2] {
            assert_eq!(rf.kind, VehicleKind::Unknown);
        }
    }
    // Single pedestrian observation (N = 1) must not confirm Pedestrian yet.
    engine.observe_pedestrian(PedestrianObservation {
        time: 8. * STEP,
        x: 12.1,
        y: 3.1,
        confidence: 0.85,
    });
    let mut entry = input(8, &pts);
    entry.speed = 0.0;
    let out = engine.step(entry);
    assert_eq!(
        out.slots[2].expect("walking radar track shown in RF").kind,
        VehicleKind::Unknown
    );

    // Second pedestrian observation (N = 2) confirms Pedestrian.
    engine.observe_pedestrian(PedestrianObservation {
        time: 9. * STEP,
        x: 12.1,
        y: 3.1,
        confidence: 0.85,
    });
    let mut entry = input(9, &pts);
    entry.speed = 0.0;
    let out = engine.step(entry);
    assert_eq!(
        out.slots[2].expect("pedestrian shown in RF").kind,
        VehicleKind::Pedestrian
    );

    // Pedestrian observation alone (without radar) must never create a displayed slot.
    let mut empty_engine = MapEngine::default();
    for tick in 0..6 {
        empty_engine.observe_pedestrian(PedestrianObservation {
            time: f64::from(tick) * STEP,
            x: 8.,
            y: 3.0,
            confidence: 0.9,
        });
        let out = empty_engine.step(input(tick, &[]));
        assert!(out.slots.iter().all(Option::is_none));
    }

    // Stationary roadside radar clutter (motion_state = 0, not moving) must never be promoted
    // into a new displayed slot by pedestrian observations (preserves 482 G4 new_shown = 0).
    let mut clutter_engine = MapEngine::default();
    let mut bollard = radar(88, 12., 3.2, 0.0);
    bollard.motion_state = 0;
    let bollard_pts = [bollard];
    for tick in 0..10 {
        clutter_engine.observe_pedestrian(PedestrianObservation {
            time: f64::from(tick) * STEP,
            x: 12.0,
            y: 3.2,
            confidence: 0.85,
        });
        let mut entry = input(tick, &bollard_pts);
        entry.speed = 0.0;
        let out = clutter_engine.step(entry);
        assert!(
            out.slots[2].is_none(),
            "stationary bollard must not become a new shown slot at tick {tick}"
        );
    }
}

#[test]
fn motorcycle_rider_priority_and_pedestrian_size_guard_in_front_frame() {
    use crate::pipeline::Pipeline;
    use crate::vision::{
        kind::{FrontCam, FOCAL, KIND_MOTORCYCLE, KIND_PEDESTRIAN},
        Box as VisionBox, FrontBox,
    };

    let calib = [0.0_f32, 0.0, 0.0, 0.0, 0.0, 0.0, 1.22];
    let cam = FrontCam::new([0., 0., 0.], 1.22).unwrap();
    let make_box =
        |d_rel: f64, y_rel: f64, w_m: f64, h_m: f64, class_id: u8, conf: f64| -> FrontBox {
            let (u, v) = cam.radar_ground(d_rel, y_rel).unwrap();
            let x = d_rel + det_rules::CAM2B;
            let w_px = w_m * FOCAL / x;
            let h_px = h_m * FOCAL / x;
            FrontBox {
                detection: VisionBox {
                    xyxy: [u - w_px / 2., v - h_px, u + w_px / 2., v],
                    confidence: conf,
                    class_id,
                },
                cut: false,
            }
        };

    // Case 1: Person box overlapping a motorcycle box -> rider priority selects Motorcycle, not Pedestrian.
    let mut pipe = Pipeline::new(1);
    let mut last_map = None;
    for tick in 0..10u64 {
        let t_ns = 1_000_000_000 + tick * 50_000_000;
        if tick >= 5 {
            let moto = make_box(12.0, 3.2, 0.8, 1.3, 3, 0.65);
            // Rider sitting on motorcycle: overlaps upper portion of motorcycle box.
            let rider = make_box(12.0, 3.2, 0.6, 1.7, 0, 0.85);
            pipe.front_frame(t_ns, &calib, &[moto, rider]);
        }
        let mut moto_pt = radar(51, 12.0, -3.2, 1.5);
        moto_pt.motion_state = 2;
        last_map = Some(pipe.step_for_test(t_ns, 0.0, &[moto_pt]));
    }
    let lf = last_map.unwrap().slots[1].expect("LF motorcycle shown");
    assert_eq!(
        lf.kind, KIND_MOTORCYCLE,
        "rider overlapping motorcycle must emit KIND_MOTORCYCLE"
    );
    assert!(lf.kind_confirmed);

    // Case 2: Bollard/pole failing physical size guard (0.12 m wide, 0.6 m tall) must not confirm Pedestrian.
    let mut pipe_small = Pipeline::new(1);
    let mut last_small = None;
    for tick in 0..10u64 {
        let t_ns = 1_000_000_000 + tick * 50_000_000;
        if tick >= 5 {
            let bollard_box = make_box(12.0, -3.2, 0.12, 0.6, 0, 0.85);
            pipe_small.front_frame(t_ns, &calib, &[bollard_box]);
        }
        let mut pt = radar(52, 12.0, 3.2, 1.2);
        pt.motion_state = 2;
        last_small = Some(pipe_small.step_for_test(t_ns, 0.0, &[pt]));
    }
    let rf_small = last_small.unwrap().slots[2].expect("RF radar track shown");
    assert_eq!(
        rf_small.kind, 0,
        "out-of-size-guard box must not confirm Pedestrian"
    );

    // Case 3: Valid person box (0.6 m wide, 1.7 m tall) for N >= 2 frames confirms KIND_PEDESTRIAN.
    let mut pipe_ped = Pipeline::new(1);
    let mut last_ped = None;
    for tick in 0..10u64 {
        let t_ns = 1_000_000_000 + tick * 50_000_000;
        if tick >= 7 {
            let ped_box = make_box(12.0, -3.2, 0.6, 1.7, 0, 0.80);
            pipe_ped.front_frame(t_ns, &calib, &[ped_box]);
        }
        let mut pt = radar(53, 12.0, 3.2, 1.2);
        pt.motion_state = 2;
        last_ped = Some(pipe_ped.step_for_test(t_ns, 0.0, &[pt]));
    }
    let rf_ped = last_ped.unwrap().slots[2].expect("RF pedestrian shown");
    assert_eq!(
        rf_ped.kind, KIND_PEDESTRIAN,
        "valid N>=2 person box must emit KIND_PEDESTRIAN"
    );
    assert!(rf_ped.kind_confirmed);
}

#[test]
fn rear_handoff_preserves_heavy_motorcycle_and_pedestrian_kinds() {
    for kind in [
        VehicleKind::Heavy,
        VehicleKind::Motorcycle,
        VehicleKind::Pedestrian,
    ] {
        // Stage 2: RearPass is absorbed into MapWorld virtual rear simulation.
        // Verify MapEngine preserves Heavy/Motorcycle/Pedestrian kinds across 0 m crossing and virtual rear coasting.
        let mut eng = MapEngine::default();
        let mut seen_rear_cross = false;
        let mut seen_rear_coast = false;
        for tick in 0..90 {
            let x = 10.0 - tick as f32 * 0.20;
            let pts = [radar(99, x, -3.5, -4.0)];
            let mut entry = input(tick, if x >= 0.8 { &pts } else { &[] });
            entry.speed = 12.0;
            let lr = eng.step(entry).slots[3];
            if tick == 10 {
                if let Some(o) = eng
                    .tracker
                    .objects
                    .iter_mut()
                    .find(|o| o.evidence.last_track_id == Some(99))
                {
                    o.detector_kind = kind;
                    o.kind = kind;
                }
            }
            if let Some(lr) = lr {
                assert_eq!(
                    lr.kind, kind,
                    "LR virtual rear must preserve {kind:?} at tick {tick}"
                );
                if lr.x == 0.0 {
                    seen_rear_cross = true;
                } else if lr.x < -1.0 {
                    seen_rear_coast = true;
                }
            }
        }
        assert!(
            seen_rear_cross && seen_rear_coast,
            "virtual rear crossing and coasting must both occur for {kind:?}"
        );
    }
}

#[test]
fn motorcycle_keeps_separate_track_and_does_not_displace_settled_adjacent_car() {
    let mut engine = MapEngine::default();
    // Establish a moving passenger car in RF at (15 m, +3.5 m).
    let car_pts = [radar(10, 15., 3.5, 2.0)];
    for tick in 0..20 {
        let mut entry = input(tick, &car_pts);
        entry.speed = 6.0;
        engine.step(entry);
    }
    // A lane-splitting motorcycle appears straddling the right lane boundary at (10 m, +1.8 m, u ~ 0.51).
    let both_pts = [radar(10, 15., 3.5, 2.0), radar(11, 10., 1.8, 2.5)];
    let mut car_kept = true;
    for tick in 20..26 {
        let t = f64::from(tick) * STEP;
        let obs = [VisionObservation {
            time: t,
            x: 10.,
            y: 1.8,
            kind: VehicleKind::Motorcycle,
            confidence: 0.8,
            side_camera: None,
            position: true,
        }];
        let mut entry = input(tick, &both_pts);
        entry.speed = 6.0;
        entry.vision = &obs;
        let out = engine.step(entry);
        if out.slots[2].is_some_and(|s| s.last_track_id != Some(10)) {
            car_kept = false;
        }
    }
    assert!(
        car_kept,
        "lane-splitting motorcycle must not displace established RF car"
    );
    let moto_obj = engine
        .objects()
        .iter()
        .find(|o| o.evidence.last_track_id == Some(11))
        .unwrap();
    assert_eq!(moto_obj.kind, VehicleKind::Motorcycle);
}

#[test]
fn dynamic_pitch_compensation_restores_ground_range_under_braking_dive() {
    let level = FrontCam::new([0., 0., 0.], 1.22).unwrap();
    // Under braking dive (-1.15 deg = -0.02 rad nose down), a point at 20 m projects higher in the image.
    let dive = -0.02_f64;
    let tilted = FrontCam::new([0., -dive, 0.], 1.22).unwrap();
    let (u, v_tilted) = tilted.radar_ground(20.0 - det_rules::CAM2B, 0.0).unwrap();
    let (x_uncomp, _) = level.ground_from_pixel(u, v_tilted).unwrap();
    let (x_comp, _) = tilted.ground_from_pixel(u, v_tilted).unwrap();
    assert!(
        x_uncomp > 25.0,
        "uncompensated braking dive inflates ground range: {x_uncomp}"
    );
    assert!(
        (x_comp - 20.0).abs() < 1e-6,
        "compensated range must match 20.0 m: {x_comp}"
    );

    // Verify WCam::ground_with_pitch matches exact pitch rotation.
    let calib_level = det_rules::Calib {
        rpy: [0., -0.01, 0.004],
        wide_from_device: [0., -0.01, -0.02],
        height: 1.22,
    };
    let calib_tilted = det_rules::Calib {
        rpy: [0., -0.01 - dive, 0.004],
        wide_from_device: [0., -0.01, -0.02],
        height: 1.22,
    };
    let w_level = det_rules::geom::WCam::new(&calib_level, det_rules::geom::LENS);
    let w_tilted = det_rules::geom::WCam::new(&calib_tilted, det_rules::geom::LENS);
    let ray = w_level.ray(672., 430.);
    let g_exact = w_tilted.ground(w_tilted.ray(672., 430.)).unwrap();
    let g_comp = w_level.ground_with_pitch(ray, dive).unwrap();
    assert!((g_exact[0] - g_comp[0]).abs() < 0.05 && (g_exact[1] - g_comp[1]).abs() < 0.05);
}

#[test]
fn side_kinds_confirms_tall_side_bus_and_rejects_short_side_van() {
    use crate::vision::{
        kind::{KindResult, KindView, KIND_BUS},
        Side,
    };
    use det_rules::{Cand, View};

    let mut engine = MapEngine::default();
    let cam = FrontCam::new([0.; 3], 1.22).unwrap();
    let points = [radar(5, 4.0, 3.5, 0.)];
    confirm(&mut engine, &points);
    // Tall bus box in SideR (height 180 px at range ~6.5 m -> ~3.8 m tall, >= 48 px and >= 2.05 m).
    let mut cand = Cand::at(View::SideR, 4.0, 3.5);
    cand.bbox = [100., 80., 300., 260.];
    let bus_ans = |t_ns| KindResult {
        time_ns: t_ns,
        view: KindView::Side(Side::Right),
        xyxy: cand.bbox,
        kind: KIND_BUS,
        prob: 0.96,
    };
    engine.observe_kinds(400_000_000, &cam, &[bus_ans(350_000_000)], |_, _| {
        Some(vec![cand])
    });
    let out = engine.step(input(8, &points));
    assert_eq!(out.slots[2].unwrap().kind, VehicleKind::Heavy);

    // Short van box in SideR (height 75 px at range ~6.5 m -> ~1.60 m < MIN_TRUCK_HEIGHT_M=2.05 m).
    let mut van_engine = MapEngine::default();
    confirm(&mut van_engine, &points);
    let mut van_cand = Cand::at(View::SideR, 4.0, 3.5);
    van_cand.bbox = [100., 185., 260., 260.];
    let van_ans = KindResult {
        time_ns: 350_000_000,
        view: KindView::Side(Side::Right),
        xyxy: van_cand.bbox,
        kind: KIND_BUS,
        prob: 0.98,
    };
    van_engine.observe_kinds(400_000_000, &cam, &[van_ans], |_, _| Some(vec![van_cand]));
    let out = van_engine.step(input(8, &points));
    assert_ne!(
        out.slots[2].unwrap().kind,
        VehicleKind::Heavy,
        "low side van must not confirm as Heavy"
    );
}

#[test]
fn driving_blind_spot_vision_track_survives_cruise_cadence_with_comoving_init() {
    let mut engine = MapEngine::default();
    let speed = 18.0;
    // Cruise wide cadence: 500 ms total -> 1.0 s per side (every 20 ticks at 20 Hz), with 75 ms latency.
    for tick in 0..70 {
        let mut entry = input(tick, &[]);
        entry.speed = speed;
        let obs = (tick % 20 == 0).then(|| {
            let age = 0.075;
            VisionObservation {
                time: entry.time - age,
                // Static ground-contact warp shifts captured x by -speed * age; co-moving v_s = 0 restores s = 4.0.
                x: 4.0 - speed * age,
                y: 3.5,
                kind: VehicleKind::Car,
                confidence: 0.85,
                side_camera: None,
                position: true,
            }
        });
        entry.vision = obs.as_slice();
        let out = engine.step(entry);
        let slot2 = out.slots[2];
        if tick == 0 {
            let obj = engine
                .objects()
                .iter()
                .find(|o| (o.d - 3.5).abs() < 0.5)
                .expect("blind-spot track created");
            assert!(
                obj.v_s.abs() < 0.5,
                "driving vision birth must initialize v_s near 0, got {}",
                obj.v_s
            );
        }
        if tick == 19 {
            assert!(
                !engine.objects().is_empty(),
                "blind-spot track must survive 1.0 s cruise gap"
            );
        }
        if tick >= 40 {
            assert!(
                slot2.is_some(),
                "confirmed blind-spot car must stay visible at tick {tick}"
            );
        }
    }
}

#[test]
fn driving_parked_roadside_radar_not_promoted_by_side_vision() {
    let mut engine = MapEngine::default();
    let speed = 12.0;
    // Stationary roadside parked car approaching at -speed with radar + matching wide vision.
    for tick in 0..15 {
        let x = 14.0 - speed * (tick as f64) * STEP;
        let mut parked = radar(77, x as f32, 3.5, -(speed as f32));
        parked.motion_state = 1;
        let points = [parked];
        let mut entry = input(tick, &points);
        entry.speed = speed;
        let obs = (tick % 4 == 0 && x > 0.5).then_some(VisionObservation {
            time: entry.time,
            x,
            y: 3.5,
            kind: VehicleKind::Car,
            confidence: 0.9,
            side_camera: None,
            position: true,
        });
        entry.vision = obs.as_slice();
        let out = engine.step(entry);
        assert!(
            out.slots[2].is_none(),
            "parked roadside car at tick {tick} must not be promoted by side vision"
        );
    }
}

#[test]
fn side_raw_yolox_bus_or_truck_does_not_bypass_min_truck_height() {
    use crate::pipeline::Pipeline;
    use crate::vision::{Box as VisionBox, Calib, Frame, FrameView, Geometry};

    let calib = Calib {
        rpy: [0.; 3],
        wide_from_device: [0.; 3],
        height: 1.22,
    };
    let mut pipe = Pipeline::new(1);
    pipe.set_vision_geometry(Geometry::build(&calib));
    let frame = Frame {
        time_ns: 1_000_000_000,
        view: FrameView::Side(crate::vision::Side::Right),
        calibration: [0., 0., 0., 0., 0., 0., 1.22],
        // Large SideR box with raw YOLOX class 5 (bus) and 7 (truck).
        boxes: vec![
            VisionBox {
                xyxy: [180., 185., 340., 260.],
                confidence: 0.92,
                class_id: 5,
            },
            VisionBox {
                xyxy: [180., 185., 340., 260.],
                confidence: 0.92,
                class_id: 7,
            },
        ],
    };
    pipe.vision(1_050_000_000, &frame).unwrap();
    assert!(pipe.objects().iter().all(|o| o.kind != VehicleKind::Heavy));
}

#[test]
fn side_vehicle_far_band_50_to_70m_gates_moving_width_and_curve() {
    // Moving side vehicle at 60 m in adjacent lane (y=3.5 m, u=1.0) is displayed on straight road.
    let mut engine = MapEngine::default();
    for tick in 0..30 {
        let points = [radar(81, 60., 3.5, 0.)];
        let mut entry = input(tick, &points);
        entry.speed = 25.;
        let out = engine.step(entry);
        if tick == 25 {
            let rf = out.slots[2].expect("moving 60 m side car should be shown");
            assert!(
                (rf.x - 60.).abs() < 1.0,
                "slot.x must not be clamped to 50 m, got {}",
                rf.x
            );
        }
    }
    // Sharp curve (R = 300 m < 400 m -> yaw = speed / 300) shrinks side limit back to 50 m.
    let mut curve_engine = MapEngine::default();
    for tick in 0..30 {
        let points = [radar(82, 60., 3.5, 0.)];
        let mut entry = input(tick, &points);
        entry.speed = 25.;
        entry.yaw = Some(25. / 300.);
        let out = curve_engine.step(entry);
        if tick >= 20 {
            assert!(
                out.slots[2].is_none(),
                "60 m side car must be hidden on R<400m curve"
            );
        }
    }
    // Too wide (y=4.8 m > 4.4 m) in 50..70 m band is rejected.
    let mut wide_engine = MapEngine::default();
    for tick in 0..30 {
        let points = [radar(83, 60., 4.8, 0.)];
        let mut entry = input(tick, &points);
        entry.speed = 25.;
        let out = wide_engine.step(entry);
        if tick >= 20 {
            assert!(
                out.slots[2].is_none(),
                "60 m car outside 4.4 m width gate must be hidden"
            );
        }
    }
}

#[test]
fn stopped_side_vehicle_fast_mnn_vision_holds_without_flicker() {
    let mut engine = MapEngine::default();
    // Stopped ego + stopped adjacent radar car at 5.5 m, fast MNN vision (age = 0.10 s) every 0.60 s.
    for tick in 0..80 {
        let mut car = radar(91, 5.5, 3.5, 0.);
        car.motion_state = 1;
        let points = [car];
        let mut entry = input(tick, &points);
        entry.speed = 0.;
        let obs = (tick >= 8 && tick % 12 == 0).then_some(VisionObservation {
            time: entry.time - 0.10,
            x: 5.5,
            y: 3.5,
            kind: VehicleKind::Car,
            confidence: 0.85,
            side_camera: None,
            position: true,
        });
        entry.vision = obs.as_slice();
        let out = engine.step(entry);
        // After two vision frames (tick 24), RF must stay continuously ON with zero off-flickers.
        if tick >= 25 {
            assert!(
                out.slots[2].is_some(),
                "stopped side car flickered off at tick {tick}"
            );
        }
    }
}

#[test]
fn highway_median_mirror_ghost_and_oblique_guardrail_rejected() {
    use crate::input::model_v2::Line;
    // Case 3-A: FF truck at 43 m + LF radar-only mirror ghost at 44 m, y=-4.3 m outside left roadEdge (-2.8 m).
    let mut engine = MapEngine::default();
    let model = Model {
        lane_lines: Vec::new(),
        lane_line_probs: Vec::new(),
        road_edges: vec![
            Line {
                x: vec![0., 10., 50., 80.],
                y: vec![-2.8, -2.8, -2.8, -2.8],
            },
            Line {
                x: vec![0., 10., 50., 80.],
                y: vec![10.0, 10.0, 10.0, 10.0],
            },
        ],
    };
    for tick in 0..30 {
        let points = [radar(101, 43., 0., 0.), radar(102, 44., -4.3, 0.)];
        let mut entry = input(tick, &points);
        entry.speed = 28.;
        let straight60 = ps(&[(0., 0.), (60., 0.)]);
        entry.road = Some(RoadObservation {
            time: entry.time,
            path: &straight60,
            lines: Some(&model),
            road_edge_stds: [0.25, 1.2],
            changing_lanes: false,
            meta: ModelMeta::default(),
        });
        let out = engine.step(entry);
        if tick >= 10 {
            assert!(out.slots[0].is_some(), "FF lead must remain visible");
            assert!(
                out.slots[1].is_none(),
                "mirror ghost outside roadEdge must be rejected at tick {tick}"
            );
        }
    }
    // Case 3-B: Oblique stationary guardrail at x=6.0 m, y=-3.7 m, vEgo=22.4, vRel=-20.9 (vAbs=+1.5 m/s).
    let mut rail_engine = MapEngine::default();
    for tick in 0..10 {
        let x = 7.3 - 0.5 * (tick as f32);
        let mut rail = radar(103, x, -3.7, -20.9);
        rail.motion_state = 1;
        let points = [rail];
        let mut entry = input(tick, &points);
        entry.speed = 22.4;
        let out = rail_engine.step(entry);
        assert!(
            out.slots[1].is_none(),
            "oblique guardrail must be rejected at tick {tick}"
        );
    }
}

#[test]
fn bsd_only_animates_approach_and_retreat_smoothly() {
    let mut engine = MapEngine::default();
    let mut on_xs = Vec::new();
    for tick in 0..60 {
        let mut entry = input(tick, &[]);
        entry.speed = 15.;
        entry.blind = [true, false];
        let out = engine.step(entry);
        let lr = out.slots[3].expect("BSD-only must emit animated LR slot");
        assert_eq!(lr.obj_id, 0);
        assert!(lr.rear_animated);
        on_xs.push(lr.x);
    }
    assert!(
        (on_xs[0] - (-20.)).abs() < 1e-6,
        "BSD ON must start at -20 m (16 m cluster), got {}",
        on_xs[0]
    );
    assert!(
        (*on_xs.last().unwrap() - (-10.)).abs() < 0.1,
        "BSD ON must settle at -10 m (8 m cluster), got {}",
        on_xs.last().unwrap()
    );
    assert!(
        on_xs.windows(2).all(|w| w[1] >= w[0] - 1e-9),
        "BSD approach must be monotonic"
    );

    let mut off_xs = Vec::new();
    let mut cleared = false;
    for tick in 60..240 {
        let mut entry = input(tick, &[]);
        entry.speed = 15.;
        entry.blind = [false, false];
        let out = engine.step(entry);
        if let Some(lr) = out.slots[3] {
            off_xs.push(lr.x);
        } else {
            cleared = true;
            break;
        }
    }
    assert!(
        cleared,
        "BSD OFF must clear after 3s hold + retreating to -20 m"
    );
    // First 3.0 s (60 ticks at 20 Hz) after BSD OFF must hold at -10 m without retreating.
    assert!(
        off_xs.len() >= 70,
        "BSD OFF must hold 3s then retreat smoothly, got {} ticks",
        off_xs.len()
    );
    assert!(
        off_xs[..60].iter().all(|&x| (x - (-10.)).abs() < 0.1),
        "BSD OFF must hold at -10 m for 3.0 s without retreating, min={}",
        off_xs[..60].iter().copied().fold(f64::INFINITY, f64::min),
    );
    assert!(
        off_xs[60] < -10.05,
        "BSD OFF must begin retreating after 3.0 s hold, got {}",
        off_xs[60]
    );
    assert!(
        off_xs.windows(2).all(|w| w[1] <= w[0] + 1e-9),
        "BSD retreat must be monotonic"
    );
}

#[test]
fn bsd_only_holds_three_seconds_and_joins_front_without_retreat() {
    // 1. End-to-end MapEngine: BSD ON (-20 -> -10 m), BSD OFF (hold at -10 m during B-pillar blind zone),
    //    then overtaking vehicle emerges in front -> FrontJoin (-10 -> 0 m -> LF) with zero backwards steps.
    let mut engine = MapEngine::default();
    let mut all_xs = Vec::new();
    let mut saw_origin = false;
    let mut saw_lf = false;
    for tick in 0_u32..140 {
        let points = if tick >= 80 {
            let x = 3.5 + (tick - 80) as f32 * 0.12;
            vec![radar(41, x, -3.5, 2.4)]
        } else {
            Vec::new()
        };
        let mut entry = input(tick, &points);
        entry.speed = 15.;
        entry.blind = [tick < 60, false];
        let out = engine.step(entry);
        let slot = out.slots[1]
            .or(out.slots[3])
            .expect("overtaking car must stay visible through hold and handoff");
        all_xs.push(slot.x);
        if (60..80).contains(&tick) {
            assert!(
                (slot.x - (-10.)).abs() < 0.1,
                "must hold at -10 m during BSD OFF, tick {tick} x={}",
                slot.x
            );
        }
        if slot.x == 0. {
            saw_origin = true;
        }
        if out.slots[1].is_some() {
            saw_lf = true;
        }
    }
    assert!(saw_origin, "FrontJoin must pass through exact origin 0 m");
    assert!(saw_lf, "overtaking car must hand off into LF");
    assert!(
        all_xs.windows(2).all(|w| w[1] >= w[0] - 1e-9),
        "BSD approach -> hold -> FrontJoin -> LF must never move backwards",
    );

    // 2. Direct SideDisplay::update with old_rear = Some(BsdOnly { obj_id: 0 }):
    //    from_bsd must still fire and start from the held BsdOnly x without retreating.
    let mut engine = MapEngine::default();
    confirm(&mut engine, &[radar(42, 3.5, -3.5, 2.5)]);
    let front_slot = engine.displayed[1].unwrap();
    let mut display = rear_display::SideDisplay::default();
    let mut prev = [None; 5];
    for i in 0..60 {
        let mut slots = [None; 5];
        display.update(i as f64 * STEP, 0, true, prev, &mut slots);
        prev = slots;
    }
    // BSD OFF for 1.5 s: held at -10 m with obj_id == 0 in prev[3].
    for i in 60..90 {
        let mut slots = [None; 5];
        display.update(i as f64 * STEP, 0, false, prev, &mut slots);
        assert_eq!(slots[3].unwrap().obj_id, 0);
        assert!((slots[3].unwrap().x - (-10.)).abs() < 0.1);
        prev = slots;
    }
    let mut join_xs = Vec::new();
    for i in 90..115 {
        let mut slots = [
            None,
            Some(EngineSlot {
                s: 3.5,
                x: 3.5,
                v_s: 2.5,
                ..front_slot
            }),
            None,
            None,
            None,
        ];
        display.update(i as f64 * STEP, 0, false, prev, &mut slots);
        let active = slots[1].or(slots[3]).expect("FrontJoin must stay visible");
        join_xs.push(active.x);
        prev = slots;
    }
    assert!(
        (join_xs[0] - (-10.)).abs() < 0.1,
        "FrontJoin must start from held BsdOnly x=-10 m, got {}",
        join_xs[0]
    );
    assert!(
        join_xs.iter().any(|&x| x == 0.),
        "FrontJoin must pass through 0 m"
    );
    assert!(
        join_xs.last().unwrap() > &3.0,
        "FrontJoin must complete into LF"
    );
    assert!(
        join_xs.windows(2).all(|w| w[1] >= w[0] - 1e-9),
        "FrontJoin must advance monotonically"
    );
}

#[test]
fn standstill_oncoming_radar_and_vision_are_rejected_without_breaking_stopped_side() {
    use crate::input::model_v2::Line;

    // 1. Oncoming vehicle at standstill (vRel = -2.4 m/s, motion_state = 2) with radar + vision
    //    must never appear in LF/LR, while a stopped adjacent RF car stays continuously ON.
    let mut engine = MapEngine::default();
    for tick in 0..60 {
        let oncoming_x = 14.0 - 0.12 * tick as f32;
        let mut oncoming = radar(111, oncoming_x, -3.5, -2.4);
        oncoming.motion_state = 2;
        let mut stopped_rf = radar(112, 5.5, 3.5, 0.0);
        stopped_rf.motion_state = 1;
        let points = [oncoming, stopped_rf];
        let mut entry = input(tick, &points);
        entry.speed = 0.;
        let vis = [
            VisionObservation {
                time: entry.time - 0.10,
                x: f64::from(oncoming_x),
                y: -3.5,
                kind: VehicleKind::Car,
                confidence: 0.9,
                side_camera: None,
                position: true,
            },
            VisionObservation {
                time: entry.time - 0.10,
                x: 5.5,
                y: 3.5,
                kind: VehicleKind::Car,
                confidence: 0.85,
                side_camera: None,
                position: true,
            },
        ];
        entry.vision = if tick >= 8 && tick % 12 == 0 {
            &vis
        } else {
            &[]
        };
        let out = engine.step(entry);
        assert!(out.slots[1].is_none(), "oncoming LF flashed at tick {tick}");
        assert!(out.slots[3].is_none(), "oncoming LR flashed at tick {tick}");
        if tick >= 25 {
            assert!(
                out.slots[2].is_some(),
                "stopped RF must stay ON at tick {tick}"
            );
        }
    }

    // 2. Unconfirmed vision-only detections spaced 1.4 s apart (passing oncoming stream) must
    //    decay instead of stitching into vision_hits >= 3 and flashing LF.
    let mut stream_engine = MapEngine::default();
    for tick in 0..100 {
        let mut entry = input(tick, &[]);
        entry.speed = 0.;
        let obs = (tick == 5 || tick == 33 || tick == 61).then_some(VisionObservation {
            time: entry.time - 0.10,
            x: 3.8,
            y: -3.7,
            kind: VehicleKind::Car,
            confidence: 0.85,
            side_camera: None,
            position: true,
        });
        entry.vision = obs.as_slice();
        let out = stream_engine.step(entry);
        assert!(
            out.slots[1].is_none(),
            "passing oncoming vision stream flashed LF at tick {tick}"
        );
        assert!(
            out.slots[3].is_none(),
            "passing oncoming vision stream flashed LR at tick {tick}"
        );
    }

    // 3. Repeated vision hits beyond a trusted outer lane line must not confirm a stationary echo.
    let mut outer_engine = MapEngine::default();
    let model = Model {
        lane_lines: vec![Line {
            x: vec![0., 30.],
            y: vec![-4.0; 2],
        }],
        lane_line_probs: vec![0.9],
        road_edges: Vec::new(),
    };
    for tick in 0..60 {
        let mut echo = radar(113, 12.0, -4.6, 0.0);
        echo.motion_state = 1;
        let points = [echo];
        let mut entry = input(tick, &points);
        entry.speed = 0.;
        entry.road = Some(RoadObservation {
            time: entry.time,
            path: &[],
            lines: Some(&model),
            road_edge_stds: [f32::INFINITY; 2],
            changing_lanes: false,
            meta: ModelMeta::default(),
        });
        let obs = (tick == 12 || tick == 24 || tick == 36).then_some(VisionObservation {
            time: entry.time - 0.10,
            x: 12.0,
            y: -4.6,
            kind: VehicleKind::Car,
            confidence: 0.9,
            side_camera: None,
            position: true,
        });
        entry.vision = obs.as_slice();
        let out = outer_engine.step(entry);
        // After the immediate 0.45 s vision window expires, stationary_vision_confirmed must stay false.
        if tick >= 50 {
            assert!(
                out.slots[1].is_none(),
                "echo beyond outer lane line stayed confirmed at tick {tick}"
            );
        }
    }
}

#[test]
fn side_fr_min_gap_enforces_car_and_heavy_thresholds_smoothly() {
    let mut engine = MapEngine::default();
    confirm(&mut engine, &[radar(201, 4.0, 3.5, 0.)]);
    let base_front = engine.displayed[2].unwrap();
    let base_rear = EngineSlot {
        obj_id: base_front.obj_id + 1,
        s: 0.,
        x: 0.,
        v_s: 0.,
        ..base_front
    };

    // 1. Both cars simultaneously present (R at 0 m -> d_r = 0, F at 3.5 m -> d_f = 2.8 m):
    //    F must be separated to d_f >= 6.5 m (x >= 8.125 m) while R stays at 0 m.
    let mut display = rear_display::SideDisplay::default();
    let mut prev = [None; 5];
    let mut slots = [
        None,
        None,
        Some(EngineSlot {
            s: 3.5,
            x: 3.5,
            kind: VehicleKind::Car,
            ..base_front
        }),
        None,
        Some(EngineSlot {
            s: 0.,
            x: 0.,
            kind: VehicleKind::Car,
            ..base_rear
        }),
    ];
    display.update(0.0, 1, false, prev, &mut slots);
    let rf = slots[2].unwrap();
    let rr = slots[4].unwrap();
    let gap_car = 0.8 * rf.x + 0.8 * (-rr.x).max(0.);
    assert!(
        (gap_car - 6.5).abs() < 1e-6,
        "car+car display gap must be 6.5 m, got {gap_car}"
    );
    assert_eq!(rr.x, 0., "rear car must keep 0 m alongside position");

    // As R recedes to -5.0 m (d_r = 4.0 m), F (physical x = 3.5 m, d_f = 2.8 m -> gap = 6.8 m >= 6.5 m)
    // smoothly glides back to its physical 3.5 m without any jump.
    prev = slots;
    let mut prev_x = rf.x;
    for i in 1..=60 {
        let mut s = [
            None,
            None,
            Some(EngineSlot {
                s: 3.5,
                x: 3.5,
                kind: VehicleKind::Car,
                ..base_front
            }),
            None,
            Some(EngineSlot {
                s: -5.0,
                x: -5.0,
                kind: VehicleKind::Car,
                ..base_rear
            }),
        ];
        display.update(i as f64 * STEP, 1, false, prev, &mut s);
        let cur_x = s[2].unwrap().x;
        assert!(
            (cur_x - prev_x).abs() <= 0.35,
            "receding R must not cause front jump: {prev_x} -> {cur_x}"
        );
        let gap = 0.8 * cur_x + 0.8 * (-s[4].unwrap().x).max(0.);
        assert!(
            gap >= 6.5 - 1e-6,
            "gap must stay >= 6.5 m while R recedes, got {gap}"
        );
        prev_x = cur_x;
        prev = s;
    }
    assert!(
        (prev_x - 3.5).abs() < 0.05,
        "F must converge to physical 3.5 m once d_r=4.0 m gives gap >= 6.5 m, got {prev_x}"
    );

    // 2. Heavy vehicle in either F or R requires 8.5 m display gap (x >= 10.625 m when d_r = 0).
    for (f_kind, r_kind) in [
        (VehicleKind::Heavy, VehicleKind::Car),
        (VehicleKind::Car, VehicleKind::Heavy),
        (VehicleKind::Heavy, VehicleKind::Heavy),
    ] {
        let mut d = rear_display::SideDisplay::default();
        let mut s = [
            None,
            None,
            Some(EngineSlot {
                s: 4.0,
                x: 4.0,
                kind: f_kind,
                ..base_front
            }),
            None,
            Some(EngineSlot {
                s: 0.,
                x: 0.,
                kind: r_kind,
                ..base_rear
            }),
        ];
        d.update(0.0, 1, false, [None; 5], &mut s);
        let gap = 0.8 * s[2].unwrap().x + 0.8 * (-s[4].unwrap().x).max(0.);
        assert!(
            (gap - 8.5).abs() < 1e-6,
            "heavy pair ({f_kind:?}, {r_kind:?}) gap must be 8.5 m, got {gap}"
        );
    }

    // 3. No 1-tick jump when R suddenly appears next to an already-displayed F, or suddenly disappears.
    let mut smooth = rear_display::SideDisplay::default();
    let mut prev = [None; 5];
    // F alone at x = 3.5 m (d_f = 2.8 m) for 3 ticks.
    for i in 0..3 {
        let mut s = [
            None,
            None,
            Some(EngineSlot {
                s: 3.5,
                x: 3.5,
                kind: VehicleKind::Car,
                ..base_front
            }),
            None,
            None,
        ];
        smooth.update(i as f64 * STEP, 1, false, prev, &mut s);
        assert!((s[2].unwrap().x - 3.5).abs() < 1e-9);
        prev = s;
    }
    // R suddenly appears at x = 0 m: F must ramp smoothly (<= 1.0 m/tick map = 0.8 m/tick display) to 8.125 m.
    let mut last_x = 3.5;
    for i in 3..15 {
        let mut s = [
            None,
            None,
            Some(EngineSlot {
                s: 3.5,
                x: 3.5,
                kind: VehicleKind::Car,
                ..base_front
            }),
            None,
            Some(EngineSlot {
                s: 0.,
                x: 0.,
                kind: VehicleKind::Car,
                ..base_rear
            }),
        ];
        smooth.update(i as f64 * STEP, 1, false, prev, &mut s);
        let x = s[2].unwrap().x;
        let step_disp = 0.8 * (x - last_x).abs();
        assert!(
            step_disp <= 0.8001,
            "R appearance caused 1-tick spike: {step_disp} m display at tick {i}"
        );
        assert!(x >= last_x - 1e-9, "F must ramp monotonically upward");
        last_x = x;
        prev = s;
    }
    assert!(
        (0.8 * last_x - 6.5).abs() < 1e-6,
        "F must reach 6.5 m display, got {}",
        0.8 * last_x
    );

    // R suddenly disappears: F must glide smoothly back to 3.5 m without 1-tick drop.
    for i in 15..65 {
        let mut s = [
            None,
            None,
            Some(EngineSlot {
                s: 3.5,
                x: 3.5,
                kind: VehicleKind::Car,
                ..base_front
            }),
            None,
            None,
        ];
        smooth.update(i as f64 * STEP, 1, false, prev, &mut s);
        let x = s[2].unwrap().x;
        let step_disp = 0.8 * (x - last_x).abs();
        assert!(
            step_disp <= 0.25,
            "R disappearance caused 1-tick drop: {step_disp} m display at tick {i}"
        );
        assert!(x <= last_x + 1e-9, "F must return monotonically");
        last_x = x;
        prev = s;
    }
    assert!(
        (last_x - 3.5).abs() < 0.05,
        "F must settle back to physical 3.5 m, got {last_x}"
    );

    // 4. Single-vehicle origin crossing (MapWorld origin-anchored x = 0.0) must NOT be interfered with.
    let mut single = rear_display::SideDisplay::default();
    let mut prev = [None; 5];
    let mut s0 = [
        None,
        None,
        Some(EngineSlot {
            s: 0.2,
            x: 0.2,
            v_s: -3.0,
            ..base_front
        }),
        None,
        None,
    ];
    single.update(0.0, 1, false, prev, &mut s0);
    assert!((s0[2].unwrap().x - 0.2).abs() < 1e-9);
    prev = s0;
    let mut s1 = [
        None,
        None,
        None,
        None,
        Some(EngineSlot {
            s: 0.0,
            x: 0.0,
            rear_animated: true,
            v_s: -3.0,
            ..base_front
        }),
    ];
    single.update(STEP, 1, false, prev, &mut s1);
    assert!(s1[2].is_none());
    assert_eq!(
        s1[4].unwrap().x,
        0.0,
        "single-car origin-anchored tick must remain exact 0.0 m"
    );

    // 5. Fast-passing F approaching 0 m while R is already receding behind ego:
    //    F keeps its physical trajectory to 0 m (no handoff jump) while R opens the gap rearward.
    let mut passing = rear_display::SideDisplay::default();
    let mut prev = [None; 5];
    let mut last_rx = -0.2;
    for i in 0..10 {
        let fx = 3.2 - 0.32 * i as f64;
        let rx = -0.2 - 0.30 * i as f64;
        let mut s = [
            None,
            None,
            Some(EngineSlot {
                s: fx,
                x: fx,
                v_s: -6.4,
                kind: VehicleKind::Car,
                ..base_front
            }),
            None,
            Some(EngineSlot {
                s: rx,
                x: rx,
                v_s: -6.0,
                kind: VehicleKind::Car,
                ..base_rear
            }),
        ];
        passing.update(i as f64 * STEP, 1, false, prev, &mut s);
        assert!(
            (s[2].unwrap().x - fx).abs() < 1e-9,
            "fast-passing F must not be held away from 0 m"
        );
        let cur_rx = s[4].unwrap().x;
        assert!(cur_rx <= rx + 1e-9, "receding R must open gap rearward");
        if i > 0 {
            assert!(
                0.8 * (last_rx - cur_rx).abs() <= 0.85,
                "R rearward ramp must stay smooth"
            );
        }
        last_rx = cur_rx;
        prev = s;
    }
}

#[test]
fn bsd_hold_hands_off_near_overtake_despite_distant_lf_occupant() {
    let mut engine = MapEngine::default();
    confirm(&mut engine, &[radar(210, 42.0, -3.5, 1.0)]);
    let far_front = engine.displayed[1].unwrap();

    for cand_s in [4.7_f64, 7.5_f64] {
        let mut display = rear_display::SideDisplay::default();
        let mut prev = [None; 5];

        // 1. BSD ON (0..3.0 s) while a distant car occupies LF at 42 m.
        for i in 0..60 {
            let mut slots = [
                None,
                Some(EngineSlot {
                    s: 42.0,
                    x: 42.0,
                    v_s: 1.0,
                    ..far_front
                }),
                None,
                None,
                None,
            ];
            display.update(i as f64 * STEP, 0, true, prev, &mut slots);
            prev = slots;
        }

        // 2. BSD OFF for +1.5 s (ticks 60..90, inside 3.0 s hold) with distant LF still at 42 m.
        for i in 60..90 {
            let mut slots = [
                None,
                Some(EngineSlot {
                    s: 42.0,
                    x: 42.0,
                    v_s: 1.0,
                    ..far_front
                }),
                None,
                None,
                None,
            ];
            display.update(i as f64 * STEP, 0, false, prev, &mut slots);
            assert_eq!(slots[3].unwrap().obj_id, 0);
            assert!((slots[3].unwrap().x - (-10.)).abs() < 0.1);
            prev = slots;
        }

        // 3. Near overtaking vehicle (s = 4.7 m or 7.5 m) supersedes distant LF during hold:
        //    BsdOnly must clear immediately and hand off 1 vehicle (-10 m -> 0 m -> LF).
        let near_vid = far_front.obj_id + 100;
        let mut join_xs = Vec::new();
        let mut saw_origin = false;
        let mut saw_lf = false;
        for i in 90..120 {
            let x = cand_s + (i - 90) as f64 * 0.15;
            let cand = EngineSlot {
                obj_id: near_vid,
                s: x,
                x,
                v_s: 3.0,
                radar_seen: true,
                ..far_front
            };
            let mut slots = [None, Some(cand), None, None, None];
            display.update(i as f64 * STEP, 0, false, prev, &mut slots);
            // Zero duplicate ticks (never both LF and LR at once) and BsdOnly immediately gone.
            assert!(
                slots[1].is_none() || slots[3].is_none(),
                "cand_s={cand_s} tick {i}: duplicate LF+LR during handoff",
            );
            assert!(
                slots[3].is_none_or(|r| r.obj_id != 0),
                "cand_s={cand_s} tick {i}: BsdOnly must clear immediately on handoff",
            );
            let active = slots[1]
                .or(slots[3])
                .expect("single vehicle must stay visible");
            assert_eq!(active.obj_id, near_vid);
            if active.x == 0. {
                saw_origin = true;
            }
            if slots[1].is_some() {
                saw_lf = true;
            }
            join_xs.push(active.x);
            prev = slots;
        }
        assert!(
            (join_xs[0] - (-10.)).abs() < 0.1,
            "cand_s={cand_s}: FrontJoin must start from held 8 m (-10 m map), got {}",
            join_xs[0],
        );
        assert!(
            saw_origin,
            "cand_s={cand_s}: FrontJoin must cross exact 0 m"
        );
        assert!(saw_lf, "cand_s={cand_s}: FrontJoin must complete into LF");
        assert!(
            join_xs.windows(2).all(|w| w[1] >= w[0] - 1e-9),
            "cand_s={cand_s}: handoff must advance monotonically without retreat",
        );
    }
}

#[test]
fn bsd_retreating_after_hold_does_not_jump_forward_on_new_lf() {
    let mut engine = MapEngine::default();
    confirm(&mut engine, &[radar(211, 4.5, -3.5, 3.0)]);
    let cand_base = engine.displayed[1].unwrap();

    let mut display = rear_display::SideDisplay::default();
    let mut prev = [None; 5];

    // 1. BSD ON (0..3.0 s): BsdOnly reaches -10 m (8 m display).
    for i in 0..60 {
        let mut slots = [None; 5];
        display.update(i as f64 * STEP, 0, true, prev, &mut slots);
        prev = slots;
    }

    // 2. BSD OFF for +3.5 s (ticks 60..130): 3.0 s hold finishes and LR starts retreating behind -10 m.
    for i in 60..130 {
        let mut slots = [None; 5];
        display.update(i as f64 * STEP, 0, false, prev, &mut slots);
        prev = slots;
    }
    let retreat_start_x = prev[3].expect("LR must still be retreating at +3.5 s").x;
    assert!(
        retreat_start_x < -10.5,
        "LR must already be retreating behind -10 m at +3.5 s, got {retreat_start_x}",
    );

    // 3. New close LF appears while LR is retreating: from_bsd must NOT fire.
    //    LF appears directly in front; LR keeps retreating monotonically until it clears.
    let mut rear_xs = vec![retreat_start_x];
    let mut rear_cleared = false;
    for i in 130..240 {
        let x = 4.5 + (i - 130) as f64 * 0.15;
        let cand = EngineSlot {
            obj_id: cand_base.obj_id + 100,
            s: x,
            x,
            v_s: 3.0,
            radar_seen: true,
            ..cand_base
        };
        let mut slots = [None, Some(cand), None, None, None];
        display.update(i as f64 * STEP, 0, false, prev, &mut slots);
        let lf = slots[1].expect("LF must appear directly without being pulled into FrontJoin");
        assert_eq!(lf.obj_id, cand.obj_id);
        assert!(
            lf.x >= x - 1e-6,
            "LF must not be pulled back to 0 m: {} vs {x}",
            lf.x
        );
        if let Some(lr) = slots[3] {
            assert_eq!(
                lr.obj_id, 0,
                "LR must remain retreating BsdOnly, not FrontJoin"
            );
            assert!(
                lr.x <= *rear_xs.last().unwrap() + 1e-9,
                "retreating LR must never jump forward at tick {i}: {} -> {}",
                rear_xs.last().unwrap(),
                lr.x,
            );
            rear_xs.push(lr.x);
        } else {
            rear_cleared = true;
        }
        prev = slots;
    }
    assert!(
        rear_cleared,
        "retreating LR must finish retreating and clear"
    );
}

#[test]
fn consecutive_bsd_overtakes_under_continuous_blind_both_hand_off() {
    let mut engine = MapEngine::default();
    confirm(&mut engine, &[radar(212, 5.0, -3.5, 3.0)]);
    let base = engine.displayed[1].unwrap();
    let mut display = rear_display::SideDisplay::default();
    let mut prev = [None; 5];

    // Car 1 enters BSD (ticks 0..40) and hands off while blind stays continuously true for Car 2.
    for i in 0..40 {
        let mut slots = [None; 5];
        display.update(i as f64 * STEP, 0, true, prev, &mut slots);
        prev = slots;
    }
    let car1_vid = base.obj_id + 10;
    for i in 40..65 {
        let x = 5.0 + (i - 40) as f64 * 0.25;
        let car1 = EngineSlot {
            obj_id: car1_vid,
            s: x,
            x,
            v_s: 5.0,
            radar_seen: true,
            ..base
        };
        let mut slots = [None, Some(car1), None, None, None];
        display.update(i as f64 * STEP, 0, true, prev, &mut slots);
        prev = slots;
    }
    // Car 1 is now far ahead (> 20 m); blind stayed true continuously for Car 2, then turns OFF.
    for i in 65..125 {
        let x = 22.0 + (i - 65) as f64 * 0.2;
        let car1 = EngineSlot {
            obj_id: car1_vid,
            s: x,
            x,
            v_s: 4.0,
            radar_seen: true,
            ..base
        };
        let mut slots = [None, Some(car1), None, None, None];
        display.update(i as f64 * STEP, 0, i < 105, prev, &mut slots);
        prev = slots;
    }
    assert_eq!(
        prev[3].unwrap().obj_id,
        0,
        "Car 2 BsdOnly must be holding at -10 m"
    );

    // Car 2 emerges at s = 4.9 m during 3 s hold: must hand off cleanly instead of being dropped.
    let car2_vid = base.obj_id + 20;
    let mut saw_rear_join = false;
    let mut saw_origin = false;
    for i in 125..150 {
        let x = 4.9 + (i - 125) as f64 * 0.15;
        let car2 = EngineSlot {
            obj_id: car2_vid,
            s: x,
            x,
            v_s: 3.0,
            radar_seen: true,
            ..base
        };
        let mut slots = [None, Some(car2), None, None, None];
        display.update(i as f64 * STEP, 0, false, prev, &mut slots);
        assert!(
            slots[1].is_none() || slots[3].is_none(),
            "Car 2 handoff must have 0 duplicate ticks"
        );
        if let Some(r) = slots[3] {
            assert_eq!(r.obj_id, car2_vid);
            saw_rear_join = true;
        }
        if slots[1].is_some_and(|f| f.x == 0.) {
            saw_origin = true;
        }
        prev = slots;
    }
    assert!(
        saw_rear_join && saw_origin,
        "Car 2 must complete BsdOnly -> FrontJoin -> 0 m -> LF"
    );
}

#[test]
fn world_spine_lock_auto_and_manual_blinker_and_coshifting() {
    use crate::input::model_v2::Line;

    let mut engine = MapEngine::default();
    let straight = ps(&[(0., 0.), (15., 0.), (30., 0.), (50., 0.), (70., 0.)]);
    let s_curve_right = ps(&[(0., 0.), (15., 0.6), (30., 1.8), (50., 3.1), (70., 3.4)]);
    let model_straight = Model {
        lane_lines: [-5.25, -1.75, 1.75, 5.25]
            .map(|y| Line {
                x: vec![0., 60.],
                y: vec![y, y],
            })
            .into(),
        lane_line_probs: vec![0.95; 4],
        road_edges: vec![
            Line {
                x: vec![0., 60.],
                y: vec![-2.8, -2.8],
            },
            Line {
                x: vec![0., 60.],
                y: vec![6.0, 6.0],
            },
        ],
    };
    let pts = [radar(10, 45., 0., 0.), radar(20, 45., 3.5, 0.)];

    // Establish straight cruise + left barrier at d = -2.8 m.
    for tick in 0..15 {
        let mut entry = input(tick, &pts);
        entry.speed = 18.0;
        entry.road = Some(RoadObservation {
            time: entry.time,
            path: &straight,
            lines: Some(&model_straight),
            road_edge_stds: [0.3, 0.3],
            changing_lanes: false,
            meta: ModelMeta::default(),
        });
        let out = engine.step(entry);
        if tick >= 8 {
            assert_eq!(out.slots[0].unwrap().last_track_id, Some(10));
            assert_eq!(out.slots[2].unwrap().last_track_id, Some(20));
        }
    }

    // Manual right blinker (laneChangeState == 0!) with S-curve preview while ego has NOT crossed yet:
    // World-Spine Lock must prevent FF(10) and RF(20) from swapping!
    for tick in 15..25 {
        let mut entry = input(tick, &pts);
        entry.speed = 18.0;
        entry.blinkers = [false, true];
        entry.steering_pressed = true;
        entry.road = Some(RoadObservation {
            time: entry.time,
            path: &s_curve_right,
            lines: Some(&model_straight),
            road_edge_stds: [0.3, 0.3],
            changing_lanes: false,
            meta: ModelMeta::default(),
        });
        let out = engine.step(entry);
        assert_eq!(
            out.slots[0].unwrap().last_track_id,
            Some(10),
            "FF must not swap before crossing at tick {tick}"
        );
        assert_eq!(
            out.slots[2].unwrap().last_track_id,
            Some(20),
            "RF must not swap before crossing at tick {tick}"
        );
        assert!(
            engine.previous.as_ref().unwrap().is_locked(),
            "manual blinker must engage World-Spine Lock"
        );
    }

    // Verify BarrierMap co-shift when crossing into right lane (delta_d = -3.5 m moves left wall from -2.8 to -6.3 m).
    let wall_before = engine
        .barrier
        .has_wall_at(0, 20.0)
        .expect("left wall should be confirmed");
    engine.barrier.shift_lateral(-3.5);
    let wall_after = engine
        .barrier
        .has_wall_at(0, 20.0)
        .expect("left wall should stay confirmed after co-shift");
    assert!((wall_after - (wall_before - 3.5)).abs() < 1e-6);
}

#[test]
fn ic_split_merge_width_freeze_and_anchor() {
    use crate::input::model_v2::Line;

    let mut mem = road_frame::RoadFrameMemory::default();
    let straight = ps(&[(0., 0.), (20., 0.), (40., 0.), (60., 0.)]);
    let pose = PoseAt::default();

    // Establish normal 3.5 m lane first.
    let normal = Model {
        lane_lines: [-5.25, -1.75, 1.75, 5.25]
            .map(|y| Line {
                x: vec![0., 60.],
                y: vec![y, y],
            })
            .into(),
        lane_line_probs: vec![0.95; 4],
        road_edges: Vec::new(),
    };
    let (f0, _) = RoadFrame::build(
        road_frame::RoadBuildInput {
            now: 0.0,
            dt: 0.05,
            speed: 15.0,
            yaw: Some(0.0),
            blinkers: [false; 2],
            steering_pressed: false,
            road: Some(RoadObservation {
                time: 0.0,
                path: &straight,
                lines: Some(&normal),
                road_edge_stds: [f32::INFINITY; 2],
                changing_lanes: false,
                meta: ModelMeta::default(),
            }),
            model_pose: pose,
            ego: pose,
            previous_pose: pose,
            previous: None,
        },
        std::iter::empty(),
        &mut mem,
    );
    assert!((f0.lane_width() - 3.5).abs() < 0.05);

    // IC/JC split pocket: w = 5.4 m (486--21 / 488--82) with high probs -> width MUST freeze <= 3.85 m!
    let pocket = Model {
        lane_lines: vec![
            Line {
                x: vec![0., 60.],
                y: vec![-5.25, -5.25],
            },
            Line {
                x: vec![0., 60.],
                y: vec![-1.75, -1.75],
            },
            Line {
                x: vec![0., 60.],
                y: vec![3.65, 5.5],
            },
            Line {
                x: vec![0., 60.],
                y: vec![7.5, 9.0],
            },
        ],
        lane_line_probs: vec![0.9, 0.9, 0.85, 0.8],
        road_edges: Vec::new(),
    };
    let mut prev = f0;
    for i in 1..20 {
        let (f, _) = RoadFrame::build(
            road_frame::RoadBuildInput {
                now: i as f64 * 0.05,
                dt: 0.05,
                speed: 15.0,
                yaw: Some(0.0),
                blinkers: [false; 2],
                steering_pressed: false,
                road: Some(RoadObservation {
                    time: i as f64 * 0.05,
                    path: &straight,
                    lines: Some(&pocket),
                    road_edge_stds: [f32::INFINITY; 2],
                    changing_lanes: false,
                    meta: ModelMeta::default(),
                }),
                model_pose: pose,
                ego: pose,
                previous_pose: pose,
                previous: Some((&prev, pose)),
            },
            std::iter::empty(),
            &mut mem,
        );
        assert!(
            f.lane_width() <= 3.85,
            "IC pocket expanded width to {}",
            f.lane_width()
        );
        prev = f;
    }
}

#[test]
fn sharp_turn_90deg_tangent_cap_no_arc_curl() {
    let mut mem = road_frame::RoadFrameMemory::default();
    let pose = PoseAt::default();
    // 90-degree right turn path ending around s_valid ~ 14 m with steep curvature.
    let turn_path = ps(&[
        (0.0, 0.0),
        (3.0, 0.5),
        (6.0, 1.9),
        (8.5, 4.2),
        (10.0, 7.5),
        (10.8, 11.2),
    ]);
    let (frame, _) = RoadFrame::build(
        road_frame::RoadBuildInput {
            now: 0.0,
            dt: 0.05,
            speed: 4.0,
            yaw: Some(-0.32), // right turn
            blinkers: [false, true],
            steering_pressed: true,
            road: Some(RoadObservation {
                time: 0.0,
                path: &turn_path,
                lines: None,
                road_edge_stds: [f32::INFINITY; 2],
                changing_lanes: false,
                meta: ModelMeta {
                    desire: 2,
                    ..ModelMeta::default()
                },
            }),
            model_pose: pose,
            ego: pose,
            previous_pose: pose,
            previous: None,
        },
        std::iter::empty(),
        &mut mem,
    );
    assert!(
        frame.max_abs_tangent_rad() <= road_frame::MAX_TANGENT_RAD + 1e-6,
        "tangent exceeded 75 deg: {:.2} deg",
        frame.max_abs_tangent_rad().to_degrees()
    );
    // Extrapolated spine must never curl backward in x!
    let mut prev_x = 0.0;
    for s in [5.0, 10.0, 15.0, 20.0, 30.0, 40.0, 60.0] {
        let (x, _) = frame.cartesian(s, 0.0);
        assert!(
            x.is_finite() && x >= prev_x,
            "arc curled backward at s={s}: x={x} < {prev_x}"
        );
        prev_x = x;
    }
}

#[test]
fn stop_then_turn_discards_stale_straight_spine() {
    let mut mem = road_frame::RoadFrameMemory::default();
    let pose0 = PoseAt::default();
    // 1. Build straight 50 m WorldSpineMemory before stop.
    let straight = ps(&[(0., 0.), (10., 0.), (20., 0.), (35., 0.), (50., 0.)]);
    let (f0, _) = RoadFrame::build(
        road_frame::RoadBuildInput {
            now: 0.0,
            dt: 0.05,
            speed: 5.0,
            yaw: Some(0.0),
            blinkers: [false; 2],
            steering_pressed: false,
            road: Some(RoadObservation {
                time: 0.0,
                path: &straight,
                lines: None,
                road_edge_stds: [f32::INFINITY; 2],
                changing_lanes: false,
                meta: ModelMeta::default(),
            }),
            model_pose: pose0,
            ego: pose0,
            previous_pose: pose0,
            previous: None,
        },
        std::iter::empty(),
        &mut mem,
    );
    assert!(mem.world_spine.is_some());

    // 2. Stopped in same lane (collapsed path) -> memory MUST be preserved!
    let collapsed = ps(&[(0., 0.), (0.4, 0.0)]);
    let (f_stop, _) = RoadFrame::build(
        road_frame::RoadBuildInput {
            now: 1.0,
            dt: 0.05,
            speed: 0.0,
            yaw: Some(0.0),
            blinkers: [false; 2],
            steering_pressed: false,
            road: Some(RoadObservation {
                time: 1.0,
                path: &collapsed,
                lines: None,
                road_edge_stds: [f32::INFINITY; 2],
                changing_lanes: false,
                meta: ModelMeta::default(),
            }),
            model_pose: pose0,
            ego: pose0,
            previous_pose: pose0,
            previous: Some((&f0, pose0)),
        },
        std::iter::empty(),
        &mut mem,
    );
    assert!(
        mem.world_spine.is_some(),
        "same-lane stop must keep WorldSpineMemory"
    );
    assert!(f_stop.cartesian(30., 0.).1.abs() < 0.2);

    // 3. Left-turn departure (48a--04): short left-curving path -> compatibility gate MUST discard stale straight memory!
    let left_turn = ps(&[(0., 0.), (3., -0.5), (6., -2.2), (8.5, -5.0)]);
    let (f_turn, _) = RoadFrame::build(
        road_frame::RoadBuildInput {
            now: 2.0,
            dt: 0.05,
            speed: 3.5,
            yaw: Some(0.25),
            blinkers: [true, false],
            steering_pressed: true,
            road: Some(RoadObservation {
                time: 2.0,
                path: &left_turn,
                lines: None,
                road_edge_stds: [f32::INFINITY; 2],
                changing_lanes: false,
                meta: ModelMeta {
                    desire: 1,
                    ..ModelMeta::default()
                },
            }),
            model_pose: pose0,
            ego: pose0,
            previous_pose: pose0,
            previous: Some((&f_stop, pose0)),
        },
        std::iter::empty(),
        &mut mem,
    );
    assert!(
        mem.world_spine.is_none(),
        "stale straight spine must be discarded on turn departure"
    );
    assert!(
        f_turn.cartesian(20., 0.).1 < -6.0,
        "turn extrapolation must continue left, not zigzag back to y=0"
    );
}

#[test]
fn barrier_map_w1_lane_exclusion_and_mirror_ghost_rejection() {
    use crate::input::model_v2::Line;

    // 1. Invariant W1: 7 stopped cars lined up in left adjacent lane (d = -2.55 m, roadEdge = -8.5 m)
    //    must NEVER form a wall inside the drivable lane (488--59).
    let mut barrier = BarrierMap::default();
    let pose = PoseAt::default();
    let frame = RoadFrame::new(
        &[(0., 0.), (60., 0.)],
        None,
        pose,
        pose,
        std::iter::empty(),
        false,
    );
    let model_city = Model {
        lane_lines: [-4.62, -1.75, 1.75, 4.92]
            .map(|y| Line {
                x: vec![0., 60.],
                y: vec![y, y],
            })
            .into(),
        lane_line_probs: vec![0.8, 0.9, 0.9, 0.8],
        road_edges: vec![
            Line {
                x: vec![0., 60.],
                y: vec![-8.55, -8.55],
            },
            Line {
                x: vec![0., 60.],
                y: vec![6.31, 6.31],
            },
        ],
    };
    let straight = ps(&[(0., 0.), (60., 0.)]);
    let queue_radar: Vec<RawPoint> = (0..7)
        .map(|i| {
            let mut p = radar(200 + i, 10. + i as f32 * 6.0, -2.55, -3.5);
            p.motion_state = 1;
            p
        })
        .collect();
    for tick in 0..20 {
        let now = tick as f64 * STEP;
        barrier.update(
            now,
            STEP,
            3.5,
            Some(0.0),
            &frame,
            Some(RoadObservation {
                time: now,
                path: &straight,
                lines: Some(&model_city),
                road_edge_stds: [0.91, 1.12],
                changing_lanes: false,
                meta: ModelMeta::default(),
            }),
            pose,
            pose,
            &queue_radar,
            &[],
            &[],
        );
    }
    // No wall may exist inside the left drivable lane around d = -2.55 m.
    for s in [10., 20., 30., 40.] {
        if let Some(d_w) = barrier.has_wall_at(0, s) {
            assert!(
                d_w.abs() >= 6.0,
                "false wall formed inside drivable lane at s={s}: d_wall={d_w}"
            );
        }
    }

    // 2. Mirror reflection ghost across highway median wall (d_wall = -2.3 m, interior FF at d = 0.0 -> mirror at -4.6 m).
    let mut engine = MapEngine::default();
    let model_hwy = Model {
        lane_lines: [-5.25, -1.75, 1.75, 5.25]
            .map(|y| Line {
                x: vec![0., 60.],
                y: vec![y, y],
            })
            .into(),
        lane_line_probs: vec![0.1, 0.9, 0.9, 0.1],
        road_edges: vec![
            Line {
                x: vec![0., 60.],
                y: vec![-2.3, -2.3],
            },
            Line {
                x: vec![0., 60.],
                y: vec![5.5, 5.5],
            },
        ],
    };
    for tick in 0..20 {
        let pts = [radar(301, 35.0, 0.0, 0.0), radar(302, 35.5, -4.6, 0.0)];
        let mut entry = input(tick, &pts);
        entry.speed = 25.0;
        entry.road = Some(RoadObservation {
            time: entry.time,
            path: &straight,
            lines: Some(&model_hwy),
            road_edge_stds: [0.25, 1.4],
            changing_lanes: false,
            meta: ModelMeta::default(),
        });
        let out = engine.step(entry);
        if tick >= 8 {
            assert_eq!(out.slots[0].unwrap().last_track_id, Some(301));
            assert!(
                out.slots[1].is_none(),
                "mirror ghost across median must be rejected at tick {tick}"
            );
        }
    }
}

#[test]
fn oncoming_vehicle_blocked_in_ff_and_side_lanes() {
    let mut engine = MapEngine::default();
    let pts = [radar(401, 25.0, 0.0, -5.0), radar(402, 20.0, -3.5, -4.5)];
    for tick in 0..15 {
        let mut entry = input(tick, &pts);
        entry.speed = 2.0; // v_abs = -3.0 and -2.5 < -0.9 m/s!
        entry.lead = Some((
            entry.time,
            DisplayLead {
                motion: (25.0, 0.0, -5.0),
                measured_track: Some(401),
                model_prob: 0.95,
            },
        ));
        let out = engine.step(entry);
        assert!(
            out.slots[0].is_none(),
            "oncoming vehicle must never enter FF at tick {tick}"
        );
        assert!(
            out.slots[1].is_none(),
            "oncoming vehicle must never enter LF at tick {tick}"
        );
    }
}

#[test]
fn zero_doppler_stationary_hold_and_first_vision_confirm() {
    let mut engine = MapEngine::default();
    let mut stopped = radar(501, 9.0, -3.5, 0.0);
    stopped.motion_state = 1;
    let pts = [stopped];
    // Establish radar track for 10 ticks, then confirm on the VERY FIRST >= 0.48 vision frame.
    for tick in 0..200 {
        let radar_in: &[RawPoint] = if tick < 15 { &pts } else { &[] };
        let mut entry = input(tick, radar_in);
        entry.speed = 0.0;
        // First vision frame at tick 10 (conf=0.50), then sparse GPU camera refresh every 40 ticks (2.0 s).
        let vis = (tick == 10 || (tick >= 40 && tick % 40 == 0)).then_some(VisionObservation {
            time: entry.time,
            x: 9.0,
            y: -3.5,
            kind: VehicleKind::Car,
            confidence: 0.50,
            side_camera: None,
            position: true,
        });
        entry.vision = vis.as_slice();
        let out = engine.step(entry);
        if tick < 40 {
            assert!(
                out.slots[1].is_none(),
                "single stationary vision box must not confirm before second independent capture at tick {tick}"
            );
        } else {
            assert!(
                out.slots[1].is_some(),
                "zero-Doppler stopped adjacent car must confirm on second capture (2.0 s) and stay visible at tick {tick}"
            );
        }
    }
}

#[test]
fn origin_crossing_first_tick_anchors_x_zero_and_rear_animated() {
    let mut engine = MapEngine::default();
    let mut saw_origin_anchor = false;
    let mut saw_receding = false;
    // Fast passing adjacent car (v_s = -20.0 m/s) crosses s = 0 m.
    for tick in 0..55 {
        let x = 20.0 - tick as f32 * 1.0;
        let pts = [radar(502, x, 3.5, -20.0)];
        let mut entry = input(tick, if x >= 1.0 { &pts } else { &[] });
        entry.speed = 25.0;
        let out = engine.step(entry);
        if let Some(rr) = out.slots[4] {
            assert!(
                rr.rear_animated,
                "virtual rear slot must set rear_animated=true at tick {tick}"
            );
            if !saw_origin_anchor {
                assert_eq!(
                    rr.x, 0.0,
                    "first rear tick after 0 m crossing must anchor x = 0.0"
                );
                saw_origin_anchor = true;
            } else if rr.x < -2.0 {
                saw_receding = true;
            }
        }
    }
    assert!(
        saw_origin_anchor && saw_receding,
        "must anchor x=0.0 on first tick then recede"
    );
}

#[test]
fn fr_min_gap_opens_rearward_at_origin_and_slow_queue() {
    let mut engine = MapEngine::default();
    confirm(&mut engine, &[radar(503, 4.0, 3.5, 0.0)]);
    let base = engine.displayed[2].unwrap();
    let mut disp = rear_display::SideDisplay::default();
    // Rear at exact origin (x = 0.0) and front slowly closing (v_s = -1.2 < -0.5):
    // must open gap rearward without pushing front forward.
    let mut slots = [
        None,
        None,
        Some(EngineSlot {
            obj_id: base.obj_id,
            s: 3.5,
            x: 3.5,
            v_s: -1.2,
            kind: VehicleKind::Car,
            ..base
        }),
        None,
        Some(EngineSlot {
            obj_id: base.obj_id + 1,
            s: 0.0,
            x: 0.0,
            v_s: -1.5,
            rear_animated: true,
            kind: VehicleKind::Car,
            ..base
        }),
    ];
    disp.update(0.0, 1, false, [None; 5], &mut slots);
    assert!(
        (slots[2].unwrap().x - 3.5).abs() < 1e-9,
        "front car must not be pushed forward"
    );
    let rx = slots[4].unwrap().x;
    assert!(
        rx < -4.0,
        "rear car must open gap rearward from origin, got {rx}"
    );
    let gap = 0.8 * slots[2].unwrap().x + 0.8 * (-rx);
    assert!(
        (gap - 6.5).abs() < 1e-6,
        "display gap must be 6.5 m, got {gap}"
    );
}

#[test]
fn bsd_front_join_replaces_far_front_vehicle() {
    let mut engine = MapEngine::default();
    confirm(&mut engine, &[radar(504, 45.0, -3.5, 0.0)]);
    let far_lf = engine.displayed[1].unwrap();
    let mut disp = rear_display::SideDisplay::default();

    // Activate BSD for 10 ticks while far LF (45 m) is displayed.
    let mut prev = [None, Some(far_lf), None, None, None];
    for i in 0..10 {
        let mut s = [None, Some(far_lf), None, None, None];
        disp.update(i as f64 * STEP, 0, true, prev, &mut s);
        prev = s;
    }
    // New overtaking vehicle appears at s = 6.0 m (v_s = +3.0 m/s) while far LF was at 45 m (> 6 + 10 m).
    let overtake = EngineSlot {
        obj_id: far_lf.obj_id + 1,
        s: 6.0,
        x: 6.0,
        v_s: 3.0,
        radar_seen: true,
        ..far_lf
    };
    let mut s = [None, Some(overtake), None, None, None];
    disp.update(10.0 * STEP, 0, true, prev, &mut s);
    // FrontJoin must take over in LR animating toward 0 m (not jump straight to 6 m while leaving BSD).
    let lr = s[3].expect("FrontJoin must animate overtaking car from BSD to origin");
    assert_eq!(lr.obj_id, overtake.obj_id);
    assert!(
        lr.rear_animated && lr.x < 0.0,
        "FrontJoin must start behind origin, got {}",
        lr.x
    );
    assert!(
        s[1].is_none(),
        "LF must stay empty until FrontJoin reaches origin"
    );
}

#[test]
fn intersection_turn_resets_lock_and_no_lane_blocks_reentry() {
    use crate::input::model_v2::Line;

    let mut engine = MapEngine::default();
    let straight = ps(&[(0., 0.), (15., 0.), (30., 0.), (50., 0.)]);
    let model_with_lanes = Model {
        lane_lines: [-5.25, -1.75, 1.75, 5.25]
            .map(|y| Line {
                x: vec![0., 60.],
                y: vec![y, y],
            })
            .into(),
        lane_line_probs: vec![0.9, 0.9, 0.9, 0.9],
        road_edges: vec![],
    };
    let model_no_lanes = Model {
        lane_lines: [-5.25, -1.75, 1.75, 5.25]
            .map(|y| Line {
                x: vec![0., 60.],
                y: vec![y, y],
            })
            .into(),
        lane_line_probs: vec![0.05, 0.10, 0.12, 0.05],
        road_edges: vec![],
    };

    // 1. Enter World-Spine Lock while cruising straight with blinker on.
    for tick in 0..8 {
        let mut entry = input(tick, &[]);
        entry.speed = 12.0;
        entry.blinkers = [false, tick >= 4];
        entry.road = Some(RoadObservation {
            time: entry.time,
            path: &straight,
            lines: Some(&model_with_lanes),
            road_edge_stds: [0.5, 0.5],
            changing_lanes: false,
            meta: ModelMeta::default(),
        });
        engine.step(entry);
    }
    assert!(
        engine.spine_locked(),
        "must lock during normal blinker lane change"
    );

    // 2. Intersection turn (v = 7.5 m/s < 8.5 && |yaw| = 0.20 > 0.12) immediately clears lock.
    let mut turn_entry = input(8, &[]);
    turn_entry.speed = 7.5;
    turn_entry.yaw = Some(-0.20);
    turn_entry.blinkers = [false, true];
    turn_entry.road = Some(RoadObservation {
        time: turn_entry.time,
        path: &straight,
        lines: Some(&model_no_lanes),
        road_edge_stds: [2.0, 2.0],
        changing_lanes: false,
        meta: ModelMeta::default(),
    });
    engine.step(turn_entry);
    assert!(
        !engine.spine_locked(),
        "intersection turn must immediately release World-Spine Lock"
    );

    // 3. Momentarily low yaw in no-lane intersection (probs[1,2] < 0.50) must NOT re-enter lock.
    let mut reentry = input(9, &[]);
    reentry.speed = 7.5;
    reentry.yaw = Some(-0.05);
    reentry.blinkers = [false, true];
    reentry.road = Some(RoadObservation {
        time: reentry.time,
        path: &straight,
        lines: Some(&model_no_lanes),
        road_edge_stds: [2.0, 2.0],
        changing_lanes: false,
        meta: ModelMeta::default(),
    });
    engine.step(reentry);
    assert!(
        !engine.spine_locked(),
        "no-lane zone must forbid World-Spine Lock re-entry"
    );
}


#[test]
fn front_join_completion_does_not_spawn_same_tick_bsd_only_rear() {
    // Regression for 15:42 (48e--8): when FrontJoin reaches origin_at while blind is still true,
    // slots[LR] must remain empty during JOIN_DURATION instead of spawning BsdOnly(-20 m) on the
    // exact same tick.
    let mut engine = MapEngine::default();
    confirm(&mut engine, &[radar(301, 4.5, -3.5, 4.0)]);
    let base = engine.displayed[1].unwrap();
    let mut display = rear_display::SideDisplay::default();
    let mut prev = [None; 5];

    for i in 0..45 {
        let mut slots = [None; 5];
        display.update(i as f64 * STEP, 0, true, prev, &mut slots);
        prev = slots;
    }
    let vid = base.obj_id + 50;
    let mut saw_origin_lf = false;
    for i in 45..65 {
        let x = 4.5 + (i - 45) as f64 * 0.25;
        let cand = EngineSlot { obj_id: vid, s: x, x, v_s: 5.0, radar_seen: true, ..base };
        let mut slots = [None, Some(cand), None, None, None];
        display.update(i as f64 * STEP, 0, true, prev, &mut slots);
        if slots[1].is_some_and(|f| f.obj_id == vid && f.x == 0.) {
            saw_origin_lf = true;
            assert!(
                slots[3].is_none(),
                "tick {i}: BsdOnly must not spawn on the exact FrontJoin origin tick"
            );
        }
        prev = slots;
    }
    assert!(saw_origin_lf, "FrontJoin must publish exact 0 m LF tick");
}

#[test]
fn standstill_vision_bias_after_radar_drop_does_not_kill_or_oscillate_lf() {
    // Regression for 15:47 (2A: LF drop after radar loss + closer vision) and
    // 17:36 (4: 9.5 s damped oscillation from 1 Hz vision alpha-beta v_s injection).
    let mut engine = MapEngine::default();
    let straight: Vec<PathSample> = (0..10).map(|i| PathSample::from((f64::from(i) * 10., 0.))).collect();
    let mut tick = 0u32;

    // 1. Confirm stopped LF car with radar at 4.9 m (motion_state=2 while arriving, then stopped)
    //    and 1 Hz vision at 3.2 m (within monocular range gate, matching 15:47/17:36 offset).
    for k in 0..30u32 {
        tick += 1;
        let mut r = radar(46, 4.9, -3.4, if k < 10 { 0.4 } else { 0.0 });
        r.motion_state = if k < 10 { 2 } else { 0 };
        let pts = [r];
        let mut entry = input(tick, &pts);
        entry.speed = 0.0;
        entry.road = Some(RoadObservation {
            time: entry.time,
            path: &straight,
            lines: None,
            road_edge_stds: [2.0, 2.0],
            changing_lanes: false,
            meta: ModelMeta::default(),
        });
        let vis = [VisionObservation {
            time: entry.time - 0.05,
            x: 3.2,
            y: -3.4,
            kind: VehicleKind::Car,
            confidence: 0.72,
            side_camera: None,
            position: true,
        }];
        entry.vision = if tick % 18 == 0 { &vis } else { &[] };
        engine.step(entry);
    }
    assert!(engine.displayed[1].is_some(), "LF must be confirmed before radar dropout");

    // 2. Radar drops out (zero-Doppler) for 20 seconds while 1 Hz vision stays steady at 3.2 m.
    //    LF must never drop (oncoming false-kill) and must converge monotonically without oscillation.
    let mut xs = Vec::new();
    for k in 0..400u32 {
        tick += 1;
        let mut entry = input(tick, &[]);
        entry.speed = 0.0;
        entry.road = Some(RoadObservation {
            time: entry.time,
            path: &straight,
            lines: None,
            road_edge_stds: [2.0, 2.0],
            changing_lanes: false,
            meta: ModelMeta::default(),
        });
        let vis = [VisionObservation {
            time: entry.time - 0.05,
            x: 3.2,
            y: -3.4,
            kind: VehicleKind::Car,
            confidence: 0.72,
            side_camera: None,
            position: true,
        }];
        entry.vision = if k % 19 == 5 { &vis } else { &[] };
        let out = engine.step(entry);
        let lf = out.slots[1].unwrap_or_else(|| panic!("LF dropped at dropout tick {k}"));
        xs.push(lf.x);
    }
    let min_x = xs.iter().copied().fold(f64::INFINITY, f64::min);
    let max_x = xs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    assert!(
        min_x >= 3.05 && max_x <= 5.0,
        "LF must converge monotonically from 4.9 m to 3.2 m without undershoot/oscillation: min={min_x:.3}, max={max_x:.3}"
    );
}

#[test]
fn standstill_inner_bumper_radar_does_not_pull_confirmed_rf_into_ff() {
    // Regression for 15:47 (2B): confirmed stopped RF car at d=+3.2 m matches a stationary
    // inner-corner radar echo at d=+1.60 m; non-holonomic standstill lock must preserve lane center.
    let mut engine = MapEngine::default();
    let straight: Vec<PathSample> = (0..10).map(|i| PathSample::from((f64::from(i) * 10., 0.))).collect();
    let mut tick = 0u32;

    // 1. Confirm RF via near-side vision at x=3.1 m, y=+3.2 m (right lane center).
    for k in 0..60u32 {
        tick += 1;
        let mut entry = input(tick, &[]);
        entry.speed = 0.0;
        entry.road = Some(RoadObservation {
            time: entry.time,
            path: &straight,
            lines: None,
            road_edge_stds: [2.0, 2.0],
            changing_lanes: false,
            meta: ModelMeta::default(),
        });
        let vis = [VisionObservation {
            time: entry.time - 0.05,
            x: 3.1,
            y: 3.2,
            kind: VehicleKind::Car,
            confidence: 0.78,
            side_camera: None,
            position: true,
        }];
        entry.vision = if k % 15 == 0 { &vis } else { &[] };
        engine.step(entry);
    }
    assert!(engine.displayed[2].is_some(), "RF must be confirmed before inner-corner radar");

    // 2. Stationary inner-corner radar (right-positive d = +1.60 m) appears for 10 seconds.
    for _ in 0..200 {
        tick += 1;
        let mut r = radar(34, 4.75, 1.60, 0.0);
        r.motion_state = 0;
        let pts = [r];
        let mut entry = input(tick, &pts);
        entry.speed = 0.0;
        entry.road = Some(RoadObservation {
            time: entry.time,
            path: &straight,
            lines: None,
            road_edge_stds: [2.0, 2.0],
            changing_lanes: false,
            meta: ModelMeta::default(),
        });
        let out = engine.step(entry);
        let rf = out.slots[2].expect("RF must remain displayed");
        assert!(
            rf.display_d >= 2.5,
            "RF must stay anchored in right lane instead of pulling onto FF: display_d={:.3}",
            rf.display_d
        );
    }
}

#[test]
fn standstill_vision_only_lf_does_not_expire_from_var_d_divergence() {
    // Regression for 17:27 (490--5): a 1 Hz vision-only stopped LF car at 3.0 m previously
    // bypassed the var_d.min(1.5) clamp via `if observed { continue; }` and was killed every 3.2 s.
    let mut engine = MapEngine::default();
    let straight: Vec<PathSample> = (0..10).map(|i| PathSample::from((f64::from(i) * 10., 0.))).collect();
    let mut tick = 0u32;
    let mut confirmed_vid = None;

    for k in 0..400u32 {
        tick += 1;
        let mut r_far = radar(38, 9.3, -3.4, 0.0);
        r_far.motion_state = 0;
        let pts = [r_far];
        let mut entry = input(tick, &pts);
        entry.speed = 0.0;
        entry.road = Some(RoadObservation {
            time: entry.time,
            path: &straight,
            lines: None,
            road_edge_stds: [2.0, 2.0],
            changing_lanes: false,
            meta: ModelMeta::default(),
        });
        let vis = [VisionObservation {
            time: entry.time - 0.05,
            x: 3.0,
            y: -3.4,
            kind: VehicleKind::Car,
            confidence: 0.78,
            side_camera: None,
            position: true,
        }];
        entry.vision = if k % 18 == 0 { &vis } else { &[] };
        let out = engine.step(entry);
        if k >= 55 {
            let lf = out.slots[1].unwrap_or_else(|| panic!("LF missing at tick {k}"));
            assert!(
                lf.x < 4.5,
                "tick {k}: near 3.0 m vision-only LF expired and jumped to far radar x={:.2}",
                lf.x
            );
            let vid = *confirmed_vid.get_or_insert(lf.obj_id);
            assert_eq!(lf.obj_id, vid, "tick {k}: LF vid churned {vid} -> {}", lf.obj_id);
        }
    }
}

#[test]
fn driving_overtake_vision_after_radar_loss_preserves_v_s_and_rear_transition() {
    // Regression for REVIEW_KO #1: normal driving overtake (30/-8, 15/-6, 12/+6 m/s)
    // must preserve relative speed v_s and LF->LR origin transition timing without damping.
    let straight: Vec<PathSample> = (0..12).map(|i| PathSample::from((f64::from(i) * 10., 0.))).collect();

    for (speed, v_rel, expected_lr_tick, expected_v_at_38) in [
        (30.0_f64, -8.0_f64, Some(43u32), -8.0_f64),
        (15.0_f64, -6.0_f64, Some(47u32), -6.0_f64),
        (12.0_f64, 6.0_f64, None, 6.0_f64),
    ] {
        let mut engine = MapEngine::default();
        let mut first_lr_tick = None;
        let mut v_s_at_38 = None;

        for tick in 1..=50u32 {
            let t = f64::from(tick) * STEP;
            let x = 5.1 + v_rel * (t - 1.5);
            let pts = if tick <= 27 && x > 0.1 {
                vec![radar(901, x as f32, -3.4, v_rel as f32)]
            } else {
                vec![]
            };
            let vis = if matches!(tick, 24 | 31 | 38) && x > 0.0 {
                vec![VisionObservation {
                    time: t,
                    x,
                    y: -3.4,
                    kind: VehicleKind::Car,
                    confidence: 0.85,
                    side_camera: None,
                    position: true,
                }]
            } else {
                vec![]
            };
            let mut entry = input(tick, &pts);
            entry.speed = speed;
            entry.road = Some(RoadObservation {
                time: t,
                path: &straight,
                lines: None,
                road_edge_stds: [2.0, 2.0],
                changing_lanes: false,
                meta: ModelMeta::default(),
            });
            entry.vision = &vis;
            let out = engine.step(entry);
            if tick == 38 {
                v_s_at_38 = out.slots[1].map(|s| s.v_s);
            }
            if first_lr_tick.is_none() && out.slots[3].is_some() {
                first_lr_tick = Some(tick);
            }
        }

        let got_v = v_s_at_38.unwrap_or_else(|| panic!("speed={speed} v_rel={v_rel}: LF missing at tick 38"));
        assert!(
            (got_v - expected_v_at_38).abs() <= 0.35,
            "speed={speed} v_rel={v_rel}: tick 38 v_s drifted to {got_v:.3} (expected ~{expected_v_at_38:.1})"
        );
        if let Some(exp_tick) = expected_lr_tick {
            assert_eq!(
                first_lr_tick,
                Some(exp_tick),
                "speed={speed} v_rel={v_rel}: LF->LR transition tick {first_lr_tick:?} != baseline {exp_tick}"
            );
        }
    }
}

#[test]
fn far_radar_track_cannot_punch_through_a_narrow_edge_backed_wall() {
    use super::barrier::WallBin;

    let mut engine = MapEngine::default();
    confirm(&mut engine, &[radar(40, 25., -2.5, 0.)]);
    let mut track = engine.tracker.objects[0].clone();
    track.moved = true;
    track.verified_travel = 3.;
    let frame = engine.previous.as_ref().unwrap();
    let pose = PoseAt::default();
    for (s, d, edge_backed, camera_fresh, expected) in [
        (30., -2.5, true, false, 5.),
        (25., -2.5, true, false, 3.),
        (30., -2.5, true, true, 3.),
        (30., -2.5, false, false, 3.),
        (30., -5.5, true, false, 3.),
    ] {
        track.s = s;
        track.d = d;
        track.camera_fresh = camera_fresh;
        let mut wall = BarrierMap::default();
        let idx = BarrierMap::bin_index(s).unwrap();
        wall.sides[0][idx] = WallBin {
            d_wall: d,
            log_odds: 5.,
            edge_backed,
            ..WallBin::default()
        };
        wall.update(
            1.,
            0.,
            10.,
            None,
            frame,
            None,
            pose,
            pose,
            &[],
            &[],
            std::slice::from_ref(&track),
        );
        assert_eq!(wall.sides[0][idx].log_odds, expected);
    }
}

fn barrier_test_road(edge: f32) -> Model {
    use crate::input::model_v2::Line;

    let line = |y| Line {
        x: vec![0., 70.],
        y: vec![y, y],
    };
    Model {
        lane_lines: [-5.2, -1.5, 1.5, 5.2].map(line).into(),
        lane_line_probs: vec![0.9; 4],
        road_edges: vec![line(edge)],
    }
}

#[test]
fn curved_adjacent_openings_and_median_edges_keep_their_side_after_crossing_zero() {
    use super::barrier::WallBin;
    use crate::input::model_v2::Line;

    let pose = PoseAt::default();
    let x = [0., 5., 15., 42.5, 70.];
    for (side, sign) in [(0, -1.0_f32), (1, 1.0)] {
        let center = |x| -sign * x * x / 180.0;
        let points = x.map(|x| (f64::from(x), f64::from(center(x))));
        let path = ps(&points);
        let frame = RoadFrame::new(&points, None, pose, pose, std::iter::empty(), false);
        let line = |offset: f32| Line {
            x: x.into(),
            y: x.map(|x| center(x) + offset).into(),
        };
        let mut model = Model {
            lane_lines: [-5.2, -1.5, 1.5, 5.2].map(line).into(),
            lane_line_probs: vec![0.49; 4],
            road_edges: vec![line(-2.2), line(2.2)],
        };
        let target = 42.5;
        let mut stds = [f32::INFINITY; 2];
        stds[side] = 1.2;
        model.road_edges[side] = Line {
            x: x.into(),
            y: x.map(|x| center(x) + sign * if x > 15. { 4.2 } else { 2.2 })
                .into(),
        };
        assert!(model.lane_lines[side + 1].y[3] * sign < 0.0);
        let mut wall = BarrierMap::default();
        let bin = WallBin {
            d_wall: f64::from(sign) * 2.3,
            log_odds: 4.0,
            ..WallBin::default()
        };
        let idx = BarrierMap::bin_index(target).unwrap();
        wall.sides[side][idx - 1..=idx + 1].fill(bin);
        let road = RoadObservation {
            time: 1.,
            path: &path,
            lines: None,
            road_edge_stds: stds,
            changing_lanes: false,
            meta: ModelMeta::default(),
        };
        wall.update(
            1.,
            STEP,
            10.,
            None,
            &frame,
            Some(RoadObservation {
                lines: Some(&model),
                ..road
            }),
            pose,
            pose,
            &[],
            &[],
            &[],
        );
        assert!(wall.observed_adjacent_lane(side, target));
        assert!(!wall.blocks_adjacent_lane(side, target, f64::from(sign) * 1.5));

        // At the far sample, even the outer line is on the opposite side of y=0.
        stds[side] = 0.8;
        let candidate_y = |edge: f32| f64::from(center(target as f32) + sign * (edge + 0.9));
        for (edge, outside) in [(2.2, true), (1.0, false), (4.2, false)] {
            model.road_edges[side] = line(sign * edge);
            let road = RoadObservation {
                lines: Some(&model),
                road_edge_stds: stds,
                ..road
            };
            assert_eq!(
                road_frame::outside_road_edge(road, pose, pose, side, target, candidate_y(edge)),
                outside
            );
        }
    }
}

#[test]
fn narrow_shoulder_survives_a_dropped_sample_but_not_lane_changes_or_expiry() {
    use crate::input::model_v2::Line;

    let pose = PoseAt::default();
    let points = [(0., 0.), (70., 0.)];
    let path = ps(&points);
    let frame = RoadFrame::new(&points, None, pose, pose, std::iter::empty(), false);
    let mut model = barrier_test_road(-2.3);
    model.road_edges.push(Line {
        x: vec![0., 70.],
        y: vec![2.3; 2],
    });
    let road = RoadObservation {
        time: 1.,
        path: &path,
        lines: Some(&model),
        road_edge_stds: [0.8; 2],
        changing_lanes: false,
        meta: ModelMeta::default(),
    };
    let mut wall = BarrierMap::default();
    let update = |wall: &mut BarrierMap, road, dt| {
        wall.update(1., dt, 10., None, &frame, road, pose, pose, &[], &[], &[]);
    };
    let supports_both = |wall: &BarrierMap, expected| {
        for side in 0..2 {
            assert_eq!(wall.supports_narrow_corridor(side, 30.), expected);
        }
    };
    update(&mut wall, Some(road), STEP);
    update(&mut wall, None, STEP);
    wall.shift_lateral(0.99);
    supports_both(&wall, true);
    wall.shift_lateral(-1.0);
    supports_both(&wall, false);
    update(&mut wall, Some(road), STEP);
    update(
        &mut wall,
        Some(RoadObservation {
            changing_lanes: true,
            ..road
        }),
        STEP,
    );
    supports_both(&wall, false);
    update(&mut wall, Some(road), STEP);
    update(&mut wall, None, 2. * STEP);
    supports_both(&wall, true);
    update(&mut wall, None, STEP);
    supports_both(&wall, false);
}

#[test]
fn absent_inner_line_uses_the_curved_spine_to_measure_the_shoulder() {
    use crate::input::model_v2::Line;

    let pose = PoseAt::default();
    let x = [0., 5., 15., 25., 70.];
    for (side, sign) in [(0, -1.0_f32), (1, 1.0)] {
        let y = [0., -0.3, -2.8, -5.6, -18.];
        let points = x
            .map(f64::from)
            .into_iter()
            .zip(y.map(|y| f64::from(sign * y)))
            .collect::<Vec<_>>();
        let path = ps(&points);
        let frame = RoadFrame::new(&points, None, pose, pose, std::iter::empty(), false);
        let mut model = barrier_test_road(-2.2);
        model.road_edges.push(Line {
            x: vec![0., 70.],
            y: vec![2.2; 2],
        });
        model.lane_line_probs.fill(0.);
        let mut edge_std = [f32::INFINITY; 2];
        edge_std[side] = 0.8;
        for (far_edge, narrow) in [(2.2, true), (4.6, false)] {
            model.road_edges[side] = Line {
                x: x.into(),
                y: y.into_iter()
                    .enumerate()
                    .map(|(i, y)| sign * (y + if i < 2 { 2.2 } else { far_edge }))
                    .collect(),
            };
            let road = RoadObservation {
                time: 1.,
                path: &path,
                lines: Some(&model),
                road_edge_stds: edge_std,
                changing_lanes: false,
                meta: ModelMeta::default(),
            };
            let mut wall = BarrierMap::default();
            wall.update(
                1.,
                STEP,
                10.,
                None,
                &frame,
                Some(road),
                pose,
                pose,
                &[],
                &[],
                &[],
            );
            assert_eq!(wall.supports_narrow_corridor(side, 30.), narrow);
        }
    }
}

#[test]
fn narrow_continuous_wall_excludes_only_unconfirmed_adjacent_traffic() {
    use super::barrier::WallBin;

    let mut engine = MapEngine::default();
    confirm(&mut engine, &[radar(40, 19., -2.5, 0.)]);
    let track = engine.tracker.objects[0].clone();
    let frame = engine.previous.as_ref().unwrap();
    let pose = PoseAt::default();
    let path = ps(&[(0., 0.), (70., 0.)]);
    let model = barrier_test_road(-2.5);
    let open_model = barrier_test_road(-4.2);
    let idx = BarrierMap::bin_index(19.).unwrap();
    let inner = frame.lane_center(19., -0.5);
    for (neighbors, gap, road_model, vision, expected) in [
        (true, 1.0, &model, None, -2),
        (false, 1.0, &model, None, -1),
        (true, 1.86, &model, None, -1),
        (true, 1.0, &open_model, None, -1),
        (true, 1.0, &model, Some(VehicleKind::Car), -1),
        (true, 1.0, &model, Some(VehicleKind::Motorcycle), -1),
    ] {
        let wall_bin = WallBin {
            d_wall: inner - 1.0,
            log_odds: 4.,
            ..WallBin::default()
        };
        let mut wall = BarrierMap::default();
        let road = RoadObservation {
            time: 1.,
            path: &path,
            lines: Some(road_model),
            road_edge_stds: [0.8, f32::INFINITY],
            changing_lanes: false,
            meta: ModelMeta::default(),
        };
        wall.update(
            1.,
            0.,
            10.,
            None,
            frame,
            Some(road),
            pose,
            pose,
            &[],
            &[],
            &[],
        );
        if neighbors {
            wall.sides[0][idx - 1] = wall_bin;
            wall.sides[0][idx + 1] = wall_bin;
        }
        wall.sides[0][idx] = WallBin {
            d_wall: inner - gap,
            ..wall_bin
        };
        let mut tracker = tracker::Tracker::default();
        let mut object = track.clone();
        object.evidence.last_radar_t = Some(1.);
        if let Some(kind) = vision {
            object.kind = kind;
            object.detector_kind = kind;
        }
        tracker.objects.push(object);
        tracker.lifecycle(
            1.,
            STEP,
            10.,
            false,
            frame,
            pose,
            &wall,
            &[],
            [false; 2],
            [None; 5],
            None,
            |_| false,
            |_, _| false,
        );
        assert_eq!(tracker.objects[0].effective_lane, expected);
    }
}

#[test]
fn confident_median_edge_overrides_a_conflicting_outer_line() {
    let path = ps(&[(0., 0.), (60., 0.)]);
    let pose = PoseAt::default();
    let frame = RoadFrame::new(
        &[(0., 0.), (60., 0.)],
        None,
        pose,
        pose,
        std::iter::empty(),
        false,
    );
    for (edge, std, blocked) in [(-2.2, 0.80, true), (-2.2, 0.90, false), (-4.9, 0.80, false)] {
        let model = barrier_test_road(edge);
        let road = RoadObservation {
            time: 1.,
            path: &path,
            lines: Some(&model),
            road_edge_stds: [std, f32::INFINITY],
            changing_lanes: false,
            meta: ModelMeta::default(),
        };
        assert_eq!(
            road_frame::outside_road_edge(road, pose, pose, 0, 30., -3.1),
            blocked
        );
        let floor = BarrierMap::d_inner_only(0, 30., &frame, Some(road), pose, pose);
        assert_eq!(floor, blocked.then_some(1.65));

        let mut wall = BarrierMap::default();
        let posts = [5., 7., 9., 11., 13.]
            .map(|x: f32| radar(31 + x as u64, x, -1.65, -10. * x / x.hypot(1.65)));
        for tick in 0..12 {
            let time = f64::from(tick) * STEP;
            wall.update(
                time,
                STEP,
                10.,
                None,
                &frame,
                Some(RoadObservation { time, ..road }),
                pose,
                pose,
                &posts,
                &[],
                &[],
            );
        }
        assert_eq!(
            wall.sides[0].iter().any(|bin| bin.static_posts > 0),
            blocked
        );
    }
}

#[test]
fn far_radar_follower_waits_for_lane_hysteresis_but_close_and_ff_handoffs_do_not() {
    let mut engine = MapEngine::default();
    confirm(&mut engine, &[radar(40, 32., 0., 0.)]);
    let track = engine.tracker.objects[0].clone();
    let frame = engine.previous.as_ref().unwrap();
    let pose = PoseAt::default();
    let path = ps(&[(0., 0.), (70., 0.)]);
    let closed_model = barrier_test_road(-2.5);
    let open_model = barrier_test_road(-4.2);
    for (s, last_ff, fresh_camera, filtered, model, expected) in [
        (32., None, false, -0.20, &closed_model, 0),
        (32., None, false, -0.65, &closed_model, -1),
        (25., None, false, -0.20, &closed_model, -1),
        (32., None, true, -0.20, &closed_model, -1),
        (32., Some(0.80), false, -0.20, &closed_model, -1),
        (32., None, false, -0.20, &open_model, -1),
    ] {
        let mut wall = BarrierMap::default();
        let road = RoadObservation {
            time: 1.,
            path: &path,
            lines: Some(model),
            road_edge_stds: [0.8, f32::INFINITY],
            changing_lanes: false,
            meta: ModelMeta::default(),
        };
        wall.update(
            1.,
            0.,
            10.,
            None,
            frame,
            Some(road),
            pose,
            pose,
            &[],
            &[],
            &[],
        );
        let mut tracker = tracker::Tracker::default();
        let mut object = track.clone();
        object.s = s;
        object.d = frame.lane_center(s, -0.65);
        object.lane_filtered = filtered;
        object.last_ff_t = last_ff;
        object.evidence.last_radar_t = Some(1.);
        object.evidence.last_vision_t = fresh_camera.then_some(1.);
        tracker.objects.push(object);
        tracker.lifecycle(
            1.,
            STEP,
            10.,
            false,
            frame,
            pose,
            &wall,
            &[],
            [false; 2],
            [None; 5],
            Some(123),
            |_| false,
            |_, _| false,
        );
        assert_eq!(tracker.objects[0].effective_lane, expected);
    }
}

#[test]
fn outside_road_edge_stationary_ghost_blocked_while_outer_lane_real_car_preserved() {
    use crate::input::model_v2::Line;

    let straight: Vec<PathSample> = (0..10).map(|i| PathSample::from((f64::from(i) * 10., 0.))).collect();

    // 1. Outermost lane (no outer right lane line, right road edge at +2.35 m, std=0.45):
    //    oblique stationary radar (motion_state=1, v_rel = -speed * cos_theta) + low-conf vision (0.38)
    //    must never promote into RF or RR.
    let outermost_model = Model {
        lane_lines: vec![
            Line { x: vec![0., 40.], y: vec![-5.25, -5.25] },
            Line { x: vec![0., 40.], y: vec![-1.75, -1.75] },
            Line { x: vec![0., 40.], y: vec![1.75, 1.75] },
            Line { x: vec![0., 40.], y: vec![5.25, 5.25] },
        ],
        lane_line_probs: vec![0.8, 0.9, 0.9, 0.05],
        road_edges: vec![
            Line { x: vec![0., 40.], y: vec![-5.8, -5.8] },
            Line { x: vec![0., 40.], y: vec![2.35, 2.35] },
        ],
    };
    let mut engine_ghost = MapEngine::default();
    for tick in 1..=35u32 {
        let t = f64::from(tick) * STEP;
        let speed = 6.0;
        let x = (8.0 - 0.18 * f64::from(tick)).max(1.0);
        let y_r = 3.5;
        let cos_t = x / x.hypot(y_r);
        let mut r = radar(51, x as f32, y_r as f32, -(speed * cos_t) as f32);
        r.motion_state = 1;
        let pts = [r];
        let vis = if tick == 8 || tick == 16 {
            vec![VisionObservation {
                time: t,
                x,
                y: y_r,
                kind: VehicleKind::Car,
                confidence: 0.38,
                side_camera: None,
                position: true,
            }]
        } else {
            vec![]
        };
        let mut entry = input(tick, &pts);
        entry.speed = speed;
        entry.road = Some(RoadObservation {
            time: t,
            path: &straight,
            lines: Some(&outermost_model),
            road_edge_stds: [0.5, 0.45],
            changing_lanes: false,
            meta: ModelMeta::default(),
        });
        entry.vision = &vis;
        let out = engine_ghost.step(entry);
        assert!(out.slots[2].is_none(), "tick {tick}: outside-road-edge ghost leaked into RF");
        assert!(out.slots[4].is_none(), "tick {tick}: outside-road-edge ghost leaked into RR");
    }

    // 2. Trusted outer right lane line exists (prob=0.85 at +5.25 m):
    //    a real moving right-lane car at d=+3.5 m must stay displayed even if road_edges[1] dips to +2.4 m.
    let multi_lane_model = Model {
        lane_lines: [-5.25, -1.75, 1.75, 5.25]
            .map(|y| Line { x: vec![0., 40.], y: vec![y, y] })
            .into(),
        lane_line_probs: vec![0.85, 0.9, 0.9, 0.85],
        road_edges: vec![
            Line { x: vec![0., 40.], y: vec![-5.8, -5.8] },
            Line { x: vec![0., 40.], y: vec![2.4, 2.4] },
        ],
    };
    let mut engine_real = MapEngine::default();
    for tick in 1..=25u32 {
        let t = f64::from(tick) * STEP;
        let pts = [radar(62, 12.0, 3.5, 0.0)];
        let mut entry = input(tick, &pts);
        entry.speed = 12.0;
        entry.road = Some(RoadObservation {
            time: t,
            path: &straight,
            lines: Some(&multi_lane_model),
            road_edge_stds: [0.5, 1.20],
            changing_lanes: false,
            meta: ModelMeta::default(),
        });
        let out = engine_real.step(entry);
        if tick >= 12 {
            assert!(out.slots[2].is_some(), "tick {tick}: real right-lane car blocked despite trusted outer lane line");
        }
    }
}

#[test]
fn a_pedestrian_or_motorcycle_outside_the_lane_takes_only_an_empty_side_slot() {
    let mut engine = MapEngine::default();
    let base = confirm(&mut engine, &[radar(40, 20., 3.5, 0.)]);
    assert!(base.slots[2].is_some());
    let frame = engine.previous.as_ref().unwrap();
    let template = engine.tracker.objects[0].clone();
    let make = |id: u64, s: f64, lane_u: f64, eff: i8, kind: VehicleKind| {
        let mut o = template.clone();
        o.obj_id = id;
        o.state = TrackState::Confirmed;
        o.s = s;
        o.d = lane_u * 3.5;
        o.lane_u = lane_u;
        o.lane = eff.signum();
        o.effective_lane = eff;
        o.kind = kind;
        o.in_rear_zone = false;
        o
    };

    // A pedestrian on the right sidewalk and nothing in the right lane: RF shows the pedestrian.
    let ped = make(1, 8.0, 1.8, 2, VehicleKind::Pedestrian);
    let slots = selector::select(frame, &[ped.clone()], [None; 5], None, false);
    assert_eq!(slots[2].map(|s| s.obj_id), Some(1));
    assert_eq!(slots[2].unwrap().kind, VehicleKind::Pedestrian);
    assert!(slots[1].is_none());

    // A car in the right lane, even farther away, keeps RF.
    let car = make(2, 25.0, 1.0, 1, VehicleKind::Car);
    let slots = selector::select(frame, &[ped.clone(), car], slots, None, false);
    assert_eq!(slots[2].map(|s| s.obj_id), Some(2));

    // A four-wheeler outside the road edge stays hidden (#294).
    let parked = make(3, 8.0, 1.8, 2, VehicleKind::Car);
    let unknown = make(4, 8.0, 1.8, 2, VehicleKind::Unknown);
    let slots = selector::select(frame, &[parked, unknown], [None; 5], None, false);
    assert!(slots[2].is_none());

    // A motorcycle left of the left lane takes LF; one beyond the next lane or in the far band does not.
    let moto = make(5, 12.0, -1.9, -2, VehicleKind::Motorcycle);
    let slots = selector::select(frame, &[moto], [None; 5], None, false);
    assert_eq!(slots[1].map(|s| s.obj_id), Some(5));
    let wide = make(6, 12.0, -2.8, -2, VehicleKind::Motorcycle);
    let far = make(7, 55.0, -1.9, -2, VehicleKind::Motorcycle);
    let slots = selector::select(frame, &[wide, far], [None; 5], None, false);
    assert!(slots[1].is_none());

    // In the rear zone it is not drawn on LR/RR.
    let mut passed = make(8, -2.0, 1.8, 2, VehicleKind::Pedestrian);
    passed.in_rear_zone = true;
    let slots = selector::select(frame, &[passed], [None; 5], None, false);
    assert!(slots[2].is_none() && slots[4].is_none());
}

#[test]
fn without_lane_evidence_side_and_rear_slots_take_camera_confirmed_objects_only() {
    let mut engine = MapEngine::default();
    let base = confirm(&mut engine, &[radar(40, 20., 3.5, 0.)]);
    assert!(base.slots[2].is_some());
    let frame = engine.previous.as_ref().unwrap();
    let template = engine.tracker.objects[0].clone();
    let make = |id: u64, s: f64, lane: i8, camera: bool| {
        let mut o = template.clone();
        o.obj_id = id;
        o.state = TrackState::Confirmed;
        o.s = s;
        o.d = f64::from(lane) * 3.5;
        o.lane_u = f64::from(lane);
        o.lane = lane;
        o.effective_lane = lane;
        o.kind = VehicleKind::Unknown;
        o.evidence.last_vision_t = camera.then_some(0.);
        o.stationary_vision_confirmed = false;
        o
    };
    let lead = make(1, 15.0, 0, false);
    let radar_only = make(2, 4.0, 1, false);
    let seen = make(3, 9.0, 1, true);
    let objs = [lead, radar_only, seen];
    // With lane evidence the nearest radar-only object takes RF.
    let slots = selector::select(frame, &objs, [None; 5], None, false);
    assert_eq!(slots[2].map(|s| s.obj_id), Some(2));
    // Without it RF falls to the camera-confirmed one; FF keeps the radar-only lead.
    let slots = selector::select(frame, &objs, slots, None, true);
    assert_eq!(slots[2].map(|s| s.obj_id), Some(3));
    assert_eq!(slots[0].map(|s| s.obj_id), Some(1));
    // A camera kind vote also counts as camera confirmation.
    let mut voted = make(4, 4.0, -1, false);
    voted.kind = VehicleKind::Car;
    let slots = selector::select(frame, &[voted, make(5, 3.0, -1, false)], [None; 5], None, true);
    assert_eq!(slots[1].map(|s| s.obj_id), Some(4));
}

#[test]
fn lane_evidence_needs_a_sustained_crawl_without_lines_and_returns_with_lines_or_speed() {
    let mut gate = LaneEvidence::default();
    let mut t = 0.0;
    let mut run = |gate: &mut LaneEvidence, secs: f64, speed: f64, p: Option<f32>| {
        let mut lost = gate.lost;
        let end = t + secs;
        while t < end - 1e-9 {
            t += 0.05;
            lost = gate.update(t, speed, p);
        }
        lost
    };
    // A brief drop (tunnel entry, a worn patch) at a crawl does not trip it.
    assert!(!run(&mut gate, 3.5, 3.0, Some(0.1)));
    assert!(!run(&mut gate, 0.5, 3.0, Some(0.8)));
    // No lines while driving faster than 6 m/s never trips it.
    assert!(!run(&mut gate, 10.0, 7.0, Some(0.05)));
    // Four seconds without lines at a crawl does.
    assert!(run(&mut gate, 4.1, 3.0, Some(0.1)));
    // A stale model keeps the state.
    assert!(run(&mut gate, 2.0, 3.0, None));
    // Lines flickering back for under a second keep it; a second of lines ends it.
    assert!(run(&mut gate, 0.8, 3.0, Some(0.7)));
    assert!(run(&mut gate, 0.2, 3.0, Some(0.2)));
    assert!(!run(&mut gate, 1.1, 3.0, Some(0.7)));
    // Speed above 9 m/s ends it at once.
    assert!(run(&mut gate, 4.1, 3.0, Some(0.1)));
    assert!(!run(&mut gate, 0.05, 9.5, Some(0.1)));
}

#[test]
fn a_near_truck_reflection_cannot_spawn_a_second_object_across_origin() {
    let mut engine = MapEngine::default();
    let cam = FrontCam::new([0.; 3], 1.22).unwrap();
    let range = |tick| 13.0 - 3.0 * STEP * f64::from(tick);
    let mut origin = false;
    let mut two_vehicles = false;
    for tick in 0..110 {
        if tick == 18 {
            let capture = tick - 1;
            let answer = front_kind(&cam, capture, range(capture), 3.5, crate::vision::kind::KIND_BUS, 3.);
            engine.observe_front_kinds(u64::from(tick) * 50_000_000, &cam, &[answer]);
        }
        let near = range(tick);
        let echo = near + if near < 2.8 { 5.2 } else { 0.0 };
        let points = [radar(1, echo as f32, 3.5, -3.), radar(2, (near + 15.) as f32, 3.5, -3.)];
        let mut step = input(tick, &points);
        step.speed = 15.;
        step.blind[1] = near <= 0.;
        let out = engine.step(step);
        assert!(out.objects.iter().filter(|o| o.evidence.last_track_id == Some(1)).count() <= 1);
        if let Some(rear) = out.slots[4].filter(|r| r.last_track_id == Some(1)) {
            if rear.x == 0. {
                origin = true;
                assert!(out.slots[2].is_none());
            }
            if out.slots[2].is_some_and(|f| f.last_track_id == Some(2)) {
                two_vehicles = true;
            }
        }
    }
    assert!(origin && two_vehicles);
}

#[test]
fn a_side_incumbent_has_two_ticks_of_grace_at_the_range_limit() {
    let mut engine = MapEngine::default();
    let pts = [radar(1, 15., 3.5, 0.)];
    let out = confirm(&mut engine, &pts);
    let id = out.slots[2].unwrap().obj_id;
    let frame = engine.previous.as_ref().unwrap();
    let previous = engine.displayed;
    let o = engine.tracker.objects.iter_mut().find(|o| o.obj_id == id).unwrap();
    o.s = selector::dynamic_side_limit(frame) + 0.5;
    o.moved = true;
    o.range_consistent = true;
    o.verified_travel = 10.;
    let mut previous = previous;
    for (tick, hold) in [(8, true), (9, true), (10, false)] {
        let now = f64::from(tick) * STEP;
        engine.tracker.objects[0].evidence.last_radar_t = Some(now);
        engine.tracker.lifecycle(
            now, STEP, 10., false, frame, engine.pose.current(), &engine.barrier, &[], [false; 2],
            previous.map(|s| s.map(|slot| slot.obj_id)), None, |_| false, |_, _| false,
        );
        previous = selector::select(frame, &engine.tracker.objects, previous, None, false);
        assert_eq!(previous[2].map(|s| s.obj_id), hold.then_some(id));
    }

    // A physical edge overrides even the first tick of a marginal range loss.
    let now = 11. * STEP;
    engine.tracker.objects[0].evidence.last_radar_t = Some(now);
    engine.tracker.lifecycle(
        now, STEP, 10., false, frame, engine.pose.current(), &engine.barrier, &[], [false; 2],
        engine.displayed.map(|s| s.map(|slot| slot.obj_id)), None, |_| false, |_, _| true,
    );
    assert!(selector::select(frame, &engine.tracker.objects, engine.displayed, None, false)[2].is_none());
}

fn inner_only_model(inner_y: f32, p_inner: f32, p_outer: f32) -> Model {
    use crate::input::model_v2::Line;
    let mk = |y: f32| Line {
        x: vec![0., 60.],
        y: vec![y, y],
    };
    Model {
        lane_lines: vec![mk(-5.25), mk(-inner_y), mk(inner_y), mk(5.25)],
        lane_line_probs: vec![p_outer, p_inner, p_inner, p_outer],
        road_edges: Vec::new(),
    }
}

#[test]
fn rw401_a_radar_id_reuse_boundaries_and_continuous_protection() {
    let straight = ps(&[(0., 0.), (30., 0.), (60., 0.)]);
    let model = inner_only_model(1.75, 0.85, 0.10);

    // 1. Gap boundary (0.299 / 0.300 / 0.301) with speed jump (old_v_abs > 1.0, |new_v_ground| <= 0.60).
    for (gap, should_split) in [(0.299, false), (0.300, true), (0.301, true)] {
        let mut engine = MapEngine::default();
        let p_moving = [radar(32, 4.5, -0.5, 1.5)];
        for tick in 0..8 {
            let mut e = input(tick, &p_moving);
            e.speed = 1.0; // old_v_abs = 2.5 > 1.0
            engine.step(e);
        }
        let old_vid = engine.tracker.objects[0].obj_id;
        engine.tracker.objects[0].state = TrackState::Confirmed;
        engine.tracker.objects[0].existence_log_odds = 4.0;
        engine.tracker.objects[0].handoff_until = 2.0;
        engine.tracker.objects[0].moved = true;
        engine.tracker.objects[0].detector_kind = VehicleKind::Car;

        let last_t = 7.0 * STEP;
        let target_t = last_t + gap;
        // Advance in 0.05s radar-empty ticks up to target_t so dt <= 0.25 (no engine reset).
        let mut t = last_t + 0.05;
        while t < target_t - 0.002 {
            let mut e = input(0, &[]);
            e.time = t;
            e.speed = 1.0;
            engine.step(e);
            t += 0.05;
        }
        let mut reuse_pt = radar(32, 4.5, -0.5, -1.0); // v_ground = 0.0 <= 0.6
        reuse_pt.motion_state = 1;
        let reuse_pts = [reuse_pt];
        let mut e = input(0, &reuse_pts);
        e.time = target_t;
        e.speed = 1.0;
        engine.step(e);

        let owners: Vec<_> = engine
            .tracker
            .objects
            .iter()
            .filter(|o| o.evidence.last_track_id == Some(32))
            .collect();
        assert_eq!(owners.len(), 1, "raw ID must never be shared across two VIDs (gap={gap})");
        if should_split {
            assert_ne!(owners[0].obj_id, old_vid, "gap={gap} must split to new VID");
            assert_eq!(owners[0].state, TrackState::Tentative);
            assert!(!owners[0].moved);
            assert_eq!(owners[0].kind, VehicleKind::Unknown);
        } else {
            assert_eq!(owners[0].obj_id, old_vid, "gap={gap} must keep same VID");
        }
    }

    // 2. Speed boundaries: old_v_abs = 1.00 vs 1.01; |new_v_ground| = 0.60 vs 0.61 (and -0.60 vs -0.61).
    for (old_v_abs, new_v_ground, should_split) in [
        (1.00, 0.00, false),
        (1.01, 0.00, true),
        (1.50, 0.60, true),
        (1.50, -0.60, true),
        (1.50, 0.61, false),
        (1.50, -0.61, false),
    ] {
        let mut engine = MapEngine::default();
        let p_moving = [radar(32, 4.5, 0.0, (old_v_abs - 1.0) as f32)];
        for tick in 0..8 {
            let mut e = input(tick, &p_moving);
            e.speed = 1.0;
            engine.step(e);
        }
        let old_vid = engine.tracker.objects[0].obj_id;
        engine.tracker.objects[0].existence_log_odds = 4.0;
        engine.tracker.objects[0].handoff_until = 2.0;
        for step_i in 1..=5 {
            let mut e = input(7 + step_i, &[]);
            e.speed = 1.0;
            engine.step(e);
        }
        let mut pt = radar(32, 4.5, 0.0, (new_v_ground - 1.0) as f32);
        pt.motion_state = 1;
        let pts = [pt];
        let mut e = input(13, &pts); // gap = 6 * 0.05 = 0.300 s
        e.speed = 1.0;
        engine.step(e);
        let owner = engine
            .tracker
            .objects
            .iter()
            .find(|o| o.evidence.last_track_id == Some(32))
            .unwrap();
        assert_eq!(
            owner.obj_id != old_vid,
            should_split,
            "old_v_abs={old_v_abs}, new_v_ground={new_v_ground}"
        );
    }

    // 3. Lateral inner-boundary crossing boundaries: dd=1.19/1.20/1.21, boundary touch, same sign, sign flip,
    // and model changing_lanes disables lateral evidence.
    for (old_y, new_y, changing, should_split) in [
        (-1.16_f32, -2.35_f32, false, false), // dd = 1.19 <= 1.20
        (-1.15_f32, -2.35_f32, false, false), // dd = 1.20 <= 1.20
        (-1.14_f32, -2.35_f32, false, true),  // dd = 1.21 > 1.20, crosses -1.75
        (-1.75_f32, -3.00_f32, false, false), // boundary touch: e_old == 0 -> e_old * e_new == 0
        (-1.80_f32, -3.10_f32, false, false), // same sign (both outside -1.75)
        (-1.14_f32, -2.35_f32, true, false),  // changing_lanes -> lateral jump disabled
    ] {
        let mut engine = MapEngine::default();
        // Keep old_v_abs = 0.0 so only lateral jump can trigger split.
        let p0 = [radar(32, 4.5, old_y, 0.0)];
        for tick in 0..8 {
            let mut e = input(tick, &p0);
            e.speed = 0.0;
            e.road = Some(RoadObservation {
                time: e.time,
                path: &straight,
                lines: Some(&model),
                road_edge_stds: [f32::INFINITY; 2],
                changing_lanes: false,
                meta: ModelMeta::default(),
            });
            engine.step(e);
        }
        let old_vid = engine.tracker.objects[0].obj_id;
        engine.tracker.objects[0].existence_log_odds = 4.0;
        engine.tracker.objects[0].handoff_until = 2.0;
        for step_i in 1..=5 {
            let mut e = input(7 + step_i, &[]);
            e.speed = 0.0;
            e.road = Some(RoadObservation {
                time: e.time,
                path: &straight,
                lines: Some(&model),
                road_edge_stds: [f32::INFINITY; 2],
                changing_lanes: false,
                meta: ModelMeta::default(),
            });
            engine.step(e);
        }
        let p1 = [radar(32, 4.5, new_y, 0.0)];
        let mut e = input(13, &p1); // gap = 0.300 s
        e.speed = 0.0;
        e.road = Some(RoadObservation {
            time: e.time,
            path: &straight,
            lines: Some(&model),
            road_edge_stds: [f32::INFINITY; 2],
            changing_lanes: changing,
            meta: ModelMeta::default(),
        });
        engine.step(e);
        let owner = engine
            .tracker
            .objects
            .iter()
            .find(|o| o.evidence.last_track_id == Some(32))
            .unwrap();
        assert_eq!(
            owner.obj_id != old_vid,
            should_split,
            "old_y={old_y}, new_y={new_y}, changing={changing}"
        );
    }

    // 4. Continuous cut-in (0.05s, 1.25m lateral step) and hard brake keep the same VID.
    let mut engine = MapEngine::default();
    let p_a = [radar(33, 15.0, -2.50, 1.5)];
    for tick in 0..8 {
        let mut e = input(tick, &p_a);
        e.speed = 2.0;
        e.road = Some(RoadObservation {
            time: e.time,
            path: &straight,
            lines: Some(&model),
            road_edge_stds: [f32::INFINITY; 2],
            changing_lanes: false,
            meta: ModelMeta::default(),
        });
        engine.step(e);
    }
    let vid = engine.tracker.objects[0].obj_id;
    let p_b = [radar(33, 15.0, -1.25, -2.0)]; // 0.05s gap, 1.25m cross + sudden stop
    let mut e = input(8, &p_b);
    e.speed = 2.0;
    e.road = Some(RoadObservation {
        time: e.time,
        path: &straight,
        lines: Some(&model),
        road_edge_stds: [f32::INFINITY; 2],
        changing_lanes: false,
        meta: ModelMeta::default(),
    });
    engine.step(e);
    let owner = engine
        .tracker
        .objects
        .iter()
        .find(|o| o.evidence.last_track_id == Some(33))
        .unwrap();
    assert_eq!(owner.obj_id, vid, "continuous 0.05s cut-in + brake must keep same VID");
}

#[test]
fn rw401_b_stationary_boundary_depth_oncoming_mask_and_vulnerable_preservation() {
    use crate::vision::kind::{front_stationary_gate, FrontCam};
    use det_rules::{Track, CAM2B};

    let straight = ps(&[(0., 0.), (30., 0.), (60., 0.)]);
    let pose = PoseAt::default();

    // 1. outside_stationary_boundary probability boundaries: p_inner 0.549/0.55, p_outer 0.299/0.30/0.45, CF excluded.
    for (p_in, p_out, lane_u, y, expected) in [
        (0.549, 0.10, -0.7, -2.10, false),
        (0.550, 0.299, -0.7, -2.10, true),
        (0.550, 0.300, -0.7, -2.10, false),
        (0.800, 0.450, -0.7, -2.10, false),
        (0.800, 0.100, -0.4, -2.10, false), // CF excluded
        (0.800, 0.100, -0.7, -2.00, false), // exactly 0.25 m outside -1.75 (not > 0.25)
        (0.800, 0.100, -0.7, -2.01, true),  // 0.26 m outside -1.75
    ] {
        let model = inner_only_model(1.75, p_in, p_out);
        let obs = RoadObservation {
            time: 0.0,
            path: &straight,
            lines: Some(&model),
            road_edge_stds: [f32::INFINITY; 2],
            changing_lanes: false,
            meta: ModelMeta::default(),
        };
        assert_eq!(
            road_frame::outside_stationary_boundary(obs, pose, pose, lane_u, 10.0, y),
            expected,
            "p_in={p_in} p_out={p_out} lane_u={lane_u} y={y}"
        );
    }

    // 2. front_stationary_gate depth boundaries: 0.699 / 0.70 / 1.40 / 1.401 and bottom-cut rejection.
    let cam = FrontCam::new([0., 0., 0.], 1.25).unwrap();
    let track = Track {
        id: 1,
        d_rel: 10.0,
        y_rel: 2.2, // left 2.2m
        v_rel: 0.0,
    };
    let track_x = track.d_rel + CAM2B;
    let (u_c, _) = cam.radar_ground(track.d_rel, track.y_rel).unwrap();
    for (ratio, ok) in [(0.699, false), (0.70, true), (1.40, true), (1.401, false)] {
        let gx = track_x * ratio;
        let (_, y2) = cam.radar_ground(gx - CAM2B, track.y_rel).unwrap();
        let bbox = [u_c - 60.0, y2 - 140.0, u_c + 60.0, y2];
        assert_eq!(
            front_stationary_gate(&cam, &track, &bbox).is_some(),
            ok,
            "depth ratio {ratio}"
        );
    }
    // Cut bottom (y2 >= 618.0) must be rejected by front_stationary_gate.
    let cut_bbox = [u_c - 80.0, 420.0, u_c + 80.0, 620.0];
    assert!(front_stationary_gate(&cam, &track, &cut_bbox).is_none());

    // 3. Oncoming ray age boundaries (0.0 / 0.399 / 0.40 / 0.401 / future) + no replacement VID on wide mask.
    for (ray_age, should_mask) in [
        (-0.05, false), // future ray must not mask
        (0.0, true),
        (0.399, true),
        (0.40, true),
        (0.401, false),
    ] {
        let mut engine = MapEngine::default();
        let model = inner_only_model(1.75, 0.85, 0.10);
        let mk_bollard = || {
            let mut b = radar(59, 9.0, -2.2, 0.0);
            b.motion_state = 1;
            b
        };
        let cap_t = 1.0;
        let ray_t = cap_t - ray_age;
        let mut times: Vec<f64> = (0..26).map(|tick| f64::from(tick) * STEP).collect();
        if !times.iter().any(|&t| (t - ray_t).abs() < 1e-6) {
            times.push(ray_t);
            times.sort_by(f64::total_cmp);
        }
        for &t in &times {
            let mut pts = vec![mk_bollard()];
            if (t - ray_t).abs() < 1e-6 {
                pts.push(radar(41, 18.0, -4.1, -12.0));
            }
            let mut e = input(0, &pts);
            e.time = t;
            e.speed = 0.0;
            e.road = Some(RoadObservation {
                time: e.time,
                path: &straight,
                lines: Some(&model),
                road_edge_stds: [f32::INFINITY; 2],
                changing_lanes: false,
                meta: ModelMeta::default(),
            });
            let vis = if (t - cap_t).abs() < 1e-6 {
                // Box depth closer to oncoming car (12.0m, still in [0.70, 1.40] of 9.0m bollard!)
                Some(VisionObservation {
                    time: cap_t,
                    x: 12.0,
                    y: -2.85,
                    kind: VehicleKind::Car,
                    confidence: 0.90,
                    side_camera: None,
                    position: true,
                })
            } else {
                None
            };
            e.vision = vis.as_slice();
            engine.step(e);
        }
        let obj = engine.tracker.objects.iter().find(|o| o.evidence.last_track_id == Some(59)).unwrap();
        assert_eq!(
            obj.vision_hits == 0,
            should_mask,
            "ray_age={ray_age} mask expectation"
        );
        // Must not create a replacement vision-only VID at the masked location.
        assert_eq!(engine.tracker.objects.len(), 1, "masked box must not spawn replacement VID");
    }

    // 4. Same bearing, different distance: closer real stationary car clearly fits depth better -> NOT masked!
    {
        let mut engine = MapEngine::default();
        let model = inner_only_model(1.75, 0.85, 0.10);
        let mut shoulder_car = radar(59, 9.0, -2.2, 0.0);
        shoulder_car.motion_state = 1;
        let far_oncoming = radar(41, 20.0, -4.5, -12.0);
        let pts = [shoulder_car, far_oncoming];
        for tick in 0..25 {
            let mut e = input(tick, &pts);
            e.speed = 0.0;
            e.road = Some(RoadObservation {
                time: e.time,
                path: &straight,
                lines: Some(&model),
                road_edge_stds: [f32::INFINITY; 2],
                changing_lanes: false,
                meta: ModelMeta::default(),
            });
            // Two independent captures at exact shoulder car depth (9.0m, -2.2m) -> must NOT be masked and MUST confirm on frame 2!
            let vis = (tick == 10 || tick == 20).then_some(VisionObservation {
                time: e.time,
                x: 9.0,
                y: -2.2,
                kind: VehicleKind::Car,
                confidence: 0.85,
                side_camera: None,
                position: true,
            });
            e.vision = vis.as_slice();
            let out = engine.step(e);
            if tick < 20 {
                assert!(out.slots[1].is_none(), "shoulder car must stay unconfirmed after 1 frame (tick {tick})");
            } else {
                assert!(out.slots[1].is_some(), "closer shoulder car must win over far oncoming ray and confirm on frame 2 (tick {tick})");
            }
        }
    }

    // 5. Duplicate / out-of-order / same-frame multiple boxes count once (never confirm on 1 frame).
    {
        let mut engine = MapEngine::default();
        let mut stopped = radar(60, 10.0, -3.5, 0.0);
        stopped.motion_state = 1;
        let pts = [stopped];
        for tick in 0..16 {
            let mut e = input(tick, &pts);
            e.speed = 0.0;
            let vis: Vec<VisionObservation> = match tick {
                10 => vec![
                    VisionObservation { time: 0.50, x: 10.0, y: -3.5, kind: VehicleKind::Car, confidence: 0.9,side_camera: None,  position: true },
                    VisionObservation { time: 0.50, x: 10.1, y: -3.4, kind: VehicleKind::Car, confidence: 0.9,side_camera: None,  position: true },
                ],
                12 => vec![
                    VisionObservation { time: 0.40, x: 10.0, y: -3.5, kind: VehicleKind::Car, confidence: 0.9,side_camera: None,  position: true }, // out-of-order
                ],
                _ => vec![],
            };
            e.vision = &vis;
            let out = engine.step(e);
            assert!(out.slots[1].is_none(), "duplicate/out-of-order must not confirm (tick {tick})");
        }
    }

    // 6. Vulnerable preservation: vision-only motorcycle (3 hits), radar+vision pedestrian (2 hits),
    // and radar-less pedestrian spawns 0 ghosts.
    {
        let mut engine = MapEngine::default();
        for tick in 0..12 {
            let mut e = input(tick, &[]);
            e.speed = 6.0;
            let vis = (tick == 2 || tick == 5 || tick == 8).then_some(VisionObservation {
                time: e.time,
                x: 4.0,
                y: 3.5,
                kind: VehicleKind::Motorcycle,
                confidence: 0.85,
                side_camera: None,
                position: true,
            });
            e.vision = vis.as_slice();
            let out = engine.step(e);
            if tick >= 8 {
                let rf = out.slots[2].expect("vision-only motorcycle must appear within 3 frames");
                assert_eq!(rf.kind, VehicleKind::Motorcycle);
            }
        }
        // Radar-less pedestrian must never spawn a ghost slot.
        let mut ped_only = MapEngine::default();
        for tick in 0..10 {
            ped_only.observe_pedestrian(PedestrianObservation {
                time: f64::from(tick) * STEP,
                x: 6.0,
                y: -3.5,
                confidence: 0.9,
            });
            let out = ped_only.step(input(tick, &[]));
            assert!(out.slots.iter().all(Option::is_none));
        }
        // Radar + 2 pedestrian observations classifies Pedestrian.
        let mut ped_radar = MapEngine::default();
        let p = [radar(70, 8.0, -3.5, 0.5)];
        for tick in 0..12 {
            if tick == 4 || tick == 8 {
                ped_radar.observe_pedestrian(PedestrianObservation {
                    time: f64::from(tick) * STEP,
                    x: 8.0,
                    y: -3.5,
                    confidence: 0.85,
                });
            }
            let mut e = input(tick, &p);
            e.speed = 1.0;
            ped_radar.step(e);
        }
        assert_eq!(ped_radar.tracker.objects[0].kind, VehicleKind::Pedestrian);
    }
}

#[test]
fn rw401_c_low_speed_barrier_freeze_inner_chain_and_real_vehicle_protection() {
    let straight = ps(&[(0., 0.), (30., 0.), (60., 0.)]);
    let model_inner = inner_only_model(1.75, 0.85, 0.10);
    let model_open_lane = inner_only_model(1.75, 0.85, 0.55); // adjacent lane opens!

    // 1. Confirmed wall freezes at speed <= 2.50 m/s for 10s, decays at speed = 2.501 m/s;
    // unconfirmed wall still decays at speed <= 2.50.
    {
        let mut bm = BarrierMap::default();
        let frame = RoadFrame::new(&[(0., 0.), (60., 0.)], None, PoseAt::default(), PoseAt::default(), std::iter::empty(), false);
        bm.sides[0][4] = barrier::WallBin {
            d_wall: -3.5,
            d_var: 0.1,
            log_odds: 2.0, // confirmed (>= 1.25)
            static_posts: 4,
            edge_backed: true,
            near_boundary: false,
        };
        bm.sides[0][5] = barrier::WallBin {
            d_wall: -3.5,
            d_var: 0.1,
            log_odds: 0.9, // unconfirmed (< 1.25)
            static_posts: 1,
            edge_backed: false,
            near_boundary: false,
        };
        for tick in 1..=200 {
            bm.update(f64::from(tick) * STEP, STEP, 2.50, None, &frame, None, PoseAt::default(), PoseAt::default(), &[], &[], &[]);
        }
        assert!(bm.has_wall_at(0, 12.5).is_some(), "confirmed bin must stay frozen for 10s at speed=2.50");
        assert!(bm.sides[0][5].log_odds < 0.2, "unconfirmed bin must still decay at speed=2.50");

        // At speed=2.501, confirmed bin must decay normally.
        for tick in 201..=400 {
            bm.update(f64::from(tick) * STEP, STEP, 2.501, None, &frame, None, PoseAt::default(), PoseAt::default(), &[], &[], &[]);
        }
        assert!(bm.has_wall_at(0, 12.5).is_none(), "confirmed bin must decay at speed=2.501");
    }

    // 2. Inner-boundary chain gates: speed 0.299 vs 0.300, d_inner+0.149 vs 0.150,
    // span 5.0 / 7.99 / 8.00, 4 consecutive 2m buckets vs gap, sigma 0.299/0.300/0.301, lane opening clears immediately.
    let run_chain = |speed: f64, pts_xy: &[(f32, f32)], extra_objs: &[TrackedObject]| -> BarrierMap {
        let mut bm = BarrierMap::default();
        let frame = RoadFrame::new(&[(0., 0.), (60., 0.)], None, PoseAt::default(), PoseAt::default(), std::iter::empty(), false);
        // Warm up inner-only boundary for >= 0.30s across distinct model timestamps.
        for i in 0..8 {
            let t = f64::from(i) * STEP;
            let road = RoadObservation {
                time: t,
                path: &straight,
                lines: Some(&model_inner),
                road_edge_stds: [f32::INFINITY; 2],
                changing_lanes: false,
                meta: ModelMeta::default(),
            };
            bm.update(t, STEP, speed, None, &frame, Some(road), PoseAt::default(), PoseAt::default(), &[], &[], extra_objs);
        }
        let raw: Vec<RawPoint> = pts_xy
            .iter()
            .enumerate()
            .map(|(idx, &(x, y))| {
                let mut p = radar(100 + idx as u64, x, y, -(speed as f32));
                p.motion_state = 1;
                p
            })
            .collect();
        for i in 8..12 {
            let t = f64::from(i) * STEP;
            let road = RoadObservation {
                time: t,
                path: &straight,
                lines: Some(&model_inner),
                road_edge_stds: [f32::INFINITY; 2],
                changing_lanes: false,
                meta: ModelMeta::default(),
            };
            bm.update(t, STEP, speed, None, &frame, Some(road), PoseAt::default(), PoseAt::default(), &raw, &[], extra_objs);
        }
        bm
    };

    // d_inner = 1.75 -> floor = 1.90. Test 1.899 (fail) vs 1.900 (pass).
    let chain_8m = [(10.0, -1.90), (12.5, -1.90), (14.5, -1.90), (16.5, -1.90), (18.0, -1.90)];
    let chain_inside = [(10.0, -1.899), (12.5, -1.899), (14.5, -1.899), (16.5, -1.899), (18.0, -1.899)];
    let chain_5m_car = [(10.0, -2.10), (12.0, -2.10), (14.5, -2.10), (15.0, -2.10)]; // 5m single car
    let chain_7_99m = [(10.0, -2.10), (12.5, -2.10), (14.5, -2.10), (16.5, -2.10), (17.99, -2.10)];
    let chain_gapped = [(10.0, -2.10), (12.5, -2.10), (16.5, -2.10), (18.5, -2.10)]; // missing bucket 7 (14..16)
    let chain_sigma_ok = [(10.0, -2.10), (12.5, -2.698), (14.5, -2.10), (16.5, -2.698), (18.0, -2.399)]; // sigma <= 0.30
    let chain_sigma_bad = [(10.0, -2.10), (12.5, -2.75), (14.5, -2.10), (16.5, -2.75), (18.0, -2.10)]; // sigma > 0.30

    assert!(run_chain(0.299, &chain_8m, &[]).has_wall_at(0, 12.5).is_none(), "speed=0.299 must not ingest");
    let mut bm_ok = run_chain(0.300, &chain_8m, &[]);
    assert!(bm_ok.has_wall_at(0, 12.5).is_some(), "speed=0.300, span=8.00, d=d_inner+0.150 must confirm");
    assert!(run_chain(1.5, &chain_inside, &[]).has_wall_at(0, 12.5).is_none(), "d_inner+0.149 must not promote");
    assert!(run_chain(1.5, &chain_5m_car, &[]).has_wall_at(0, 12.5).is_none(), "5m single parked car must not promote");
    assert!(run_chain(1.5, &chain_7_99m, &[]).has_wall_at(0, 12.5).is_none(), "span=7.99m must not promote");
    assert!(run_chain(1.5, &chain_gapped, &[]).has_wall_at(0, 12.5).is_none(), "gapped buckets must not promote");
    assert!(run_chain(1.5, &chain_sigma_ok, &[]).has_wall_at(0, 12.5).is_some(), "sigma<=0.30 must promote");
    assert!(run_chain(1.5, &chain_sigma_bad, &[]).has_wall_at(0, 12.5).is_none(), "sigma>0.30 must not promote");

    // When adjacent driving lane opens (p_outer >= 0.30), near-boundary bin clears immediately!
    let frame = RoadFrame::new(&[(0., 0.), (60., 0.)], None, PoseAt::default(), PoseAt::default(), std::iter::empty(), false);
    let open_road = RoadObservation {
        time: 1.0,
        path: &straight,
        lines: Some(&model_open_lane),
        road_edge_stds: [f32::INFINITY; 2],
        changing_lanes: false,
        meta: ModelMeta::default(),
    };
    bm_ok.update(1.0, STEP, 1.0, None, &frame, Some(open_road), PoseAt::default(), PoseAt::default(), &[], &[], &[]);
    assert!(bm_ok.has_wall_at(0, 12.5).is_none(), "near-boundary wall must clear immediately when adjacent lane opens");
}

#[test]
fn rw401_d_stationary_drift_clamp_rear_20m_and_early_heavy_handover() {
    // 1. Pre-prediction stationary clamp: radar_age 0.249/0.25/0.251, speed 0.499/0.50,
    // zero backward drift at stop and zero false rear transitions even with negative vision velocity.
    {
        let mut engine = MapEngine::default();
        let mut p = radar(59, 0.25, -3.5, -0.73);
        p.motion_state = 1;
        let pts = [p];
        for tick in 0..8 {
            let mut e = input(tick, &pts);
            e.speed = 0.0;
            engine.step(e);
        }
        engine.tracker.objects[0].state = TrackState::Confirmed;
        engine.tracker.objects[0].existence_log_odds = 3.0;
        engine.tracker.objects[0].v_s = -0.73;
        engine.tracker.objects[0].s = 0.30;
        let last_radar_t = 7.0 * STEP;

        // age = 0.250s (exact boundary -> NOT clamped yet).
        for step_i in 1..=5 {
            let mut e = input(7 + step_i, &[]);
            e.speed = 0.0;
            engine.step(e);
        }
        assert!(
            engine.tracker.objects[0].v_s < -0.5,
            "at age <= 0.250 s, v_s must not be clamped yet"
        );
        // Set s back to 0.30 and advance past age = 0.251 s -> clamped to v_s = 0.0, drift <= 0.05 m, 0 rear transitions!
        engine.tracker.objects[0].s = 0.30;
        let s_before = engine.tracker.objects[0].s;
        for step_i in 6..=40 {
            let mut e = input(7 + step_i, &[]);
            e.speed = 0.0;
            let out = engine.step(e);
            assert!(out.slots[3].is_none(), "stopped clutter must never enter LR (tick {})", 7 + step_i);
        }
        assert_eq!(engine.tracker.objects[0].v_s, 0.0);
        assert!((engine.tracker.objects[0].s - s_before).abs() <= 0.05);
        assert!(engine.tracker.objects[0].radar_age(47.0 * STEP) > 0.25 && last_radar_t > 0.0);

        // Speed boundary 0.499 vs 0.50 for unconfirmed track (outside zero_doppler_hold).
        for (spd, expect_clamp) in [(0.499, true), (0.500, false)] {
            let mut eng = MapEngine::default();
            let mut q = radar(61, 4.5, -3.5, -0.5);
            q.motion_state = 1;
            let qpts = [q];
            for tick in 0..4 {
                let mut e = input(tick, &qpts);
                e.speed = spd;
                eng.step(e);
            }
            eng.tracker.objects[0].existence_log_odds = 3.5;
            eng.tracker.objects[0].v_s = -0.5;
            for step_i in 1..=6 {
                let mut e = input(3 + step_i, &[]);
                e.speed = spd;
                eng.step(e);
            }
            assert_eq!(eng.tracker.objects[0].v_s == 0.0, expect_clamp, "speed={spd}");
        }
    }

    // 2. Early Heavy handover boundaries: s=3.50 vs 3.51, v_rel=-2.00 vs -2.01, Heavy vs Car, both sides L/R.
    for (side_y, front_slot, rear_slot) in [(-3.5_f32, 1usize, 3usize), (3.5_f32, 2usize, 4usize)] {
        for (kind, last_s, v_rel, expect_early) in [
            (VehicleKind::Heavy, 3.50_f32, -2.01_f32, true),
            (VehicleKind::Heavy, 3.51_f32, -2.01_f32, false),
            (VehicleKind::Heavy, 3.50_f32, -2.00_f32, false),
            (VehicleKind::Car, 2.00_f32, -5.00_f32, false),
            (VehicleKind::Motorcycle, 2.00_f32, -5.00_f32, false),
        ] {
            let mut engine = MapEngine::default();
            for tick in 0..8 {
                let x = last_s + (7 - tick) as f32 * (-v_rel) * STEP as f32;
                let pts = [radar(42, x, side_y, v_rel)];
                let mut e = input(tick, &pts);
                e.speed = 10.0;
                engine.step(e);
            }
            // Force exact confirmed kind & last_s right before disappearance.
            let vid = engine.tracker.objects[0].obj_id;
            engine.tracker.objects[0].state = TrackState::Confirmed;
            engine.tracker.objects[0].detector_kind = kind;
            engine.tracker.objects[0].kind = kind;
            let pts_last = [radar(42, last_s, side_y, v_rel)];
            let mut e_last = input(8, &pts_last);
            e_last.speed = 10.0;
            let out_last = engine.step(e_last);
            assert_eq!(out_last.slots[front_slot].map(|s| s.obj_id), Some(vid));

            // Radar disappears on tick 9!
            let mut e_lost = input(9, &[]);
            e_lost.speed = 10.0;
            let out_lost = engine.step(e_lost);
            if expect_early {
                let rear = out_lost.slots[rear_slot].expect("eligible heavy must hand over immediately");
                assert_eq!(rear.obj_id, vid);
                assert_eq!(rear.x, 0.0, "first rear tick must be exact 0.0 m");
                assert!(out_lost.slots[front_slot].is_none(), "front slot must be empty on 0 m handover tick");
            } else {
                assert!(
                    out_lost.slots[rear_slot].is_none(),
                    "ineligible case (kind={kind:?}, s={last_s}, v_rel={v_rel}) must not early-handover"
                );
            }
        }
    }

    // 3. No-BSD rear exit: fast pass hits -20.0 m and exits next tick; slow pass exits at 3.50 s.
    {
        // Fast pass (-10 m/s -> hits -20 m at 2.00 s = 40 ticks, exits at tick 41).
        let mut engine = MapEngine::default();
        for tick in 0..6 {
            let x = 2.0 + (5 - tick) as f32 * 0.5;
            let pts = [radar(42, x, 3.5, -10.0)];
            let mut e = input(tick, &pts);
            e.speed = 15.0;
            engine.step(e);
        }
        engine.tracker.objects[0].state = TrackState::Confirmed;
        engine.tracker.objects[0].detector_kind = VehicleKind::Heavy;
        engine.tracker.objects[0].kind = VehicleKind::Heavy;
        let pts6 = [radar(42, 2.0, 3.5, -10.0)];
        let mut e6 = input(6, &pts6);
        e6.speed = 15.0;
        engine.step(e6);
        let mut rear_xs = Vec::new();
        for tick in 7..60 {
            let mut e = input(tick, &[]);
            e.speed = 15.0;
            if let Some(rr) = engine.step(e).slots[4] {
                rear_xs.push((tick, rr.x));
            }
        }
        assert_eq!(rear_xs.first().unwrap().1, 0.0);
        assert!((rear_xs.last().unwrap().1 + 20.0).abs() <= 0.05, "fast pass must reach -20.0 m, got {:?}", rear_xs.last());
        assert!(rear_xs.len() <= 45, "fast pass must exit right after -20.0 m");

        // Slow pass (-2.5 m/s -> exits at 3.50 s = 71 ticks before reaching -20.0 m).
        let mut eng_slow = MapEngine::default();
        for tick in 0..6 {
            let x = 2.0 + (5 - tick) as f32 * 0.125;
            let pts = [radar(43, x, 3.5, -2.5)];
            let mut e = input(tick, &pts);
            e.speed = 10.0;
            eng_slow.step(e);
        }
        eng_slow.tracker.objects[0].state = TrackState::Confirmed;
        eng_slow.tracker.objects[0].detector_kind = VehicleKind::Heavy;
        eng_slow.tracker.objects[0].kind = VehicleKind::Heavy;
        let pts_s6 = [radar(43, 2.0, 3.5, -2.5)];
        let mut es6 = input(6, &pts_s6);
        es6.speed = 10.0;
        eng_slow.step(es6);
        let mut slow_ticks = Vec::new();
        for tick in 7..90 {
            let mut e = input(tick, &[]);
            e.speed = 10.0;
            if let Some(rr) = eng_slow.step(e).slots[4] {
                slow_ticks.push((tick, rr.x));
            }
        }
        let dur_s = f64::from(slow_ticks.last().unwrap().0 - slow_ticks.first().unwrap().0) * STEP;
        assert!((3.45..=3.55).contains(&dur_s), "slow pass must exit at 3.50 s cap, got {dur_s}");
    }
}

#[test]
fn rw401_codex_review_regressions() {
    let straight = ps(&[(0., 0.), (30., 0.), (60., 0.)]);
    let model_inner = inner_only_model(1.75, 0.85, 0.10);

    // B1: Vision-only motorcycle (3 captures) must NOT be blocked by a masked stationary radar echo.
    // Exact Codex counterexample: straight, stopped, p_inner=0.85, p_outer=0.10, oncoming (6.5,-3.6,-12),
    // stationary echo (3.2,-2.2,0), motorcycle box (4.7,-2.8) conf 0.90 at 0.40/0.70/1.00s -> LF Motorcycle!
    {
        let mut engine = MapEngine::default();
        let oncoming = radar(80, 6.5, -3.6, -12.0);
        let mut static_echo = radar(81, 3.2, -2.2, 0.0);
        static_echo.motion_state = 1;
        let pts = [oncoming, static_echo];
        let mut last_lf = None;
        for tick in 0..=22 {
            let t = f64::from(tick) * STEP;
            let road = RoadObservation {
                time: t,
                path: &straight,
                lines: Some(&model_inner),
                road_edge_stds: [f32::INFINITY; 2],
                changing_lanes: false,
                meta: ModelMeta::default(),
            };
            let mut e = input(tick, &pts);
            e.speed = 0.0;
            e.road = Some(road);
            let vis = (tick == 8 || tick == 14 || tick == 20).then_some(VisionObservation {
                time: t,
                x: 4.7,
                y: -2.8,
                kind: VehicleKind::Motorcycle,
                confidence: 0.90,
                side_camera: None,
                position: true,
            });
            e.vision = vis.as_slice();
            let out = engine.step(e);
            if tick >= 20 {
                last_lf = out.slots[1];
            }
        }
        let lf = last_lf.expect("vision-only motorcycle must appear on LF even with masked static echo");
        assert_eq!(lf.kind, VehicleKind::Motorcycle);
    }

    // B2.1: Depth-mismatched vision box (ratio = (2.30+1.52)/(4.0+1.52) = 0.692029 < 0.70) on
    // stationary radar must NOT pollute last_vision_t, vision_hits, kind, or support.
    {
        let mut engine = MapEngine::default();
        let mut p = radar(82, 4.0, -3.5, 0.0);
        p.motion_state = 1;
        let pts = [p];
        for tick in 0..=22 {
            let t = f64::from(tick) * STEP;
            let mut e = input(tick, &pts);
            e.speed = 0.0;
            let vis = (tick == 8 || tick == 14 || tick == 20).then_some(VisionObservation {
                time: t,
                x: 2.30,
                y: -3.5,
                kind: VehicleKind::Car,
                confidence: 0.90,
                side_camera: None,
                position: true,
            });
            e.vision = vis.as_slice();
            let out = engine.step(e);
            assert!(out.slots[1].is_none(), "depth-mismatched box must not confirm LF");
        }
        let obj = &engine.tracker.objects[0];
        assert_eq!(obj.evidence.last_vision_t, None, "depth-mismatched box must not write last_vision_t");
        assert_eq!(obj.vision_hits, 0, "depth-mismatched box must not increment vision_hits");
        assert_eq!(obj.kind, VehicleKind::Unknown, "depth-mismatched box must not vote kind");
    }

    // B2.1b (Codex delta Major 1): Depth-rejected stationary echo ID59 (4.0, -3.50) with lower
    // geometric cost must NOT shadow a depth-valid runner-up candidate ID60 (2.30, -4.70).
    {
        let mut engine = MapEngine::default();
        let model_outer40 = inner_only_model(1.75, 0.85, 0.40);
        let mut p59 = radar(59, 4.0, -3.50, 0.0);
        p59.motion_state = 1;
        let mut p60 = radar(60, 2.30, -4.70, 0.0);
        p60.motion_state = 1;
        let pts = [p59, p60];
        for tick in 0..=22 {
            let t = f64::from(tick) * STEP;
            let road = RoadObservation {
                time: t,
                path: &straight,
                lines: Some(&model_outer40),
                road_edge_stds: [f32::INFINITY; 2],
                changing_lanes: false,
                meta: ModelMeta::default(),
            };
            let mut e = input(tick, &pts);
            e.speed = 0.0;
            e.road = Some(road);
            let vis = (tick == 8 || tick == 14 || tick == 20).then_some(VisionObservation {
                time: t,
                x: 2.30,
                y: -3.50,
                kind: VehicleKind::Car,
                confidence: 0.90,
                side_camera: None,
                position: true,
            });
            e.vision = vis.as_slice();
            engine.step(e);
        }
        let o59 = engine
            .tracker
            .objects
            .iter()
            .find(|o| o.evidence.last_track_id == Some(59))
            .expect("ID59 present");
        let o60 = engine
            .tracker
            .objects
            .iter()
            .find(|o| o.evidence.last_track_id == Some(60))
            .expect("ID60 present");
        assert_eq!(
            o59.evidence.last_vision_t, None,
            "depth-mismatched ID59 must remain unpolluted"
        );
        assert!(
            o60.evidence
                .last_vision_t
                .is_some_and(|t| (t - 1.0).abs() < 1e-6),
            "depth-valid runner-up ID60 must receive the vision observation (got {:?})",
            o60.evidence.last_vision_t
        );
    }

    // B2.2: outside_stationary_boundary strictly requires p_inner >= 0.55 && p_outer < 0.30
    // (must return false when p_outer >= 0.75 even outside outer line).
    {
        let model_outer_conf = inner_only_model(1.75, 0.85, 0.80);
        let road = RoadObservation {
            time: 0.0,
            path: &straight,
            lines: Some(&model_outer_conf),
            road_edge_stds: [f32::INFINITY; 2],
            changing_lanes: false,
            meta: ModelMeta::default(),
        };
        assert!(
            !road_frame::outside_stationary_boundary(road, PoseAt::default(), PoseAt::default(), -1.8, 10.0, -6.5),
            "p_outer >= 0.75 must NOT be included in new inner-only stationary mask"
        );
    }

    // B2.3: Radar discontinuity (break_radar_continuity) clears stationary_vision_cand so a single
    // post-discontinuity capture cannot pair with a pre-discontinuity capture to confirm.
    {
        let mut engine = MapEngine::default();
        let mut p = radar(83, 10.0, -3.5, 0.0);
        p.motion_state = 1;
        let pts = [p];
        for tick in 0..8 {
            let mut e = input(tick, &pts);
            e.speed = 0.0;
            let vis = (tick == 6).then_some(VisionObservation {
                time: e.time,
                x: 10.0,
                y: -3.5,
                kind: VehicleKind::Car,
                confidence: 0.90,
                side_camera: None,
                position: true,
            });
            e.vision = vis.as_slice();
            engine.step(e);
        }
        assert!(engine.tracker.objects[0].stationary_vision_cand.is_some());
        engine.break_radar_continuity();
        assert!(
            engine.tracker.objects[0].stationary_vision_cand.is_none(),
            "break_radar_continuity must clear stationary_vision_cand"
        );
        // Second capture after discontinuity must act as 1st capture only, not confirm!
        let mut e2 = input(14, &pts);
        e2.speed = 0.0;
        let vis2 = [VisionObservation {
            time: e2.time,
            x: 10.0,
            y: -3.5,
            kind: VehicleKind::Car,
            confidence: 0.90,
            side_camera: None,
            position: true,
        }];
        e2.vision = &vis2;
        let out = engine.step(e2);
        assert!(out.slots[1].is_none(), "single capture after discontinuity must not confirm");
        assert!(!engine.tracker.objects[0].stationary_vision_confirmed);
    }

    // C1.1: Existing non-near_boundary wall bin (-3.5 m) updated by inner-boundary point chain (-2.2 m)
    // must record near_boundary = true and clear immediately when adjacent lane opens (p_outer = 0.30).
    {
        let mut bm = BarrierMap::default();
        let frame = RoadFrame::new(&[(0., 0.), (60., 0.)], None, PoseAt::default(), PoseAt::default(), std::iter::empty(), false);
        bm.sides[0][4] = barrier::WallBin {
            d_wall: -3.5,
            d_var: 0.1,
            log_odds: 2.0,
            static_posts: 3,
            edge_backed: true,
            near_boundary: false,
        };
        for i in 0..8 {
            let t = f64::from(i) * STEP;
            let road = RoadObservation {
                time: t,
                path: &straight,
                lines: Some(&model_inner),
                road_edge_stds: [f32::INFINITY; 2],
                changing_lanes: false,
                meta: ModelMeta::default(),
            };
            bm.update(t, STEP, 1.5, None, &frame, Some(road), PoseAt::default(), PoseAt::default(), &[], &[], &[]);
        }
        let chain_pts = [(10.0_f32, -2.2_f32), (12.5, -2.2), (14.5, -2.2), (16.5, -2.2), (18.5, -2.2)];
        let raw: Vec<RawPoint> = chain_pts
            .iter()
            .enumerate()
            .map(|(k, &(x, y))| {
                let mut p = radar(200 + k as u64, x, y, -1.5);
                p.motion_state = 1;
                p
            })
            .collect();
        for i in 8..13 {
            let t = f64::from(i) * STEP;
            let road = RoadObservation {
                time: t,
                path: &straight,
                lines: Some(&model_inner),
                road_edge_stds: [f32::INFINITY; 2],
                changing_lanes: false,
                meta: ModelMeta::default(),
            };
            bm.update(t, STEP, 1.5, None, &frame, Some(road), PoseAt::default(), PoseAt::default(), &raw, &[], &[]);
        }
        assert!(
            bm.sides[0][4].near_boundary,
            "existing regular bin updated by inner-boundary chain must mark near_boundary = true"
        );
        // Lane opens at exact p_outer = 0.30 -> must clear immediately!
        let model_open_30 = inner_only_model(1.75, 0.85, 0.30);
        let open_road = RoadObservation {
            time: 1.0,
            path: &straight,
            lines: Some(&model_open_30),
            road_edge_stds: [f32::INFINITY; 2],
            changing_lanes: false,
            meta: ModelMeta::default(),
        };
        bm.update(1.0, STEP, 1.5, None, &frame, Some(open_road), PoseAt::default(), PoseAt::default(), &[], &[], &[]);
        assert!(
            bm.has_wall_at(0, 12.5).is_none(),
            "re-trained near-boundary bin must clear immediately at p_outer = 0.30"
        );
    }

    // C1.2: At speed > 2.5 m/s, echoes with 0.8 < |v_ground| <= 1.3 must NOT promote via the
    // lower-floor inner-boundary point chain.
    {
        let mut bm = BarrierMap::default();
        let frame = RoadFrame::new(&[(0., 0.), (60., 0.)], None, PoseAt::default(), PoseAt::default(), std::iter::empty(), false);
        let speed = 3.0_f64;
        for i in 0..8 {
            let t = f64::from(i) * STEP;
            let road = RoadObservation {
                time: t,
                path: &straight,
                lines: Some(&model_inner),
                road_edge_stds: [f32::INFINITY; 2],
                changing_lanes: false,
                meta: ModelMeta::default(),
            };
            bm.update(t, STEP, speed, None, &frame, Some(road), PoseAt::default(), PoseAt::default(), &[], &[], &[]);
        }
        // v_ground ~ +1.1 m/s (0.8 < 1.1 <= 1.3): accepted into high-speed ring but NOT strict_static!
        let slow_moving_pts = [(10.0_f32, -2.1_f32), (12.5, -2.1), (14.5, -2.1), (16.5, -2.1), (18.5, -2.1)];
        let raw: Vec<RawPoint> = slow_moving_pts
            .iter()
            .enumerate()
            .map(|(k, &(x, y))| {
                let mut p = radar(220 + k as u64, x, y, -1.9); // v_rel=-1.9, speed=3.0 => v_ground ~ +1.05
                p.motion_state = 1;
                p
            })
            .collect();
        for i in 8..14 {
            let t = f64::from(i) * STEP;
            let road = RoadObservation {
                time: t,
                path: &straight,
                lines: Some(&model_inner),
                road_edge_stds: [f32::INFINITY; 2],
                changing_lanes: false,
                meta: ModelMeta::default(),
            };
            bm.update(t, STEP, speed, None, &frame, Some(road), PoseAt::default(), PoseAt::default(), &raw, &[], &[]);
        }
        assert!(
            bm.has_wall_at(0, 12.5).is_none(),
            "0.8 < |v_ground| <= 1.3 echoes at speed > 2.5 must not promote lower-floor inner-boundary wall"
        );
    }

    // D1.1: Early Heavy handover must NOT fire if the Heavy's raw radar track_id is still present in
    // this normal radar tick (even if filtered out by lateral/distance gate or unmatched).
    {
        let mut engine = MapEngine::default();
        for tick in 0..8 {
            let x = 2.0 + (7 - tick) as f32 * 0.25;
            let pts = [radar(42, x, 3.5, -5.0)];
            let mut e = input(tick, &pts);
            e.speed = 10.0;
            engine.step(e);
        }
        let vid = engine.tracker.objects[0].obj_id;
        engine.tracker.objects[0].state = TrackState::Confirmed;
        engine.tracker.objects[0].detector_kind = VehicleKind::Heavy;
        engine.tracker.objects[0].kind = VehicleKind::Heavy;
        let pts8 = [radar(42, 2.0, 3.5, -5.0)];
        let mut e8 = input(8, &pts8);
        e8.speed = 10.0;
        assert_eq!(engine.step(e8).slots[2].map(|s| s.obj_id), Some(vid));

        // Tick 9: raw track_id=42 is STILL present in raw radar, but outside d.abs() > 8.5 (filtered out)!
        let pts9 = [radar(42, 1.8, 10.0, -5.0)];
        let mut e9 = input(9, &pts9);
        e9.speed = 10.0;
        let out9 = engine.step(e9);
        assert!(
            out9.slots[4].is_none(),
            "raw track_id still present (filtered/unmatched) must NOT trigger early heavy handover"
        );
    }

    // D1.2: During stationary clamp (radar_age > 0.25s, speed = 0.0), negative vision position
    // innovation must NOT drag o.s backward or trigger rear transition; and verified independent
    // forward motion is exempt from clamping.
    {
        let mut engine = MapEngine::default();
        let mut p = radar(59, 0.35, -3.5, -0.73);
        p.motion_state = 1;
        let pts = [p];
        for tick in 0..8 {
            let mut e = input(tick, &pts);
            e.speed = 0.0;
            engine.step(e);
        }
        engine.tracker.objects[0].state = TrackState::Confirmed;
        engine.tracker.objects[0].existence_log_odds = 3.0;
        engine.tracker.objects[0].v_s = -0.73;
        engine.tracker.objects[0].s = 0.35;
        // Advance past age = 0.25 s with negative vision boxes trying to drag s toward/past 0.
        for step_i in 1..=14 {
            let tick = 7 + step_i;
            let t = f64::from(tick) * STEP;
            let mut e = input(tick, &[]);
            e.speed = 0.0;
            let vis = (step_i >= 7).then_some(VisionObservation {
                time: t,
                x: 0.05, // negative innovation (0.05 - 0.35 = -0.30), ratio (1.57/1.87=0.84 -> passes depth_ok!)
                y: -3.5,
                kind: VehicleKind::Car,
                confidence: 0.85,
                side_camera: None,
                position: true,
            });
            e.vision = vis.as_slice();
            let out = engine.step(e);
            assert!(out.slots[3].is_none(), "clamped stopped track must not be dragged into LR by vision (tick {tick})");
        }
        assert!(
            engine.tracker.objects[0].s >= 0.05 && (engine.tracker.objects[0].s - 0.35).abs() <= 0.25,
            "clamped track must not be dragged backward by vision innovation after clamp engages: s={}",
            engine.tracker.objects[0].s
        );
        // Verify zero backward movement once clamped (tick 14..21).
        let s_clamped = engine.tracker.objects[0].s;
        for step_i in 15..=24 {
            let tick = 7 + step_i;
            let t = f64::from(tick) * STEP;
            let mut e = input(tick, &[]);
            e.speed = 0.0;
            let vis = [VisionObservation {
                time: t,
                x: 0.02,
                y: -3.5,
                kind: VehicleKind::Car,
                confidence: 0.85,
                side_camera: None,
                position: true,
            }];
            e.vision = &vis;
            let out = engine.step(e);
            assert!(out.slots[3].is_none());
            assert!(
                engine.tracker.objects[0].s >= s_clamped - 1e-6,
                "clamped s must not decrease under negative vision innovation: {} < {}",
                engine.tracker.objects[0].s,
                s_clamped
            );
        }

        // Verified independent forward motion (moved + verified_travel >= 1.5 + v_abs > 0.8) must NOT be clamped.
        let mut eng_mv = MapEngine::default();
        let pts_mv = [radar(65, 5.0, -3.5, 0.7)];
        for tick in 0..4 {
            let mut e = input(tick, &pts_mv);
            e.speed = 0.4;
            eng_mv.step(e);
        }
        eng_mv.tracker.objects[0].state = TrackState::Confirmed;
        eng_mv.tracker.objects[0].moved = true;
        eng_mv.tracker.objects[0].verified_travel = 2.5;
        eng_mv.tracker.objects[0].v_s = 0.65; // v_abs = 0.65 + 0.4 = 1.05 > 0.8
        for step_i in 1..=7 {
            let mut e = input(3 + step_i, &[]);
            e.speed = 0.4;
            eng_mv.step(e);
        }
        assert!(
            eng_mv.tracker.objects[0].v_s > 0.5 && !eng_mv.tracker.objects[0].stationary_clamped,
            "verified independently moving forward vehicle must not be stationary-clamped"
        );
    }
}

#[test]
fn vision_only_side_motorcycle_accepts_device_latency_up_to_350ms_and_rejects_stale() {
    use crate::input::model_v2::Line;

    let path = ps(&[(0., 0.), (10., 0.), (20., 0.), (30., 0.)]);
    let road_model = Model {
        lane_lines: [-5.25, -1.75, 1.75, 5.25]
            .map(|y| Line {
                x: vec![0., 30.],
                y: vec![y, y],
            })
            .into(),
        lane_line_probs: vec![0.8; 4],
        road_edges: Vec::new(),
    };

    // Realistic SideL latency on device is 202-258 ms (capture + MNN inference + 20 Hz tick wait).
    // Verify age=0.25 s creates and confirms a vision-only LF motorcycle track, while age=0.40 s is rejected.
    let mut engine = MapEngine::default();
    let mut confirmed_lf = None;
    for tick in 0..40_u32 {
        let mut e = input(tick, &[]);
        e.speed = 0.0;
        e.road = Some(RoadObservation {
            time: e.time,
            path: &path,
            lines: Some(&road_model),
            road_edge_stds: [0.2; 2],
            changing_lanes: false,
            meta: ModelMeta::default(),
        });
        let vis = if tick >= 10 && (tick - 10) % 6 == 0 {
            vec![VisionObservation {
                time: e.time - 0.25,
                x: 3.0,
                y: -3.2,
                kind: VehicleKind::Motorcycle,
                confidence: 0.65,
                side_camera: None,
                position: true,
            }]
        } else {
            Vec::new()
        };
        e.vision = &vis;
        let out = engine.step(e);
        if let Some(lf) = out.slots[1] {
            confirmed_lf = Some(lf);
        }
    }
    let lf = confirmed_lf.expect("SideL motorcycle at age=250 ms must create and confirm LF track");
    assert_eq!(lf.kind, VehicleKind::Motorcycle);

    // Observations older than 350 ms (e.g. 400 ms) must still be rejected for vision-only track creation.
    let mut stale_engine = MapEngine::default();
    for tick in 0..40_u32 {
        let mut e = input(tick, &[]);
        e.speed = 0.0;
        e.road = Some(RoadObservation {
            time: e.time,
            path: &path,
            lines: Some(&road_model),
            road_edge_stds: [0.2; 2],
            changing_lanes: false,
            meta: ModelMeta::default(),
        });
        let vis = if tick >= 10 && (tick - 10) % 6 == 0 {
            vec![VisionObservation {
                time: e.time - 0.40,
                x: 3.0,
                y: -3.2,
                kind: VehicleKind::Motorcycle,
                confidence: 0.65,
                side_camera: None,
                position: true,
            }]
        } else {
            Vec::new()
        };
        e.vision = &vis;
        let out = stale_engine.step(e);
        assert!(
            out.slots[1].is_none(),
            "stale age=400 ms vision observation must not create a vision-only track"
        );
    }
}

// Feed the same stationary return on every tick so the two captures share radar continuity.
fn stationary_queue_captures(x: f32, outer_prob: f32, frames: &[(u32, f64, bool)]) -> Vec<bool> {
    let mut engine = MapEngine::default();
    let model = inner_only_model(1.75, 0.85, outer_prob);
    let path = ps(&[(0., 0.), (30., 0.)]);
    let mut stationary = radar(32, x, -3.0, 0.);
    stationary.motion_state = 1;
    let points = [stationary];
    let mut confirmed = Vec::new();
    for tick in 0..=frames.last().unwrap().0 {
        let mut entry = input(tick, &points);
        entry.road = Some(RoadObservation {
            time: entry.time,
            path: &path,
            lines: Some(&model),
            road_edge_stds: [f32::INFINITY; 2],
            changing_lanes: false,
            meta: ModelMeta::default(),
        });
        let obs = frames.iter().find(|&&(frame, _, _)| frame == tick).map(
            |&(_, confidence, side_camera)| VisionObservation {
                time: entry.time,
                x: f64::from(x),
                y: -3.0,
                kind: VehicleKind::Car,
                confidence,
                side_camera: side_camera.then_some(true),
                position: true,
            },
        );
        entry.vision = obs.as_slice();
        engine.step(entry);
        if obs.is_some() {
            confirmed.push(engine.tracker.objects.iter().any(|o| o.stationary_vision_confirmed));
        }
    }
    confirmed
}

#[test]
fn stationary_crop_front_captures_can_be_five_seconds_apart() {
    assert_eq!(
        stationary_queue_captures(12., 0.8, &[(30, 0.60, false), (130, 0.60, false)]),
        [false, true]
    );
    assert_eq!(
        stationary_queue_captures(12., 0.8, &[(30, 0.60, false), (147, 0.60, false)]),
        [false, false]
    );
}

#[test]
fn pipeline_crop_front_confirms_moderate_box_after_five_seconds() {
    use crate::pipeline::Pipeline;
    use crate::vision::{
        kind::{FrontCam, FOCAL},
        Box as VisionBox, FrontBox,
    };

    let calib = [0., 0., 0., 0., 0., 0., 1.25];
    let camera = FrontCam::new([0.; 3], 1.25).unwrap();
    for speed in [0.0, 0.7] {
        let mut pipeline = Pipeline::new(1);
        for tick in 0..=130 {
            let stamp = 1_000_000_000 + tick * 50_000_000;
            let x = 12. - (tick as f64 - 30.) * STEP * speed;
            if tick == 30 || tick == 130 {
                let (u, v) = camera.radar_ground(x, 3.0).unwrap();
                let px = FOCAL / (x + det_rules::CAM2B);
                let body = FrontBox {
                    detection: VisionBox {
                        xyxy: [u - 0.9 * px, v - 1.5 * px, u + 0.9 * px, v],
                        confidence: 0.58,
                        class_id: 2,
                    },
                    cut: false,
                };
                pipeline.front_frame(stamp, &calib, std::slice::from_ref(&body));
                if tick == 30 {
                    pipeline.front_frame(stamp, &calib, &[body]);
                }
            }
            let mut point = radar(32, x as f32, -3., -speed as f32);
            point.motion_state = 1;
            let map = pipeline.step_for_test(stamp, speed, &[point]);
            assert_eq!(map.slots[1].is_some(), tick == 130, "speed={speed} tick={tick}");
        }
    }
}

#[test]
fn strong_stationary_first_capture_requires_an_inside_adjacent_lane() {
    assert_eq!(stationary_queue_captures(12., 0.8, &[(30, 0.65, false)]), [true]);
    assert_eq!(
        stationary_queue_captures(12., 0.1, &[(30, 0.65, false), (44, 0.65, false)]),
        [false, true]
    );
    assert_eq!(stationary_queue_captures(12., 0.8, &[(30, 0.649, false)]), [false]);
}

#[test]
fn stationary_side_followup_at_point_42_requires_existing_inside_evidence() {
    assert_eq!(
        stationary_queue_captures(8.3, 0.8, &[(30, 0.54, false), (44, 0.42, true)]),
        [false, true]
    );
    assert_eq!(
        stationary_queue_captures(8.3, 0.1, &[(30, 0.54, false), (44, 0.42, true)]),
        [false, false]
    );
    assert_eq!(
        stationary_queue_captures(8.3, 0.8, &[(30, 0.54, false), (44, 0.42, false)]),
        [false, false]
    );
    assert_eq!(
        stationary_queue_captures(8.3, 0.8, &[(30, 0.42, true), (44, 0.42, true)]),
        [false, false]
    );
}

#[test]
fn ego_braking_preserves_vision_only_track_but_cannot_rescue_true_oncoming_motion() {
    let path = ps(&[(0., 0.), (30., 0.)]);
    let model = inner_only_model(1.75, 0.85, 0.8);
    for ground_speed in [0.0, -0.85, -1.05] {
        let mut engine = MapEngine::default();
        for tick in 0..4 {
            let mut entry = input(tick, &[]);
            entry.speed = 2.;
            entry.road = Some(RoadObservation {
                time: entry.time,
                path: &path,
                lines: Some(&model),
                road_edge_stds: [f32::INFINITY; 2],
                changing_lanes: false,
                meta: ModelMeta::default(),
            });
            let obs = (tick == 3).then_some(VisionObservation {
                time: entry.time,
                x: 4.,
                y: -3.,
                kind: VehicleKind::Motorcycle,
                confidence: 0.6,
                side_camera: Some(false),
                position: true,
            });
            entry.vision = obs.as_slice();
            engine.step(entry);
        }
        engine.tracker.objects[0].v_s = ground_speed - 2.;
        let mut braking = input(4, &[]);
        braking.speed = 0.9;
        engine.step(braking);
        if ground_speed >= -0.9 {
            let o = &engine.tracker.objects[0];
            assert_eq!(o.radar_hits, 0);
            assert!((o.v_s + 0.9 - ground_speed).abs() < 1e-9);
        } else {
            assert!(engine.tracker.objects.is_empty());
        }
    }
}

#[test]
fn three_recent_side_captures_confirm_near_vision_only_track_in_a_lane() {
    let path = ps(&[(0., 0.), (30., 0.)]);
    for (outer_prob, middle_conf, last_tick, expected) in [
        (0.8, 0.57, 38, true),
        (0.8, 0.35, 38, false),
        (0.8, 0.57, 42, false),
        (0.1, 0.57, 38, false),
    ] {
        let mut engine = MapEngine::default();
        let model = inner_only_model(1.75, 0.85, outer_prob);
        for tick in 0..=last_tick {
            let mut entry = input(tick, &[]);
            entry.speed = 1.;
            entry.road = Some(RoadObservation {
                time: entry.time,
                path: &path,
                lines: Some(&model),
                road_edge_stds: [f32::INFINITY; 2],
                changing_lanes: false,
                meta: ModelMeta::default(),
            });
            let confidence = if tick == 10 {
                Some(0.49)
            } else if tick == 24 {
                Some(middle_conf)
            } else {
                (tick == last_tick).then_some(0.76)
            };
            let obs = confidence.map(|confidence| VisionObservation {
                time: entry.time - 0.25,
                x: 3.,
                y: -3.,
                kind: VehicleKind::Motorcycle,
                confidence,
                side_camera: Some(false),
                position: true,
            });
            entry.vision = obs.as_slice();
            let out = engine.step(entry);
            assert_eq!(out.slots[1].is_some(), expected && tick == last_tick);
        }
    }
}

fn stopped_overlap_tick<'a>(
    tick: u32,
    points: &'a [RawPoint],
    vision: &'a [VisionObservation],
) -> EngineInput<'a> {
    let mut entry = input(tick, points);
    if let Some(ff) = points.first().filter(|point| point.track_id == 40) {
        entry.lead = Some((
            entry.time,
            DisplayLead {
                motion: (ff.d_rel.into(), ff.y_rel.into(), ff.v_rel.into()),
                measured_track: Some(40),
                model_prob: 0.98,
            },
        ));
    }
    entry.vision = vision;
    entry
}

fn overlap_box(tick: u32, x: f64, y: f64, delay: f64) -> VisionObservation {
    VisionObservation {
        time: f64::from(tick) * STEP - delay,
        x,
        y,
        confidence: 0.9,
        kind: VehicleKind::Car,
        side_camera: Some(false),
        position: true,
    }
}

fn stopped_overlap_pair(sign: f32) -> (MapEngine, [RawPoint; 2], usize, usize) {
    let mut engine = MapEngine::default();
    let points = [radar(40, 3.5, 0.80 * sign, 0.), radar(33, 6.5, 2.05 * sign, 0.)];
    let front_slot = if sign < 0. { 1 } else { 2 };
    let rear_slot = front_slot + 2;
    for tick in 0..12 {
        engine.step(stopped_overlap_tick(tick, &points, &[]));
    }
    assert_eq!(engine.displayed[0].unwrap().last_track_id, Some(40));
    assert_eq!(engine.displayed[front_slot].unwrap().last_track_id, Some(33));
    (engine, points, front_slot, rear_slot)
}

#[test]
fn stationary_shared_box_releases_for_independent_radar_or_expires_without_departure_flash() {
    for sign in [-1., 1.] {
        for delay in [0.15, 0.65] {
            for reacquire in [true, false] {
                let (mut engine, points, front_slot, _) = stopped_overlap_pair(sign);
                let old_vid = engine.displayed[front_slot].unwrap().obj_id;
                let mut first_hidden = None;
                let mut prior_vision = None;
                for tick in 12..42 {
                    let separate_car = [radar(40, 3.5, 0.80 * sign, 0.), radar(39, 5.2, 2.9 * sign, 1.88)];
                    let returns = if reacquire && tick == 21 { &separate_car[..] } else { &points[..1] };
                    let distance_since_departure = if reacquire {
                        0.
                    } else {
                        (f64::from(tick) * STEP - delay - 20. * STEP).max(0.) * 1.6
                    };
                    let shared = [overlap_box(tick, 5.75 - distance_since_departure, 1.45 * f64::from(sign), delay)];
                    let mut entry = stopped_overlap_tick(tick, returns, &shared);
                    if !reacquire && tick >= 21 {
                        entry.speed = 1.6;
                        entry.lead = None;
                    }
                    let slot = engine.step(entry).slots[front_slot];
                    if reacquire && tick == 21 {
                        assert_eq!(slot.and_then(|s| s.last_track_id), Some(39));
                        assert_eq!(slot.unwrap().obj_id, old_vid);
                        break;
                    }
                    if engine.objects().iter().any(|o| o.obj_id == old_vid && o.side_suppressed()) {
                        assert!(slot.is_none());
                        first_hidden.get_or_insert(tick);
                    }
                    if !reacquire && first_hidden.is_some() {
                        assert!(slot.is_none(), "display flashed at tick {tick}, side {sign}, delay {delay}: {slot:?}; {:?}", engine.objects().iter().map(|o| (o.obj_id,o.front_overlap,o.evidence.last_vision_t)).collect::<Vec<_>>());
                    }
                    let ghost = engine.objects().iter().find(|o| o.obj_id == old_vid);
                    if let Some(hidden_at) = first_hidden {
                        if tick < hidden_at + 20 {
                            let ghost = ghost.expect("one second recovery interval");
                            let frozen = prior_vision.get_or_insert(ghost.evidence.last_vision_t);
                            assert_eq!(*frozen, ghost.evidence.last_vision_t);
                        } else if tick > hidden_at + 20 {
                            assert!(ghost.is_none(), "suppressed object was retained past one second");
                        }
                    }
                }
                assert!(first_hidden.is_some(), "shared box never suppressed side {sign}, delay {delay}");
            }
        }
    }
}

#[test]
fn stationary_close_pair_keeps_independent_radar_and_separate_camera_on_both_sides() {
    for sign in [-1., 1.] {
        let (mut engine, points, front_slot, _) = stopped_overlap_pair(sign);
        let vid = engine.displayed[front_slot].unwrap().obj_id;
        for tick in 12..32 {
            let shared = overlap_box(tick, 5.75, 1.45 * f64::from(sign), 0.15);
            // A second box with its own bearing is valid even across the close geometric pair.
            let separate = overlap_box(tick, 6.5, 2.55 * f64::from(sign), 0.15);
            let observations = if tick % 2 == 0 { [shared, separate] } else { [separate, shared] };
            let (radar, camera) = if tick < 20 {
                (&points[..], &observations[..1])
            } else {
                (&points[..1], &observations[..])
            };
            let out = engine.step(stopped_overlap_tick(tick, radar, camera));
            let slot = out.slots[front_slot];
            assert_eq!(slot.map(|s| s.obj_id), Some(vid), "tick {tick}, side {sign}: {:?}", engine.objects().iter().map(|o| (o.obj_id,o.s,o.d,o.v_s,o.lane_u,o.effective_lane,o.front_overlap,o.evidence.last_vision_t)).collect::<Vec<_>>());
        }
    }
}

#[test]
fn independently_measured_side_car_hands_off_at_origin_with_bsd() {
    for sign in [-1., 1.] {
        let (mut engine, _, front_slot, rear_slot) = stopped_overlap_pair(sign);
        let vid = engine.displayed[front_slot].unwrap().obj_id;
        let mut handed_off = false;
        for tick in 12..65 {
            let x = 6.5 - (tick - 12) as f32 * 0.22;
            let side = radar(33, x.max(0.2), 2.05 * sign, -4.4);
            let samples = [radar(40, 3.5, 0.80 * sign, 0.), side];
            let radar = if x > 0.5 { &samples[..] } else { &samples[..1] };
            let mut entry = stopped_overlap_tick(tick, radar, &[]);
            entry.speed = if x > 0.5 { 4.5 } else { 5. };
            entry.blind[front_slot - 1] = x < 1.;
            let out = engine.step(entry);
            if let Some(rear) = out.slots[rear_slot].filter(|rear| rear.obj_id == vid) {
                assert_eq!(rear.x, 0.0);
                assert!(out.blind[front_slot - 1]);
                assert!(out.slots[front_slot].is_none());
                handed_off = true;
                break;
            }
            assert_eq!(out.slots[front_slot].map(|s| s.obj_id), Some(vid), "tick {tick}, side {sign}");
        }
        assert!(handed_off, "did not hand off on side {sign}");
        assert!(engine.objects().iter().any(|o| o.obj_id == vid && o.in_rear_zone));
    }
}

#[test]
fn independent_track_after_overlap_expiry_uses_normal_confirmation_on_both_sides() {
    for sign in [-1., 1.] {
        let (mut engine, points, front_slot, _) = stopped_overlap_pair(sign);
        let expired = engine.displayed[front_slot].unwrap().obj_id;
        let mut clean = MapEngine::default();
        for tick in 0..42 {
            clean.step(stopped_overlap_tick(tick, &points[..1], &[]));
            if tick >= 12 {
                let shared = [overlap_box(tick, 5.75, 1.45 * f64::from(sign), 0.15)];
                engine.step(stopped_overlap_tick(tick, &points[..1], &shared));
            }
        }
        assert!(engine.objects().iter().all(|o| o.obj_id != expired));
        let mut first = None;
        for tick in 42..52 {
            let x = 4.65 + (tick - 42) as f32 * 0.1;
            let radar = [radar(40, 3.5, 0.80 * sign, 0.), radar(39, x, 2.75 * sign, 1.88)];
            let a = clean.step(stopped_overlap_tick(tick, &radar, &[])).slots[front_slot];
            let b = engine.step(stopped_overlap_tick(tick, &radar, &[])).slots[front_slot];
            assert_eq!(a.and_then(|s| s.last_track_id), b.and_then(|s| s.last_track_id));
            if let Some(b) = b {
                assert_eq!(b.last_track_id, Some(39));
                assert_ne!(b.obj_id, expired);
                first.get_or_insert(tick);
            }
        }
        assert_eq!(first, Some(45));
    }
}
