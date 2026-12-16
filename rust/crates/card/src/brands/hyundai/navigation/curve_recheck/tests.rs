use super::*;
use crate::brands::hyundai::wire::values;

// TUCSON_CURVE_RLOGS is a colon-separated list of ordered rlog.zst paths
// (December 16, segments 15-17). Use the recorded stock outputs as baseline.
#[test]
#[ignore = "requires local NX4 rlogs"]
fn replay_tucson_curve_2023() -> Result<(), Box<dyn std::error::Error>> {
    use openpilot_cereal::log_capnp::event;
    use std::{env, fs::File, io::BufReader, path::Path};
    let dbc = Dbc::load(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc"),
    )?;
    let mut tracker = Tracker::default();
    let mut packets = Vec::new();
    let mut bytes = Vec::new();
    let mut hits = Vec::new();
    for path in env::split_paths(&env::var_os("TUCSON_CURVE_RLOGS").expect("supply ordered rlogs"))
    {
        let mut input = BufReader::new(zstd::stream::read::Decoder::new(File::open(path)?)?);
        while ccnc_map::input::framing::next(&mut input, &mut bytes)? {
            let message = capnp::serialize::read_message_from_flat_slice(
                &mut bytes.as_slice(),
                Default::default(),
            )?;
            let e = message.get_root::<event::Reader<'_>>()?;
            let now = e.get_log_mono_time();
            match e.which() {
                Ok(event::Can(Ok(can))) if e.get_valid() => {
                    let mut frames = Vec::new();
                    for f in can {
                        if f.get_src() == 0
                            && matches!(
                                f.get_address(),
                                0x4A3 | 0x4B4 | 0x4B9 | 0x4BA | 0x4B7 | 0x4BF | 0x4DC | 0x4B0
                            )
                        {
                            frames.push(openpilot_can::Frame {
                                address: f.get_address(),
                                bus: 0,
                                data: f.get_dat()?.into(),
                            });
                        }
                    }
                    if !frames.is_empty() {
                        packets.push(Packet {
                            mono_time: now,
                            frames,
                        });
                    }
                }
                Ok(event::CarState(Ok(c))) => {
                    let mut copy = capnp::message::Builder::new_default();
                    copy.set_root(c)?;
                    let mut car = copy.get_root::<car_state::Builder>()?;
                    // A CAN event can be logged before a carState that used
                    // an earlier packet. Keep future samples for their tick.
                    let radar = c.get_radar_input()?;
                    let at = radar.get_receive_mono_time();
                    let count =
                        packets.partition_point(|p| p.mono_time <= radar.get_last_can_mono_time());
                    tracker.update(
                        &packets[..count],
                        0,
                        &dbc,
                        at,
                        CurveConfig {
                            speed_factor: 0.9,
                            lower_limit: 40.,
                            decel_rate: 1.7,
                            ..CurveConfig::default()
                        },
                        car.reborrow(),
                    );
                    packets.drain(..count);
                    let result = car.reborrow_as_reader();
                    if result.get_vehicle_navi_curve_route_active()
                        && !c.get_vehicle_navi_curve_route_active()
                    {
                        assert_eq!(c.get_vehicle_navi_curve_route_state(), 3);
                        assert!(!result.get_vehicle_navi_curve_is_ramp());
                        let distance = result.get_vehicle_navi_curve_distance();
                        let curvature = result.get_vehicle_navi_curve_curvature();
                        hits.push((now, distance, curvature));
                    }
                }
                _ => {}
            }
        }
    }
    eprintln!(
        "added={} first={:?} last={:?}",
        hits.len(),
        hits.first(),
        hits.last()
    );
    assert!(hits
        .iter()
        .any(|&(ns, d, k)| (1049 * SECOND..1054 * SECOND).contains(&ns)
            && d > 40.
            && (k - 1. / 92.4).abs() < 1e-6));
    assert!(hits
        .iter()
        .all(|&(ns, _, k)| (1049 * SECOND..1057 * SECOND).contains(&ns) && k > 0.));
    Ok(())
}

fn segment(path: u8, route: u8) -> Values {
    values(&[
        ("BYTE_1", 10.),
        ("BYTE_2", f64::from(path << 5)),
        ("BYTE_3", f64::from((route << 6) | (path >> 3))),
    ])
}

fn curve(offset: f64, code: f64) -> Values {
    values(&[
        ("PROSHORT_PROFILE_TYPE", 1.),
        ("PROSHORT_PATH_INDEX", 8.),
        ("PROSHORT_OFFSET", offset),
        ("PROSHORT_DISTANCE", 85.),
        ("PROSHORT_VALUE_0", code),
    ])
}

fn approach() -> Tracker {
    let mut t = Tracker::default();
    t.consume(0x4B9, &segment(8, 1), SECOND);
    // December 16: 4BA repeats 52 and 81 ms later, after the
    // ordinary route has already expired. Selection returns on approach.
    for dt in [0, 52_000_000, 81_000_000] {
        t.consume(0x4BA, &curve(1824., 532.), 5 * SECOND + dt);
    }
    t.distance = 22.;
    let mut next = curve(1972., 552.);
    next.insert("PROSHORT_DISTANCE".into(), 10.);
    for dt in [0, 78_000_000] {
        t.consume(0x4BA, &next, 6 * SECOND + dt);
    }
    t.consume(0x4B9, &segment(8, 1), 47 * SECOND);
    t.distance = 1600.;
    t.consume(0x4B9, &segment(8, 1), 95 * SECOND);
    t.distance = 1730.;
    t
}

#[test]
fn requires_new_same_path_profile_and_matching_motion() {
    let mut t = approach();
    assert!(t.candidate(104 * SECOND, 5.).is_none());
    let mut wrong = curve(1978., 502.);
    wrong.insert("PROSHORT_PATH_INDEX".into(), 9.);
    t.consume(0x4BA, &wrong, 103 * SECOND);
    t.consume(0x4B7, &curve(1978., 502.), 103 * SECOND);
    assert!(t.candidate(104 * SECOND, 5.).is_none());
    assert!(t.points.iter().all(|p| p.profile.is_none()));
    let mut t = approach();
    t.consume(0x4BA, &curve(1978., 502.), 104 * SECOND);
    assert!(t.candidate(104 * SECOND, -12.).is_none());
    assert!(t.candidate(104 * SECOND, 0.).is_none());
    let (meters, curvature, _) = t.candidate(104 * SECOND, 5.).unwrap();
    assert_eq!(meters, 94.);
    assert!((curvature - 1. / 92.4).abs() < 1e-9);
    assert!(t.candidate(111 * SECOND, 5.).is_none());
    t.distance = 1825.;
    assert!(t.candidate(109 * SECOND, 5.).is_none());
}

#[test]
fn reset_or_change_cannot_resurrect_a_point_on_reselection() {
    for (path, route) in [(9, 1), (8, 0), (8, 2), (8, 3), (0, 1), (63, 1)] {
        let mut t = approach();
        t.consume(0x4B9, &segment(path, route), 99 * SECOND);
        t.consume(0x4B9, &segment(8, 1), 100 * SECOND);
        t.consume(0x4BA, &curve(1978., 502.), 104 * SECOND);
        assert!(t.candidate(104 * SECOND, 5.).is_none());
    }
}

#[test]
fn rejects_singleton_opposite_ambiguous_and_exit_points() {
    for case in 0..8 {
        let mut t = approach();
        match case {
            0 => t.points[0].repeated = false,
            1 => {
                t.consume(0x4BA, &curve(110., 490.), 103 * SECOND);
            }
            2 => {
                t.consume(0x4BA, &curve(94., 546.), 103 * SECOND);
            }
            3 => {
                t.consume(0x4DC, &curve(125., 532.), 103 * SECOND);
            }
            4 => {
                t.points.pop();
            }
            5 => {
                t.points[1].target += 30.;
            }
            6 => {
                t.consume(0x4BA, &curve(210., 490.), 103 * SECOND);
            }
            _ => {
                t.consume(
                    0x4BF,
                    &values(&[("STUB_OFFSET", 50.), ("STUB_BRANCH_TYPE", 73.)]),
                    103 * SECOND,
                );
            }
        }
        t.consume(0x4BA, &curve(1978., 502.), 104 * SECOND);
        assert!(t.candidate(104 * SECOND, 5.).is_none(), "case {case}");
    }
}

#[test]
fn only_fresh_unobstructed_approaches_can_start() {
    let dbc = Dbc::parse("empty", "").unwrap();
    let now = 104 * SECOND;
    for case in 0..13 {
        let mut t = approach();
        t.tick = now;
        t.position = now;
        t.road = now;
        t.consume(0x4BA, &curve(1978., 502.), now);
        let mut msg = capnp::message::Builder::new_default();
        let mut car = msg.init_root::<car_state::Builder>();
        car.set_gear_shifter(GearShifter::Drive);
        car.set_can_valid(true);
        car.set_vehicle_navi_curve_route_state(3);
        car.set_vehicle_navi_curve_road_allowed(true);
        car.set_v_ego(15.);
        car.set_steering_angle_deg(5.);
        match case {
            0 => {}
            1 => car.set_right_blinker(true),
            2 => car.set_left_blinker(true),
            3 => car.set_vehicle_navi_frw_info(2),
            4 => car.set_vehicle_navi_junction_type(1),
            5 => car.set_vehicle_navi_curve_is_ramp(true),
            6 => car.set_gear_shifter(GearShifter::Reverse),
            7 => car.set_can_valid(false),
            8 => t.position -= SECOND + 1,
            9 => t.road -= SECOND + 1,
            10 => t.distance = 1790.,
            11 => car.set_v_ego(30.),
            _ => t.tick += 1,
        }
        t.update(&[], 0, &dbc, now, CurveConfig::default(), car.reborrow());
        let result = car.reborrow_as_reader();
        assert_eq!(
            result.get_vehicle_navi_curve_route_active(),
            case == 0,
            "case {case}"
        );
        assert_eq!(result.get_vehicle_navi_curve_speed() > 0., case == 0);
        assert_eq!(result.get_vehicle_navi_curve_is_ramp(), case == 5);
        assert_eq!(result.get_vehicle_navi_junction_type(), u8::from(case == 4));
    }
}

#[test]
fn selection_gap_and_unanchored_bursts_cannot_seed_a_new_trip() {
    let mut t = approach();
    t.consume(0x4B9, &segment(8, 1), 156 * SECOND);
    assert!(t.points.is_empty());
    t.consume(0x4B9, &segment(8, 2), 157 * SECOND);
    t.consume(0x4BA, &curve(1824., 532.), 158 * SECOND);
    t.consume(0x4BA, &curve(1824., 532.), 158 * SECOND + 81_000_000);
    assert!(!t.points[0].repeated);
    t.consume(0x4B9, &segment(8, 1), 159 * SECOND);
    assert!(t.points.is_empty());
}
