//! Cars other than the owner's Ioniq 5 PE, fed the frames of the carrot tests.
use super::{
    wire::{values, CanWriter},
    Hyundai, ParamsInput, Setup,
};
use openpilot_can::{Frame, Packet};
use openpilot_cereal::car_capnp::{car_control, car_params, car_state};
use openpilot_cereal::log_capnp::radar_state;
use openpilot_params::Params;
use std::path::{Path, PathBuf};

type Fingerprint = Vec<(u8, Vec<(u32, usize)>)>;

fn dbc() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../opendbc_repo/opendbc/dbc")
}

struct Car {
    hyundai: Hyundai,
    writer: CanWriter,
    params: Vec<u8>,
    now: u64,
    _root: tempfile::TempDir,
}

impl Car {
    fn new(candidate: &str, fingerprints: &Fingerprint, settings: &[(&str, &str)]) -> Self {
        let root = tempfile::tempdir().unwrap();
        let open = || Params::open(root.path(), "d").unwrap();
        for (key, value) in settings {
            open().put(key, value.as_bytes()).unwrap();
        }
        let params = Hyundai::parameters(ParamsInput {
            candidate,
            fingerprints,
            firmware: &[],
            alpha_long: false,
            is_release: false,
            settings: &open(),
        })
        .unwrap();
        let params = capnp::serialize::write_message_to_words(&params);
        let mut hyundai = Hyundai::new(Setup {
            params_bytes: &params,
            dbc_root: &dbc(),
            settings: open(),
            fingerprints,
            now_ns: 1_000_000_000,
        })
        .unwrap();
        hyundai.state.inputs.pt.controls_ready = true;
        hyundai.state.inputs.cam.controls_ready = true;
        let file = if hyundai.state.config.flags & super::flags::CANFD != 0 {
            "hyundai_canfd_generated.dbc"
        } else {
            "hyundai_kia_generic.dbc"
        };
        Self {
            hyundai,
            writer: CanWriter::new(&dbc().join(file)).unwrap(),
            params,
            now: 1_000_000_000,
            _root: root,
        }
    }

    fn params<T>(&self, read: impl Fn(car_params::Reader<'_>) -> T) -> T {
        let message = capnp::serialize::read_message(
            self.params.as_slice(),
            capnp::message::ReaderOptions::new(),
        )
        .unwrap();
        read(message.get_root().unwrap())
    }

    fn frame(&mut self, name: &str, bus: u8, signals: &[(&str, f64)]) -> Frame {
        self.writer
            .frame(name, bus, &values(signals), None)
            .unwrap()
    }

    /// One card cycle `step` ns after the last one.
    fn step<T>(
        &mut self,
        step: u64,
        frames: Vec<Frame>,
        read: impl Fn(car_state::Reader<'_>) -> T,
    ) -> T {
        self.now += step;
        let packet = Packet {
            mono_time: self.now,
            frames,
        };
        let message = self.hyundai.update(&[packet], self.now).unwrap();
        read(message.get_root_as_reader().unwrap())
    }
}

/// A control cycle on the last carState: what card sends.
fn sent(
    car: &mut Car,
    set: impl Fn(car_control::Builder<'_>),
    radar: Option<radar_state::Reader<'_>>,
) -> Vec<Frame> {
    let mut control = capnp::message::Builder::new_default();
    set(control.init_root());
    let input = super::ApplyInput {
        control: control.get_root_as_reader().unwrap(),
        now_ns: car.now,
        subscribers: None,
        initialized: true,
        lateral_ready: true,
        impact_reboot: false,
        vision: None,
        monotonic_ns: car.now,
        model: None,
        radar,
    };
    car.hyundai.apply(input).unwrap().can
}

/// Signals of the only frame of `name` on bus 0.
fn read<const N: usize>(car: &Car, frames: &[Frame], name: &str, signals: [&str; N]) -> [f64; N] {
    let message = car.writer.packer.dbc.message(name).unwrap();
    let found = |f: &&Frame| (f.address, f.bus) == (message.address, 0);
    assert_eq!(frames.iter().filter(found).count(), 1, "{name}");
    let data = &frames.iter().find(found).unwrap().data;
    signals.map(|name| {
        let signal = message.signals.iter().find(|s| s.name == name).unwrap();
        signal.physical(&signal.raw(data).unwrap()).unwrap()
    })
}

fn raw(address: u32, bus: u8, hex: &str) -> Frame {
    let data = (0..hex.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap())
        .collect();
    Frame { address, data, bus }
}

/// carrot test_genesis_gv80_pe.py: a 2027 GV80 PE recorded 2026-11-29..12-07.
mod gv80_pe {
    use super::*;
    use crate::firmware::{Catalog, MatchOptions};

    fn fingerprint() -> Fingerprint {
        let bus0 = [
            (0x040, 32),
            (0x060, 32),
            (0x0a0, 24),
            (0x0ea, 24),
            (0x100, 32),
            (0x125, 16),
            (0x165, 24),
            (0x16a, 32),
            (0x175, 24),
            (0x1aa, 16),
            (0x1b5, 32),
            (0x1cf, 8),
            (0x1fa, 32),
            (0x2af, 8),
            (0x374, 8),
            (0x3a0, 16),
            (0x3c1, 8),
            (0x411, 8),
            (0x412, 8),
            (0x413, 8),
            (0x4a3, 8),
            (0x4b4, 8),
            (0x4b8, 8),
            (0x4b9, 8),
            (0x4ba, 8),
            (0x4be, 8),
            (0x4bf, 8),
        ];
        let mut bus1 = vec![
            (0x100, 32),
            (0x110, 32),
            (0x165, 16),
            (0x230, 8),
            (0x362, 32),
            (0x380, 24),
            (0x3a0, 16),
        ];
        bus1.extend((0x235..0x249).map(|address| (address, 32)));
        bus1.extend((0x3a5..0x3c5).map(|address| (address, 24)));
        let bus2 = [
            (0x0cb, 24),
            (0x12a, 16),
            (0x160, 16),
            (0x161, 32),
            (0x162, 32),
            (0x1a0, 32),
            (0x1ba, 24),
            (0x1da, 32),
            (0x1e0, 16),
            (0x1e5, 16),
            (0x1ea, 32),
            (0x200, 8),
        ];
        vec![(0, bus0.to_vec()), (1, bus1), (2, bus2.to_vec())]
    }

    const SETTINGS: [(&str, &str); 7] = [
        ("CanfdHDA2", "1"),
        ("HyundaiCameraSCC", "1"),
        ("VehicleNaviCanControl", "1"),
        ("VehicleNaviSectionAvgControl", "1"),
        ("EnableRadarTracks", "3"),
        ("EnableCornerRadar", "2"),
        ("ControlsReady", "1"),
    ];

    #[test]
    fn its_firmware_is_not_the_old_gv80() {
        let catalog = Catalog::load().unwrap();
        for name in ["GENESIS_GV80", "GENESIS_GV80_PE"] {
            let model = catalog.models.iter().find(|m| m.name == name).unwrap();
            let versions = model
                .firmware
                .iter()
                .map(|ecu| crate::firmware::Firmware {
                    ecu: ecu.ecu,
                    fw_version: ecu.versions[0].clone(),
                    address: ecu.address,
                    sub_address: ecu.subaddress.unwrap_or(0),
                    brand: "hyundai".into(),
                    ..Default::default()
                })
                .collect::<Vec<_>>();
            let found = catalog
                .match_car(
                    &versions,
                    "",
                    MatchOptions {
                        exact: true,
                        fuzzy: true,
                    },
                )
                .unwrap();
            assert!(found.exact);
            assert_eq!(found.candidates.into_iter().collect::<Vec<_>>(), [name]);
        }
        assert_eq!(
            catalog.selected_platform("Genesis GV80 PE (with HDA II) 2027"),
            Some("GENESIS_GV80_PE")
        );
    }

    #[test]
    fn it_steers_by_angle_with_and_without_a_fingerprint() {
        use super::super::flags as f;
        let car = Car::new("GENESIS_GV80_PE", &fingerprint(), &SETTINGS);
        let (flags, ext, angle, wheelbase) = car.params(|cp| {
            (
                cp.get_flags(),
                cp.get_ext_flags(),
                cp.get_steer_control_type().unwrap() == car_params::SteerControlType::Angle,
                cp.get_wheelbase(),
            )
        });
        assert!(angle);
        assert_eq!(wheelbase, 2.95);
        let expected =
            f::ANGLE_CONTROL | f::HDA2 | f::ALT_STEERING | f::CAMERA_SCC | f::ALT_GEARS | f::CANFD;
        assert_eq!(flags, expected);
        assert_ne!(ext & f::ext::NAVI_CLUSTER, 0);
        assert_ne!(ext & f::ext::CORNER_235, 0);
        let car = Car::new("GENESIS_GV80_PE", &vec![(0, vec![]), (1, vec![])], &[]);
        assert!(car.params(|cp| {
            cp.get_steer_control_type().unwrap() == car_params::SteerControlType::Angle
        }));
    }

    #[test]
    fn the_warning_of_a_dead_0x4a3_does_not_join_the_limit_of_0x380() {
        use super::super::parser_inputs::Channel;
        let mut car = Car::new("GENESIS_GV80_PE", &fingerprint(), &SETTINGS);
        car.hyundai.state.monitor.count = 123;
        let hda = (Channel::Pt, "HDA_INFO_4A3", "hda_info_4a3");
        assert!(car.hyundai.state.inputs.capture(hda, false, 0).unwrap());
        // A camera warning without a limit, and 80 km/h on A-CAN.
        let warning = || raw(0x4a3, 0, "0000001000000000");
        let limit = || raw(0x380, 1, "df2ff8004900000000001042501071000000000000000000");
        let read =
            |cs: car_state::Reader<'_>| (cs.get_speed_limit(), cs.get_speed_limit_distance() > 0.);
        let both = || vec![warning(), limit()];
        assert_eq!(car.step(10_000_000, both(), read), (80., true));
        assert_eq!(car.step(2_000_000_000, vec![limit()], read), (80., true));
        assert_eq!(car.step(10_000_000, vec![limit()], read), (80., false));
        assert_eq!(car.step(10_000_000, both(), read), (80., true));
    }

    #[test]
    fn its_gear_position_navigation_and_speed_limit_are_read() {
        let mut car = Car::new("GENESIS_GV80_PE", &fingerprint(), &SETTINGS);
        car.hyundai.state.monitor.count = 122;
        let mut frames = Vec::new();
        for name in [
            "ACCELERATOR_BRAKE_ALT",
            "TCS",
            "WHEEL_SPEEDS",
            "STEERING_SENSORS",
            "MDPS",
            "CRUISE_BUTTONS",
            "CRUISE_BUTTONS_ALT",
            "DOORS_SEATBELTS",
            "ESP_STATUS",
            "BLINKERS",
        ] {
            frames.push(car.frame(name, 0, &[]));
        }
        for name in [
            "SCC_CONTROL",
            "ADRV_0x161",
            "CCNC_0x162",
            "ADRV_0x1ea",
            "ADRV_0x160",
            "ADRV_0x200",
            "LFA_ALT",
            "LFAHDA_CLUSTER",
        ] {
            frames.push(car.frame(name, 2, &[]));
        }
        // The first gear frame registers GEAR_ALT, the second one is read.
        let gear = || {
            raw(
                0x40,
                0,
                "2a1d000010ff07180100ff070000000000000000000000000000000000000000",
            )
        };
        frames.push(gear());
        car.step(10_000_000, frames, |_| ());
        let (step, shifter) = car.step(10_000_000, vec![gear()], |cs| {
            (cs.get_gear_step(), cs.get_gear_shifter().unwrap())
        });
        assert_eq!((step, shifter), (0, car_state::GearShifter::Park));

        // 0x4A3 without a limit: the 80 km/h of A-CAN 0x380, for a second.
        let status = "df2ff8004900000000001042501071000000000000000000";
        let no_limit = || raw(0x4a3, 0, "0000000000000000");
        let limit = |cs: car_state::Reader<'_>| cs.get_speed_limit();
        let frames = vec![no_limit(), raw(0x380, 1, status)];
        assert_eq!(car.step(10_000_000, frames, limit), 80.);
        // Never on a car that shows mph.
        for (counter, unit, expected) in [(1., 1., 0.), (2., 0., 80.)] {
            let signals = [("COUNTER", counter), ("DISTANCE_UNIT", unit)];
            let frames = vec![no_limit(), car.frame("CRUISE_BUTTONS_ALT", 0, &signals)];
            assert_eq!(car.step(10_000_000, frames, limit), expected);
        }
        let freeway = raw(0x4a3, 0, "41649a0940000100");
        assert_eq!(car.step(10_000_000, vec![freeway], limit), 100.);
        assert_eq!(car.step(10_000_000, vec![no_limit()], limit), 80.);
        assert_eq!(car.step(1_100_000_000, vec![no_limit()], limit), 0.);

        // 10 Hz 0x2D2 with the heading of 0x2D3; 0x374 at 1 Hz comes second.
        let mut fix = None;
        for _ in 0..3 {
            let frames = vec![
                raw(0x2d3, 0, "2037150500000000"),
                raw(0x2d2, 0, "b2b62b1987ae9d5b"),
                raw(0x374, 0, "a49f1e026f7eaf07"),
            ];
            fix = Some(car.step(100_000_000, frames, |cs| {
                let gps = cs.get_vehicle_gps().unwrap();
                (
                    [gps.get_valid(), gps.get_heading_valid()],
                    [gps.get_latitude(), gps.get_longitude()],
                    gps.get_heading_deg(),
                )
            }));
        }
        let (valid, [latitude, longitude], heading) = fix.unwrap();
        assert_eq!(valid, [true; 2]);
        assert!((latitude - 35.396376).abs() < 1e-4 && (longitude - 128.834918).abs() < 1e-4);
        assert!((heading - 77.52).abs() < 0.1);

        // 0x4DC: only a curve of path 9 beside our own path 8 is a ramp.
        car.step(
            10_000_000,
            vec![
                raw(0x4b9, 0, "cc07410100000000"),
                raw(0x4dc, 0, "c62781022e00206c"),
            ],
            |_| (),
        );
        assert_eq!(car.hyundai.state.navigation.curve.path_index, Some(8));
        assert!(car.hyundai.state.navigation.curve.ramp_curves.is_empty());
        for (path, length, expected) in [(8, 8, 0), (9, 7, 0), (9, 8, 1)] {
            // offset 300 m, distance 5, value 490, type 1
            let bits: u64 = 300 | path << 13 | 5 << 23 | 490 << 33 | 1 << 53;
            let frame = Frame {
                address: 0x4dc,
                data: bits.to_le_bytes()[..length].to_vec(),
                bus: 0,
            };
            car.step(10_000_000, vec![frame], |_| ());
            assert_eq!(
                car.hyundai.state.navigation.curve.ramp_curves.len(),
                expected
            );
        }
    }
}

/// carrot casper_scc.py: the front-camera (FCA11) and the cruise (SCC12) diagnosis are two.
#[test]
fn a_casper_ev_reports_the_front_camera_and_the_cruise_fault_apart() {
    let fingerprints = vec![(0, vec![(0x38d, 8)]), (2, vec![(0x38d, 8)])];
    let settings = [("HyundaiCameraSCC", "1")];
    let mut car = Car::new("HYUNDAI_CASPER_EV", &fingerprints, &settings);
    let read = |cs: car_state::Reader<'_>| {
        [
            cs.get_stock_fca_fault(),
            cs.get_stock_scc_fault(),
            cs.get_stock_fcw(),
        ]
    };
    for (cycle, (fca, scc, expected)) in [
        (vec![], vec![], [false; 3]),
        (vec![], vec![], [false; 3]),
        (vec![("CF_VSM_Warn", 1.)], vec![], [false, false, true]),
        (
            vec![("FCA_Failinfo", 3.), ("CF_VSM_Warn", 1.)],
            vec![],
            [true, false, false],
        ),
        (vec![("FCA_Status", 3.)], vec![], [true, false, false]),
        (vec![], vec![("ACCFailInfo", 1.)], [false, true, false]),
        (vec![], vec![("ACCMode", 3.)], [false, true, false]),
    ]
    .into_iter()
    .enumerate()
    {
        let counter = cycle as f64 + 1.;
        let fca: Vec<_> = [("CR_FCA_Alive", counter)].into_iter().chain(fca).collect();
        let scc: Vec<_> = [("CR_VSM_Alive", counter)].into_iter().chain(scc).collect();
        let frames = vec![car.frame("FCA11", 2, &fca), car.frame("SCC12", 2, &scc)];
        assert_eq!(car.step(20_000_000, frames, read), expected, "{cycle}");
    }
}

/// carrot test_casper_fault_reporting.py: an AEB failure at once, a front-camera fault after
/// 100 ms, or 200 ms while SCC11 runs without an object and nothing warns.
#[test]
fn a_casper_ev_confirms_a_lasting_front_camera_fault() {
    let fingerprints = vec![(0, vec![(0x38d, 8)]), (2, vec![(0x38d, 8)])];
    let settings = [("HyundaiCameraSCC", "1"), ("ControlsReady", "1")];
    let mut car = Car::new("HYUNDAI_CASPER_EV", &fingerprints, &settings);
    let mut alive = 0.;
    let mut step =
        |fail: f64, aeb: f64, warn: f64, object: (f64, f64, f64), counter: Option<f64>| {
            alive = (alive + 1.) % 15.;
            let frames = vec![
                car.frame(
                    "FCA11",
                    2,
                    &[
                        ("CR_FCA_Alive", alive),
                        ("FCA_Failinfo", fail),
                        ("CF_VSM_Warn", warn),
                    ],
                ),
                car.frame(
                    "SCC12",
                    2,
                    &[("CR_VSM_Alive", alive), ("AEB_Failinfo", aeb)],
                ),
                car.frame(
                    "SCC11",
                    2,
                    &[
                        ("AliveCounterACC", counter.unwrap_or(alive)),
                        ("ACC_ObjStatus", object.0),
                        ("ACC_ObjDist", object.1),
                        ("ACC_ObjRelSpd", object.2),
                    ],
                ),
            ];
            car.step(20_000_000, frames, |cs| cs.get_stock_fca_fault_confirmed())
        };
    const LEAD: (f64, f64, f64) = (1., 24., -1.5);
    const NO_OBJECT: (f64, f64, f64) = (2., 204.7, 239.5);
    // SCC11 is registered once the monitor has seen it.
    for _ in 0..110 {
        assert!(!step(0., 0., 0., LEAD, None));
    }
    assert!(step(0., 1., 0., LEAD, None));
    for (object, warn, counter, limit) in [
        (LEAD, 0., None, 100),
        (NO_OBJECT, 0., None, 200),
        (NO_OBJECT, 1., None, 100),
        (NO_OBJECT, 0., Some(3.), 100),
    ] {
        for _ in 0..4 {
            assert!(!step(0., 0., 0., LEAD, counter));
        }
        for ms in (0..=limit).step_by(20) {
            let confirmed = step(3., 0., warn, object, counter);
            assert_eq!(confirmed, ms == limit, "{object:?} {warn} {counter:?} {ms}");
        }
    }
}

/// carrot `CarInterface.update`: canValid covers every parser, the Comma Pedal's too.
#[test]
fn a_ray_ev_without_its_pedal_sensor_has_no_valid_can() {
    let fingerprints = vec![(0, vec![(0x201, 6)])];
    let mut car = Car::new("KIA_RAY_EV", &fingerprints, &[("CommaPedalEnabled", "1")]);
    assert_ne!(
        car.hyundai.state.config.flags & super::flags::PEDAL_INTERCEPTOR,
        0
    );
    let mut pedal = CanWriter::new(&dbc().join("pedal_interceptor.dbc")).unwrap();
    let mut valid = Vec::new();
    for cycle in 0..60 {
        let counter = f64::from(cycle);
        let mut frames = vec![car.frame("CLU11", 0, &[("CF_Clu_AliveCnt1", counter % 16.)])];
        // The sensor stops after the first half second, the bus does not.
        if cycle < 25 {
            let signals = values(&[("COUNTER_PEDAL", counter % 16.)]);
            frames.push(pedal.frame("GAS_SENSOR", 0, &signals, None).unwrap());
        }
        valid.push(car.step(20_000_000, frames, |cs| {
            (cs.get_can_valid(), cs.get_can_timeout())
        }));
    }
    assert_eq!(valid[24], (true, false));
    assert_eq!(valid[30], (true, false), "within ten frames");
    assert_eq!(valid[45], (false, false), "the bus itself is alive");
}

/// carrot test_ev4_navi.py, with its logged frames.
mod ev4_navigation {
    use super::*;

    /// 77: a 30 km/h zone, 157: a 100 km/h zone.
    const PROFILE_30: &str = "f00c8affffffffff7700000000e0080cffffffffffffffff";
    const PROFILE_100: &str = "e20b3affffffffff5701000000e0080cffffffffffffffff";
    /// An end camera of 90 km/h at 1998 m.
    const PROFILE_END_90: &str = "e61a72ffffffffff30010000cee7080cffffffffffffffff";
    /// 0x094: at 1990 m a section of 7940 m, 90 km/h.
    const SECTION_90: &str = "34a1c8ffffffffffc607f9c60000136effffffffffffffffffffffffffffffff";

    /// A-CAN 0x380 with (warning code, limit).
    fn status(warning: u8, limit: u8) -> Frame {
        let mut frame = raw(0x380, 1, "a4d3a9000000200000000012001071000000000000000000");
        frame.data[10] = warning;
        frame.data[12] = limit;
        frame
    }

    struct Drive(Car, f64);

    impl Drive {
        fn new(school: bool) -> Self {
            let mut settings = vec![
                ("HyundaiCameraSCC", "1"),
                ("VehicleNaviCanControl", "1"),
                ("VehicleNaviSectionAvgControl", "1"),
                ("VehicleSpeedCameraDistanceTime", "60"),
                ("ControlsReady", "1"),
            ];
            if school {
                settings.push(("VehicleNaviSchoolZoneControl", "1"));
            }
            let mut car = Car::new("KIA_EV4", &vec![(0, vec![(0x1cf, 8)])], &settings);
            // Every message is captured in cycle 123, once seen; it is fed from here on.
            car.hyundai.state.monitor.count = 122;
            let frames = vec![
                raw(0x93, 0, "ffffffffffffffffffffffffffffffffffffffffffffffff"),
                raw(0x94, 0, "ffffffffffffffffffffffffffffffffffffffffffffffff"),
                raw(0x364, 0, "ffffffffffffffffffffffffffffffff"),
                raw(0x99, 0, "ffffffffffffffffffffffffffffffffffffffffffffffff"),
            ];
            car.step(10_000_000, frames, |_| ());
            // As if 0x364 had not come for long.
            let mut drive = Self(car, 1.01);
            drive.at(4., 0., vec![]);
            drive
        }

        /// What carState says at `time` s and `distance` m: school zone, section, its speed.
        fn at(&mut self, time: f64, distance: f64, frames: Vec<Frame>) -> (bool, bool, f32) {
            let step = ((time - self.1) * 1e9).round() as u64;
            self.1 = time;
            self.0.hyundai.state.navigation.total_distance = distance;
            self.0.step(step, frames, |cs| {
                (
                    cs.get_school_zone_active(),
                    cs.get_vehicle_navi_section_active(),
                    cs.get_vehicle_navi_speed(),
                )
            })
        }

        fn hda(&mut self, limit: f64, source: f64, link: f64) -> Frame {
            self.0.frame(
                "CANFD_HDA_INFO_364",
                0,
                &[
                    ("LinkClass", link),
                    ("SPEED_LIMIT", limit),
                    ("CountryCode", 410.),
                    ("MapSource", source),
                ],
            )
        }

        fn section(&self) -> Option<super::super::navigation::ev4_section::Section> {
            self.0.hyundai.state.navigation.ev4_section.current
        }
    }

    #[test]
    fn a_school_zone_is_confirmed_and_held_by_the_cluster_limit() {
        for (warning, limit, setting, expected) in [
            (0, 30, true, true),
            (0, 0, true, false),
            (0, 60, true, false),
            (0, 30, false, false),
        ] {
            let mut drive = Drive::new(setting);
            assert!(!drive.at(5., 0., vec![status(warning, limit)]).0);
            let frames = vec![status(warning, limit), raw(0x93, 0, PROFILE_30)];
            assert_eq!(drive.at(5.6, 0., frames).0, expected, "{limit} {setting}");
        }
        // Logged gaps: no limit for 4 s, 7.7 s with the pedestrian warning.
        let mut drive = Drive::new(true);
        assert!(!drive.at(5., 0., vec![status(0, 30)]).0);
        assert!(
            drive
                .at(5.6, 0., vec![status(0, 30), raw(0x93, 0, PROFILE_30)])
                .0
        );
        let mut time = 5.6;
        for (warning, limit, cycles) in [(0, 0, 8), (1, 30, 10), (1, 0, 16), (0, 30, 4), (0, 0, 16)]
        {
            for _ in 0..cycles {
                time += 0.5;
                assert!(drive.at(time, 0., vec![status(warning, limit)]).0, "{time}");
            }
        }
        assert!(!drive.at(time + 0.5, 0., vec![status(0, 0)]).0, "after 8 s");
        // Another limit, or no 0x380 for 1.5 s.
        for (after, frames) in [(0.5, vec![status(0, 60)]), (1.5, vec![])] {
            let mut drive = Drive::new(true);
            let frame = raw(0x93, 0, PROFILE_30);
            assert!(drive.at(5., 0., vec![status(0, 30), frame]).0);
            assert!(!drive.at(5. + after, 0., frames).0);
        }
    }

    #[test]
    fn a_kind_7_profile_starts_a_section_only_with_the_alert_of_the_cluster() {
        for (warning, limit, expected) in [
            (0x10, 100, true),
            (0, 100, false),
            (0x10, 60, false),
            (0x1b, 100, false),
        ] {
            let mut drive = Drive::new(false);
            drive.at(5., 0., vec![status(warning, limit)]);
            let frames = vec![status(warning, limit), raw(0x93, 0, PROFILE_100)];
            let (_, section, speed) = drive.at(5.4, 0., frames);
            assert_eq!(
                (section, speed == 100.),
                (expected, expected),
                "{warning} {limit}"
            );
            if expected {
                assert!(drive.at(6., 0., vec![status(0, 100)]).1);
                let again = vec![status(0, 100), raw(0x93, 0, PROFILE_100)];
                assert!(drive.at(6.5, 0., again).1, "a repeat without the alert");
                assert!(!drive.at(7., 0., vec![status(0, 60)]).1);
            }
        }
    }

    #[test]
    fn the_alert_needs_a_passed_start_camera_while_0x364_is_alive() {
        let mut drive = Drive::new(false);
        // Ramp to freeway inside the section: no camera, no section.
        let mut time = 5.;
        for (distance, source, link, expected) in [
            (100., 1., 2., false),
            (170., 1., 1., false),
            (500., 2., 1., false),
            (650., 1., 1., true),
        ] {
            time += 2.;
            let hda = drive.hda(100., source, link);
            drive.at(time, distance, vec![hda, status(0x10, 100)]);
            let frames = vec![
                drive.hda(100., source, link),
                status(0x10, 100),
                raw(0x93, 0, PROFILE_100),
            ];
            let section = drive.at(time + 0.4, distance + 10., frames).1;
            assert_eq!(section, expected, "{distance}");
        }
    }

    #[test]
    fn an_announced_section_runs_from_its_start_to_its_end() {
        let mut drive = Drive::new(false);
        let frames = vec![status(0, 60), raw(0x94, 0, SECTION_90)];
        assert!(!drive.at(5., 1000., frames).1);
        assert_eq!(
            drive.section().map(|s| (s.start, s.end)),
            Some((2990., 10930.))
        );
        // The approach road has another limit for long.
        for half in 0..20 {
            assert!(
                !drive
                    .at(5.5 + f64::from(half) * 0.5, 2000., vec![status(0, 60)])
                    .1
            );
        }
        for (time, distance, limit, inside) in [
            (20., 2989., 90, false),
            (20.5, 2990., 90, true),
            (21., 3500., 0, true),
            (21.5, 3510., 60, false),
            (22., 3520., 90, true),
            (22.5, 10929., 90, true),
            (23., 10930., 90, false),
        ] {
            let (_, section, speed) = drive.at(time, distance, vec![status(0, limit)]);
            assert_eq!((section, speed == 90.), (inside, inside), "{distance}");
        }
        assert_eq!(drive.section(), None);
        // The start is reached on another road: gone after 3 s of its limit.
        drive.at(24., 1000., vec![status(0, 90), raw(0x94, 0, SECTION_90)]);
        for half in 0..6 {
            drive.at(24.5 + f64::from(half) * 0.5, 3000., vec![status(0, 60)]);
            assert!(drive.section().is_some());
        }
        drive.at(27.5, 3000., vec![status(0, 60)]);
        assert_eq!(drive.section(), None);
    }

    /// 0000034e (2026-11-27): 0x364 warned and an unconfirmed kind 7 came 622 m before the start.
    #[test]
    fn a_section_starts_at_its_camera_and_not_at_the_first_warning() {
        let mut drive = Drive::new(false);
        let announced = "0000000000000000cc07798b0000116affffffffffffffffffffffffffffffff";
        drive.at(5., 4375.5, vec![status(0, 100), raw(0x94, 0, announced)]);
        assert_eq!(drive.section().map(|s| s.speed), Some(80.));
        let kind_7: [f64; 5] = [f64::from(0x117), 0., 1., 8., 16.];
        let names = [
            "PROLONG_VALUE",
            "PROLONG_OFFSET",
            "PROLONG_CYCLIC_COUNTER",
            "PROLONG_PATH_INDEX",
            "PROLONG_PROFILE_TYPE",
        ];
        let signals: Vec<_> = names.into_iter().zip(kind_7).collect();
        let frames = vec![
            drive.hda(80., 2., 1.),
            drive.0.frame("CANFD_NAVI_PROFILE_093", 0, &signals),
        ];
        assert!(!drive.at(7., 5749.9, frames).1);
        let frames = vec![drive.hda(80., 1., 1.)];
        assert_eq!(drive.at(8., 6369.2, frames), (false, true, 80.));
        let frames = vec![drive.hda(80., 1., 1.)];
        assert!(drive.at(9., 7369.2, frames).1);
    }

    #[test]
    fn a_section_joined_without_its_start_camera_is_dropped() {
        let mut drive = Drive::new(false);
        drive.at(5., 1000., vec![raw(0x94, 0, SECTION_90)]);
        for (index, distance) in [2600., 2800., 2950., 2995., 3100., 3200.]
            .into_iter()
            .enumerate()
        {
            let frames = vec![drive.hda(90., 1., 1.)];
            assert!(!drive.at(6. + index as f64 * 0.5, distance, frames).1);
        }
        assert_eq!(drive.section(), None);
    }

    #[test]
    fn the_end_camera_moves_the_end_and_gives_the_distance_left() {
        let mut drive = Drive::new(false);
        drive.at(5., 1000., vec![status(0, 90), raw(0x94, 0, SECTION_90)]);
        drive.at(
            5.5,
            8880.,
            vec![status(0, 90), raw(0x93, 0, PROFILE_END_90)],
        );
        assert_eq!(drive.section().map(|s| s.end), Some(10878.));
        let left = |drive: &mut Drive, time: f64, distance: f64| {
            drive.at(time, distance, vec![status(0, 90)]);
            let out = drive.0.hyundai.state.out.get_root_as_reader();
            let cs: car_state::Reader<'_> = out.unwrap();
            (cs.get_speed_limit(), cs.get_speed_limit_distance())
        };
        assert_eq!(left(&mut drive, 6., 10278.), (90., 600.));
        assert!(drive.at(6.5, 10877., vec![status(0, 90)]).1);
        assert!(!drive.at(7., 10878., vec![status(0, 90)]).1);
    }

    #[test]
    fn a_new_route_keeps_only_the_section_the_car_is_in() {
        let reset = |drive: &mut Drive| {
            let mut signals = vec![("BYTE_3", f64::from(2 << 6)), ("BYTE_4", 1.)];
            signals.extend([("BYTE_1", 0.), ("BYTE_2", 0.)]);
            drive.0.frame("CANFD_NAVI_SEGMENT_099", 0, &signals)
        };
        let mut drive = Drive::new(false);
        drive.at(5., 1000., vec![status(0, 90), raw(0x94, 0, SECTION_90)]);
        let frames = vec![reset(&mut drive), status(0, 90)];
        drive.at(5.5, 1100., frames);
        assert_eq!(drive.section(), None, "only announced");
        drive.at(6., 1000., vec![status(0, 90), raw(0x94, 0, SECTION_90)]);
        assert!(drive.at(6.5, 3000., vec![status(0, 90)]).1);
        let frames = vec![reset(&mut drive), status(0, 90)];
        assert!(
            drive.at(7., 9050., frames).1,
            "a tunnel resets the route too"
        );
    }

    /// The user's rule that a section holds its limit with the setting off is not for an EV4.
    #[test]
    fn without_the_average_setting_there_is_no_section() {
        let mut drive = Drive::new(false);
        drive.0.hyundai.state.navigation.section_avg_control = false;
        drive.at(5., 1000., vec![status(0, 90), raw(0x94, 0, SECTION_90)]);
        assert_eq!(
            drive.at(5.5, 3000., vec![status(0, 90)]),
            (false, false, 0.)
        );
        assert!(drive.section().unwrap().entered);
        let mut drive = Drive::new(false);
        drive.0.hyundai.state.navigation.section_avg_control = false;
        drive.at(5., 0., vec![status(0x10, 100)]);
        let frames = vec![status(0x10, 100), raw(0x93, 0, PROFILE_100)];
        assert_eq!(drive.at(5.4, 0., frames), (false, false, 0.));
        assert!(drive.0.hyundai.state.navigation.speed_zone_active);
    }

    /// carrot reads 0x363 there; neither a spot warning nor 0x4B4 makes a section.
    #[test]
    fn a_spot_warning_with_0x4b4_or_0x4b8_is_no_section() {
        let mut drive = Drive::new(false);
        drive.0.hyundai.state.monitor.count = 122;
        // POS_RANGE_AVG_SPEED 70
        let position = || raw(0x4b4, 0, "0000c00800000000");
        drive.at(5., 0., vec![position()]);
        let zone = raw(0x4b8, 0, "b700000000000804");
        for (time, mut frames) in [(5.1, vec![zone]), (5.2, vec![])] {
            frames.extend([drive.hda(80., 2., 1.), position()]);
            assert!(!drive.at(time, 10., frames).1);
        }
        assert!(!drive.0.hyundai.state.navigation.speed_zone_active);
    }

    #[test]
    fn a_lost_warning_is_not_the_start_camera_of_a_section() {
        let mut drive = Drive::new(false);
        let warning = drive.hda(90., 2., 1.);
        drive.at(5., 0., vec![warning]);
        drive.at(7.5, 50., vec![]);
        drive.at(8., 60., vec![raw(0x94, 0, SECTION_90)]);
        let merge = &drive.0.hyundai.state.navigation.merge;
        assert!(!merge.start_camera_passed(90., 9_000_000_000, 60.));
        for (time, distance) in [(70., 1600.), (90., 2060.)] {
            let quiet = drive.hda(90., 1., 1.);
            assert!(!drive.at(time, distance, vec![quiet]).1, "{distance}");
        }
        // Lost within 150 m of the start, it does not move the start to here either.
        let mut drive = Drive::new(false);
        drive.at(5., 1000., vec![raw(0x94, 0, SECTION_90)]);
        let warning = drive.hda(90., 2., 1.);
        drive.at(6., 2860., vec![warning]);
        assert!(!drive.at(8.5, 2900., vec![]).1);
        assert!(drive.at(9., 2990., vec![]).1);
    }

    #[test]
    fn on_route_only_mode_another_path_drops_the_announced_section() {
        let route = |path: u8| {
            let mut frame = raw(0x99, 0, "0000000000000000000041050000000000000000ffffffff");
            frame.data[9] = (path & 7) << 5;
            frame
        };
        let mut drive = Drive::new(false);
        drive.0.hyundai.state.navigation.mode = 3;
        drive.at(5., 1000., vec![route(8), raw(0x94, 0, SECTION_90)]);
        assert!(drive.section().is_some());
        drive.at(5.5, 1100., vec![route(9)]);
        assert_eq!(drive.section(), None);
    }

    #[test]
    fn a_route_that_leaves_the_section_has_no_average() {
        for (display, distance, expected) in [
            (0x42, 3000., false),
            (0x43, 3000., false),
            (0x42, 7850., true),
            (0xb7, 3000., true),
        ] {
            let mut drive = Drive::new(false);
            drive.at(5., 1000., vec![status(0, 90), raw(0x94, 0, SECTION_90)]);
            assert!(drive.at(5.5, 3000., vec![status(0, 90)]).1);
            let receiver = drive.0.hyundai.state.inputs.navi_tbt.as_ref().unwrap();
            let mut tbt = CanWriter::from_dbc(std::sync::Arc::clone(&receiver.dbc));
            let signals = values(&[
                ("ALIVE_COUNTER", 1.),
                ("TBT_DISPLAY_TYPE", f64::from(display)),
                ("TBT_DISTANCE_TURN_POINT", distance),
                ("TBT_SCALE", 0.),
            ]);
            let turn = tbt.frame("CANFD_NAVI_TBT_2A3", 0, &signals, None).unwrap();
            assert_eq!(
                drive.at(6., 3100., vec![status(0, 90), turn]).1,
                expected,
                "{display:x} {distance}"
            );
            assert!(drive.section().is_some());
        }
    }

    #[test]
    fn a_warning_finds_the_camera_690_m_ahead() {
        let mut drive = Drive::new(false);
        drive.at(5., 0., vec![raw(0x93, 0, PROFILE_END_90)]);
        let frames = vec![drive.hda(90., 2., 1.)];
        drive.at(5.2, 1998. - 690., frames);
        let navigation = &drive.0.hyundai.state.navigation;
        assert_eq!(navigation.camera_target, Some(1998.));
    }

    #[test]
    fn a_pv5_shows_its_navigation_with_0x364_alone() {
        let mut car = Car::new("KIA_PV5", &vec![(0, vec![(0x1cf, 8)])], &[]);
        car.hyundai.state.monitor.count = 122;
        let available = |cs: car_state::Reader<'_>| cs.get_vehicle_navi_available();
        assert!(!car.step(10_000_000, vec![], available));
        let hda = || raw(0x364, 0, "a4517e0000000000416e9a0900000100");
        car.step(10_000_000, vec![hda()], available);
        assert!(car.step(10_000_000, vec![hda()], available));
    }
}

/// carrot test_speed_camera.py: 0x4DE, 0x4B5 and 0x4B8 instead of 0x4B4, 0x4B9 and 0x4BE, on a
/// car of any name.
mod alt_head_unit {
    use super::*;

    /// 0x4DE of a GV80: average 85 in a section of 110, none, and waiting for a position.
    const IN_SECTION: &str = "0500b98a108ac895";
    const NO_SECTION: &str = "0200014070730430";
    const WAITING: &str = "ff1fe0ffffffffff";
    /// 0x4B4 of the same drive: the road class reads as an average of 92.
    const ROAD_CLASS: &str = "0d0085cbb18948a5";

    fn frame(address: u32, bits: u64) -> Frame {
        Frame {
            address,
            data: bits.to_le_bytes().to_vec(),
            bus: 0,
        }
    }
    /// 0x4B5: path 8, road class, and whether guidance runs.
    fn segment(road: u64, guidance: bool) -> Frame {
        frame(0x4b5, 8 << 13 | road << 32 | u64::from(guidance) << 35)
    }
    /// 0x4B4: the horizon at `offset` (path 8), or restarted (path 0).
    fn horizon(path: u64, road: u64) -> Frame {
        frame(0x4b4, path << 13 | road << 24)
    }
    fn bump(offset: u64) -> Frame {
        frame(0x4b8, 6 | offset << 32 | 8 << 48 | 16 << 54)
    }

    struct Drive(Car);

    impl Drive {
        fn new() -> Self {
            let settings = [
                ("HyundaiCameraSCC", "1"),
                ("VehicleNaviCanControl", "1"),
                ("VehicleNaviSectionAvgControl", "1"),
                ("VehicleNaviSchoolZoneControl", "1"),
                ("VehicleSpeedCameraDistanceTime", "60"),
            ];
            let mut car = Car::new("HYUNDAI_IONIQ_5", &vec![(0, vec![(0x1cf, 8)])], &settings);
            car.hyundai.state.monitor.count = 123;
            let mut drive = Self(car);
            drive.capture();
            drive
        }

        /// As after cycle 123, with every optional message captured.
        fn capture(&mut self) {
            use super::super::parser_inputs::Channel;
            let inputs = &mut self.0.hyundai.state.inputs;
            for (name, key) in [
                ("HDA_INFO_4A3", "hda_info_4a3"),
                ("NEW_MSG_4B4", "navi_position_4b4"),
                ("NEW_MSG_4B9", "navi_segment_4b9"),
                ("NEW_MSG_4B8", "navi_profile_4b8"),
            ] {
                assert!(inputs.capture((Channel::Pt, name, key), false, 0).unwrap());
            }
        }

        fn hda(&mut self, limit: f64, source: f64) -> Frame {
            let signals = [("SPEED_LIMIT", limit), ("MapSource", source)];
            self.0.frame("HDA_INFO_4A3", 0, &signals)
        }

        /// (section, its speed, bump distance, school zone) after 0.1 s.
        fn at(&mut self, distance: f64, frames: Vec<Frame>) -> (bool, f32, f32, bool) {
            self.0.hyundai.state.navigation.total_distance = distance;
            self.0.step(100_000_000, frames, |cs| {
                (
                    cs.get_vehicle_navi_section_active(),
                    cs.get_vehicle_navi_speed(),
                    cs.get_speed_bump_distance(),
                    cs.get_school_zone_active(),
                )
            })
        }
    }

    #[test]
    fn a_section_comes_from_0x4de_and_never_from_the_road_class() {
        for (position, limit, expected) in [
            (Some(WAITING), 100., false),
            (Some(NO_SECTION), 100., false),
            (Some(IN_SECTION), 110., true),
            // Any other head unit: 0x4B4 has the average.
            (None, 100., true),
        ] {
            let mut drive = Drive::new();
            let mut frames = vec![drive.hda(limit, 2.), raw(0x4b4, 0, ROAD_CLASS)];
            frames.extend(position.map(|position| raw(0x4de, 0, position)));
            let (section, speed, ..) = drive.at(0., frames);
            assert_eq!(section, expected, "{position:?}");
            assert!(!section || f64::from(speed) == limit);
        }
        // It ends with 0x4DE although the warning stays, and with 0x4DE itself.
        for (frames, cycles) in [(vec![raw(0x4de, 0, NO_SECTION)], 1), (vec![], 11)] {
            let mut drive = Drive::new();
            let start = vec![drive.hda(110., 2.), raw(0x4de, 0, IN_SECTION)];
            assert!(drive.at(0., start).0);
            let mut section = true;
            for _ in 0..cycles {
                section = drive.at(10., frames.clone()).0;
            }
            assert!(!section);
        }
        // A short 0x4DE says nothing.
        let mut drive = Drive::new();
        let mut short = raw(0x4de, 0, IN_SECTION);
        short.data.truncate(4);
        let frames = vec![drive.hda(100., 2.), raw(0x4b4, 0, ROAD_CLASS), short];
        assert!(drive.at(0., frames).0);
    }

    #[test]
    fn a_bump_needs_a_small_road_and_a_camera_its_warning() {
        let mut drive = Drive::new();
        let start = vec![raw(0x4de, 0, NO_SECTION), segment(3, true), bump(317)];
        assert_eq!(drive.at(0., start).2, 0., "a main road");
        drive.at(0., vec![raw(0x4b8, 0, "b10000002c010804")]);
        let state = &drive.0.hyundai.state;
        assert_eq!(state.navigation.camera_target, None, "50 km/h at 300 m");
        assert_eq!(state.navigation.events.len(), 2);
        assert_eq!(drive.at(0., vec![segment(6, true)]).2, 317.);
        // Guidance ends: the old route goes.
        assert_eq!(drive.at(0., vec![segment(6, false)]).2, 0.);
        assert!(drive.0.hyundai.state.navigation.events.is_empty());
        // With a 0x4B9 nothing of this holds.
        let mut drive = Drive::new();
        let standard = frame(0x4b9, 8 << 13 | 1 << 22 | 3 << 24);
        let frames = vec![raw(0x4de, 0, NO_SECTION), standard, bump(317)];
        assert_eq!(drive.at(0., frames).2, 317.);
    }

    #[test]
    fn on_a_class_5_road_only_a_bump_announced_again_from_nearer_counts() {
        let mut drive = Drive::new();
        let start = vec![raw(0x4de, 0, NO_SECTION), segment(5, true), bump(450)];
        assert_eq!(drive.at(0., start).2, 0.);
        assert_eq!(drive.at(250., vec![bump(200)]).2, 200.);
        let hda = drive.hda(60., 1.);
        assert_eq!(drive.at(250., vec![hda]).2, 0., "60 km/h road");
        let hda = drive.hda(50., 1.);
        assert_eq!(drive.at(250., vec![hda]).2, 200.);
        assert_eq!(drive.at(250., vec![segment(4, true)]).2, 0.);
    }

    #[test]
    fn a_new_horizon_keeps_the_bumps_on_a_straight_road_and_the_near_ones_after_a_turn() {
        for (road, angle, kept) in [
            (6, 8., vec![97, 134, 195, 300]),
            (4, 8., vec![97, 134]),
            (6, 80., vec![97, 134]),
        ] {
            let mut drive = Drive::new();
            let mut frames = vec![raw(0x4de, 0, NO_SECTION), segment(6, false)];
            for name in ["STEERING_SENSORS", "MDPS"] {
                frames.push(drive.0.frame(name, 0, &[("STEERING_ANGLE", angle)]));
            }
            drive.at(0., frames.clone());
            drive.at(0., frames);
            for offset in [97, 134, 195, 300] {
                drive.at(0., vec![bump(offset)]);
            }
            drive.at(0., vec![horizon(0, road)]);
            let events = &drive.0.hyundai.state.navigation.events;
            let left: Vec<_> = events.iter().map(|event| event.target as i32).collect();
            assert_eq!(left, kept, "{road} {angle}");
        }
    }

    #[test]
    fn in_a_section_a_camera_needs_its_warning_and_stays_skipped() {
        for (source, skipped, expected) in [(1., false, 0.), (2., false, 80.), (2., true, 0.)] {
            let mut drive = Drive::new();
            let camera = frame(0x4b8, 0x172 | 80 << 32 | 8 << 48 | 16 << 54);
            let mut frames = vec![drive.hda(110., source), raw(0x4de, 0, IN_SECTION), camera];
            if skipped {
                drive.at(0., std::mem::take(&mut frames));
                drive.0.hyundai.state.navigation.camera_policy.skipped = true;
                drive.0.hyundai.state.navigation_config.skip_box = true;
            }
            drive.0.step(100_000_000, frames, |cs| {
                assert!(cs.get_vehicle_navi_section_active());
                assert_eq!(
                    cs.get_speed_limit_distance(),
                    expected,
                    "{source} {skipped}"
                );
            });
        }
    }

    #[test]
    fn a_dead_0x4a3_starts_no_section() {
        let mut drive = Drive::new();
        let hda = drive.hda(110., 1.);
        drive.at(0., vec![hda, raw(0x4de, 0, NO_SECTION)]);
        drive.0.step(2_000_000_000, vec![], |_| ());
        assert!(!drive.at(0., vec![raw(0x4de, 0, IN_SECTION)]).0);
        let hda = drive.hda(110., 1.);
        assert!(drive.at(0., vec![hda]).0);
        // A running one stays while 0x4DE says so.
        let frames = vec![raw(0x4de, 0, IN_SECTION)];
        let section = |cs: car_state::Reader<'_>| cs.get_vehicle_navi_section_active();
        assert!(drive.0.step(2_100_000_000, frames, section));
    }

    #[test]
    fn a_late_0x4b9_ends_what_the_other_frames_said() {
        let mut drive = Drive::new();
        assert_eq!(drive.at(0., vec![segment(3, true), bump(317)]).2, 0.);
        let standard = frame(0x4b9, 8 << 13 | 1 << 22 | 3 << 24);
        assert_eq!(drive.at(10., vec![standard]).2, 0.);
        assert_eq!(drive.at(20., vec![bump(200)]).2, 200.);
    }

    #[test]
    fn invalid_0x4b5_frames_do_not_keep_the_guidance() {
        let mut drive = Drive::new();
        drive.at(0., vec![segment(6, true)]);
        let guidance = |drive: &mut Drive, step: u64| {
            drive.0.step(step, vec![frame(0x4b5, u64::MAX)], |_| ());
            drive.0.hyundai.state.navigation.alt.guidance
        };
        assert!(guidance(&mut drive, 600_000_000_000));
        assert!(!guidance(&mut drive, 10_000_000));
    }

    #[test]
    fn on_route_only_mode_another_path_drops_the_school_zone() {
        let mut drive = Drive::new();
        drive.0.hyundai.state.navigation.mode = 3;
        let school = frame(0x4b8, 9 | 400 << 32 | 8 << 48 | 16 << 54);
        drive.at(0., vec![segment(6, true), school]);
        assert_eq!(drive.0.hyundai.state.navigation.events.len(), 1);
        let other = frame(0x4b5, 9 << 13 | 14 << 32);
        assert!(!drive.at(250., vec![other]).3);
    }

    #[test]
    fn a_school_zone_is_announced_before_its_start() {
        let mut drive = Drive::new();
        let school = frame(0x4b8, 9 | 400 << 32 | 8 << 48 | 16 << 54);
        let start = vec![raw(0x4de, 0, NO_SECTION), segment(6, true), school];
        assert!(!drive.at(0., start).3);
        assert!(!drive.at(249., vec![]).3);
        assert!(drive.at(250., vec![]).3);
        assert!(!drive.at(401., vec![]).3);
    }
}

/// carrot interface.py: an Elantra CN7 also broadcasts an unrelated 0x3EF.
#[test]
fn an_elantra_cn7_reads_its_buttons_on_clu11_and_a_casper_on_0x3ef() {
    use super::flags::safety;
    let both = vec![(0, vec![(0x4f1, 4), (0x3ef, 8)])];
    let settings = [("HyundaiCameraSCC", "2")];
    for (candidate, fingerprints, clu11) in [
        ("HYUNDAI_ELANTRA_2021", both.clone(), true),
        (
            "HYUNDAI_ELANTRA_2021",
            vec![(0, vec![(0x4f1, 8), (0x3ef, 8)])],
            false,
        ),
        ("HYUNDAI_CASPER_EV", both, false),
    ] {
        let mut car = Car::new(candidate, &fingerprints, &settings);
        let param = car.params(|cp| cp.get_safety_configs().unwrap().get(0).get_safety_param());
        assert_eq!(
            param & safety::CLU11_CRUISE_BUTTONS != 0,
            clu11,
            "{candidate}"
        );
        assert_eq!(param & safety::CLASSIC_CGW_BLINKER, 0);
        let pressed = |cs: car_state::Reader<'_>| {
            cs.get_button_events()
                .unwrap()
                .iter()
                .any(|event| event.get_pressed())
        };
        let mut press = |name: &str, signal: &str, value: f64, counter: f64| {
            let mut frames = vec![
                car.frame("CRUISE_BUTTON_ALT", 0, &[]),
                car.frame("CLU11", 0, &[("CF_Clu_AliveCnt1", counter)]),
            ];
            frames.retain(|frame| frame.address != if name == "CLU11" { 0x4f1 } else { 0x3ef });
            let signals = if name == "CLU11" {
                vec![(signal, value), ("CF_Clu_AliveCnt1", counter)]
            } else {
                vec![(signal, value)]
            };
            frames.push(car.frame(name, 0, &signals));
            car.step(20_000_000, frames, pressed)
        };
        // Cancel, first in one message and then in the other one.
        for counter in 1..5 {
            press("CLU11", "CF_Clu_CruiseSwState", 0., f64::from(counter));
        }
        assert_eq!(press("CLU11", "CF_Clu_CruiseSwState", 4., 5.), clu11);
        press("CLU11", "CF_Clu_CruiseSwState", 0., 6.);
        assert_eq!(press("CRUISE_BUTTON_ALT", "CruiseSwState", 4., 7.), !clu11);
    }
}

/// carrot test_carstate_buttons.py: MODE goes cruise, limiter, off, cruise.
#[test]
fn a_mode_button_that_selects_the_limiter_turns_main_off() {
    let clu11 = vec![(0, vec![(0x4f1, 4)])];
    let alternate = vec![(0, vec![(0x4f1, 4), (0x3ef, 8)])];
    // (CF_Clu_CruiseSwMain, CF_Clu_SldMainSW) of the frames of one cycle, and main after it.
    type Cycle = (&'static [(f64, f64)], bool);
    let run = |fingerprints: &Fingerprint, settings: &[(&str, &str)], cycles: &[Cycle]| {
        let mut car = Car::new("HYUNDAI_KONA_EV", fingerprints, settings);
        let mut alive = 0.;
        let mut frames = |car: &mut Car, buttons: &[(f64, f64)]| {
            let frames = buttons
                .iter()
                .map(|(main, limiter)| {
                    alive = (alive + 1.) % 16.;
                    car.frame(
                        "CLU11",
                        0,
                        &[
                            ("CF_Clu_CruiseSwMain", *main),
                            ("CF_Clu_SldMainSW", *limiter),
                            ("CF_Clu_AliveCnt1", alive),
                        ],
                    )
                })
                .collect();
            car.step(20_000_000, frames, |_| ());
        };
        for _ in 0..3 {
            frames(&mut car, &[(0., 0.)]);
        }
        car.hyundai.state.main_enabled = false;
        for (index, (buttons, main)) in cycles.iter().enumerate() {
            frames(&mut car, buttons);
            assert_eq!(
                car.hyundai.state.main_enabled, *main,
                "{index} {settings:?}"
            );
        }
    };
    let long = ("HyundaiCameraSCC", "1");
    let on = ("ModeLimiterSync", "1");
    let cycle: &[Cycle] = &[
        (&[(1., 0.)], true),
        (&[(0., 0.)], true),
        // A press and its release within one cycle count.
        (&[(0., 1.), (0., 0.)], false),
        (&[(0., 1.)], false),
        (&[(0., 0.)], false),
        (&[(1., 0.)], true),
        (&[(0., 0.)], true),
    ];
    run(&clu11, &[long, on], cycle);
    // Main wins over the limiter, and the held limiter does not cancel afterwards.
    let held: &[Cycle] = &[(&[(1., 1.)], true), (&[(0., 1.)], true)];
    run(&clu11, &[long, on], held);
    let ignored: &[Cycle] = &[(&[(1., 0.)], true), (&[(0., 1.)], true)];
    run(&clu11, &[long], ignored);
    let stock_cruise = Car::new("HYUNDAI_KONA_EV", &clu11, &[("HyundaiCameraSCC", "3"), on]);
    assert!(!stock_cruise.hyundai.state.mode_limiter_sync);
    let other: &[Cycle] = &[(&[(0., 1.)], false)];
    run(&alternate, &[long, on], other);
}

/// carrot test_navi_limit_display.py: which cars have it, and what goes to the cluster.
#[test]
fn a_set_speed_at_the_limit_of_the_navigation_is_green() {
    use super::flags::ext;
    let layout = |nav, scc, lfa| {
        vec![
            (0, vec![(0x4f1, 4), (0x544, nav)]),
            (2, vec![(0x420, scc), (0x485, lfa)]),
        ]
    };
    let start = |fingerprints: &Fingerprint, camera, option| {
        let settings = [
            ("HyundaiCameraSCC", camera),
            ("NaviLimitDisplay", option),
            ("ControlsReady", "1"),
        ];
        Car::new("HYUNDAI_KONA_EV", fingerprints, &settings)
    };
    for (fingerprints, camera, option, expected) in [
        (layout(8, 8, 4), "1", "1", true),
        (layout(8, 8, 4), "1", "0", false),
        (layout(8, 8, 4), "0", "1", false),
        (layout(8, 8, 8), "1", "1", false),
        (layout(4, 8, 4), "1", "1", false),
        (layout(8, 4, 4), "1", "1", false),
    ] {
        let car = start(&fingerprints, camera, option);
        let flags = car.params(|cp| cp.get_ext_flags());
        assert_eq!(flags & ext::NAVI_LIMIT_DISPLAY != 0, expected);
    }
    // (AUTO of SCC11; HDA_Active, HDA_Icon_State, HDA_VSetReq of LFAHDA_MFC), every frame.
    let drive = |option, driver_set: f64, stale: bool| {
        let mut car = start(&layout(8, 8, 4), "1", option);
        for cycle in 0..140 {
            let alive = f64::from(cycle % 16);
            let speed = 70.;
            let mut frames = vec![
                car.frame(
                    "CLU11",
                    0,
                    &[("CF_Clu_Vanz", speed), ("CF_Clu_AliveCnt1", alive)],
                ),
                car.frame(
                    "SCC11",
                    2,
                    &[("Navi_SCC_Camera_Act", 1.), ("AliveCounterACC", alive)],
                ),
            ];
            if !(stale && cycle > 115) {
                let signals = [("SpeedLim_Nav_Clu", 70.), ("SpeedLim_Nav_Cam", 1.)];
                frames.push(car.frame("Navi_HU", 0, &signals));
            } else {
                // SCC11 went silent: what is left of it does not count.
                frames.pop();
            }
            car.step(10_000_000, frames, |_| ());
            if cycle == 120 {
                // The cruise is available from here on.
                car.hyundai.state.monitor.count = 200;
            }
            car.hyundai.state.main_enabled = true;
            car.hyundai.state.speedcam_v_cruise = driver_set;
        }
        let mut frames = Vec::new();
        for _ in 0..10 {
            let send = |mut cc: car_control::Builder<'_>| {
                cc.set_enabled(true);
                let mut hud = cc.init_hud_control();
                hud.set_set_speed(70. / 3.6);
                hud.set_active_carrot(3);
            };
            frames.extend(sent(&mut car, send, None));
        }
        let scc11 = frames.iter().find(|f| f.address == 0x420).unwrap().clone();
        let lfa = frames.iter().find(|f| f.address == 0x485).unwrap().clone();
        let [auto] = read(
            &car,
            std::slice::from_ref(&scc11),
            "SCC11",
            ["Navi_SCC_Camera_Act"],
        );
        let names = ["HDA_Active", "HDA_Icon_State", "HDA_VSetReq"];
        let hda = read(&car, std::slice::from_ref(&lfa), "LFAHDA_MFC", names);
        (auto, hda, scc11)
    };
    // The icon is in the dark half of its camera blink; only the green one does not blink.
    let (auto, hda, plain) = drive("0", 70., false);
    assert_eq!((auto, hda), (1., [0., 0., 0.]));
    let (auto, hda, _) = drive("1", 70., false);
    assert_eq!((auto, hda), (1., [1., 2., 70.]));
    let (auto, hda, green) = drive("1", 82., false);
    assert_eq!((auto, hda), (2., [0., 0., 0.]));
    let changed: Vec<u8> = (0..8).map(|i| plain.data[i] ^ green.data[i]).collect();
    assert_eq!(changed, [0, 0, 0, 0, 0, 0, 0, 0x30]);
    let (auto, hda, _) = drive("1", 70., true);
    assert_eq!((auto, hda), (1., [0., 0., 0.]));
}

/// carrot test_ccnc_front_display.py, on a car with HDA2 and 0x235 corner radar.
mod corner_cluster {
    use super::*;

    const NAMES: [&str; 2] = ["ADRV_0x1ea", "CCNC_0x162"];
    type Slot = [f64; 3];

    struct Drive {
        car: Car,
        radar: capnp::message::Builder<capnp::message::HeapAllocator>,
        stock: Vec<(&'static str, &'static str, f64)>,
    }

    fn lead(mut lead: radar_state::lead_data::Builder<'_>, sign: f32) {
        lead.set_status(true);
        lead.set_radar(true);
        lead.set_radar_track_id(if sign > 0. { 1101 } else { 1099 });
        lead.set_d_rel(30. + sign);
        lead.set_y_rel(sign * 3.1);
        lead.set_d_path(sign * 3.);
        lead.set_v_lead(12.);
    }

    impl Drive {
        fn new(settings: &[(&str, &str)]) -> Self {
            let mut all = vec![
                ("CanfdHDA2", "1"),
                ("HyundaiCameraSCC", "1"),
                ("EnableCornerRadar", "2"),
                ("ControlsReady", "1"),
            ];
            all.extend(settings);
            let bus1 = (0x235..0x249).map(|address| (address, 32)).collect();
            let bus2 = vec![(0x162, 32), (0x1ea, 32)];
            let fingerprint = vec![(0, vec![(0x1cf, 8)]), (1, bus1), (2, bus2)];
            let mut drive = Self {
                car: Car::new("HYUNDAI_IONIQ_5_PE", &fingerprint, &all),
                radar: capnp::message::Builder::new_default(),
                stock: vec![],
            };
            drive.car.hyundai.state.monitor.count = 50;
            for _ in 0..75 {
                drive.stock_frames();
            }
            let mut radar = drive.radar.init_root::<radar_state::Builder<'_>>();
            lead(radar.reborrow().init_lead_left(), 1.);
            lead(radar.init_lead_right(), -1.);
            drive.fresh();
            drive
        }
        fn radar(&mut self) -> radar_state::Builder<'_> {
            self.radar.get_root().unwrap()
        }
        fn fresh(&mut self) {
            let time = self.car.now - 10_000_000;
            self.radar().set_car_state_mono_time(time);
            self.radar().set_md_mono_time(time);
        }
        /// 50 ms with both stock messages.
        fn stock_frames(&mut self) {
            let frames = NAMES.map(|name| {
                let mut signals = vec![("RR_DETECT", 3.), ("RR_DETECT_DISTANCE", 8.1)];
                let here = self.stock.iter().filter(|stock| stock.0 == name);
                signals.extend(here.map(|stock| (stock.1, stock.2)));
                self.car.frame(name, 2, &signals)
            });
            self.car.step(50_000_000, frames.to_vec(), |_| ());
        }
        /// (LF, RF) of 0x1EA and of 0x162 as sent: detect, distance, lateral.
        fn shown(&mut self) -> [[Slot; 2]; 2] {
            let mut message = capnp::message::Builder::new_default();
            let mut cs = message.init_root::<car_state::Builder<'_>>();
            cs.set_can_valid(true);
            cs.set_gear_shifter(car_state::GearShifter::Drive);
            self.shown_with(cs.into_reader())
        }
        /// After the three frames that a car needs to appear.
        fn shown_with(&mut self, cs: car_state::Reader<'_>) -> [[Slot; 2]; 2] {
            self.frame(cs);
            self.frame(cs);
            self.frame(cs)
        }
        fn frame(&mut self, cs: car_state::Reader<'_>) -> [[Slot; 2]; 2] {
            self.car.hyundai.state.commit(cs).unwrap();
            // Settings are read at 50, CcncFrontRadarSide at 100.
            self.car.hyundai.controller.frame = 50;
            let frames = sent(
                &mut self.car,
                |_| (),
                Some(self.radar.get_root_as_reader().unwrap()),
            );
            NAMES.map(|name| {
                ["LF", "RF"].map(|side| {
                    let names = ["", "_DISTANCE", "_LATERAL"].map(|s| format!("{side}_DETECT{s}"));
                    let names = [names[0].as_str(), names[1].as_str(), names[2].as_str()];
                    read(&self.car, &frames, name, names).map(|v| (v * 10.).round() / 10.)
                })
            })
        }
    }

    const EMPTY: [[Slot; 2]; 2] = [[[0.; 3]; 2]; 2];
    const BOTH: [[Slot; 2]; 2] = [
        [[1., 31., 3.1], [1., 29., 3.1]],
        [[3., 31., 3.1], [3., 29., 3.1]],
    ];
    const RIGHT: [[Slot; 2]; 2] = [[[0.; 3], BOTH[0][1]], [[0.; 3], BOTH[1][1]]];

    #[test]
    fn an_empty_side_shows_the_car_of_the_corner_radar_in_both_messages() {
        for corner in ["1", "2"] {
            assert_eq!(Drive::new(&[("EnableCornerRadar", corner)]).shown(), BOTH);
        }
        assert_eq!(Drive::new(&[("EnableCornerRadar", "0")]).shown(), EMPTY);
        // Stock uses the side in one of the two: its own picture, as without the radar.
        for name in NAMES {
            for signal in ["LF_DETECT", "LF_DETECT_DISTANCE", "LF_DETECT_LATERAL"] {
                let picture = |corner| {
                    let mut drive = Drive::new(&[("EnableCornerRadar", corner)]);
                    drive.stock = vec![(name, signal, 1.)];
                    drive.stock_frames();
                    drive.fresh();
                    drive.shown()
                };
                let (with, without) = (picture("2"), picture("0"));
                for message in 0..2 {
                    assert_eq!(with[message][0], without[message][0], "{name} {signal}");
                    assert_eq!(with[message][1], BOTH[message][1], "{name} {signal}");
                }
            }
        }
    }

    #[test]
    fn a_lead_that_is_not_surely_a_moving_car_beside_us_is_not_drawn() {
        type Lead<'a> = radar_state::lead_data::Builder<'a>;
        for (index, change) in [
            (|mut l| l.set_status(false)) as fn(Lead<'_>),
            |mut l| l.set_radar(false),
            |mut l| l.set_radar_track_id(22),
            |mut l| l.set_radar_track_id(1_000_000),
            |mut l| l.set_d_rel(f32::NAN),
            |mut l| l.set_d_rel(61.),
            |mut l| l.set_d_rel(5.),
            |mut l| l.set_y_rel(-3.),
            |mut l| l.set_y_rel(5.1),
            |mut l| l.set_v_lead(0.),
            |mut l| l.set_v_lead(f32::INFINITY),
            |mut l| l.set_d_path(-3.),
            |mut l| l.set_d_path(f32::INFINITY),
        ]
        .into_iter()
        .enumerate()
        {
            let mut drive = Drive::new(&[]);
            change(drive.radar().get_lead_left().unwrap());
            assert_eq!(drive.shown(), RIGHT, "{index}");
        }
        let mut drive = Drive::new(&[]);
        let mut center = drive.radar().get_lead_one().unwrap();
        center.set_status(true);
        center.set_radar_track_id(1101);
        assert_eq!(drive.shown(), RIGHT);
    }

    #[test]
    fn an_input_that_is_not_sure_draws_nothing() {
        use super::super::flags::{self, ext};
        for (index, change) in [
            (|d| d.car.hyundai.state.config.flags |= flags::CLUSTER_DIRECT_TX) as fn(&mut Drive),
            |d| d.car.hyundai.state.config.flags &= !flags::HDA2,
            |d| d.car.hyundai.state.config.ext_flags |= ext::CORNER_180,
            |d| d.car.hyundai.state.config.ext_flags = 0,
            |d| d.radar().get_radar_errors().unwrap().set_radar_fault(true),
            |d| {
                let time = d.car.now - 200_000_000;
                d.radar().set_car_state_mono_time(time);
            },
            |d| {
                let time = d.car.now + 1;
                d.radar().set_md_mono_time(time);
            },
            |d| d.radar().set_md_mono_time(0),
            |d| {
                // The stock messages stop.
                d.car.step(121_000_000, vec![], |_| ());
                d.fresh();
            },
            |d| {
                let states = &mut d.car.hyundai.state.inputs.cam.states;
                states.get_mut(&0x162).unwrap().ignore_counter = true;
            },
            |d| {
                let states = &mut d.car.hyundai.state.inputs.cam.states;
                let times = &mut states.get_mut(&0x1ea).unwrap().timestamps;
                let last = *times.back().unwrap();
                times.push_back(last);
            },
        ]
        .into_iter()
        .enumerate()
        {
            let mut drive = Drive::new(&[]);
            change(&mut drive);
            assert_eq!(drive.shown(), EMPTY, "{index}");
        }
        for (valid, gear) in [
            (false, car_state::GearShifter::Drive),
            (true, car_state::GearShifter::Park),
        ] {
            let mut message = capnp::message::Builder::new_default();
            let mut cs = message.init_root::<car_state::Builder<'_>>();
            cs.set_can_valid(valid);
            cs.set_gear_shifter(gear);
            assert_eq!(Drive::new(&[]).shown_with(cs.into_reader()), EMPTY);
        }
    }

    /// A lead that flicks at the edge of the lane neither flashes up nor blinks.
    #[test]
    fn a_short_lead_is_not_drawn_and_a_short_gap_is_not_seen() {
        let mut message = capnp::message::Builder::new_default();
        let mut cs = message.init_root::<car_state::Builder<'_>>();
        cs.set_can_valid(true);
        cs.set_gear_shifter(car_state::GearShifter::Drive);
        let cs = cs.into_reader();
        let mut drive = Drive::new(&[]);
        let lead = |drive: &mut Drive, on| {
            drive.radar().get_lead_left().unwrap().set_status(on);
            drive.frame(cs)
        };
        for on in [true, true, false, true, true] {
            assert_eq!(lead(&mut drive, on)[0][0], EMPTY[0][0]);
        }
        assert_eq!(lead(&mut drive, true), BOTH);
        for _ in 0..10 {
            assert_eq!(lead(&mut drive, false), BOTH);
        }
        assert_eq!(lead(&mut drive, false), RIGHT);
        // The held car goes at once when it becomes the lead car, or when an input is not sure.
        for _ in 0..3 {
            lead(&mut drive, true);
        }
        let mut center = drive.radar().get_lead_one().unwrap();
        center.set_status(true);
        center.set_radar_track_id(1101);
        assert_eq!(lead(&mut drive, false), RIGHT);
        drive.radar().get_lead_one().unwrap().set_status(false);
        for _ in 0..3 {
            lead(&mut drive, true);
        }
        drive.radar().set_md_mono_time(0);
        assert_eq!(lead(&mut drive, false), EMPTY);
        drive.fresh();
        assert_eq!(lead(&mut drive, false), EMPTY);
    }

    /// CcncFrontRadarSide keeps its own way: 0x162 only, dPath.
    #[test]
    fn ccnc_front_radar_side_draws_alone() {
        let mut drive = Drive::new(&[]);
        drive.car.hyundai.controller.front_radar_side = 1;
        let left = [3., 31., 3.];
        let right = [3., 29., 3.];
        assert_eq!(drive.shown(), [EMPTY[0], [left, right]]);
    }
}

/// carrot test_navi_carnival.py, with its frames.
mod carnival_5w {
    use super::*;

    const LIVE: (u32, &str) = (0x4df, "0000080000000000");
    const BUMP: (u32, &str) = (0x4b2, "0600000065000010");
    const CAM: (u32, &str) = (0x4b2, "71000000852e0110");
    const SHORT: (u32, &str) = (0x4af, "ac130017a0080001");

    struct Drive(Car);

    impl Drive {
        fn new(mode: &str) -> Self {
            let settings = [("HyundaiCameraSCC", "1"), ("VehicleNaviCanControl", mode)];
            let fingerprint = vec![(0, vec![(0x1cf, 8)])];
            let mut car = Car::new("KIA_CARNIVAL_4TH_GEN", &fingerprint, &settings);
            car.hyundai.state.monitor.count = 123;
            Self(car)
        }
        fn at_bus(&mut self, ms: u64, bus: u8, frames: &[(u32, &str)]) -> (bool, String) {
            self.0.now = 1_000_000_000 + ms * 1_000_000;
            let frames = frames.iter().map(|(a, data)| raw(*a, bus, data)).collect();
            self.0.step(0, frames, |cs| {
                let log = cs.get_log_carrot().unwrap().to_string().unwrap();
                // Nothing else of carState comes from it.
                assert!(!cs.get_vehicle_navi_active() || cs.get_speed_bump_distance() > 0.);
                assert_eq!(cs.get_vehicle_navi_speed(), 0.);
                assert_eq!(cs.get_vehicle_navi_curve_speed(), 0.);
                assert_eq!(cs.get_speed_limit(), 0.);
                (cs.get_vehicle_navi_available(), log)
            })
        }
        fn at(&mut self, ms: u64, frames: &[(u32, &str)]) -> (bool, String) {
            self.at_bus(ms, 0, frames)
        }
        fn odometer(&mut self, metres: f64) {
            self.0.hyundai.state.navigation.total_distance = metres;
        }
    }

    fn preview(text: &str) -> (bool, String) {
        (true, text.to_owned())
    }

    #[test]
    fn only_a_carnival_reads_it() {
        for candidate in ["KIA_EV4", "KIA_PV5", "HYUNDAI_IONIQ_5", "GENESIS_GV80_PE"] {
            let car = Car::new(candidate, &vec![(0, vec![(0x1cf, 8)])], &[]);
            assert!(car.hyundai.state.carnival_navi.is_none());
            assert!(!car.hyundai.state.inputs.pt.states.contains_key(&0x4df));
        }
    }

    #[test]
    fn a_short_profile_alone_says_that_navigation_is_there() {
        let mut drive = Drive::new("1");
        assert!(!drive.at(1000, &[LIVE, SHORT]).0);
        assert_eq!(drive.at(1040, &[SHORT]), preview(""));
        assert!(!drive.at(2100, &[]).0);
        assert!(!drive.at(2200, &[LIVE]).0);
    }

    #[test]
    fn another_layout_or_bus_is_not_read() {
        for bad in [
            (0x4b2, "0600000065000010ff"),
            (0x4b2, "06000000650000"),
            (0x4b2, "0600000064000010"),
            (0x4b2, "0600000065000410"),
            (0x4b2, "0600000065000001"),
            (0x4b2, "06000000fdff0010"),
            (0x4b2, "0700000065000010"),
            (0x4af, "ac130417a0080001"),
            (0x4af, "ac130017a0080101"),
            (0x4af, "ac130017a0080007"),
        ] {
            let mut drive = Drive::new("1");
            assert!(!drive.at(1000, &[LIVE]).0);
            for ms in [1040, 1080] {
                assert!(!drive.at(ms, &[bad]).0, "{bad:?}");
                assert!(!drive.at_bus(ms + 10, 1, &[BUMP]).0);
            }
        }
    }

    #[test]
    fn a_repeat_counts_once_and_a_frozen_sequence_runs_out() {
        let mut drive = Drive::new("1");
        drive.odometer(0.);
        assert!(!drive.at(1000, &[LIVE, BUMP, BUMP]).0);
        assert!(!drive.at(1040, &[]).0);
        assert!(!drive.at(1300, &[BUMP]).0);
        drive.odometer(0.);
        assert!(drive.at(1340, &[BUMP]).0);
        drive.odometer(5.);
        drive.at(1380, &[BUMP]);
        drive.at(2000, &[LIVE, BUMP]);
        assert_eq!(drive.at(2040, &[BUMP]), preview("5W BUMP? ~7m"));
        assert_eq!(drive.at(62000, &[LIVE]), (false, String::new()));
    }

    #[test]
    fn the_line_follows_the_navigation_mode() {
        for (mode, line) in [
            ("0", ""),
            ("1", "5W BUMP? ~12m / CAM 30? ~1488m"),
            ("2", "5W CAM 30? ~1488m"),
            ("3", ""),
        ] {
            let mut drive = Drive::new(mode);
            drive.at(1000, &[BUMP]);
            drive.at(1020, &[LIVE]);
            drive.at(1040, &[BUMP]);
            drive.at(1080, &[BUMP]);
            drive.at(1200, &[CAM, SHORT]);
            assert_eq!(drive.at(1240, &[CAM, SHORT]), preview(line));
            drive.odometer(13.);
            assert!(!drive.at(1300, &[]).1.contains("BUMP"));
            let reset = (0x4b2, "0600000005000210");
            drive.at(1340, &[reset]);
            assert_eq!(drive.at(1380, &[reset]), preview(""));
        }
    }

    #[test]
    fn the_standard_navigation_takes_over_for_the_drive() {
        let mut drive = Drive::new("1");
        drive.at(1000, &[LIVE, BUMP]);
        assert!(drive.at(1040, &[BUMP]).0);
        assert!(!drive.at(1100, &[(0x4df, "ff030c3f00000000")]).0);
        drive.at(1200, &[LIVE, CAM]);
        assert!(drive.at(1240, &[CAM]).0);
        assert_eq!(drive.at(1300, &[(0x4b8, "060000003d410804"), BUMP]).1, "");
        assert!(drive.0.hyundai.state.carnival_navi.is_none());
        assert_eq!(drive.at(1340, &[BUMP]).1, "");
    }
}
