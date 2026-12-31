//! Cars other than the owner's Ioniq 5 PE, fed the frames of the carrot tests.
use super::{
    wire::{values, CanWriter},
    Hyundai, ParamsInput, Setup,
};
use openpilot_can::{Frame, Packet};
use openpilot_cereal::car_capnp::{car_params, car_state};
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
