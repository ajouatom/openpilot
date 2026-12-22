use super::*;
use openpilot_can::Frame;

mod whole_car;

/// Paddles and speed for a number of cycles.
struct Drive {
    shifter: Shifter,
    kph: f64,
    drive: bool,
}

impl Drive {
    fn at(kph: f64) -> Self {
        Self {
            shifter: Shifter::new(),
            kph,
            drive: true,
        }
    }

    /// Holds the paddles and returns what the press edges did.
    fn hold(&mut self, left: bool, right: bool, cycles: u32) -> Vec<Press> {
        (0..cycles)
            .map(|_| {
                self.shifter.update(&Sample {
                    left,
                    right,
                    drive: self.drive,
                    kph: self.kph,
                })
            })
            .filter(|press| *press != Press::None)
            .collect()
    }

    fn tap(&mut self, left: bool, right: bool) -> Vec<Press> {
        let out = self.hold(left, right, 8);
        assert_eq!(self.hold(false, false, 40), []);
        out
    }
}

#[test]
fn both_paddles_within_200_ms_switch_the_mode_on_and_off() {
    for (gap, on) in [(0, true), (1, true), (20, true), (21, false), (60, false)] {
        for left_first in [true, false] {
            let mut car = Drive::at(60.);
            if gap == 0 {
                car.hold(true, true, 5);
            } else {
                // The first paddle may be up again before the second goes down.
                let held = gap.min(8);
                car.hold(left_first, !left_first, held);
                car.hold(false, false, gap - held);
                car.hold(!left_first, left_first, 5);
            }
            assert_eq!(car.shifter.gear, if on { 4 } else { 0 }, "{gap} cycles");
        }
    }
    let mut car = Drive::at(60.);
    for gear in [4, 0, 4] {
        assert_eq!(car.tap(true, true), [Press::Both]);
        assert_eq!(car.shifter.gear, gear);
    }
}

#[test]
fn one_long_or_interrupted_press_is_one_gesture() {
    let mut car = Drive::at(60.);
    assert_eq!(car.hold(true, true, 300), [Press::Both]);
    // Held paddles drop out for up to 0.2 s.
    for _ in 0..5 {
        assert_eq!(car.hold(false, false, 19), []);
        assert_eq!(car.hold(true, true, 3), []);
    }
    // Letting go one after the other is not a shift either.
    assert_eq!(car.hold(true, false, 50), []);
    assert_eq!(car.shifter.gear, 4);
}

#[test]
fn a_single_press_right_after_start_up_is_not_a_gesture() {
    for (left, right) in [(true, false), (false, true)] {
        let mut car = Drive::at(60.);
        assert_eq!(car.tap(left, right), []);
        assert_eq!(car.shifter.gear, 0);
    }
}

#[test]
fn it_needs_drive_and_never_comes_back_by_itself() {
    let mut car = Drive::at(60.);
    car.drive = false;
    car.tap(true, true);
    assert_eq!(car.shifter.gear, 0);
    let mut car = Drive::at(0.);
    car.tap(true, true);
    assert_eq!(car.shifter.gear, 1, "at a standstill too");
    car.drive = false;
    car.hold(false, false, 1);
    assert_eq!(car.shifter.gear, 0);
    car.drive = true;
    car.hold(false, false, 100);
    assert_eq!(car.shifter.gear, 0);
}

#[test]
fn the_paddles_shift_once_a_press_and_refused_shifts_change_nothing() {
    let mut car = Drive::at(60.);
    car.tap(true, true);
    assert_eq!(car.hold(false, true, 100), [Press::Up], "however long");
    car.hold(false, false, 40);
    assert_eq!(car.shifter.gear, 5);
    for gear in [4, 3, 2] {
        assert_eq!(car.tap(true, false), [Press::Down]);
        assert_eq!(car.shifter.gear, gear);
    }
    assert_eq!(car.tap(true, false), [Press::Refused], "7078 rpm in first");
    for _ in 3..=7 {
        assert_eq!(car.tap(false, true), [Press::Up]);
    }
    assert_eq!(car.tap(false, true), [Press::Refused], "949 rpm in eighth");
    assert_eq!(car.shifter.gear, 7);
}

#[test]
fn it_shifts_down_with_the_speed_and_never_up() {
    let mut car = Drive::at(100.);
    car.tap(true, true);
    for (kph, gear) in [
        (100., 7),
        (51., 7),
        (49., 6),
        (30., 4),
        (15., 2),
        (5., 1),
        (150., 1),
    ] {
        car.kph = kph;
        assert_eq!(car.hold(false, false, 40), []);
        assert_eq!(car.shifter.gear, gear, "{kph}");
    }
}

/// Runs paddle events through a shifter; returns (cycle, event) that got out.
fn passed(presses: &[(u32, bool, bool)], cycles: u32) -> Vec<(u32, bool, Type)> {
    let mut car = Drive::at(60.);
    let (mut left, mut right) = (false, false);
    let mut out = Vec::new();
    for cycle in 0..cycles {
        let mut events = Vec::new();
        if let Some(&(_, l, r)) = presses.iter().find(|p| p.0 == cycle) {
            if l != left {
                events.push((l, Type::PaddleLeft));
            }
            if r != right {
                events.push((r, Type::PaddleRight));
            }
            (left, right) = (l, r);
        }
        car.hold(left, right, 1);
        for (pressed, kind) in car.shifter.pass(events) {
            out.push((cycle, pressed, kind));
        }
    }
    out
}

#[test]
fn paddle_mode_sees_single_presses_later_and_the_engine_mode_never() {
    // A tap at cycle 10: both edges, 0.2 s after the press.
    assert_eq!(
        passed(&[(10, true, false), (18, false, false)], 200),
        [(30, true, Type::PaddleLeft), (30, false, Type::PaddleLeft)]
    );
    // A long press still acts while it is held.
    let held = passed(&[(10, false, true), (100, false, false)], 200);
    assert_eq!(held[0], (30, true, Type::PaddleRight));
    assert_eq!(held[1], (120, false, Type::PaddleRight));
    // The pair, in any order, and every press in the mode: nothing.
    for first in [(10, true, false), (10, false, true)] {
        let presses = [
            first,
            (25, true, true),
            (32, false, false),
            (80, false, true),
            (90, false, false),
        ];
        assert_eq!(passed(&presses, 200), []);
    }
}

#[test]
fn a_repeated_counter_is_never_the_driver() {
    let mut wheel = Wheel {
        bus: 0,
        counter: None,
        left: false,
        right: false,
        torque: 0,
    };
    let own = |bus, counter: u8, paddles: u8| Frame {
        address: 0x1cf,
        data: vec![0, counter << 4, 0, 0x20 | paddles, 0, 0, 0, 0],
        bus,
    };
    let mut cycle = |frames: Vec<Frame>| {
        wheel.observe(&[Packet {
            mono_time: 1,
            frames,
        }]);
        (wheel.left, wheel.right)
    };
    assert_eq!(cycle(vec![own(0, 1, 0)]), (false, false));
    // The other node's press right behind the wheel frame, and in the next batch.
    assert_eq!(cycle(vec![own(0, 2, 0), own(0, 2, 8)]), (false, false));
    assert_eq!(cycle(vec![own(0, 2, 2)]), (false, false));
    // The driver's press has its own counter and lasts until the next frame.
    assert_eq!(cycle(vec![own(0, 3, 8)]), (true, false));
    assert_eq!(cycle(vec![]), (true, false));
    assert_eq!(cycle(vec![own(0, 4, 2)]), (false, true));
    // The camera side of the harness is not the wheel.
    assert_eq!(cycle(vec![own(2, 5, 8)]), (false, true));
}

#[test]
fn the_torque_in_the_log_line_is_the_cars_estimate() {
    let mut wheel = Wheel {
        bus: 0,
        counter: None,
        left: false,
        right: false,
        torque: 0,
    };
    for (raw, torque) in [(0_u16, 0), (0x014a, 33), (0x3f1a, -23), (0x1fff, 819)] {
        let mut data = vec![0xff; 32];
        let [low, high] = raw.to_le_bytes();
        data[24] = low;
        data[25] = high | 0xc0; // neighbouring bits do not belong to it
        wheel.observe(&[Packet {
            mono_time: 1,
            frames: vec![Frame {
                address: 0x10a,
                data,
                bus: 0,
            }],
        }]);
        assert_eq!(wheel.torque, torque, "{raw:x}");
    }
}

fn trial(kind: Kind) -> Trial {
    Trial {
        kind,
        cycles: 0,
        asked: 0,
        end: None,
        gas: 0.3,
        accel: 0.8,
        note: String::new(),
        low: (0.8, 50),
        later: (0.8, 50),
        torque: 50,
    }
}

const FAR: Lead = Lead {
    status: true,
    radar: false, // a vision lead counts as well
    radar_track_id: -1,
    d_rel: 60.,
    y_rel: 0.,
    v_rel: -5.,
};

/// 60 km/h, 30% gas, engaged, a far lead; the paddle gap ends after 40 cycles.
fn situation(cycle: u16) -> Situation<'static> {
    Situation {
        engaged: true,
        gas: 0.3,
        brake: false,
        kph: 60.,
        accel: 0.5,
        planner: 0.5,
        fcw: false,
        leads: Some(&[FAR]),
        paddles_up: cycle > 40,
    }
}

/// The requests of a trial over 2 s and why they ended.
fn requests(
    kind: Kind,
    change: impl Fn(u16, &mut Situation<'static>) -> bool,
) -> (Vec<(u16, f64)>, &'static str) {
    let mut trial = trial(kind);
    let mut out = Vec::new();
    for cycle in 1..=TRIAL_CYCLES {
        let mut i = situation(cycle);
        let redline = change(cycle, &mut i);
        if let Some(accel) = trial.update(&i, redline, 0) {
            out.push((cycle, accel));
        }
    }
    (out, trial.end.unwrap_or("still open"))
}

#[test]
fn the_three_trials_ask_for_what_the_specification_says() {
    let calm = |_: u16, _: &mut Situation<'static>| false;
    assert_eq!(requests(Kind::A, calm), (vec![], "done"));
    let (push, end) = requests(Kind::B, calm);
    assert_eq!((push.len(), push[0], end), (40, (41, 0.8), "done"));
    assert_eq!(push[39], (80, 0.8), "0.4 s right behind the gap");
    let (pull, end) = requests(Kind::C, calm);
    assert_eq!((pull.len(), pull[0], end), (30, (1, -1.5), "done"));
    assert_eq!(pull[29], (30, -1.5));
    assert_eq!(
        [Kind::A.next(), Kind::B.next(), Kind::C.next()],
        [Kind::B, Kind::C, Kind::A]
    );
}

#[test]
fn the_push_asks_for_the_acceleration_from_before_within_limits() {
    for (accel, asked) in [(-0.4, 0.3), (0.1, 0.3), (0.9, 0.9), (2.4, 1.2)] {
        let mut b = Trial {
            accel,
            ..trial(Kind::B)
        };
        for cycle in 1..=40 {
            assert_eq!(b.update(&situation(cycle), false, 0), None);
        }
        assert_eq!(b.update(&situation(41), false, 0), Some(asked));
    }
}

#[test]
fn every_limit_ends_the_push_in_its_own_cycle_and_for_good() {
    type Break = fn(&mut Situation<'static>);
    const NEAR: Lead = Lead {
        d_rel: 16.,
        v_rel: 3.,
        ..FAR
    };
    const CLOSING: Lead = Lead {
        d_rel: 40.,
        v_rel: -10.,
        ..FAR
    };
    const LOST: Lead = Lead {
        d_rel: f64::NAN,
        ..FAR
    };
    let limits: [(&str, Break); 12] = [
        ("cruise off", |i| i.engaged = false),
        ("brake", |i| i.brake = true),
        ("foot off", |i| i.gas = 0.),
        ("redline", |_| {}),
        ("pedal up", |i| i.gas = 0.249),
        ("fcw", |i| i.fcw = true),
        ("speed", |i| i.kph = 100.1),
        ("speed", |i| i.kph = f64::NAN),
        ("radar", |i| i.leads = None),
        ("lead", |i| i.leads = Some(&[NEAR])),
        ("lead", |i| i.leads = Some(&[FAR, CLOSING])),
        ("lead", |i| i.leads = Some(&[LOST])),
    ];
    for (reason, spoil) in limits {
        // Broken for one cycle only, during the push and already in the gap.
        for at in [60, 20] {
            let (push, end) = requests(Kind::B, |cycle, i| {
                if cycle == at {
                    spoil(i);
                }
                cycle == at && reason == "redline"
            });
            assert_eq!(end, reason);
            let expected: Vec<_> = (41..at).map(|cycle| (cycle, 0.8)).collect();
            assert_eq!(push, expected, "{reason} at {at}");
        }
    }
    // A lead that is not there, or far and leaving, does not count.
    for leads in [
        &[][..],
        &[Lead {
            status: false,
            d_rel: 0.,
            ..FAR
        }],
        &[Lead {
            d_rel: 17.,
            v_rel: 1.,
            ..FAR
        }],
    ] {
        let (push, _) = requests(Kind::B, |_, i| {
            i.leads = Some(leads);
            false
        });
        assert_eq!(push.len(), 40);
    }
}

#[test]
fn the_planner_counts_at_the_press_only() {
    let (push, end) = requests(Kind::B, |cycle, i| {
        i.planner = if cycle == 1 { -0.01 } else { 1. };
        false
    });
    assert_eq!((push, end), (vec![], "planner"));
    // The shock itself makes aEgo, and with it the target, negative.
    let (push, _) = requests(Kind::B, |cycle, i| {
        i.planner = if cycle == 1 { 0. } else { -0.5 };
        false
    });
    assert_eq!(push.len(), 40);
}

#[test]
fn a_long_paddle_press_leaves_no_push_for_later() {
    let (push, end) = requests(Kind::B, |cycle, i| {
        i.paddles_up = cycle > 150;
        false
    });
    assert_eq!((push, end), (vec![], "late"));
}

#[test]
fn the_pull_ends_with_the_pedal_and_the_brake() {
    for (reason, spoil) in [
        ("foot off", (|i| i.gas = 0.) as fn(&mut Situation<'static>)),
        ("brake", |i| i.brake = true),
        ("cruise off", |i| i.engaged = false),
    ] {
        let (pull, end) = requests(Kind::C, |cycle, i| {
            if cycle == 11 {
                spoil(i);
            }
            false
        });
        assert_eq!((pull.len(), end), (10, reason));
    }
}

#[test]
fn the_log_line_tells_what_the_car_did() {
    let mut a = trial(Kind::A);
    a.note = "gear=3 kph=60.0 gas=30".into();
    for cycle in 1..=200 {
        let mut i = situation(cycle);
        i.accel = match cycle {
            0..=40 => 0.6,
            41..=60 => -0.3,
            61..=149 => 0.2,
            150 => 0.35,
            _ => 9.,
        };
        a.update(&i, false, if cycle == 50 { -5 } else { 40 });
    }
    assert_eq!(
        a.report(),
        "trial=A gear=3 kph=60.0 gas=30 accel=+0.80 low=-0.30 later=+0.35 torque=50/-5/40 asked=0 end=done"
    );
}
