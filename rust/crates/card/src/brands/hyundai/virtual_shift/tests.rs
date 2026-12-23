use super::*;
use openpilot_can::Frame;

mod whole_car;

/// Paddles, speed and pedal for a number of cycles.
struct Drive {
    shifter: Shifter,
    gearbox: Gearbox,
    kph: f64,
    gas: f64,
    range: u8,
    on: bool,
}

impl Drive {
    fn at(kph: f64) -> Self {
        Self {
            shifter: Shifter::new(),
            gearbox: Gearbox::default(),
            kph,
            gas: 0.,
            range: 1,
            on: true,
        }
    }

    /// The mode on, in D.
    fn auto(kph: f64) -> Self {
        let mut car = Self::at(kph);
        assert_eq!(car.hold(true, true, 60), [Press::Back, Press::Both]);
        assert_eq!(car.hold(false, false, 40), []);
        assert_eq!(car.shifter.who, Who::Gearbox);
        car
    }

    /// The mode on, with the paddles.
    fn manual(kph: f64) -> Self {
        let mut car = Self::auto(kph);
        assert_eq!(car.tap(true, true), [Press::Back, Press::Tap]);
        car
    }

    /// Holds the paddles and returns what happened.
    fn hold(&mut self, left: bool, right: bool, cycles: u32) -> Vec<Press> {
        let sample = Sample {
            left,
            right,
            on: self.on,
            free: false,
            kph: self.kph,
            gas: self.gas,
            range: self.range,
        };
        (0..cycles)
            .map(|_| self.shifter.update(&sample, &self.gearbox))
            .filter(|press| *press != Press::None)
            .collect()
    }

    /// Down for 0.1 s, and 0.4 s more.
    fn tap(&mut self, left: bool, right: bool) -> Vec<Press> {
        let mut out = self.hold(left, right, 10);
        out.extend(self.hold(false, false, 40));
        out
    }

    fn state(&self) -> (u8, Who) {
        (self.shifter.gear, self.shifter.who)
    }
}

#[test]
fn both_paddles_held_for_half_a_second_switch_the_mode_on_and_off() {
    for (cycles, on) in [
        (10, false),
        (34, false),
        (49, false),
        (50, true),
        (300, true),
    ] {
        let mut car = Drive::at(60.);
        let seen = car.hold(true, true, cycles);
        assert_eq!(seen.contains(&Press::Both), on, "{cycles} cycles");
        assert_eq!(car.hold(false, false, 40), []);
        assert_eq!(car.shifter.gear, if on { 4 } else { 0 }, "{cycles} cycles");
    }
    // It counts from the second one, whichever that is.
    for early in [1, 6, 20, 45] {
        for left in [true, false] {
            let mut car = Drive::at(60.);
            assert_eq!(car.hold(left, !left, early), []);
            assert_eq!(car.hold(true, true, 49), [Press::Back]);
            assert_eq!(car.hold(true, true, 1), [Press::Both]);
            assert_eq!(car.state(), (4, Who::Gearbox));
        }
    }
    let mut car = Drive::manual(60.);
    for gear in [0, 4, 0] {
        assert_eq!(car.hold(true, true, 60), [Press::Back, Press::Both]);
        assert_eq!(car.hold(false, false, 40), []);
        assert_eq!(car.state(), (gear, Who::Gearbox), "it always starts in D");
    }
}

#[test]
fn one_long_or_interrupted_press_is_one_gesture() {
    let mut car = Drive::at(60.);
    assert_eq!(car.hold(true, true, 60), [Press::Back, Press::Both]);
    // Held paddles drop out for up to 0.2 s.
    for _ in 0..5 {
        assert_eq!(car.hold(false, false, 19), []);
        assert_eq!(car.hold(true, true, 60), []);
    }
    // Letting go one after the other is not a shift either.
    assert_eq!(car.hold(true, false, 50), []);
    assert_eq!(car.hold(false, false, 50), []);
    assert_eq!(car.state(), (4, Who::Gearbox));
}

#[test]
fn tapping_both_changes_between_d_and_the_paddles() {
    let mut car = Drive::auto(60.);
    for who in [Who::Driver, Who::Gearbox, Who::Driver] {
        assert_eq!(car.tap(true, true), [Press::Back, Press::Tap]);
        assert_eq!(car.state(), (4, who));
    }
    // One paddle is always a little early, and its shift is taken back.
    for early in 1..=20 {
        for left in [true, false] {
            let mut car = Drive::manual(60.);
            let shift = if left { Press::Down } else { Press::Up };
            assert_eq!(car.hold(left, !left, early), [shift]);
            assert_eq!(car.hold(true, true, 8), [Press::Back]);
            assert_eq!(car.shifter.gear, 4);
            assert_eq!(car.hold(!left, left, 3), []);
            assert_eq!(car.hold(false, false, 40), [Press::Tap]);
            assert_eq!(car.state(), (4, Who::Gearbox), "{early}");
        }
    }
    // Without the mode there is nothing to change.
    let mut car = Drive::at(60.);
    assert_eq!(car.tap(true, true), [Press::Back]);
    assert_eq!(car.shifter.gear, 0);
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
fn it_needs_the_setting_and_never_comes_back_by_itself() {
    let mut car = Drive::at(60.);
    car.on = false;
    car.hold(true, true, 60);
    assert_eq!(car.shifter.gear, 0);
    let mut car = Drive::auto(0.);
    assert_eq!(car.shifter.gear, 1, "at a standstill too");
    car.on = false;
    car.hold(false, false, 1);
    assert_eq!(car.shifter.gear, 0);
    car.on = true;
    car.hold(false, false, 100);
    assert_eq!(car.shifter.gear, 0);
}

#[test]
fn the_paddles_shift_once_a_press_and_refused_shifts_change_nothing() {
    let mut car = Drive::manual(60.);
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
    assert_eq!(car.state(), (7, Who::Driver));
}

/// The owner's four on 12-22 at 22:52: 0.10 to 0.12 s down, 0.06 to 0.12 s up.
#[test]
fn fast_taps_count_one_by_one() {
    let mut car = Drive::manual(110.);
    for _ in 0..4 {
        car.tap(true, false);
    }
    assert_eq!(car.shifter.gear, 3);
    for (down, up) in [(12, 12), (10, 10), (10, 6), (12, 40)] {
        assert_eq!(car.hold(false, true, down), [Press::Up]);
        assert_eq!(car.hold(false, false, up), []);
    }
    assert_eq!(car.shifter.gear, 7);
}

#[test]
fn it_shifts_down_with_the_speed_and_the_paddles_gears_never_go_up() {
    let mut car = Drive::manual(100.);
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

/// Speeds at which D shifts up while the car gains 1.7 km/h a second.
fn climbs(range: u8, gas: f64) -> Vec<f64> {
    let mut car = Drive::auto(0.);
    (car.range, car.gas) = (range, gas);
    let mut out = Vec::new();
    for step in 0..1500 {
        car.kph = f64::from(step) * 0.1;
        for press in car.hold(false, false, 6) {
            assert_eq!(press, Press::Climb, "{} km/h", car.kph);
            out.push(car.kph.round());
        }
    }
    out
}

#[test]
fn d_shifts_up_with_the_speed_the_pedal_and_the_range() {
    // 10% of the pedal, as in traffic: at 1630, 2000 and 3155 rpm. First gear turns
    // faster, or the engine would lug in second.
    assert_eq!(climbs(0, 0.1), [16., 24., 33., 44., 55., 67., 82.]);
    assert_eq!(climbs(1, 0.1), [19., 28., 41., 55., 68., 82., 101.]);
    assert_eq!(climbs(2, 0.1), [27., 44., 64., 86., 107., 130.]);
    // Floored: 4500, 6000 and 6600 rpm.
    assert_eq!(climbs(0, 1.), [38., 63., 91., 123.]);
    assert_eq!(climbs(1, 1.), [51., 84., 122.]);
    assert_eq!(climbs(2, 1.), [56., 92., 134.]);
}

/// The owner drives gently with up to a third of the pedal and saw 2500 to 3500 rpm in
/// eco (12-23). From second gear on it is now an engine that hums along.
#[test]
fn a_gentle_foot_keeps_the_revs_down() {
    for (range, most) in [(0, 2000.), (1, 2600.)] {
        for gas in [0.1, 0.2, 0.3, 0.35] {
            let mut car = Drive::auto(20.);
            (car.range, car.gas) = (range, gas);
            car.hold(false, false, 300);
            for step in 0..800 {
                car.kph = 20. + f64::from(step) * 0.1;
                car.hold(false, false, 10);
                let rpm = car.gearbox.wheel_rpm(car.kph, car.shifter.gear);
                assert!((1000. ..most).contains(&rpm), "{gas} {} {rpm}", car.kph);
            }
        }
    }
}

/// A foot that has just come down may go on down: no shift up that is taken back.
#[test]
fn the_first_touch_of_the_pedal_shifts_nothing() {
    let mut car = Drive::auto(60.);
    car.tap(true, false);
    car.hold(false, false, 1100);
    assert_eq!(car.state(), (3, Who::Gearbox), "coasting it keeps the gear");
    car.gas = 0.1;
    assert_eq!(car.hold(false, false, 50), []);
    assert_eq!(car.hold(false, false, 1), [Press::Climb]);
    // The pedal goes to the floor instead: down at once.
    let mut car = Drive::auto(60.);
    car.gas = 1.;
    assert_eq!(car.hold(false, false, 60)[0], Press::Drop);
}

#[test]
fn a_push_of_the_pedal_shifts_down_and_letting_go_does_not_shift_up() {
    let mut car = Drive::auto(60.);
    car.gas = 0.1;
    car.hold(false, false, 200);
    assert_eq!(car.shifter.gear, 5);
    car.gas = 1.;
    assert!(car
        .hold(false, false, 60)
        .iter()
        .all(|press| *press == Press::Drop));
    assert_eq!(car.shifter.gear, 2, "4308 rpm");
    // Off the pedal the engine brakes in this gear until it turns too slowly.
    car.gas = 0.;
    assert_eq!(car.hold(false, false, 1000), []);
    car.kph = 20.;
    assert_eq!(car.hold(false, false, 1), []);
    car.kph = 15.;
    assert_eq!(car.hold(false, false, 60), [Press::Drop], "1077 rpm");
    // Downhill it does shift up at the redline.
    car.kph = 57.;
    assert_eq!(car.hold(false, false, 60), [Press::Climb]);
    // And with a light foot, step by step.
    car.kph = 60.;
    car.gas = 0.1;
    assert_eq!(car.hold(false, false, 200), [Press::Climb; 3]);
    assert_eq!(car.shifter.gear, 5);
}

#[test]
fn a_paddle_in_d_borrows_the_gearbox() {
    let mut car = Drive::auto(60.);
    assert_eq!(car.tap(false, true), [Press::Up]);
    car.gas = 1.;
    assert_eq!(car.hold(false, false, 900), [], "no kick-down");
    assert_eq!(car.tap(false, true), [Press::Up]);
    assert_eq!(car.hold(false, false, 940), []);
    assert_eq!(car.shifter.gear, 6);
    assert_eq!(car.hold(false, false, 60)[0], Press::Drop, "10 s later");
    assert_eq!(car.shifter.who, Who::Gearbox);
    // Standing it is D at once.
    let mut car = Drive::auto(60.);
    car.tap(true, false);
    assert_ne!(car.shifter.who, Who::Gearbox);
    car.kph = 0.;
    car.hold(false, false, 1);
    assert_eq!(car.shifter.who, Who::Gearbox);
    // The paddles keep it there if both were tapped.
    let mut car = Drive::manual(60.);
    car.hold(false, false, 3000);
    car.kph = 0.;
    car.hold(false, false, 100);
    assert_eq!(car.state(), (1, Who::Driver));
}

#[test]
fn no_gearbox_makes_d_hunt() {
    for text in [
        "3.714,2.261,2.174,1.621,0.927,0.767,0.878,0.698,3.8,2.714",
        "3.6,2.1,1.4,1.0,0.8,0.6,0,0,3.9,3.9",
        "3.0,1.0,0,0,0,0,0,0,3.5,3.5",
        "2.0,1.9,1.8,1.7,1.6,1.5,1.4,1.3,4.0,4.0",
    ] {
        let gearbox = Gearbox::new(&Gears::parse(text).unwrap());
        for case in 0..3 * 11 * 500 {
            let (range, pedal, kph) = (case % 3, case / 3 % 11, case / 33);
            let (pedal, kph) = (f64::from(pedal) * 0.1, f64::from(kph) * 0.5);
            let step = |gear| {
                let gear = gearbox.automatic(kph, gear, pedal, true, range as u8);
                gear - u8::from(gearbox.lugs(kph, gear))
            };
            for gear in 1..=text.split(',').take(8).filter(|r| *r != "0").count() as u8 {
                let (first, then) = (step(gear), step(step(gear)));
                assert!(
                    first == gear || first > gear && then >= first || first < gear && then <= first,
                    "{text}: {kph} km/h, pedal {pedal}, range {range}: {gear} {first} {then}"
                );
            }
        }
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
    // The pair, in any order, tapped or held, and every press in the mode: nothing.
    for first in [(10, true, false), (10, false, true)] {
        let tapped = [first, (25, true, true), (32, false, false)];
        assert_eq!(passed(&tapped, 200), []);
        let held = [
            first,
            (25, true, true),
            (80, false, false),
            (120, false, true),
            (130, false, false),
        ];
        assert_eq!(passed(&held, 200), []);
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
        limiter: None,
        cruise: false,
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
        limiter: None,
        cruise: false,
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

fn trial(kind: Feel) -> Trial {
    Trial {
        kind,
        gearbox: false,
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
    kind: Feel,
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
fn only_the_push_asks_for_something() {
    let calm = |_: u16, _: &mut Situation<'static>| false;
    assert_eq!(requests(Feel::Cut, calm), (vec![], "done"));
    assert_eq!(requests(Feel::Shake, calm), (vec![], "done"));
    let (push, end) = requests(Feel::Push, calm);
    assert_eq!((push.len(), push[0], end), (20, (41, 2.), "done"));
    assert_eq!(push[19], (60, 2.), "0.2 s right behind the gap");
    let of = |value| Feel::of(value) as u8;
    assert_eq!(
        [None, Some(0), Some(1), Some(2), Some(3), Some(9)].map(of),
        [1, 1, 1, 2, 3, 1]
    );
}

#[test]
fn the_push_asks_for_more_than_the_car_does_within_limits() {
    for (accel, asked) in [(-0.4, 1.5), (0.1, 1.6), (0.4, 1.9), (2.4, 2.)] {
        let mut b = Trial {
            accel,
            ..trial(Feel::Push)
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
        for at in [50, 20] {
            let (push, end) = requests(Feel::Push, |cycle, i| {
                if cycle == at {
                    spoil(i);
                }
                cycle == at && reason == "redline"
            });
            assert_eq!(end, reason);
            let expected: Vec<_> = (41..at).map(|cycle| (cycle, 2.)).collect();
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
        let (push, _) = requests(Feel::Push, |_, i| {
            i.leads = Some(leads);
            false
        });
        assert_eq!(push.len(), 20);
    }
}

#[test]
fn the_planner_counts_at_the_press_only() {
    let (push, end) = requests(Feel::Push, |cycle, i| {
        i.planner = if cycle == 1 { -0.01 } else { 1. };
        false
    });
    assert_eq!((push, end), (vec![], "planner"));
    // The shock itself makes aEgo, and with it the target, negative.
    let (push, _) = requests(Feel::Push, |cycle, i| {
        i.planner = if cycle == 1 { 0. } else { -0.5 };
        false
    });
    assert_eq!(push.len(), 20);
}

#[test]
fn a_long_paddle_press_leaves_no_push_for_later() {
    let (push, end) = requests(Feel::Push, |cycle, i| {
        i.paddles_up = cycle > 150;
        false
    });
    assert_eq!((push, end), (vec![], "late"));
}

/// Panda and the car around the fuel cut. Panda takes the first packet of a press and no
/// other for 0.15 s. `delay` cycles later the car switches its limiter, but not while it is
/// in cruise, and 0x2E0 shows it every tenth cycle.
struct Limiter {
    cut: FuelCut,
    wheel: Wheel,
    on: bool,
    delay: usize,
    phase: usize,
    /// So many presses never arrive.
    lost: usize,
    cycle: usize,
    due: Option<usize>,
    taken: Option<usize>,
    presses: usize,
}

impl Limiter {
    fn new(delay: usize, phase: usize) -> Self {
        Self {
            cut: FuelCut::NEW,
            wheel: Wheel {
                bus: 0,
                counter: None,
                left: false,
                right: false,
                torque: 0,
                limiter: Some(false),
                cruise: false,
            },
            on: false,
            delay,
            phase,
            lost: 0,
            cycle: 0,
            due: None,
            taken: None,
            presses: 0,
        }
    }

    fn run(&mut self, want: bool, cycles: usize) {
        for _ in 0..cycles {
            self.cycle += 1;
            if self.due == Some(self.cycle) {
                (self.on, self.due) = (!self.on, None);
            }
            if self.cycle % 10 == self.phase {
                self.wheel.limiter = Some(self.on);
            }
            let asks = self.cut.update(want, &self.wheel);
            let free = self.taken.is_none_or(|taken| self.cycle >= taken + 15);
            if asks && self.cycle.is_multiple_of(2) && free {
                self.taken = Some(self.cycle);
                self.presses += 1;
                if self.lost > 0 {
                    self.lost -= 1;
                } else if !self.wheel.cruise {
                    self.due = Some(self.cycle + self.delay);
                }
            }
        }
    }

    /// openpilot takes the limiter for the driver's.
    fn drivers(&self) -> bool {
        self.wheel.limiter == Some(true) && !self.cut.ours && self.cut.since >= LATE
    }
}

#[test]
fn one_press_switches_the_limiter_on_and_one_off_again() {
    for (delay, phase) in (3..=14).flat_map(|delay| (0..10).map(move |phase| (delay, phase))) {
        let mut car = Limiter::new(delay, phase);
        car.run(false, 20);
        assert_eq!(car.presses, 0);
        for round in 1..=3 {
            car.run(true, 30);
            assert!(car.on && car.cut.ours, "{delay} {phase}");
            car.run(true, 200);
            assert_eq!((car.on, car.presses), (true, 2 * round - 1));
            car.run(false, 30);
            assert!(!car.on, "{delay} {phase}");
            car.run(false, 200);
            assert_eq!((car.cut.ours, car.presses), (false, 2 * round));
        }
        // However short the redline was: on and off again, never one press alone.
        for short in 1..60 {
            let mut car = Limiter::new(delay, phase);
            car.run(true, short);
            for _ in 0..150 {
                car.run(false, 1);
                assert!(!car.drivers());
            }
            assert_eq!(
                (car.on, car.cut.ours, car.presses),
                (false, false, 2),
                "{short}"
            );
        }
    }
}

#[test]
fn the_limiter_button_waits_until_the_car_is_out_of_the_cruise() {
    let mut car = Limiter::new(8, 3);
    car.wheel.cruise = true;
    car.run(true, 100);
    assert_eq!(car.presses, 0);
    car.wheel.cruise = false;
    car.run(true, 30);
    assert!(car.on);
    // A car that says nothing of a limiter gets no press at all.
    let mut car = Limiter::new(8, 3);
    car.phase = 99;
    car.wheel.limiter = None;
    car.run(true, 300);
    assert_eq!(car.presses, 0);
}

#[test]
fn presses_that_do_nothing_are_repeated_five_times_and_no_more() {
    let mut car = Limiter::new(8, 3);
    car.lost = 2;
    car.run(true, 200);
    assert_eq!((car.on, car.presses), (true, 3));
    // It stays on although it should not: openpilot treats it as the driver's then.
    car.lost = 99;
    car.run(false, 300);
    assert_eq!((car.on, car.presses), (true, 8));
    assert!(car.drivers());
    car.run(false, 1000);
    assert_eq!(car.presses, 8);
    // The driver ends it, and the next redline is a new one.
    (car.on, car.lost) = (false, 0);
    car.run(false, 20);
    car.run(true, 30);
    assert_eq!((car.on, car.cut.ours, car.presses), (true, true, 9));
    car.run(false, 100);
    // It never comes on: five tries at every redline.
    car.lost = 99;
    let before = car.presses;
    car.run(true, 1000);
    assert_eq!(car.presses, before + 5);
    car.run(false, 20);
    car.run(true, 1000);
    assert_eq!((car.on, car.presses), (false, before + 10));
}

#[test]
fn a_limiter_of_the_drivers_own_is_left_alone() {
    let mut car = Limiter::new(8, 3);
    (car.on, car.wheel.limiter) = (true, Some(true));
    for want in [false, true, false] {
        car.run(want, 200);
        assert_eq!((car.on, car.presses), (true, 0));
        assert!(car.drivers());
    }
    // He switches ours off while the engine is still at the redline: it comes back once.
    let mut car = Limiter::new(8, 3);
    car.run(true, 100);
    car.on = false;
    car.run(true, 100);
    assert_eq!((car.on, car.presses), (true, 2));
    car.run(false, 100);
    assert_eq!((car.on, car.presses), (false, 3));
}

#[test]
fn the_log_line_tells_what_the_car_did() {
    let mut a = trial(Feel::Cut);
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
        "trial=Cut gear=3 kph=60.0 gas=30 accel=+0.80 low=-0.30 later=+0.35 torque=50/-5/40 asked=0 end=done"
    );
}
