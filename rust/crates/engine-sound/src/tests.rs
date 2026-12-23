use crate::{
    effects::{Effects, Now},
    Demo, Drive, Engine, Tone, PRESETS, RATE,
};

fn run(engine: &mut Engine, drive: Drive, seconds: f32, small: bool) -> Vec<f32> {
    let mut out = vec![0.; (seconds * RATE as f32) as usize];
    for part in out.chunks_mut(480) {
        engine.set(drive);
        engine.render(part, small);
    }
    out
}

fn loudness(samples: &[f32]) -> f32 {
    (samples.iter().map(|x| x * x).sum::<f32>() / samples.len() as f32).sqrt()
}

#[test]
fn ids_are_the_values_of_the_setting() {
    assert!(PRESETS.iter().map(|p| p.id).eq(1..=6));
}

/// Whatever arrives, the speaker gets finite samples inside the range.
#[test]
fn output_stays_in_range() {
    for preset in PRESETS {
        for small in [false, true] {
            let mut engine = Engine::new(preset.id);
            for (rpm, load, gear) in [
                (800., 0., 1),
                (6900., 1., 1),
                (2000., 0.3, 5),
                (f32::NAN, f32::INFINITY, 2),
                (-50., -1., 1),
                (1e9, 2., 8),
                (0., 0., 0),
            ] {
                let out = run(
                    &mut engine,
                    Drive {
                        rpm,
                        load,
                        gear,
                        range: 2,
                        free: false,
                    },
                    0.7,
                    small,
                );
                assert!(
                    out.iter().all(|x| x.is_finite() && x.abs() <= 1.),
                    "{}",
                    preset.ko
                );
            }
        }
    }
}

/// Off means digital silence, at the start and half a second after the mode ends.
#[test]
fn silence_when_the_mode_is_off() {
    let mut engine = Engine::new(1);
    assert!(run(&mut engine, Drive::default(), 0.1, false)
        .iter()
        .all(|x| *x == 0.));
    let on = Drive {
        rpm: 3000.,
        load: 0.5,
        gear: 3,
        range: 2,
        free: false,
    };
    assert!(loudness(&run(&mut engine, on, 0.5, false)) > 0.02);
    assert!(!engine.silent());
    run(&mut engine, Drive { gear: 0, ..on }, 0.5, false);
    assert!(engine.silent());
    assert!(run(&mut engine, Drive::default(), 0.1, false)
        .iter()
        .all(|x| *x == 0.));
}

/// A four fires twice a turn: 100 times a second at 3,000 rpm.
#[test]
fn pitch_follows_the_revs() {
    let mut engine = Engine::new(1);
    for (rpm, lag) in [(3000., 480), (6000., 240)] {
        let drive = Drive {
            rpm,
            load: 0.8,
            gear: 3,
            range: 2,
            free: false,
        };
        run(&mut engine, drive, 1.5, false);
        let out = run(&mut engine, drive, 0.5, false);
        let like = |lag: usize| -> f32 { out.iter().zip(&out[lag..]).map(|(a, b)| a * b).sum() };
        let best = (lag * 7 / 10..lag * 13 / 10)
            .max_by(|a, b| like(*a).total_cmp(&like(*b)))
            .unwrap();
        assert!(
            best.abs_diff(lag) <= lag / 40,
            "{rpm} rpm: {best}, not {lag}"
        );
    }
}

/// The strongest tone rises with the revs. In the first version it stayed between 130
/// and 330 Hz from 1,000 to 5,000 rpm (owner, 12-23: "one register for all speeds").
#[test]
fn the_strongest_tone_climbs_with_the_revs() {
    let mut engine = Engine::new(1);
    let (mut last, mut bright) = (0., 0.);
    for rpm in [1000., 2000., 3000., 4000., 5000., 6000.] {
        let drive = Drive {
            rpm,
            load: 0.4,
            gear: 3,
            range: 2,
            free: false,
        };
        run(&mut engine, drive, 1.2, false);
        let out = run(&mut engine, drive, 0.5, false);
        // Every half order: its frequency and power (Goertzel).
        let power = |hz: f32| {
            let turn = std::f32::consts::TAU * hz / RATE as f32;
            let sum = out.iter().enumerate().fold((0., 0.), |(re, im), (i, x)| {
                let angle = turn * i as f32;
                (re + x * angle.cos(), im + x * angle.sin())
            });
            sum.0 * sum.0 + sum.1 * sum.1
        };
        let tones: Vec<_> = (1..=64).map(|order| rpm / 120. * order as f32).collect();
        let powers: Vec<_> = tones.iter().map(|hz| power(*hz)).collect();
        let loudest = (0..64)
            .max_by(|a, b| powers[*a].total_cmp(&powers[*b]))
            .unwrap();
        assert!(
            [3, 7].contains(&loudest),
            "{rpm} rpm: half order {}",
            loudest + 1
        );
        let sum: f32 = powers.iter().sum();
        let centre: f32 = tones
            .iter()
            .zip(&powers)
            .map(|(hz, power)| hz * power)
            .sum::<f32>()
            / sum;
        assert!(
            tones[loudest] > last && centre > bright * 1.1,
            "{rpm} rpm: {centre} Hz"
        );
        (last, bright) = (tones[loudest], centre);
    }
}

/// Only what the pops add: the same engine with and without them. The foot comes back after
/// `again` tenths of a second.
fn pops(range: u8, pedal: f32, rpm: f32, percent: u8) -> Vec<f32> {
    pops_of(range, pedal, rpm, percent, 30, false)
}

fn pops_of(range: u8, pedal: f32, rpm: f32, percent: u8, again: i32, free: bool) -> Vec<f32> {
    let slowed = rpm * (1. - 0.45 * again as f32 / 30.);
    let sound = |pops| {
        let mut engine = Engine::new(1);
        engine.tone(Tone {
            pops,
            ..Tone::default()
        });
        let mut out = Vec::new();
        for (from, to, load, tenths) in [
            (1500., 1500., 0.2, 10),
            (rpm * 0.5, rpm, pedal, 30),
            (rpm, slowed, 0., again),
            (slowed, slowed, pedal, 30 - again),
        ] {
            for step in 0..tenths {
                let rpm = from + (to - from) * step as f32 / tenths as f32;
                let drive = Drive {
                    rpm,
                    load,
                    gear: 2,
                    range,
                    free,
                };
                out.extend(run(&mut engine, drive, 0.1, false));
            }
        }
        out
    };
    let (with, without) = (sound(percent), sound(0));
    with.iter().zip(&without).map(|(a, b)| a - b).collect()
}

/// Bursts of 5 ms above the level, by the second in which they come.
fn bursts(samples: &[f32], second: usize) -> usize {
    let part = &samples[second * RATE as usize..(second + 1) * RATE as usize];
    part.chunks(240)
        .filter(|part| loudness(part) > 0.01)
        .count()
}

#[test]
fn it_pops_after_a_hard_pull_and_only_then() {
    let sport = pops(2, 1., 6300., 50);
    // 1 s easy, 3 s of pulling, then off the pedal.
    for second in 0..4 {
        assert_eq!(bursts(&sport, second), 0, "pops while pulling: {second}");
    }
    let (first, second, third) = (bursts(&sport, 4), bursts(&sport, 5), bursts(&sport, 6));
    assert!(
        first >= 5 && first > second && second >= third,
        "{first} {second} {third}"
    );
    let peak = |samples: &[f32]| samples.iter().fold(0_f32, |peak, x| peak.max(x.abs()));
    // Heard, but no louder than the engine while it pulls.
    assert!((0.05..0.3).contains(&peak(&sport)), "{}", peak(&sport));
    // It is over 1.45 s after the foot lifted, but for the pop that sounds then.
    assert_eq!(peak(&sport[56 * RATE as usize / 10..]), 0.);
    assert!(peak(&pops(2, 1., 6300., 100)) > 1.5 * peak(&sport));
    let normal = pops(1, 1., 6300., 50);
    assert!(peak(&normal) < 0.8 * peak(&sport) && peak(&normal) > 0.);
    for (range, pedal, rpm, why) in [
        (0, 1., 6300., "eco"),
        (2, 0.3, 5000., "a light foot"),
        (2, 1., 2300., "low revs"),
    ] {
        assert_eq!(peak(&pops(range, pedal, rpm, 50)), 0., "{why}");
    }
}

#[test]
fn the_pedal_down_again_takes_the_pops_that_were_left() {
    let whole = pops_of(2, 1., 6300., 50, 30, false);
    let short = pops_of(2, 1., 6300., 50, 4, false);
    let from = |tenths: usize| tenths * RATE as usize / 10;
    // The same up to then, and a pop that has begun rings out within 0.13 s.
    assert!(whole[..from(44)] == short[..from(44)]);
    assert!(bursts(&whole, 5) > 0 && bursts(&whole[from(5)..], 4) > 0);
    assert!(short[from(44) + from(3)..].iter().all(|x| x.abs() < 1e-4));
}

/// Revving in P or N pulls nothing, so nothing is left to go off.
#[test]
fn no_pops_in_park() {
    let sound = pops_of(2, 1., 6300., 50, 30, true);
    assert!(sound.iter().all(|x| *x == 0.));
}

/// The turbo four has its own sounds for a shift, on top of its tone.
#[test]
fn a_shift_is_heard_right_at_the_jolt() {
    let added = |range, [from, to]: [u8; 2], load| -> Vec<f32> {
        let at = |gear| Drive {
            rpm: 5000.,
            load,
            gear,
            range,
            free: false,
        };
        let sound = |mut engine: Engine| {
            run(&mut engine, at(from), 1.5, false);
            run(&mut engine, at(to), 0.6, false)
        };
        let mut plain = Engine::new(1);
        plain.effects = None;
        let (with, without) = (sound(Engine::new(1)), sound(plain));
        with.iter().zip(&without).map(|(a, b)| a - b).collect()
    };
    let part =
        |sound: &[f32], a: f32, b: f32| loudness(&sound[(a * 48e3) as usize..(b * 48e3) as usize]);
    // Up with the pedal down: from the cut on, 0.2 s after the paddle, more so in sport.
    let [eco, sport] = [0, 2].map(|range| added(range, [2, 3], 0.9));
    for (sound, times) in [(&eco, 2.), (&sport, 4.)] {
        // Before it there is only the other turbine.
        assert!(part(sound, 0.2, 0.3) > times * part(sound, 0., 0.19));
    }
    assert!(part(&sport, 0.2, 0.3) > 2. * part(&eco, 0.2, 0.3));
    // Down with the foot off: the blip begins 0.14 s after the paddle.
    let down = added(2, [3, 2], 0.);
    assert!(part(&down, 0., 0.13) == 0. && part(&down, 0.42, 0.6) < 1e-3);
    assert!(part(&down, 0.15, 0.3) > 0.04);
    // The others have none.
    for preset in &PRESETS[1..] {
        assert!(Engine::new(preset.id).effects.is_none());
    }
}

/// What the turbine has built up goes with a hiss when the foot lifts at once, and hardly
/// heard when it lifts slowly.
#[test]
fn a_foot_that_lifts_at_once_blows_the_pressure_off() {
    let hiss = |seconds: f32| {
        // Only the effects, without an engine and without pops.
        let mut effects = Effects::new();
        let mut run = |gas: &dyn Fn(f32) -> f32, seconds: f32| -> Vec<f32> {
            let samples = (seconds * RATE as f32) as usize;
            let play = |i| {
                let now = Now {
                    gas: gas(i as f32 / RATE as f32),
                    rpm: 4500.,
                    speed: 0.63,
                    sport: 0.,
                    pops: 0.,
                    free: false,
                };
                effects.over(0., &now)
            };
            (0..samples).map(play).collect()
        };
        let pull = run(&|_| 1., 2.);
        let lift = run(&|t| (1. - t / seconds).max(0.), seconds + 0.1);
        let last = |sound: &[f32]| loudness(&sound[sound.len() - 4800..]);
        (last(&pull), last(&lift))
    };
    let ((pull, at_once), (_, slowly)) = (hiss(0.01), hiss(1.5));
    assert!(at_once > 1.5 * pull, "{at_once} {pull}");
    assert!(at_once > 4. * slowly, "{at_once} {slowly}");
}

#[test]
fn the_tone_is_read_from_three_percentages() {
    let read = |pops, low, rough| Some(Tone { pops, low, rough });
    assert_eq!(Tone::parse("50,50,50"), Some(Tone::default()));
    assert_eq!(Tone::parse(" 0, 100,7"), read(0, 100, 7));
    for bad in ["", "50", "50,50", "50,50,101", "-1,0,0", "1,2,3,4", "a,b,c"] {
        assert_eq!(Tone::parse(bad), None, "{bad}");
    }
}

/// The ignition cut of an upshift is heard where the car jolts.
#[test]
fn an_upshift_cuts_the_engine_for_a_moment() {
    let mut engine = Engine::new(1);
    let drive = Drive {
        rpm: 5000.,
        load: 0.9,
        gear: 2,
        range: 2,
        free: false,
    };
    run(&mut engine, drive, 1.5, false);
    let out = run(&mut engine, Drive { gear: 3, ..drive }, 0.6, false);
    let at = |a: f32, b: f32| loudness(&out[(a * 48e3) as usize..(b * 48e3) as usize]);
    let (before, cut, after) = (at(0.05, 0.18), at(0.25, 0.28), at(0.4, 0.55));
    assert!(
        cut < 0.6 * before && after > 0.8 * before,
        "{before} {cut} {after}"
    );
}

#[test]
fn the_test_run_ends_by_itself() {
    for preset in PRESETS {
        let (mut demo, mut block, mut blocks) = (Demo::new(preset.id), [0.; 480], 0);
        while demo.render(&mut block, true) {
            blocks += 1;
            assert!(blocks < 1300, "no end");
        }
        assert!((1000..1200).contains(&blocks), "{blocks}");
        assert!(!demo.render(&mut block, true) && block == [0.; 480]);
    }
}
