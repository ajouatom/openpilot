use crate::{Demo, Drive, Engine, PRESETS, RATE};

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
                let out = run(&mut engine, Drive { rpm, load, gear }, 0.7, small);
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

/// The ignition cut of an upshift is heard where the car jolts, then the bang.
#[test]
fn an_upshift_cuts_then_bangs() {
    // Not the turbo four: its vent hisses through the cut.
    let mut engine = Engine::new(2);
    let drive = Drive {
        rpm: 5000.,
        load: 0.9,
        gear: 2,
    };
    run(&mut engine, drive, 1.5, false);
    let out = run(&mut engine, Drive { gear: 3, ..drive }, 0.5, false);
    let at = |a: f32, b: f32| loudness(&out[(a * 48e3) as usize..(b * 48e3) as usize]);
    let (before, cut, bang) = (at(0.05, 0.18), at(0.25, 0.285), at(0.292, 0.32));
    assert!(
        cut < 0.7 * before && bang > 1.5 * cut,
        "{before} {cut} {bang}"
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
