//! Against carrot-wip's own Python on the same made-up drives
//! (`tools/golden.py`; the two `drive` functions must stay the same).
use openpilot_parallax::{
    context::{Context, Motion},
    math::Weights,
    noo::{Corrections, Readout, Route},
    side::Sampler,
    Action,
};
use serde_json::Value;

fn golden() -> Value {
    let path = std::env::var("PARALLAX_GOLDEN")
        .unwrap_or_else(|_| concat!(env!("CARGO_MANIFEST_DIR"), "/tests/golden.json").to_owned());
    serde_json::from_slice(&std::fs::read(path).unwrap()).unwrap()
}
fn numbers(value: &Value) -> Vec<f64> {
    value
        .as_array()
        .unwrap()
        .iter()
        .map(|x| x.as_f64().unwrap())
        .collect()
}
fn worst<'a>(ours: impl IntoIterator<Item = f64>, theirs: &[f64]) -> f64 {
    ours.into_iter()
        .zip(theirs)
        .map(|(a, b)| (a - b).abs())
        .fold(0., f64::max)
}

#[test]
fn forecasts_match_the_original_over_a_drive() {
    let golden = golden();
    let wanted = golden["parallax"].as_array().unwrap();
    let last = wanted.last().unwrap()["frame"].as_u64().unwrap();
    let mut context = Context::new().unwrap();
    let mut answers = wanted.iter();
    let mut next = answers.next();
    let mut errors = [0f64; 5];
    let (mut seconds, mut frames) = (0., 0);
    for f in 0..=last {
        if f == 250 {
            continue; // one skipped camera frame
        }
        let t = f as f64;
        let speed = if f % 1000 < 600 {
            (9. + 9. * (t / 60.).sin()).max(0.)
        } else {
            0.
        };
        let motion = Motion {
            speed,
            curvature: 0.02 * (t / 45.).sin(),
            left_blinker: f / 40 % 5 == 1,
            right_blinker: f / 55 % 4 == 2,
            left_blindspot: f / 70 % 3 == 1,
            right_blindspot: f / 90 % 3 == 2,
            right_hand_drive: f >= 480,
        };
        let grid: Vec<f32> = (0..16384)
            .map(|i| f64::from(i))
            .map(|i| {
                (1.5 * (0.37 * i + 0.05 * t).sin() * (0.0013 * i * (1 + f % 7) as f64).cos()) as f32
            })
            .collect();
        let mut vision = vec![0f32; 3584];
        for (i, x) in vision[..3072].iter_mut().enumerate() {
            *x = (0.21 * i as f64 + 0.09 * t).sin() as f32;
        }
        let strips = (0..12800u64)
            .map(|i| ((i * 7 + i / 80 * 5 + f * 13 + (i * i / 97) % 31) % 256) as u8)
            .collect();
        let started = std::time::Instant::now();
        if !(400..440).contains(&f) {
            context.add_strips(f, strips);
        }
        let forecast = context.begin(f, f * 50_000_000, motion, true).unwrap();
        assert_eq!(forecast.is_some(), f >= 30, "{f}");
        if let Some(want) = next.filter(|want| want["frame"].as_u64() == Some(f)) {
            let forecast = forecast.unwrap();
            assert_eq!(
                forecast.source_frame,
                want["source"].as_u64().unwrap(),
                "{f}"
            );
            let action = Action::new(&forecast.output.values, speed);
            assert_eq!(action.should_stop, want["stop"].as_bool().unwrap());
            for (error, one) in errors.iter_mut().zip([
                worst(
                    forecast.output.values.map(f64::from),
                    &numbers(&want["values"]),
                ),
                (f64::from(action.acceleration) - want["acceleration"].as_f64().unwrap()).abs(),
                (f64::from(action.curvature) - want["curvature"].as_f64().unwrap()).abs(),
                worst(
                    forecast
                        .output
                        .plan(speed as f32)
                        .into_iter()
                        .flatten()
                        .map(f64::from),
                    &numbers(&want["plan"]),
                ),
                worst(
                    forecast
                        .output
                        .blinkers
                        .into_iter()
                        .flatten()
                        .map(f64::from),
                    &numbers(&want["blinkers"]),
                ),
            ]) {
                *error = error.max(one);
            }
            next = answers.next();
        }
        if f == 300 {
            context.finish_missing();
        } else {
            context.finish(&grid, &vision).unwrap();
        }
        (seconds, frames) = (seconds + started.elapsed().as_secs_f64(), frames + 1);
    }
    assert!(next.is_none());
    println!(
        "largest differences (values, m/s2, 1/m, path m, blinker): {errors:?}; {:.2} ms a frame",
        seconds * 1000. / f64::from(frames)
    );
    for (error, limit) in errors.into_iter().zip([2e-3, 5e-4, 5e-6, 5e-3, 5e-4]) {
        assert!(error < limit, "{errors:?}");
    }
}

#[test]
fn side_strips_match_the_original() {
    let golden = &golden()["strips"];
    let (width, height, stride) = (1344usize, 760usize, 1408usize);
    let mut luma = vec![0u8; stride * height];
    for y in 0..height {
        for x in 0..width {
            luma[y * stride + x] = ((x * 3 + y * 5 + (x * y) / 211) % 256) as u8;
        }
    }
    let mut sampler = Sampler::new(425.25, [672., 380.]);
    assert!(sampler.extract(&luma, stride, width, height).is_none());
    sampler.calibrate([0.01, 0.03, -0.02]);
    let out = sampler.extract(&luma, stride, width, height).unwrap();
    let step = golden["every"].as_u64().unwrap() as usize;
    let ours: Vec<f64> = out.iter().step_by(step).map(|x| f64::from(*x)).collect();
    assert!(worst(ours, &numbers(&golden["pixels"])) <= 1.);
    let total: i64 = out.iter().map(|x| i64::from(*x)).sum();
    assert!((total - golden["total"].as_i64().unwrap()).abs() < 20);
}

type NooFrame = (
    Vec<f32>,
    Vec<f32>,
    f32,
    f32,
    Vec<f32>,
    f64,
    f64,
    Option<f64>,
);
fn noo_drive(f: u64) -> NooFrame {
    let (right, g) = (f < 260, (f % 260) as f64);
    let v = 11. - 6. * (std::f64::consts::PI * g.min(200.) / 200.).sin();
    let k = if right { 0.06 } else { -0.05 } * (-((g - 110.) / 35.).powi(2)).exp();
    let mut row = vec![0f32; 2066];
    for i in 0..33 {
        let t = 10. * (i as f64 / 32.).powi(2);
        let point = &mut row[917 + 15 * i..];
        point[0] = (v * t) as f32;
        point[1] = (0.5 * k * v * v * t * t * 0.6) as f32;
        point[3] = v as f32;
        point[11] = (k * v * t * 0.6) as f32;
    }
    for i in [608, 610, 612] {
        row[i] = (1.5 + 0.3 * (g / 50.).sin()) as f32;
    }
    (row[616], row[604]) = (2.4, 2.2);
    for i in [66, 74, 536, 544] {
        row[i] = (-1.7 + 0.2 * (g / 30.).sin() - if g < 130. { 0.6 } else { 0. }) as f32;
    }
    (row[132], row[82], row[148]) = (1.9, -1.4, 2.);
    (row[531], row[533], row[1563]) = (1., 1., (-1.7 + 0.3 * (g / 20.).sin()) as f32);
    let mut turn = row[917..1412].to_vec();
    for point in turn.chunks_exact_mut(15) {
        point[1] *= 1.3;
        point[11] *= 1.2;
        point[3] += 0.3;
    }
    row[2062] = (k * v * v * 0.8 + 0.05) as f32;
    let action = (k * v * v * 0.9 + 0.06) as f32;
    let mut navigation = vec![0f32; 47];
    let distance = (90. - g * 0.9) / 100.;
    if (0. ..=1.).contains(&distance) {
        navigation[if right { 10 } else { 15 }] = 1.;
        navigation[46] = distance as f32;
    }
    let parallax = (f % 260 > 60).then_some(0.9 * k + 0.001);
    let candidate = row[2062] * 0.7;
    (row, turn, action, candidate, navigation, v, k, parallax)
}

#[test]
fn turn_corrections_and_steering_match_the_original() {
    let golden = golden();
    let mut answers = golden["noo"].as_array().unwrap().iter();
    let mut corrections = Corrections::load(&Weights::embedded().unwrap()).unwrap();
    let (mut alone, mut both) = (Readout::default(), Readout::default());
    let mut errors = [0f64; 5];
    for f in 0..520 {
        let (mut row, turn, action, candidate, navigation, v, k, parallax) = noo_drive(f);
        let map = navigation[..46].iter().any(|x| *x != 0.);
        let route = Route::read(&navigation, 7, true);
        assert_eq!(route.active().is_some(), map);
        corrections
            .apply(&mut row, &turn, action, candidate, v, &route)
            .unwrap();
        let ours = [None, parallax]
            .into_iter()
            .zip([&mut alone, &mut both])
            .map(|(parallax, readout)| {
                readout.select(f, f * 50_000_000, v, k, &row, parallax, route.active())
            });
        let ours: Vec<Option<f64>> = ours.collect();
        if f % 13 != 0 {
            continue;
        }
        let want = answers.next().unwrap();
        let column = |c: usize| {
            (0..9)
                .map(|i| f64::from(row[917 + 60 * i + c]))
                .collect::<Vec<_>>()
        };
        for (ours, name) in ours.into_iter().zip(["alone", "both"]) {
            assert_eq!(ours.is_some(), want[name].is_number(), "{f} {name}");
            errors[4] =
                errors[4].max(ours.map_or(0., |x| (x - want[name].as_f64().unwrap()).abs()));
        }
        for (error, one) in errors.iter_mut().zip([
            (f64::from(row[2062]) - want["action"].as_f64().unwrap()).abs(),
            worst(column(1), &numbers(&want["y"])),
            worst(column(11), &numbers(&want["heading"])),
            worst(column(14), &numbers(&want["rate"])),
        ]) {
            *error = error.max(one);
        }
    }
    println!("largest differences (action, path m, heading, rate, steering 1/m): {errors:?}");
    assert!(
        errors
            .iter()
            .zip([1e-5, 2e-4, 2e-5, 5e-5, 1e-6])
            .all(|(e, limit)| *e < limit),
        "{errors:?}"
    );
}
