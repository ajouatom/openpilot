//! Runs the comma's half of Springbock NOO v8 and Parallax on recorded
//! frames, for reading what they answer:
//! noo_v8_replay SPEC.json ROWS.f32 STRIPS.u8 META.f64 OUT.json
//! ROWS: the phone model's outputs. STRIPS: 12800 bytes a frame. META: per
//! frame [id, eof ns, speed, curvature, left and right blinker, left and
//! right blind spot, route id, map shown, navigation x 47].
use openpilot_jetlink::{
    adapter::Adapter,
    model_spec::ModelSpec,
    noo_v8::{NooV8, Turn},
    now_ns, Deadline,
};
use openpilot_parallax::{
    context::{Context, Motion, HIDDEN},
    noo::{Readout, Route},
    side::STRIPS,
    Action,
};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().collect();
    let spec = ModelSpec::parse(&std::fs::read(&args[1])?)?;
    let width = spec.output_count()?;
    let floats = |path: &str, size: usize| -> std::io::Result<Vec<f64>> {
        Ok(std::fs::read(path)?
            .chunks_exact(size)
            .map(|b| match size {
                4 => f64::from(f32::from_le_bytes(b.try_into().unwrap())),
                _ => f64::from_le_bytes(b.try_into().unwrap()),
            })
            .collect())
    };
    let rows: Vec<f32> = floats(&args[2], 4)?.into_iter().map(|x| x as f32).collect();
    let strips = std::fs::read(&args[3])?;
    let meta = floats(&args[4], 8)?;
    let mut noo = NooV8::for_spec(&spec)?.ok_or("not a NOO v8 model")?;
    let mut adapter = Adapter::for_spec(&spec)?;
    let vision = spec.range("parallax_vision")?;
    let mut context = Context::new()?;
    let (mut alone, mut both) = (Readout::default(), Readout::default());
    let mut out = Vec::new();
    let mut spent = [0f64; 2];
    for ((row, strips), m) in rows
        .chunks_exact(width)
        .zip(strips.chunks_exact(STRIPS))
        .zip(meta.chunks_exact(57))
    {
        let (frame, eof) = (m[0] as u64, m[1] as u64);
        let on = |i: usize| m[i] != 0.;
        let navigation: Vec<f32> = m[10..57].iter().map(|x| *x as f32).collect();
        let route = Route::read(&navigation, m[8] as u64, on(9));
        let motion = Motion {
            speed: m[2],
            curvature: m[3],
            left_blinker: on(4),
            right_blinker: on(5),
            left_blindspot: on(6),
            right_blindspot: on(7),
            right_hand_drive: false,
        };
        let started = std::time::Instant::now();
        context.add_strips(frame, strips.to_vec());
        let forecast = context.begin(frame, eof, motion, true)?;
        spent[0] += started.elapsed().as_secs_f64();
        let mut values = row.to_vec();
        let turn = Turn { speed: m[2], route };
        let (stock, wide) = noo.apply(&mut values, &turn)?;
        let parsed = adapter.parse(&values, Deadline(now_ns() + 1_000_000_000))?;
        let own = forecast
            .as_ref()
            .map(|f| (Action::new(&f.output.values, m[2]), f));
        let select = |readout: &mut Readout, own| {
            readout.select(frame, eof, m[2], m[3], &values, own, route.active())
        };
        let base = select(&mut alone, None);
        let steering = select(&mut both, own.map(|(a, _)| f64::from(a.curvature)));
        out.push(serde_json::json!({
            "frame": frame, "noo": base, "both": steering, "wide": wide,
            "stock_action": stock, "action": parsed.direct_action,
            "stock_y": (0..33).map(|i| row[917 + 15 * i + 1]).collect::<Vec<_>>(),
            "y": parsed.plan.map(|p| p[1]).to_vec(), "x": parsed.plan.map(|p| p[0]).to_vec(),
            "active": route.active().is_some(),
            "parallax": own.map(|(a, f)| serde_json::json!({
                "a": a.acceleration, "k": a.curvature, "stop": a.should_stop,
                "raw": f.output.values, "plan": f.output.plan(m[2] as f32),
                "blinkers": f.output.blinkers,
            })),
        }));
        let started = std::time::Instant::now();
        context.finish(&values[HIDDEN], &values[vision[0]..vision[1]])?;
        spent[1] += started.elapsed().as_secs_f64();
    }
    let frames = out.len() as f64;
    println!(
        "{} frames; Parallax before the answer {:.2} ms, after it {:.2} ms a frame",
        out.len(),
        spent[0] * 1e3 / frames,
        spent[1] * 1e3 / frames
    );
    std::fs::write(&args[5], serde_json::to_vec(&out)?)?;
    Ok(())
}
