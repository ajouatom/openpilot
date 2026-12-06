//! One desire-helper step per stdin line, for the closed-loop lane simulator.
//!
//! stdin: `{"t": seconds, "input": Input}` per model frame (see desire_replay
//! REPLAY_DUMP), the simulator having moved the lane lines and road edges to
//! where its simulated car is. A recorded " canceled" on the ATC type is
//! dropped and carrot-man's fork cancel (`serv/fork_cancel.rs`) decides
//! instead, from the input's steering press. stdout: one JSON line per step
//! with the helper's lane-change state, direction, desire and ATC type.
//!
//! STEP_KEEP_CANCEL=1 keeps the recorded " canceled" (carrot's old latch) for
//! a baseline run.
//!
//! usage: desire_step CONFIG_JSON
use openpilot_desire::{
    helper::DesireHelper,
    types::{Config, Input, State},
};
use std::{
    env, fs,
    io::{BufRead, Write},
};

#[allow(dead_code)]
#[path = "../../carrot-man/src/serv/fork_cancel.rs"]
mod fork_cancel;

#[derive(serde::Deserialize)]
struct Step {
    t: f64,
    input: Input,
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let path = env::args().nth(1).ok_or("usage: desire_step CONFIG_JSON")?;
    let config: Config = serde_json::from_str(&fs::read_to_string(path)?)?;
    let mut helper = DesireHelper::new(true, None);
    let mut cancel = fork_cancel::ForkCancel::default();
    let keep = env::var("STEP_KEEP_CANCEL").is_ok_and(|v| v == "1");
    let mut out = std::io::BufWriter::new(std::io::stdout().lock());
    for line in std::io::stdin().lock().lines() {
        let line = line?;
        if line.is_empty() {
            continue;
        }
        let Step { t, mut input } = serde_json::from_str(&line)?;
        let kind = input
            .navigation
            .atc_type
            .trim_end_matches(" canceled")
            .to_string();
        let armed = input.navigation.x_dist_to_turn >= 0.0
            && matches!(kind.as_str(), "fork left" | "fork right");
        let paused = cancel.update(
            t,
            armed,
            kind == "fork left",
            input.car.steering_pressed,
            input.car.steering_torque,
        );
        if !keep {
            input.navigation.atc_type = if paused {
                format!("{kind} canceled")
            } else {
                kind
            };
        }
        let cfg = config.clone();
        let ok = helper.update(&input, move || cfg.clone(), |_| None).is_ok();
        let state = match helper.lane_change_state {
            State::Off => 0,
            State::PreLaneChange => 1,
            State::Starting => 2,
            State::Finishing => 3,
        };
        writeln!(
            out,
            "{{\"ok\":{},\"lcs\":{},\"dir\":{},\"desire\":{},\"atc\":{:?},\"aa\":{}}}",
            ok,
            state,
            helper.lane_change_direction,
            helper.desire,
            input.navigation.atc_type,
            helper.atc_active
        )?;
        out.flush()?;
    }
    Ok(())
}
