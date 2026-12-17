//! Offline replay of the desire helper on a recorded drive.
//!
//! Reads decompressed rlogs (`zstd -d`), keeps the latest carState,
//! carControl, carrotMan, carrotNavi and radarState, and on every modelV2
//! builds the desire input exactly as drivingd does (`wire::desire_input`) and
//! steps `DesireHelper`. Prints one JSON line per model frame with the
//! recorded and the replayed lane-change state, so a desire change can be
//! checked against the drive before it reaches a car.
//!
//! usage: cargo run --release -p openpilot-driving-modeld --example desire_replay -- CONFIG_JSON RLOG... > out.jsonl
//! CONFIG_JSON is the desire `Config` (need_torque, bsd, atc_without_bsd,
//! line_check, delay_tenths, latched_turn, lever_wait).
//! REPLAY_MERGE=START:END:L|R[,...] (log mono seconds) asks "merge left/right"
//! in those windows where the recorded kind asks nothing (carrot-man merge.rs),
//! to check an on-ramp merge against a recorded one.
//! REPLAY_FORK_CANCEL=1 drops the recorded " canceled" from atcType and
//! applies carrot-man's current fork cancel (`serv/fork_cancel.rs`) instead.
//! REPLAY_DUMP=PATH also writes each frame's desire input as one JSON line
//! (`{"t": seconds, "input": Input}`, recorded comma lamp already dropped)
//! for the closed-loop lane simulator (`examples/desire_step.rs`).
use capnp::message::ReaderOptions;
use openpilot_cereal::log_capnp::event;
use openpilot_desire::{
    helper::DesireHelper,
    types::{Config, Indicator, State},
};
use openpilot_driving_modeld::{bus::NavLane, wire};
use std::{env, fs, io::Write};

#[allow(dead_code)]
#[path = "../../carrot-man/src/serv/fork_cancel.rs"]
mod fork_cancel;

type Owned = capnp::message::Reader<capnp::serialize::OwnedSegments>;

fn options() -> ReaderOptions {
    let mut options = ReaderOptions::new();
    options.traversal_limit_in_words(Some(1 << 30));
    options
}

fn state_code(state: State) -> u8 {
    match state {
        State::Off => 0,
        State::PreLaneChange => 1,
        State::Starting => 2,
        State::Finishing => 3,
    }
}

fn nav_lane(message: &Owned) -> Option<NavLane> {
    let event = message.get_root::<event::Reader>().ok()?;
    let event::CarrotNavi(value) = event.which().ok()? else {
        return None;
    };
    let lane = value.ok()?.get_lane_current().ok()?;
    if !lane.get_meta().ok()?.get_present() || !lane.get_visible() {
        return None;
    }
    let available = lane.get_available().ok()?;
    Some(NavLane {
        count: lane.get_count().into(),
        current: lane.get_current_lane().into(),
        on_route: (0..available.len())
            .filter(|&i| available.get(i) != 0)
            .map(|i| i64::from(i) + 1)
            .collect(),
        distance: f64::from(lane.get_distance_m()),
    })
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = env::args().collect();
    if args.len() < 3 {
        return Err("usage: desire_replay CONFIG_JSON RLOG...".into());
    }
    let config: Config = serde_json::from_str(&fs::read_to_string(&args[1])?)?;
    let mut helper = DesireHelper::new(true, None);
    let mut out = std::io::BufWriter::new(std::io::stdout().lock());
    let (mut car, mut control, mut man, mut navi, mut radar) = (
        None::<Owned>,
        None::<Owned>,
        None::<Owned>,
        None::<Owned>,
        None::<Owned>,
    );
    let mut own_until = [0u64; 2];
    let refork = env::var("REPLAY_FORK_CANCEL").is_ok_and(|v| v == "1");
    let merges: Vec<(f64, f64, bool)> = env::var("REPLAY_MERGE")
        .unwrap_or_default()
        .split(',')
        .filter_map(|w| {
            let mut it = w.split(':');
            let start = it.next()?.parse::<f64>().ok()?;
            let end = it.next()?.parse::<f64>().ok()?;
            Some((start, end, it.next()? == "L"))
        })
        .collect();
    let mut dump = match env::var("REPLAY_DUMP") {
        Ok(path) => Some(std::io::BufWriter::new(fs::File::create(path)?)),
        Err(_) => None,
    };
    let mut cancel = fork_cancel::ForkCancel::default();
    for path in &args[2..] {
        let bytes = fs::read(path)?;
        let mut rest: &[u8] = &bytes;
        while !rest.is_empty() {
            let before = rest.len();
            let Ok(message) = capnp::serialize::read_message_from_flat_slice(&mut rest, options())
            else {
                break;
            };
            let span = &bytes[bytes.len() - before..bytes.len() - rest.len()];
            let Ok(event) = message.get_root::<event::Reader>() else {
                continue;
            };
            let Ok(which) = event.which() else {
                continue;
            };
            let own = || capnp::serialize::read_message(&mut &span[..], options()).ok();
            match which {
                event::CarState(_) => car = own(),
                event::CarControl(_) => control = own(),
                event::CarrotMan(_) => man = own(),
                event::CarrotNavi(_) => navi = own(),
                event::RadarState(_) => radar = own(),
                event::ModelV2(model) => {
                    let (Some(c), Some(cc), Some(m), Some(r)) = (&car, &control, &man, &radar)
                    else {
                        continue;
                    };
                    let (
                        event::CarState(cs),
                        event::CarControl(ctl),
                        event::CarrotMan(nav),
                        event::RadarState(rs),
                    ) = (
                        c.get_root::<event::Reader>()?.which()?,
                        cc.get_root::<event::Reader>()?.which()?,
                        m.get_root::<event::Reader>()?.which()?,
                        r.get_root::<event::Reader>()?.which()?,
                    )
                    else {
                        continue;
                    };
                    let model = model?;
                    let recorded = model.get_meta()?;
                    let (rec_state, rec_dir) = (
                        recorded.get_lane_change_state().map_or(9, |s| s as u8),
                        recorded.get_lane_change_direction().map_or(9, |d| d as u8),
                    );
                    let ctl = ctl?;
                    let lane = navi.as_ref().and_then(nav_lane);
                    let mut input = match wire::desire_input(
                        cs?,
                        model,
                        nav?,
                        lane.as_ref(),
                        rs?,
                        ctl.get_lat_active(),
                        Indicator::default(),
                        [openpilot_desire::types::RemoteLaneBlock::None; 2],
                    ) {
                        Ok(input) => input,
                        Err(_) => continue,
                    };
                    // The recorded lamp the recorded comma lit is not the
                    // driver's lever: drop it, or the old code's blinker feeds
                    // the replayed helper back as a driver request.
                    // (held 1 s: the lamp goes dark a moment after the command)
                    let now = event.get_log_mono_time();
                    if ctl.get_left_blinker() {
                        own_until[0] = now + 1_000_000_000;
                    }
                    if ctl.get_right_blinker() {
                        own_until[1] = now + 1_000_000_000;
                    }
                    let (own_left, own_right) = (now <= own_until[0], now <= own_until[1]);
                    let driver_lamp = (input.car.left_blinker && !own_left)
                        || (input.car.right_blinker && !own_right);
                    input.car.left_blinker &= !own_left;
                    input.car.right_blinker &= !own_right;
                    if let Some(dump) = dump.as_mut() {
                        writeln!(
                            dump,
                            "{{\"t\":{},\"input\":{}}}",
                            now as f64 * 1e-9,
                            serde_json::to_string(&input)?
                        )?;
                    }
                    let (pressed, torque) = (input.car.steering_pressed, input.car.steering_torque);
                    if refork {
                        let kind = input
                            .navigation
                            .atc_type
                            .trim_end_matches(" canceled")
                            .to_string();
                        let armed = input.navigation.x_dist_to_turn >= 0.0
                            && matches!(kind.as_str(), "fork left" | "fork right");
                        let paused = cancel.update(
                            now as f64 * 1e-9,
                            armed,
                            kind == "fork left",
                            pressed,
                            torque,
                        );
                        input.navigation.atc_type = if paused {
                            format!("{kind} canceled")
                        } else {
                            kind
                        };
                    }
                    let t = now as f64 * 1e-9;
                    if let Some(&(_, _, left)) = merges.iter().find(|(a, b, _)| *a <= t && t <= *b)
                    {
                        let kind = input.navigation.atc_type.as_str();
                        if matches!(kind, "none" | "straight" | "") || kind.ends_with(" prepare") {
                            input.navigation.atc_type =
                                if left { "merge left" } else { "merge right" }.into();
                        }
                    }
                    let cfg = config.clone();
                    if helper
                        .update(&input, move || cfg.clone(), |_| None)
                        .is_err()
                    {
                        continue;
                    }
                    writeln!(
                        out,
                        "{{\"t\":{},\"v\":{:.2},\"atc\":{:?},\"td\":{},\"rec_lcs\":{},\"rec_dir\":{},\"lcs\":{},\"dir\":{},\"desire\":{},\"avl\":{},\"avr\":{},\"dl\":{:.2},\"dr\":{:.2},\"rla\":{},\"rea\":{},\"rex\":{},\"aa\":{},\"lla\":{},\"lea\":{},\"lex\":{},\"drv\":{},\"pr\":{},\"tq\":{:.2}}}",
                        event.get_log_mono_time(),
                        input.car.v_ego,
                        input.navigation.atc_type,
                        input.navigation.x_dist_to_turn,
                        rec_state,
                        rec_dir,
                        state_code(helper.lane_change_state),
                        helper.lane_change_direction,
                        helper.desire,
                        u8::from(helper.lane_change_available_left),
                        u8::from(helper.lane_change_available_right),
                        helper.left.dist_to_edge,
                        helper.right.dist_to_edge,
                        u8::from(helper.right.lane_available),
                        u8::from(helper.right.edge_available),
                        helper.right.lane_exist_count.counter,
                        helper.atc_active,
                        u8::from(helper.left.lane_available),
                        u8::from(helper.left.edge_available),
                        helper.left.lane_exist_count.counter,
                        u8::from(driver_lamp),
                        u8::from(pressed),
                        torque,
                    )?;
                }
                _ => {}
            }
        }
    }
    Ok(())
}
