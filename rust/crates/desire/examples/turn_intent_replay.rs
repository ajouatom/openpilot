//! Replays the turn-intent detector (`openpilot_desire::turn_intent`) over the
//! CSVs of 06_dev/turn_intent_replay_20261218. No data lives in the repository.
//!
//! usage: cargo run -p openpilot-desire --example turn_intent_replay -- DIR [--trace] [--latched-turn KPH]
//! Reads every DIR/stream*.csv (one row per published modelV2, see ingest.py),
//! prints each candidate and each latch's statuses, then compares them with the
//! `timed` rows of DIR/events.csv and with DIR/decision_trace.csv when present.
//! For each candidate it also prints what the next update would do with it
//! (LeverTurnIntent on), from the stream's next row, and the inputs the stream
//! does not record. --latched-turn gives BlinkerLatchedTurn in km/h.
//! --trace also prints every latched frame in decision_trace.csv's columns.
use openpilot_desire::{
    helper::Gates,
    lever::{lever_maneuver, LeverChoice},
    turn_intent::{
        Car, Control, Frame, Lever, Step, Take, TurnIntent, CAR_MAX_AGE_S, GAP_S, LEVER_MAX_AGE_S,
    },
    types::State,
};
use std::{collections::HashMap, env, error::Error, fs, path::Path};

struct Table {
    columns: HashMap<String, usize>,
    rows: Vec<Vec<String>>,
}

impl Table {
    fn read(path: &Path) -> Result<Self, Box<dyn Error>> {
        let text = fs::read_to_string(path)?;
        let mut lines = text.lines();
        let header = lines.next().ok_or("empty csv")?;
        Ok(Self {
            columns: header
                .trim_start_matches('\u{feff}')
                .split(',')
                .enumerate()
                .map(|(i, name)| (name.to_owned(), i))
                .collect(),
            rows: lines
                .map(|line| line.split(',').map(str::to_owned).collect())
                .collect(),
        })
    }

    fn text<'a>(&self, row: &'a [String], name: &str) -> &'a str {
        self.columns
            .get(name)
            .and_then(|&i| row.get(i))
            .map_or("", String::as_str)
    }

    /// Empty or missing is NaN, never 0.
    fn num(&self, row: &[String], name: &str) -> f64 {
        self.text(row, name).parse().unwrap_or(f64::NAN)
    }
}

/// One stream row as drivingd would hand it over (ingest.py's columns).
fn frame(table: &Table, row: &[String]) -> Frame {
    let text = |name| table.text(row, name);
    let num = |name| table.num(row, name);
    Frame {
        t: num("t"),
        model_valid: text("valid") == "True",
        native: text("src") == "native",
        phase: match text("phase") {
            "off" => State::Off,
            "laneChangeStarting" => State::Starting,
            "laneChangeFinishing" => State::Finishing,
            _ => State::PreLaneChange,
        },
        // A missing desire must not read as "no desire" (0).
        desire: {
            let desire = num("desire");
            if desire.is_finite() {
                desire as u8
            } else {
                u8::MAX
            }
        },
        lines: [num("y1"), num("y2")],
        edges: [num("edgeL"), num("edgeR")],
        outer_probs: [num("p0"), num("p3")],
        turn_probs: [num("prL"), num("prR")],
        heading: num("yaw25"),
        car: (num("csAge") <= CAR_MAX_AGE_S).then(|| Car {
            can_valid: text("canValid") == "True",
            drive: text("gearShifter") == "drive",
            trailer: text("trailerConnected") == "True",
            v_ego: num("vEgo"),
            steering_angle_deg: num("steeringAngleDeg"),
            blinker_lever: num("blinkerLever") as u8,
        }),
        control: (num("ccAge") <= CAR_MAX_AGE_S).then(|| Control {
            valid: num("ccValid") == 1.,
            lat_active: num("active") == 1.,
        }),
        lever: (num("canAge") <= LEVER_MAX_AGE_S).then(|| Lever {
            direction: num("direction") as u8,
            position: num("stalk") as u8,
        }),
    }
}

fn side(step: &Step) -> &'static str {
    if step.direction == 2 {
        "R"
    } else {
        "L"
    }
}

fn phase(state: State) -> &'static str {
    match state {
        State::Off => "off",
        State::PreLaneChange => "preLaneChange",
        State::Starting => "laneChangeStarting",
        State::Finishing => "laneChangeFinishing",
    }
}

/// decision_trace.csv's columns that hold numbers, with ours.
fn values(step: &Step) -> [(&'static str, f64); 10] {
    [
        ("start", step.start),
        ("speed", step.speed),
        ("steer", step.angle),
        ("room", step.room),
        ("near", step.near),
        ("outer", step.outer),
        ("yaw", step.yaw),
        ("pr", step.prob),
        ("delta", step.delta),
        ("long", f64::from(u8::from(step.long))),
    ]
}

/// The update after a candidate, from the stream's next row: the take the
/// recorded inputs give and the inputs the stream does not record (taken as
/// passing).
fn take(
    table: &Table,
    next: Option<&Vec<String>>,
    step: &Step,
    t: f64,
    latched_turn: Option<f64>,
) -> String {
    let Some(row) = next else {
        return "take=unknown (no next frame)".into();
    };
    let text = |name| table.text(row, name);
    let num = |name| table.num(row, name);
    let missing: Vec<&str> = [
        "t",
        "active",
        "trailerConnected",
        "canValid",
        "valid",
        "csAge",
        "ccAge",
        "gearShifter",
        "vEgo",
        "blinkerLever",
        "canAge",
        "direction",
        "leftBlinker",
        "rightBlinker",
        "mask",
    ]
    .into_iter()
    .filter(|&name| text(name).is_empty())
    .collect();
    if !missing.is_empty() {
        return format!("take=unknown missing={}", missing.join(","));
    }
    let mut unrecorded = vec![
        // The Kick's verified-lever flag: the raw 0x3C1 age stands in.
        "turnSignalDriverValid",
        "canTimeout",
        "vehicleSensorsInvalid",
        "orientationRate",
        "turnDisableCount",
        "LaneChangeNeedTorque",
        "LaneChangeLeverWait",
    ];
    if latched_turn.is_none() {
        unrecorded.push("BlinkerLatchedTurn");
    }
    let lamps =
        u8::from(text("leftBlinker") == "True") | (u8::from(text("rightBlinker") == "True") << 1);
    let latched = num("blinkerLever") == 2.
        && num("canAge") <= LEVER_MAX_AGE_S
        && num("direction") == f64::from(step.direction)
        && (lamps & !(num("mask") as u8)) == step.direction
        && (0. ..=GAP_S).contains(&(num("t") - t));
    let blocked = num("active") != 1. || text("trailerConnected") == "True";
    let v_ego = num("vEgo");
    let vehicle_ready = text("canValid") == "True"
        && text("valid") == "True"
        && num("csAge") <= 0.35
        && num("ccAge") <= 0.35
        && matches!(
            text("gearShifter"),
            "drive" | "sport" | "low" | "brake" | "eco" | "manumatic"
        )
        && v_ego >= 0.;
    let lever_turn = latched_turn
        .is_none_or(|kph| lever_maneuver(2, v_ego, kph / 3.6, true).0 == Some(LeverChoice::Turn));
    let gates = Gates {
        blocked,
        vehicle_ready,
        turn_allowed: !blocked && vehicle_ready,
    };
    format!(
        "take={} after={:.3}s unrecorded={}",
        Take::decide(true, latched, text("phase") == "off", gates, lever_turn).name(),
        num("t") - t,
        unrecorded.join(","),
    )
}

struct Summary {
    route: String,
    start: f64,
    side: &'static str,
    candidate: Option<f64>,
    counts: Vec<(&'static str, usize)>,
}

fn close(a: f64, b: f64) -> bool {
    (a.is_nan() && b.is_nan()) || (a - b).abs() < 1e-5
}

fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<String> = env::args().skip(1).collect();
    let dir = Path::new(
        args.first()
            .ok_or("usage: turn_intent_replay DIR [--trace] [--latched-turn KPH]")?,
    );
    let trace = args.iter().any(|arg| arg == "--trace");
    let latched_turn = args
        .iter()
        .position(|arg| arg == "--latched-turn")
        .map(|i| {
            args.get(i + 1)
                .and_then(|kph| kph.parse::<f64>().ok())
                .ok_or("--latched-turn needs km/h")
        })
        .transpose()?;
    let mut streams: Vec<_> = fs::read_dir(dir)?
        .filter_map(|entry| entry.ok()?.file_name().into_string().ok())
        .filter(|name| name.starts_with("stream") && name.ends_with(".csv"))
        .collect();
    streams.sort();
    // (route, t, phase, step) of every latched frame, in time order per route.
    let mut ours: Vec<(String, f64, State, Step)> = Vec::new();
    let mut takes = Vec::new();
    for name in &streams {
        let route = name["stream".len()..name.len() - ".csv".len()].to_owned();
        let table = Table::read(&dir.join(name))?;
        let mut detector = TurnIntent::default();
        for (i, row) in table.rows.iter().enumerate() {
            let frame = frame(&table, row);
            if let Some(step) = detector.update(&frame) {
                if step.candidate {
                    let next = table.rows.get(i + 1);
                    takes.push(format!(
                        "take route={route} t={:.6} side={} {}",
                        frame.t,
                        side(&step),
                        take(&table, next, &step, frame.t, latched_turn)
                    ));
                }
                ours.push((route.clone(), frame.t, frame.phase, step));
            }
        }
        println!("route {route}: {} frames", table.rows.len());
    }
    if trace {
        println!("t,start,side,speed,steer,phase,room,near,outer,yaw,pr,delta,long,status,route");
        for (route, t, state, s) in &ours {
            println!(
                "{t:.6},{:.6},{},{:.6},{:.6},{},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{},{},{route}",
                s.start,
                side(s),
                s.speed,
                s.angle,
                phase(*state),
                s.room,
                s.near,
                s.outer,
                s.yaw,
                s.prob,
                s.delta,
                if s.long { "True" } else { "False" },
                s.status.name(),
            );
        }
    }
    // Each latch: its candidate, if any, and how many frames held for each reason.
    let mut latches: Vec<Summary> = Vec::new();
    for (route, t, state, s) in &ours {
        if s.candidate {
            println!(
                "candidate route={route} t={t:.6} side={} branch={} start={:.6} hold={:.3} \
                 speed={:.2} dv={:.2} angle={:.1} near={:.3} room={:.3} outer={:.4} yaw={:.2} \
                 prob={:.6} phase={}",
                side(s),
                if s.long { "B" } else { "A" },
                s.start,
                s.hold,
                s.speed,
                s.delta,
                s.angle,
                s.near,
                s.room,
                s.outer,
                s.yaw,
                s.prob,
                phase(*state),
            );
        }
        let same = latches.last().is_some_and(|latch| {
            latch.route == *route && latch.start == s.start && latch.side == side(s)
        });
        if !same {
            latches.push(Summary {
                route: route.clone(),
                start: s.start,
                side: side(s),
                candidate: None,
                counts: Vec::new(),
            });
        }
        let Some(latch) = latches.last_mut() else {
            continue;
        };
        if s.candidate {
            latch.candidate = Some(*t);
        }
        match latch
            .counts
            .iter_mut()
            .find(|(name, _)| *name == s.status.name())
        {
            Some((_, count)) => *count += 1,
            None => latch.counts.push((s.status.name(), 1)),
        }
    }
    for line in &takes {
        println!("{line}");
    }
    for mut latch in latches {
        latch
            .counts
            .sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(b.0)));
        let counts: Vec<String> = latch
            .counts
            .iter()
            .map(|(n, c)| format!("{n} {c}"))
            .collect();
        let candidate = latch
            .candidate
            .map_or("-".to_owned(), |t| format!("{t:.6}"));
        println!(
            "latch route={} start={:.6} side={} candidate={candidate} statuses: {}",
            latch.route,
            latch.start,
            latch.side,
            counts.join(" / ")
        );
    }
    if let Ok(events) = Table::read(&dir.join("events.csv")) {
        let mut found = 0;
        let mut missing = Vec::new();
        let expected: Vec<&Vec<String>> = events
            .rows
            .iter()
            .filter(|row| events.text(row, "rule") == "timed")
            .collect();
        for row in &expected {
            let (route, decision) = (events.text(row, "route"), events.num(row, "decision"));
            let hit = ours.iter().any(|(r, t, _, s)| {
                s.candidate
                    && r == route
                    && side(s) == events.text(row, "side")
                    && (t - decision).abs() < 1e-5
            });
            if hit {
                found += 1;
            } else {
                missing.push(format!("{route}:{decision:.6}"));
            }
        }
        let candidates = ours.iter().filter(|(.., s)| s.candidate).count();
        println!(
            "events.csv timed: expected {}, matched {found}, missing {missing:?}, extra {}",
            expected.len(),
            candidates - found
        );
    }
    if let Ok(expected) = Table::read(&dir.join("decision_trace.csv")) {
        let (mut matched, mut statuses, mut numbers, mut missing) = (0, 0, 0, 0);
        let mut first: Option<String> = None;
        let mut index: HashMap<&str, Vec<(f64, &Step)>> = HashMap::new();
        for (route, t, _, step) in &ours {
            index.entry(route.as_str()).or_default().push((*t, step));
        }
        for row in &expected.rows {
            let (route, t) = (expected.text(row, "route"), expected.num(row, "t"));
            let found = index.get(route).and_then(|rows| {
                let i = rows.partition_point(|(ours, _)| *ours < t - 2e-6);
                rows.get(i).filter(|(ours, _)| (ours - t).abs() < 2e-6)
            });
            let Some((_, step)) = found else {
                missing += 1;
                first.get_or_insert_with(|| format!("{route}:{t:.6} has no latched frame"));
                continue;
            };
            matched += 1;
            let status = expected.text(row, "status");
            if status != step.status.name() || expected.text(row, "side") != side(step) {
                statuses += 1;
                first.get_or_insert_with(|| {
                    format!(
                        "{route}:{t:.6} status {status}, ours {}",
                        step.status.name()
                    )
                });
            }
            let long = f64::from(u8::from(expected.text(row, "long") == "True"));
            let differs = values(step).into_iter().find(|&(name, ours)| {
                !close(
                    if name == "long" {
                        long
                    } else {
                        expected.num(row, name)
                    },
                    ours,
                )
            });
            if let Some((name, value)) = differs {
                numbers += 1;
                first.get_or_insert_with(|| {
                    format!(
                        "{route}:{t:.6} {name} {}, ours {value:.6}",
                        expected.text(row, name)
                    )
                });
            }
        }
        println!(
            "decision_trace.csv: expected {}, ours {}, matched {matched}, missing {missing}, \
             status differs {statuses}, values differ {numbers}, first difference: {}",
            expected.rows.len(),
            ours.len(),
            first.as_deref().unwrap_or("none"),
        );
    }
    Ok(())
}
