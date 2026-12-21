//! Host check of the phone HUD path: builds Jetlink HUD snapshots (0x4000)
//! from an rlog the way the comma's `hud::snapshot` does, feeds them to
//! `remote::RemoteHud` and writes rendered frames as PNG.
//!
//! `cargo run -p openpilot-cluster --example remote_hud_png -- \
//!     <rlog> <asset root> <out dir> [start s] [frames] [width] [height]`
//!
//! Screen checks: `HUD_GEAR=P|R` (onroad P/R screens), `HUD_INDICATOR`
//! (automatic-indicator line), `HUD_VNAVI` (stock-navi curve and fork),
//! `HUD_WEATHER` (parked-screen weather; run with `EV6_WEATHER_NO_FETCH=1`).
#![allow(clippy::cast_precision_loss)] // log clocks as seconds, as the comma does
use base64::{engine::general_purpose::STANDARD, Engine};
use capnp::{message::ReaderOptions, serialize};
use openpilot_cereal::{car_capnp::car_state::GearShifter, log_capnp::event};
use openpilot_cluster::{remote::RemoteHud, route_replay::read_log_bytes};
use serde_json::{json, Map, Value};
use std::{collections::BTreeMap, path::PathBuf};

/// `hud::snapshot::SERVICES` on the comma.
const SERVICES: [&str; 26] = [
    "carState",
    "carParams",
    "modelV2",
    "radarState",
    "liveTracks",
    "longitudinalPlan",
    "lateralPlan",
    "controlsState",
    "selfdriveState",
    "carControl",
    "carOutput",
    "deviceState",
    "roadCameraState",
    "cameraOdometry",
    "liveCalibration",
    "livePose",
    "drivingModelData",
    "liveDelay",
    "liveParameters",
    "liveTorqueParameters",
    "navInstruction",
    "navInstructionCarrot",
    "navRoute",
    "carrotMan",
    "carrotNavi",
    "wideRoadCameraState",
];

/// `HUD_GEAR` / `HUD_VNAVI`: the logged event with display inputs changed.
fn patched(raw: &[u8], name: &str) -> Result<Vec<u8>, Box<dyn std::error::Error>> {
    let gear = std::env::var("HUD_GEAR").ok();
    let vnavi = std::env::var_os("HUD_VNAVI").is_some();
    if !((name == "carState" && gear.is_some()) || (name == "carrotMan" && vnavi)) {
        return Ok(raw.to_vec());
    }
    let mut slice = raw;
    let message = serialize::read_message_from_flat_slice(&mut slice, ReaderOptions::new())?;
    let mut builder = capnp::message::Builder::new_default();
    builder.set_root(message.get_root::<event::Reader<'_>>()?)?;
    match builder.get_root::<event::Builder<'_>>()?.which()? {
        event::CarState(car) => {
            let mut car = car?;
            let reverse = gear.as_deref() == Some("R");
            car.set_gear_shifter(if reverse {
                GearShifter::Reverse
            } else {
                GearShifter::Park
            });
            if reverse {
                car.set_v_ego(1.2);
                car.set_steering_angle_deg(120.0);
                car.set_left_blindspot(true);
            }
        }
        event::CarrotMan(man) => {
            let mut man = man?;
            man.set_vehicle_navi_curve_current_speed(45.0);
            man.set_vehicle_navi_junction_type(1);
            man.set_vehicle_navi_junction_side(2);
            man.set_vehicle_navi_junction_distance(350);
        }
        _ => {}
    }
    Ok(serialize::write_message_to_words(&builder))
}

fn base_params() -> Map<String, Value> {
    let mut params = Map::new();
    for (key, value) in [
        ("IsMetric", "1"),
        ("LanguageSetting", "main_ko"),
        ("ShowDateTime", "1"),
        ("IsOnroad", "1"),
    ] {
        params.insert(key.into(), json!(STANDARD.encode(value)));
    }
    if std::env::var_os("HUD_CAMERA_JPEG").is_some() {
        // Road camera behind the cluster, as a comma with it switched on.
        params.insert(
            "ClusterHudCameraViewMode".into(),
            json!(STANDARD.encode("2")),
        );
    }
    if std::env::var_os("HUD_WEATHER").is_some() {
        openpilot_cluster::renderer::gear_weather_preview(
            openpilot_cluster::renderer::GearWeather {
                kind: "partly".into(),
                label: "오늘 비 40%".into(),
                temp: 18.0,
                max: Some(21.0),
                min: Some(12.0),
                dust: Some(1),
            },
        );
    }
    params
}

struct Latest {
    bytes: Vec<u8>,
    mono: u64,
    valid: bool,
}

fn service(reader: event::Reader<'_>) -> Option<String> {
    let capnp::dynamic_value::Reader::Struct(dynamic) = reader.into() else {
        return None;
    };
    let field = dynamic.which().ok()??;
    Some(field.get_proto().get_name().ok()?.to_str().ok()?.to_owned())
}

fn snapshot(latest: &BTreeMap<String, Latest>, params: &Map<String, Value>, now: u64) -> Vec<u8> {
    let sent = now as f64 / 1e9;
    // HUD_CAMERA_JPEG: a 384x240 JPEG sent as the road camera preview.
    let cameras = std::env::var("HUD_CAMERA_JPEG")
        .ok()
        .and_then(|path| std::fs::read(path).ok())
        .map_or_else(
            || json!({}),
            |jpeg| {
                json!({"road": {"width": 384, "height": 240, "frame": now / 50_000_000,
            "time": sent - 0.02, "source_width": 1344, "source_height": 760,
            "capture_time": sent - 0.05, "jpeg": STANDARD.encode(jpeg)}})
            },
        );
    let (mut events, mut received, mut mono, mut valid, mut alive) =
        (Map::new(), Map::new(), Map::new(), Map::new(), Map::new());
    for name in SERVICES {
        let Some(item) = latest.get(name) else {
            received.insert(name.into(), json!(0.0));
            mono.insert(name.into(), json!(0));
            valid.insert(name.into(), json!(true));
            alive.insert(name.into(), json!(false));
            continue;
        };
        events.insert(name.into(), json!(STANDARD.encode(&item.bytes)));
        received.insert(name.into(), json!(item.mono as f64 / 1e9));
        mono.insert(name.into(), json!(item.mono));
        valid.insert(name.into(), json!(item.valid));
        // Snapshot alive: seen within the last two seconds of log time.
        alive.insert(
            name.into(),
            json!(now.saturating_sub(item.mono) < 2_000_000_000),
        );
    }
    serde_json::to_vec(&json!({
        "version": 1,
        "sent": sent,
        "events": events,
        "params": params,
        "vehicle_network_address": "192.168.0.10",
        "external_compute_label": "Jetlink",
        "received": received,
        "mono": mono,
        "valid": valid,
        "alive": alive,
        "cameras": cameras,
        // HUD_INDICATOR: an ATC lane-change request waiting on its conditions.
        "indicator_display": if std::env::var_os("HUD_INDICATOR").is_some() {
            json!({"version": 1, "stamp": sent - 0.1, "state": "request", "origin": "lane",
                   "direction": "left", "reason": "waiting_conditions", "lamp": "left"})
        } else {
            Value::Null
        },
        // HUD_SIGNAL: a red light over the preview (SignalAssistMode on).
        "signal_display": if std::env::var_os("HUD_SIGNAL").is_some() {
            json!({"version": 1, "enabled": true, "record": {"version": 1, "stream": "road",
                "size": [1344, 760], "timestamp": sent - 0.05, "frame_id": now / 50_000_000,
                "session": "example", "tracks": [{"id": 7, "box": [700.0, 180.0, 760.0, 300.0],
                "age": 0.0, "state": "red", "raw": "red"}]}})
        } else {
            json!({"version": 1, "enabled": false, "record": null})
        },
    }))
    .expect("snapshot JSON")
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().collect();
    let [_, rlog, root, out, rest @ ..] = args.as_slice() else {
        return Err(
            "usage: <rlog> <asset root> <out dir> [start s] [frames] [width] [height]".into(),
        );
    };
    let start: f64 = rest.first().map_or(Ok(30.0), |v| v.parse())?;
    let frames: usize = rest.get(1).map_or(Ok(5), |v| v.parse())?;
    let width: i32 = rest.get(2).map_or(Ok(1920), |v| v.parse())?;
    let height: i32 = rest.get(3).map_or(Ok(480), |v| v.parse())?;
    let out = PathBuf::from(out);
    std::fs::create_dir_all(&out)?;

    let data = read_log_bytes(std::path::Path::new(rlog))?;
    let mut slice = data.as_slice();
    let mut first = None;
    let mut latest = BTreeMap::new();
    let mut params = base_params();
    let mut boundaries = (0..frames)
        .map(|index| start + index as f64 * 0.5)
        .collect::<Vec<_>>()
        .into_iter()
        .peekable();
    let mut snapshots = Vec::new();
    while !slice.is_empty() {
        let before = slice.len();
        let message = serialize::read_message_from_flat_slice(&mut slice, ReaderOptions::new())?;
        let raw = &data[data.len() - before..data.len() - slice.len()];
        let reader: event::Reader<'_> = message.get_root()?;
        let mono = reader.get_log_mono_time();
        let Some(name) = service(reader) else {
            continue;
        };
        if name == "initData" {
            // Stamped at logger start, before the segment's first events.
            continue;
        }
        let begin = *first.get_or_insert(mono);
        if std::env::var_os("HUD_DEBUG").is_some() {
            eprintln!("{name} {}", mono.saturating_sub(begin) / 1_000_000);
        }
        if name == "carParams" {
            if let Ok(event::CarParams(Ok(cp))) = reader.which() {
                let mut builder = capnp::message::Builder::new_default();
                builder.set_root(cp)?;
                let bytes = serialize::write_message_to_words(&builder);
                params.insert("CarParams".into(), json!(STANDARD.encode(bytes)));
            }
        }
        if SERVICES.contains(&name.as_str()) {
            let bytes = patched(raw, &name)?;
            latest.insert(
                name,
                Latest {
                    bytes,
                    mono,
                    valid: reader.get_valid(),
                },
            );
        }
        while let Some(&at) = boundaries.peek() {
            if mono.saturating_sub(begin) as f64 / 1e9 < at {
                break;
            }
            snapshots.push(snapshot(&latest, &params, mono));
            boundaries.next();
        }
        if boundaries.peek().is_none() {
            break;
        }
    }
    println!(
        "{} snapshots, last {} bytes, services {:?}",
        snapshots.len(),
        snapshots.last().map_or(0, Vec::len),
        latest.keys().collect::<Vec<_>>()
    );

    let mut hud = RemoteHud::new(
        std::path::Path::new(root),
        &out.join("params"),
        width,
        height,
    )?;
    hud.open()?;
    for (index, payload) in snapshots.iter().enumerate() {
        hud.feed(payload)?;
        let png = hud.render_png(9 * 3600)?;
        let path = out.join(format!("frame_{index:02}.png"));
        std::fs::write(&path, png)?;
        println!("{}", path.display());
    }
    hud.close()?;
    Ok(())
}
