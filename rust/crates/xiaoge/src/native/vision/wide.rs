use super::super::{platform, shared::Shared, Error};
use super::{
    camera::Camera,
    diagnostics::{self, Diagnostics},
    publisher::Publisher,
};
use crate::{
    compute::{BsdMode, BsdTarget},
    inference::BlindspotModel,
    remote::Remote,
    service::{state::Timing, Stream},
    vision::{gate, Gate, GateInput, Side},
};
use openpilot_cereal::log_capnp::{event, jetlink_frame_status::Source};
use openpilot_messaging::{
    runtime::SubMaster,
    state::{Options, State},
};
use std::{
    path::Path,
    sync::{atomic::Ordering, mpsc, Arc},
    time::Duration,
};

// This watcher is independent of the camera/inference thread. Invalidate a
// previous detection even if the camera stalls or a USB request is pending.
fn watch_link(shared: Arc<Shared>, publisher: Publisher) -> Result<(), Error> {
    let mut probe = Remote::default();
    let mut subscriber = None;
    while shared.running.load(Ordering::Acquire) {
        if matches!(shared.state()?.bsd_mode, BsdMode::Jetson { .. }) {
            if subscriber.is_none() {
                subscriber = Some(SubMaster::for_runtime(&["modelV2"], Options::default())?);
            }
            if let Some(input) = subscriber.as_mut() {
                input.update(Duration::from_millis(50))?;
                let epoch = probe.watch_primary(active_primary(&input.state));
                let changed = shared.state()?.observe_jetson(epoch);
                if changed {
                    publisher.publish(&shared)?;
                }
            }
        } else {
            if subscriber.take().is_some() {
                probe.watch_primary(None);
            }
            platform::sleep(0.1)?;
        }
    }
    Ok(())
}

// A HELLO and a healthy USB session do not imply that this model is still
// driving. Subscribe independently so a blocked camera cannot extend a result.
fn active_primary(state: &State) -> Option<(&str, u64)> {
    let topic = state.topic("modelV2").ok()?;
    if !topic.fresh(platform::monotonic().ok()?, 0.15)
        || platform::timestamp()
            .ok()?
            .checked_sub(topic.log_mono_time)?
            >= 150_000_000
    {
        return None;
    }
    let event::ModelV2(model) = topic.event().ok()?.which().ok()? else {
        return None;
    };
    let status = model.ok()?.get_jetlink().ok()?;
    let ms = status.get_execution_ms();
    let generation = status.get_generation().ok()?.to_str().ok()?;
    (status.get_source() == Ok(Source::Jetlink)
        && status.get_phase().ok()?.as_bytes() == b"ACTIVE"
        && status.get_validated()
        && !status.get_loss_latched()
        && ms > 0.0
        && ms < 50.0
        && !generation.is_empty())
    .then_some((generation, topic.log_mono_time))
}

const BSD_FRAME_AGE_NS: u64 = 400_000_000;

// Camera SOF is CLOCK_BOOTTIME. Consumers use CLOCK_MONOTONIC, so only
// carry the age across clock domains. Reject stale ring frames before work.
fn frame_stamp(sof: u64, boot: u64, mono: u64) -> Option<u64> {
    let age = boot.checked_sub(sof)?;
    if sof == 0 || age > 150_000_000 {
        return None;
    }
    mono.checked_sub(age).filter(|&stamp| stamp > 0)
}

fn update_gate(
    state: &State,
    configured: [bool; 2],
    next_side: Side,
    jetson: bool,
) -> Result<Gate, Error> {
    let mut valid =
        state.all_alive(&["carState", "modelV2"])? && state.all_valid(&["carState", "modelV2"])?;
    let (left_width, right_width) = if valid {
        let event::ModelV2(model) = state
            .topic("modelV2")?
            .event()?
            .which()
            .map_err(capnp::Error::from)?
        else {
            return Err(Error::Contract("unexpected gate modelV2"));
        };
        let model = model?;
        if jetson {
            valid = active_primary(state).is_some();
        }
        let meta = model.get_meta()?;
        (
            f64::from(meta.get_lane_width_left()),
            f64::from(meta.get_lane_width_right()),
        )
    } else {
        (0.0, 0.0)
    };
    Ok(gate(GateInput {
        alive_valid: valid,
        left_width,
        right_width,
        configured,
        next_side,
    }))
}

pub fn run(
    shared: Arc<Shared>,
    publisher: Publisher,
    ready: mpsc::SyncSender<Result<(), Error>>,
    start: mpsc::Receiver<()>,
) -> Result<(), Error> {
    let (path, config) = {
        let state = shared.state()?;
        (state.models[0].path.clone(), state.config.clone())
    };
    // The network is loaded when `OnnxBsdEnabled` turns on and dropped when
    // it turns off (carrot starts unloaded and loads on the first refresh).
    let mut model = BlindspotModel::unloaded(config);
    let mut loaded_bsd_generation = u64::MAX;
    let mut subscriber = SubMaster::for_runtime(&["carState", "modelV2"], Options::default())?;
    {
        let mut state = shared.state()?;
        state.models[0].loaded = model.loaded();
        state.models[0].error = model.error().to_owned();
    }
    ready
        .send(Ok(()))
        .map_err(|_| Error::Contract("wide startup receiver closed"))?;
    if start.recv().is_err() {
        return Ok(());
    }
    let mut camera = Camera::new(Stream::Wide);
    let mut diagnostics = Diagnostics::new();
    let watch = Arc::clone(&shared);
    let clear = publisher.clone();
    std::thread::Builder::new()
        .name("bsd-link".into())
        .spawn(move || {
            if let Err(error) = watch_link(Arc::clone(&watch), clear.clone()) {
                eprintln!("visual BSD link monitor stopped: {error}");
                if let Ok(mut state) = watch.state() {
                    state.observe_jetson(None);
                }
                let _ = clear.publish(&watch);
            }
        })?;
    while shared.running.load(Ordering::Acquire) {
        let result = (|| {
            shared.refresh(false)?;
            let (target, bsd_generation, compute_mode, snapshot) = {
                let state = shared.state()?;
                let status = &state.cameras[0];
                (
                    state.bsd_target(),
                    state.bsd_generation,
                    state.compute_mode,
                    (status.snapshot_response < status.snapshot_request)
                        .then_some(status.snapshot_request),
                )
            };
            if loaded_bsd_generation != bsd_generation {
                let config = shared.state()?.config.clone();
                model = match target {
                    Some(target) => BlindspotModel::for_target(Path::new(&path), config, target),
                    None => BlindspotModel::unloaded(config),
                };
                if target == Some(BsdTarget::FollowCompute) {
                    model.set_compute_mode(compute_mode, bsd_generation);
                }
                let status = model.compute_status();
                {
                    let mut state = shared.state()?;
                    if state.bsd_generation != bsd_generation {
                        return Ok(());
                    }
                    // A readable ONNX file only means we can request it. Wait
                    // for a validated result before reporting the remote ready.
                    state.models[0].loaded =
                        matches!(target, Some(BsdTarget::Cpu | BsdTarget::FollowCompute))
                            && model.loaded();
                    state.models[0].error = model.error().to_owned();
                    state.compute_status[0] = diagnostics::log_fields(status.clone());
                }
                diagnostics.backend(Stream::Wide, bsd_generation, status);
                if loaded_bsd_generation != u64::MAX {
                    publisher.publish(&shared)?;
                }
                loaded_bsd_generation = bsd_generation;
            }
            if target.is_none() && snapshot.is_none() {
                platform::sleep(0.05)?;
                return Ok(());
            }
            let jetson = matches!(target, Some(BsdTarget::Jetson { .. }));
            subscriber.update(Duration::ZERO)?;
            let (configured, next_side) = {
                let state = shared.state()?;
                (
                    [
                        state.config.poly_left.len() >= 3,
                        state.config.poly_right.len() >= 3,
                    ],
                    state.next_side,
                )
            };
            let gate = update_gate(&subscriber.state, configured, next_side, jetson)?;
            let side = gate.side.filter(|_| gate.active);
            let (infer, interval, settings) = {
                let state = shared.state()?;
                let now = platform::monotonic()?;
                let interval = side.map_or(0.0, |side| {
                    if now < state.followup_until[side.index()] {
                        0.15
                    } else {
                        state.settings.base_interval_seconds
                    }
                });
                (
                    target.is_some()
                        && side.is_some()
                        && model.loaded()
                        && state.metrics[0].ready(now, interval),
                    interval,
                    state.settings,
                )
            };
            camera.receive(&shared, infer || snapshot.is_some(), |camera| {
                let now = platform::monotonic()?;
                let clear = {
                    let mut state = shared.state()?;
                    let camera_state = &mut state.cameras[0];
                    camera_state.last_frame = now;
                    camera_state.error.clear();
                    if let Some(request) = snapshot {
                        camera_state.jpeg = Some(camera.snapshot()?);
                        camera_state.snapshot_response = request;
                        shared.snapshot.notify_all();
                    }
                    if target.is_none() || state.bsd_generation != bsd_generation {
                        return Ok(());
                    }
                    state.gate = gate;
                    let mut clear = false;
                    for candidate in [Side::Left, Side::Right] {
                        if !state.gate.eligible_sides.contains(&candidate) {
                            clear |= state.blindspot_side_updated[candidate.index()] != 0;
                            model.clear_side(candidate);
                            state.sides[candidate.index()] = crate::vision::Detection::default();
                            state.side_at[candidate.index()] = 0.0;
                            state.followup_until[candidate.index()] = 0.0;
                            state.blindspot_active[candidate.index()] = false;
                            state.blindspot_side_updated[candidate.index()] = 0;
                        }
                    }
                    if side.is_none() {
                        state.blindspot_active = [false; 2];
                        state.blindspot_side = None;
                        state.blindspot_updated = platform::timestamp()?;
                    }
                    clear
                };
                if clear {
                    publisher.publish(&shared)?;
                }
                let Some(side) = side else {
                    return Ok(());
                };
                if !infer {
                    return Ok(());
                }
                let clock = rustix::time::clock_gettime(rustix::time::ClockId::Boottime);
                let boot = (clock.tv_sec as u64)
                    .saturating_mul(1_000_000_000)
                    .saturating_add(clock.tv_nsec as u64);
                let Some(captured) =
                    frame_stamp(camera.timestamp_sof, boot, platform::timestamp()?)
                else {
                    model.reset();
                    let mut state = shared.state()?;
                    if state.bsd_generation != bsd_generation {
                        return Ok(());
                    }
                    state.reject_bsd("stale camera frame".into());
                    drop(state);
                    return publisher.publish(&shared);
                };
                let operation = shared
                    .vasm_operation
                    .lock()
                    .map_err(|_| Error::Contract("blindspot operation poisoned"))?;
                let previous = {
                    let state = shared.state()?;
                    if state.bsd_generation != bsd_generation {
                        return Ok(());
                    }
                    state.side_at[side.index()]
                };
                if !model.configured(side) {
                    return Ok(());
                }
                let frame = camera.frame()?;
                let started = platform::monotonic()?;
                let cpu = platform::thread_cpu()?;
                let result = model.update(
                    &frame,
                    side,
                    &settings,
                    if previous != 0.0 {
                        now - previous
                    } else {
                        interval
                    },
                    captured.saturating_add(BSD_FRAME_AGE_NS),
                );
                drop(operation);
                let finished = platform::monotonic()?;
                let thread_cpu_ms = (platform::thread_cpu()? - cpu) * 1000.0;
                // A USB wait can span multiple frames. Recheck the selected side
                // and current generation instead of refreshing an old camera result.
                subscriber.update(Duration::ZERO)?;
                let current = update_gate(&subscriber.state, configured, side, jetson)?;
                let good = result.is_ok()
                    && crate::vision::fresh(captured, platform::timestamp()?, BSD_FRAME_AGE_NS)
                    && current.eligible_sides.contains(&side);
                let active = good && model.side(side).active;
                let status = model.compute_status();
                let timing = model.compute_timing();
                let detection = serde_json::json!({
                    "side": side.name(), "active": active,
                    "confidence": model.side(side).confidence, "threshold": settings.threshold,
                    "configured_interval_ms": interval * 1000.0,
                    "smoothing_ms": settings.smoothing_seconds * 1000.0,
                });
                {
                    let mut state = shared.state()?;
                    if state.bsd_generation != bsd_generation {
                        return Ok(());
                    }
                    state.gate = current;
                    state.compute_status[0] = diagnostics::log_fields(status.clone());
                    state.metrics[0].record(Timing {
                        received: now,
                        started,
                        finished,
                        thread_cpu_ms,
                    })?;
                    if !good {
                        model.reset();
                        state.reject_bsd(result.err().map_or_else(
                            || "stale camera or inactive gate".into(),
                            |e| e.to_string(),
                        ));
                        drop(state);
                        return publisher.publish(&shared);
                    }
                    state.models[0].loaded = true;
                    state.models[0].error.clear();
                    state.side_at[side.index()] = now;
                    if active {
                        state.followup_until[side.index()] = now + 1.5;
                    }
                    state.sides = [*model.side(Side::Left), *model.side(Side::Right)];
                    state.blindspot_active[side.index()] = active;
                    state.blindspot_side = Some(side);
                    state.blindspot_updated = captured;
                    state.blindspot_side_updated[side.index()] = state.blindspot_updated;
                    let other = if side == Side::Left {
                        Side::Right
                    } else {
                        Side::Left
                    };
                    state.next_side = if state.gate.eligible_sides.contains(&other) {
                        other
                    } else {
                        side
                    };
                }
                diagnostics.inference(
                    Stream::Wide,
                    camera.frame_id,
                    camera.timestamp_sof,
                    bsd_generation,
                    (finished - started) * 1000.0,
                    thread_cpu_ms,
                    status,
                    timing,
                    detection,
                );
                publisher.publish(&shared)
            })
        })();
        if let Err(error) = result {
            camera.recover(error, &shared)?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_fresh_active_primary_frames_under_50_ms_can_renew_bsd() {
        let sample = |source, phase: &str, ms, validated, lost, age| {
            let mut packet = capnp::message::Builder::new_default();
            let mut root = packet.init_root::<event::Builder>();
            let stamp = platform::timestamp().unwrap() - age;
            root.set_log_mono_time(stamp);
            root.set_valid(true);
            let mut status = root.init_model_v2().init_jetlink();
            status.set_generation("0123456789abcdef0123456789abcdef");
            status.set_source(source);
            status.set_phase(phase);
            status.set_validated(validated);
            status.set_loss_latched(lost);
            status.set_execution_ms(ms);
            let mut state = State::new(&["modelV2"], Options::default()).unwrap();
            state
                .update(
                    platform::monotonic().unwrap(),
                    &[capnp::serialize::write_message_to_words(&packet)],
                )
                .unwrap();
            active_primary(&state).map(|(_, at)| at) == Some(stamp)
        };
        assert!(sample(Source::Jetlink, "ACTIVE", 49.9, true, false, 0));
        assert!(!sample(Source::Native, "ACTIVE", 40., true, false, 0));
        assert!(!sample(Source::Jetlink, "READY", 40., true, false, 0));
        assert!(!sample(Source::Jetlink, "ACTIVE", 50., true, false, 0));
        assert!(!sample(Source::Jetlink, "ACTIVE", f32::NAN, true, false, 0));
        assert!(!sample(Source::Jetlink, "ACTIVE", 40., false, false, 0));
        assert!(!sample(Source::Jetlink, "ACTIVE", 40., true, true, 0));
        assert!(!sample(
            Source::Jetlink,
            "ACTIVE",
            40.,
            true,
            false,
            150_000_001
        ));
    }

    #[test]
    fn camera_age_survives_suspend_and_cannot_be_renewed_by_a_delayed_result() {
        let boot = 20_000_000_000;
        let now = 2_000_000_000;
        assert!(frame_stamp(0, boot, now).is_none());
        assert!(frame_stamp(boot + 1, boot, now).is_none());
        assert!(frame_stamp(boot - 150_000_001, boot, now).is_none());
        assert!(frame_stamp(boot - 150_000_000, boot, 10).is_none());
        let stamp = frame_stamp(boot - 150_000_000, boot, now).unwrap();
        assert_eq!(stamp, now - 150_000_000);
        assert!(!crate::vision::fresh(stamp, now + 250_000_001, 400_000_000));
    }
}
