use super::super::{platform, shared::Shared, Error};
use super::{camera::Camera, diagnostics::Diagnostics, publisher::Publisher};
use crate::{
    inference::Recognizer,
    service::{state::Timing, Stream},
};
use std::{
    path::Path,
    sync::{atomic::Ordering, mpsc, Arc},
};

// Never hold up a camera, inference or the BSD link watcher on display data.
// A disconnected producer expires using the original observation times.
fn watch_front(shared: Arc<Shared>, publisher: Publisher) -> Result<(), Error> {
    use openpilot_carrot_state::lane_marking::{read_stamped, SERVICE};
    use openpilot_messaging::{runtime::SubMaster, state::Options};
    let mut input = None;
    let mut previous = None;
    let mut seen = 0;
    while shared.running.load(Ordering::Acquire) {
        shared.refresh(false)?;
        let (generation, display) = {
            let state = shared.state()?;
            (state.compute_generation, state.front.display.any())
        };
        if previous != Some(generation) {
            previous = Some(generation);
            input = None;
            seen = platform::timestamp()?;
            shared.state()?.ccnc = [None; 2];
            publisher.publish(&shared)?;
        }
        if !display {
            platform::sleep(0.1)?;
            continue;
        }
        if input.is_none() {
            input = Some(SubMaster::for_runtime(&[SERVICE], Options::default())?);
        }
        if let Some(sub) = input.as_mut() {
            sub.update(std::time::Duration::from_millis(100))?;
            let topic = sub.state.topic(SERVICE)?;
            if !topic.updated {
                continue;
            }
            let now = platform::timestamp()?;
            let mut state = shared.state()?;
            if generation == state.compute_generation {
                state.ccnc = if topic.log_mono_time > seen && topic.log_mono_time <= now {
                    seen = topic.log_mono_time;
                    topic
                        .event()
                        .ok()
                        .map_or([None; 2], |e| read_stamped(e, now))
                } else {
                    [None; 2]
                };
            }
        }
    }
    Ok(())
}

pub fn run(
    shared: Arc<Shared>,
    publisher: Publisher,
    ready: mpsc::SyncSender<Result<(), Error>>,
    start: mpsc::Receiver<()>,
) -> Result<(), Error> {
    let path = shared.state()?.models[1].path.clone();
    let mut recognizer = None;
    let mut last_generation = None;
    ready
        .send(Ok(()))
        .map_err(|_| Error::Contract("road startup receiver closed"))?;
    if start.recv().is_err() {
        return Ok(());
    }
    let watch = Arc::clone(&shared);
    let clear = publisher.clone();
    std::thread::Builder::new()
        .name("xiaoge-front-status".into())
        .spawn(move || {
            if let Err(e) = watch_front(Arc::clone(&watch), clear) {
                eprintln!("front status monitor stopped: {e}");
                if let Ok(mut state) = watch.state() {
                    state.ccnc = [None; 2];
                }
            }
        })?;
    let mut camera = Camera::new(Stream::Road);
    let mut diagnostics = Diagnostics::new();
    while shared.running.load(Ordering::Acquire) {
        let result = (|| {
            shared.refresh(false)?;
            let (compute_generation, options) = {
                let state = shared.state()?;
                (state.compute_generation, state.front)
            };
            if last_generation != Some(compute_generation) {
                last_generation = Some(compute_generation);
                recognizer = Recognizer::find(Path::new(&path), options);
                let mut state = shared.state()?;
                if state.compute_generation != compute_generation {
                    return Ok(());
                }
                state.front_models(
                    recognizer
                        .as_ref()
                        .map_or([false; 2], Recognizer::available),
                );
            }
            let recognize = recognizer.as_ref().is_some_and(Recognizer::due);
            let snapshot = {
                let state = shared.state()?;
                let status = &state.cameras[1];
                (status.snapshot_response < status.snapshot_request)
                    .then_some(status.snapshot_request)
            };
            if !recognize && snapshot.is_none() {
                // Backing off after a refusal (or no bundle): no frame needed.
                platform::sleep(0.05)?;
                if recognizer.is_none() {
                    if camera.frame_id != 0 {
                        camera = Camera::new(Stream::Road);
                    }
                    return Ok(());
                }
            }
            camera.receive(&shared, recognize || snapshot.is_some(), |camera| {
                let now = platform::monotonic()?;
                {
                    let mut state = shared.state()?;
                    let status = &mut state.cameras[1];
                    status.last_frame = now;
                    status.error.clear();
                    if let Some(request) = snapshot {
                        status.jpeg = Some(camera.snapshot_recognizer()?);
                        status.snapshot_response = request;
                        shared.snapshot.notify_all();
                    }
                }
                let Some(recognizer) = recognizer.as_mut().filter(|_| recognize) else {
                    return Ok(());
                };
                let clock = rustix::time::clock_gettime(rustix::time::ClockId::Boottime);
                let boot = (clock.tv_sec as u64)
                    .saturating_mul(1_000_000_000)
                    .saturating_add(clock.tv_nsec as u64);
                let Some(stamp) = super::wide::frame_stamp(
                    camera.timestamp_sof, boot, platform::timestamp()?,
                ) else {
                    return Ok(());
                };
                let frame = camera.frame()?;
                let started = platform::monotonic()?;
                let cpu = platform::thread_cpu()?;
                let outcome = recognizer.run(&frame);
                let finished = platform::monotonic()?;
                let thread_cpu_ms = (platform::thread_cpu()? - cpu) * 1000.0;
                let status = recognizer.status();
                match &outcome {
                    Ok(_) => diagnostics.recognizer("ok", status.clone()),
                    Err(error) => {
                        diagnostics.recognizer(&format!("error: {error}"), status.clone())
                    }
                }
                shared.refresh(false)?;
                let mut state = shared.state()?;
                if state.compute_generation != compute_generation {
                    return Ok(());
                }
                state.recognition_status = status;
                let Ok((lane, recognition)) = outcome else {
                    return Ok(());
                };
                state.metrics[1].record(Timing {
                    received: now,
                    started,
                    finished,
                    thread_cpu_ms,
                })?;
                let observed = platform::timestamp()?;
                let road = lane.is_some();
                // Log just this model's result. The combined service cache can
                // still contain an expired observation from the other model.
                let detection = serde_json::json!({"result": lane, "recognition": recognition});
                if !state.observe_front(lane, recognition, stamp, observed) {
                    return Ok(());
                }
                if road && !options.uses_ccnc() {
                    let confirmed = recognizer.confirm_lane(&mut state.lane, stamp, observed);
                    state.lane_updated = confirmed;
                }
                drop(state);
                diagnostics.inference(
                    Stream::Road,
                    camera.frame_id,
                    camera.timestamp_sof,
                    compute_generation,
                    (finished - started) * 1000.0,
                    thread_cpu_ms,
                    serde_json::json!({"mode":"jetlink","effective_backend":"recognizer","fallback_reason":""}),
                    serde_json::json!({}),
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
