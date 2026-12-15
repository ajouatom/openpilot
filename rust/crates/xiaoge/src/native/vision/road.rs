use super::super::{platform, shared::Shared, Error};
use super::{
    camera::Camera,
    diagnostics::{self, Diagnostics},
    publisher::Publisher,
};
use crate::{
    inference::{LaneModel, Recognizer},
    service::{state::Timing, Stream},
};
use std::{
    path::Path,
    sync::{atomic::Ordering, mpsc, Arc},
};

/// Road camera lane inference: runs the default ONNX lane model (`lane.onnx`)
/// according to `OnnxComputeMode` while `OnnxCarrotRecognizer` is 0, and
/// switches to the Jetlink App Carrot recognizer (`device-inputs/recog`) while
/// `OnnxCarrotRecognizer` is 1.
pub fn run(
    shared: Arc<Shared>,
    publisher: Publisher,
    ready: mpsc::SyncSender<Result<(), Error>>,
    start: mpsc::Receiver<()>,
) -> Result<(), Error> {
    let path = shared.state()?.models[1].path.clone();
    // Loaded on the first loop after `shared.refresh(true)` selects between
    // `lane.onnx` and the Jetlink App Carrot recognizer.
    let mut model = LaneModel::unloaded();
    let mut recognizer: Option<Recognizer> = None;
    let mut loaded_recognizer_generation = u64::MAX;
    let mut seen_recognizer_generation = u64::MAX;
    let mut applied_generation = u64::MAX;
    {
        let mut state = shared.state()?;
        state.models[1].loaded = model.loaded();
        state.models[1].error = model.error().to_owned();
    }
    ready
        .send(Ok(()))
        .map_err(|_| Error::Contract("road startup receiver closed"))?;
    if start.recv().is_err() {
        return Ok(());
    }
    let mut camera = Camera::new(Stream::Road);
    let mut diagnostics = Diagnostics::new();
    while shared.running.load(Ordering::Acquire) {
        let result = (|| {
            shared.refresh(false)?;
            let (compute_mode, compute_generation, recognizer_enabled, recognizer_generation) = {
                let state = shared.state()?;
                (
                    state.compute_mode,
                    state.compute_generation,
                    state.recognizer_enabled,
                    state.recognizer_generation,
                )
            };
            if loaded_recognizer_generation != recognizer_generation {
                if recognizer_enabled {
                    model = LaneModel::unloaded();
                    if recognizer.is_none() {
                        recognizer = Recognizer::find(Path::new(&path));
                    }
                    let mut state = shared.state()?;
                    state.models[1].loaded = recognizer.is_some();
                    state.models[1].error = if recognizer.is_some() {
                        String::new()
                    } else {
                        "Carrot recognizer bundle not installed (device-inputs/recog)".to_owned()
                    };
                    state.compute_status[1] = None;
                } else {
                    recognizer = None;
                    model = LaneModel::load(Path::new(&path));
                    // The freshly loaded session needs the current compute mode applied.
                    applied_generation = u64::MAX;
                    let mut state = shared.state()?;
                    state.models[1].loaded = model.loaded();
                    state.models[1].error = model.error().to_owned();
                    state.recognition_status = serde_json::Value::Null;
                }
                let switched = seen_recognizer_generation != u64::MAX
                    && seen_recognizer_generation != recognizer_generation;
                loaded_recognizer_generation = recognizer_generation;
                seen_recognizer_generation = recognizer_generation;
                if switched {
                    publisher.publish(&shared)?;
                }
            }
            if !recognizer_enabled && applied_generation != compute_generation {
                model.set_compute_mode(compute_mode, compute_generation);
                let status = model.compute_status();
                {
                    let mut state = shared.state()?;
                    if state.compute_generation != compute_generation
                        || state.recognizer_generation != recognizer_generation
                    {
                        return Ok(());
                    }
                    state.models[1].loaded = model.loaded();
                    state.models[1].error = model.error().to_owned();
                    state.compute_status[1] = diagnostics::log_fields(status.clone());
                }
                diagnostics.backend(Stream::Road, compute_generation, status);
                applied_generation = compute_generation;
            }
            let (recognize, infer, threshold, interval, snapshot) = {
                let state = shared.state()?;
                let status = &state.cameras[1];
                let recognize =
                    recognizer_enabled && recognizer.as_ref().is_some_and(Recognizer::due);
                let infer = !recognizer_enabled
                    && model.loaded()
                    && state.metrics[1]
                        .ready(platform::monotonic()?, state.settings.lane_interval_seconds);
                (
                    recognize,
                    infer,
                    state.settings.lane_threshold,
                    state.settings.lane_interval_seconds,
                    (status.snapshot_response < status.snapshot_request)
                        .then_some(status.snapshot_request),
                )
            };
            if recognizer_enabled {
                if recognizer.is_none() {
                    diagnostics.recognizer(
                        "no bundle",
                        serde_json::json!({"lane_model": path, "expected": "recog/carrot_lane_v2.onnx"}),
                    );
                }
                if !recognize && snapshot.is_none() {
                    // Backing off after a refusal (or no bundle): no frame needed.
                    platform::sleep(0.05)?;
                }
            }
            camera.receive(
                &shared,
                recognize || infer || snapshot.is_some(),
                |camera| {
                    let now = platform::monotonic()?;
                    {
                        let mut state = shared.state()?;
                        let status = &mut state.cameras[1];
                        status.last_frame = now;
                        status.error.clear();
                        if let Some(request) = snapshot {
                            status.jpeg = Some(if recognizer_enabled && recognizer.is_some() {
                                camera.snapshot_recognizer()?
                            } else {
                                camera.snapshot()?
                            });
                            status.snapshot_response = request;
                            shared.snapshot.notify_all();
                        }
                    }
                    if recognizer_enabled {
                        let Some(recognizer) = recognizer.as_mut().filter(|_| recognize) else {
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
                        let mut state = shared.state()?;
                        if state.compute_generation != compute_generation
                            || state.recognizer_generation != recognizer_generation
                        {
                            return Ok(());
                        }
                        state.recognition_status = status;
                        // Refused or failed: nothing runs instead; the last result
                        // ages out (lane 4 s, recognizer 1.5 s).
                        // An obstacle frame (Ok(None)) brings no lane result; its
                        // obstacles ride along with the next lane results.
                        let Ok(Some((lane, recognition))) = outcome else {
                            return Ok(());
                        };
                        state.metrics[1].record(Timing {
                            received: now,
                            started,
                            finished,
                            thread_cpu_ms,
                        })?;
                        let detection =
                            serde_json::json!({"result":lane,"recognition":recognition});
                        let stamp = platform::timestamp()?;
                        state.lane = lane;
                        state.lane_updated = stamp;
                        state.recognition = recognition;
                        state.recognition_updated = stamp;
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
                        return publisher.publish(&shared);
                    }
                    if !infer {
                        return Ok(());
                    }
                    let frame = camera.frame()?;
                    let started = platform::monotonic()?;
                    let cpu = platform::thread_cpu()?;
                    let result = model.infer(&frame, threshold);
                    let finished = platform::monotonic()?;
                    let thread_cpu_ms = (platform::thread_cpu()? - cpu) * 1000.0;
                    let status = model.compute_status();
                    let timing = model.compute_timing();
                    let detection = serde_json::json!({"result":result,"confidence_threshold":threshold,
                        "configured_interval_ms":interval*1000.0});
                    {
                        let mut state = shared.state()?;
                        if state.compute_generation != compute_generation
                            || state.recognizer_generation != recognizer_generation
                        {
                            return Ok(());
                        }
                        state.compute_status[1] = diagnostics::log_fields(status.clone());
                        state.metrics[1].record(Timing {
                            received: now,
                            started,
                            finished,
                            thread_cpu_ms,
                        })?;
                        state.lane = result;
                        state.lane_updated = platform::timestamp()?;
                    }
                    diagnostics.inference(
                        Stream::Road,
                        camera.frame_id,
                        camera.timestamp_sof,
                        compute_generation,
                        (finished - started) * 1000.0,
                        thread_cpu_ms,
                        status,
                        timing,
                        detection,
                    );
                    publisher.publish(&shared)
                },
            )
        })();
        if let Err(error) = result {
            camera.recover(error, &shared)?;
        }
    }
    Ok(())
}
