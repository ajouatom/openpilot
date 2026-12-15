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

/// md: the road camera has only the Carrot recognizer, on the Jetlink App.
/// The comma's own lane model (lane.onnx) no longer runs; without the App or
/// the recognizer bundle there is no lane recognition and the lane result goes
/// stale, so carState keeps the car's own lane information.
pub fn run(
    shared: Arc<Shared>,
    publisher: Publisher,
    ready: mpsc::SyncSender<Result<(), Error>>,
    start: mpsc::Receiver<()>,
) -> Result<(), Error> {
    let path = shared.state()?.models[1].path.clone();
    let mut recognizer = Recognizer::find(Path::new(&path));
    {
        let mut state = shared.state()?;
        state.models[1].loaded = recognizer.is_some();
        state.models[1].error = if recognizer.is_some() {
            String::new()
        } else {
            "Carrot recognizer bundle not installed (device-inputs/recog)".to_owned()
        };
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
            let compute_generation = shared.state()?.compute_generation;
            if recognizer.is_none() {
                diagnostics.recognizer(
                    "no bundle",
                    serde_json::json!({"lane_model": path, "expected": "recog/carrot_lane_v2.onnx"}),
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
                if state.compute_generation != compute_generation {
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
                let detection = serde_json::json!({"result":lane,"recognition":recognition});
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
                publisher.publish(&shared)
            })
        })();
        if let Err(error) = result {
            camera.recover(error, &shared)?;
        }
    }
    Ok(())
}
