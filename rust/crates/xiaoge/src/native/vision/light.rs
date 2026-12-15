use super::super::{platform, shared::Shared, Error};
use super::{camera::Camera, publisher::Publisher};
use crate::{
    inference::{LightRecognizer, LightView},
    nv12::Frame,
    service::Stream,
};
use std::{
    path::Path,
    sync::{atomic::Ordering, mpsc, Arc},
    time::{Duration, Instant},
};

/// One recognition every this: the 2.5 Hz the recordings were scored at.
const PERIOD: Duration = Duration::from_millis(400);
/// The longest wait for a camera's next frame.
const FRAME_WAIT: Duration = Duration::from_millis(150);
/// How often `NooLightVision` is read.
const PARAM_EVERY: Duration = Duration::from_secs(2);

/// md: the NOO traffic light recognizer (`inference::light`) over the road and wide
/// cameras' top bands, on the Jetlink App. Its own camera clients, so the road
/// thread's recognizer keeps its pace. `NooLightVision` 0 stops it; without the App or
/// the bundle nothing is published and drivingd keeps the NOO head's light.
pub fn run(
    shared: Arc<Shared>,
    publisher: Publisher,
    ready: mpsc::SyncSender<Result<(), Error>>,
    start: mpsc::Receiver<()>,
) -> Result<(), Error> {
    let lane = shared.state()?.models[1].path.clone();
    let mut recognizer = Path::new(&lane).parent().and_then(LightRecognizer::find);
    shared.state()?.light_status = match &recognizer {
        Some(recognizer) => recognizer.status(),
        None => serde_json::json!({
            "error": "light recognizer bundle not installed (device-inputs/tlight)"
        }),
    };
    ready
        .send(Ok(()))
        .map_err(|_| Error::Contract("light startup receiver closed"))?;
    if start.recv().is_err() {
        return Ok(());
    }
    let mut road = Camera::new(Stream::Road);
    let mut wide = Camera::new(Stream::Wide);
    let mut enabled = true;
    let mut param_at: Option<Instant> = None;
    let mut next = Instant::now();
    while shared.running.load(Ordering::Acquire) {
        if param_at.is_none_or(|at| at.elapsed() >= PARAM_EVERY) {
            enabled = light_enabled(&shared);
            param_at = Some(Instant::now());
        }
        let Some(recognizer) = recognizer.as_mut().filter(|r| enabled && r.due()) else {
            platform::sleep(0.2)?;
            continue;
        };
        let now = Instant::now();
        if now < next {
            platform::sleep((next - now).as_secs_f64().min(0.05))?;
            continue;
        }
        next = now + PERIOD;
        let result = (|| -> Result<(), Error> {
            let stamp = platform::timestamp()?;
            let at = Instant::now();
            if !grab(&mut road, &shared)? {
                return Ok(());
            }
            let has_wide = grab(&mut wide, &shared)?;
            let mut views = vec![LightView {
                frame: Frame::new(&road.bytes, road.layout)?,
                wide: false,
            }];
            if has_wide {
                views.push(LightView {
                    frame: Frame::new(&wide.bytes, wide.layout)?,
                    wide: true,
                });
            }
            let outcome = recognizer.run(&views, road.frame_id, at);
            let mut status = recognizer.status();
            status["cameras"] = serde_json::json!(views.len());
            let mut state = shared.state()?;
            match outcome {
                Ok(light) => {
                    state.light = light;
                    state.light_updated = stamp;
                    state.light_status = status;
                }
                Err(error) => {
                    // Refused or failed: the last result ages out in drivingd.
                    status["error"] = serde_json::json!(error);
                    state.light_status = status;
                    return Ok(());
                }
            }
            drop(state);
            publisher.publish(&shared)
        })();
        if let Err(error) = result {
            road.recover(error, &shared)?;
        }
    }
    Ok(())
}

/// The newest frame of `camera` with its pixels; false when none came in time.
fn grab(camera: &mut Camera, shared: &Shared) -> Result<bool, Error> {
    let until = Instant::now() + FRAME_WAIT;
    while Instant::now() < until {
        let mut got = false;
        camera.receive(shared, true, |_| {
            got = true;
            Ok(())
        })?;
        if got {
            return Ok(true);
        }
    }
    Ok(false)
}

/// `NooLightVision`: anything but 0 (missing included) runs it.
fn light_enabled(shared: &Shared) -> bool {
    shared
        .params
        .as_ref()
        .and_then(|params| params.get("NooLightVision").ok().flatten())
        .and_then(|bytes| String::from_utf8(bytes).ok())
        .and_then(|text| text.trim().parse::<i64>().ok())
        != Some(0)
}
