//! Lends the display to the onroad library and takes it back.
use super::{
    display::{Announced, Drm},
    failure,
    failures::Failures,
    library::{Options, Renderer, Stats},
    log,
    recorder::Recorder,
    Failure, Result, WORKSPACE,
};
use openpilot_logging::record::Level;
use std::{
    path::Path,
    time::{Duration, Instant},
};

/// The brightness filter assumes 20 Hz.
const TICK: Duration = Duration::from_millis(50);
const LOG_EVERY: Duration = Duration::from_secs(60);
/// Long enough that one slow picture does not end in the legacy screen.
const YIELD: Duration = Duration::from_millis(1500);
const STOP: Duration = Duration::from_secs(2);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// Open the settings; true for the toggles panel.
    Settings(bool),
    CarrotWeb,
    /// A tap nothing on the road screen used.
    Touched,
    Experimental,
}

pub struct Host {
    renderer: Option<Renderer>,
    recorder: Recorder,
    failures: Option<Failures>,
    drm: Option<Drm>,
    announced: Option<Announced>,
    drawing: bool,
    /// The reason was recorded already.
    failed: bool,
    next_tick: Instant,
    log_at: Instant,
    /// Frames and total draw time at the last report.
    drawn: (u64, f64),
}

fn option(name: &str, values: [&str; 3]) -> u32 {
    let Ok(value) = std::env::var(name) else {
        return 0;
    };
    values
        .iter()
        .position(|known| *known == value)
        .and_then(|index| u32::try_from(index).ok())
        .unwrap_or_else(|| {
            log(
                Level::Warning,
                format!("unknown {name}={value}, using auto"),
            );
            0
        })
}

impl Host {
    pub(super) fn new(root: &Path, library: &Path, device: &str, language: &str) -> Result<Self> {
        let device = match device {
            "tici" | "tizi" => 1,
            "mici" => 2,
            _ => 0,
        };
        let renderer = Renderer::create(
            library,
            &Options {
                device,
                present: option("CARROT_UI_PRESENT", ["auto", "plane", "composite"]),
                raster: option("CARROT_UI_RASTER", ["auto", "gles", "cpu"]),
                follow: option("CARROT_UI_FOLLOW", ["auto", "camera", "model"]),
                assets: &root.join(WORKSPACE).join("assets"),
                locale: language,
            },
        )?;
        let (drm, announced) = match Drm::open() {
            Ok(drm) => drm,
            Err(error) => {
                renderer.stop(STOP);
                return Err(error);
            }
        };
        let now = Instant::now();
        Ok(Self {
            renderer: Some(renderer),
            recorder: Recorder::new(library, device),
            failures: None,
            drm: Some(drm),
            announced: Some(announced),
            drawing: false,
            failed: false,
            next_tick: now,
            log_at: now,
            drawn: (0, 0.0),
        })
    }

    pub(super) fn with(mut self, failures: Failures) -> Self {
        self.failures = Some(failures);
        self
    }

    /// raylib has opened its window and read the descriptor.
    pub fn window_opened(&mut self) {
        self.announced = None;
    }

    pub fn drawing(&self) -> bool {
        self.drawing
    }

    fn renderer(&self) -> Result<&Renderer> {
        self.renderer
            .as_ref()
            .ok_or_else(|| failure("the renderer is stopped"))
    }

    /// raylib finished its frame and its touch input is stopped.
    pub fn take_display(&mut self) -> Result<()> {
        if let Some(failures) = &mut self.failures {
            failures.drawing(true);
        }
        let result = self.renderer().and_then(|renderer| {
            let drm = self.drm.as_ref().ok_or_else(|| failure("no DRM fd"))?;
            renderer.start(drm.fd())
        });
        self.keep(result)?;
        self.drawing = true;
        self.next_tick = Instant::now();
        self.log_at = self.next_tick + LOG_EVERY;
        Ok(())
    }

    /// True when a recording was running and should go on in raylib.
    pub fn return_display(&mut self) -> Result<bool> {
        self.log_stats();
        let recording = self.is_recording();
        self.stop_recording();
        let result = self
            .renderer()
            .and_then(|renderer| renderer.yield_display(YIELD));
        self.keep(result)?;
        self.drawing = false;
        if let Some(failures) = &mut self.failures {
            failures.drawing(false);
        }
        Ok(recording)
    }

    /// Wait for the next 20 Hz tick. Returns early with an event that opens something.
    pub fn wait(&mut self) -> Result<Vec<Event>> {
        self.next_tick = (self.next_tick + TICK).max(Instant::now());
        let mut events = Vec::new();
        loop {
            let left = self.next_tick.saturating_duration_since(Instant::now());
            // Rounded up: a timeout of 0 ms would spin through the last one.
            let timeout =
                Duration::from_millis(u64::try_from(left.as_micros().div_ceil(1000)).unwrap_or(50));
            let result = self
                .renderer()
                .and_then(|renderer| renderer.wait_event(timeout));
            let event = match self.keep(result)? {
                None => break,
                Some((1, value)) => Event::Settings(value == 1),
                Some((2, _)) => Event::CarrotWeb,
                Some((3, value)) => {
                    return self.keep(Err(failure(format!("renderer failed ({value})"))))
                }
                Some((4, _)) => Event::Touched,
                Some((5, _)) => Event::Experimental,
                Some(_) => continue,
            };
            events.push(event);
            if event != Event::Experimental {
                break;
            }
        }
        if let Some(failures) = &mut self.failures {
            failures.tick();
        }
        if Instant::now() >= self.log_at {
            self.log_at += LOG_EVERY;
            self.log_stats();
        }
        Ok(events)
    }

    /// Mean draw time since the last call, in ms.
    pub fn draw_time(&mut self) -> Option<f32> {
        let stats = self.stats()?;
        let total = stats.frames as f64 * f64::from(stats.draw_ms_avg);
        let (frames, before) = std::mem::replace(&mut self.drawn, (stats.frames, total));
        let new = stats.frames.checked_sub(frames).filter(|new| *new > 0)?;
        Some(((total - before) / new as f64).max(0.0) as f32)
    }

    pub fn is_recording(&mut self) -> bool {
        let renderer = &self.renderer;
        self.recorder.active(|socket| record(renderer, socket))
    }
    pub fn start_recording(&mut self) {
        let renderer = &self.renderer;
        self.recorder.start(|socket| record(renderer, socket));
    }
    pub fn stop_recording(&mut self) {
        let renderer = &self.renderer;
        self.recorder.stop(|socket| record(renderer, socket));
    }

    fn stats(&self) -> Option<Stats> {
        self.renderer.as_ref()?.stats()
    }

    fn log_stats(&self) {
        if let Some(s) = self.stats() {
            log(
                Level::Info,
                format!(
                    "frames={} dropped={} draw_ms_avg={:.2} draw_ms_max={:.2} uneven={} delay_ms_avg={:.1} last_error={}",
                    s.frames, s.dropped, s.draw_ms_avg, s.draw_ms_max, s.uneven, s.delay_ms_avg, s.last_error
                ),
            );
        }
    }

    /// A failed call ends this renderer. The UI exits with the error and the
    /// manager starts it again, now with the legacy screen.
    fn keep<T>(&mut self, result: Result<T>) -> Result<T> {
        if let Err(Failure(reason)) = &result {
            let reason = reason.clone();
            log(
                Level::Error,
                format!("{reason}, restarting with the legacy UI"),
            );
            self.record_failure(&reason);
            self.stop(&reason);
        }
        result
    }

    /// The UI ends because of an error of its own.
    pub fn record_failure(&mut self, reason: &str) {
        if !std::mem::replace(&mut self.failed, true) {
            if let Some(failures) = &mut self.failures {
                failures.record(reason, false);
            }
        }
    }

    fn stop(&mut self, reason: &str) {
        self.drawing = false;
        let Some(renderer) = self.renderer.take() else {
            return;
        };
        if !renderer.stop(STOP) {
            // A stuck thread may hold EGL, and closing raylib would hang with it.
            if let Some(failures) = &mut self.failures {
                failures.record(&format!("{reason}, and the renderer did not stop"), true);
            }
            if let Err(error) = rustix::process::kill_process(
                rustix::process::getpid(),
                rustix::process::Signal::KILL,
            ) {
                log(Level::Error, format!("cannot end the UI: {error}"));
            }
        }
    }

    /// Must come before raylib closes.
    pub fn close(&mut self) {
        self.stop("closing");
        if let Some(failures) = self.failures.as_mut().filter(|_| !self.failed) {
            failures.finish();
        }
    }
}

fn record(renderer: &Option<Renderer>, socket: Option<std::os::fd::BorrowedFd<'_>>) -> Result<()> {
    renderer
        .as_ref()
        .ok_or_else(|| failure("the renderer is stopped"))?
        .record(socket)
}

impl Drop for Host {
    fn drop(&mut self) {
        self.close();
    }
}
