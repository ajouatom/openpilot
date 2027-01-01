use crate::{recovery::Recovery, recovery_prepare::Preparation, Error};
use openpilot_params::Params;
use openpilot_usbgpu::{
    hardware,
    model::{self, Paths},
};
use std::{
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc::{self, Receiver},
        Arc,
    },
    thread,
    time::Duration,
};

#[derive(Clone)]
pub struct Configuration {
    pub paths: Paths,
    pub devices: PathBuf,
    pub worker: PathBuf,
    pub cancelled: Arc<AtomicBool>,
}
impl Configuration {
    pub fn for_runtime(cancelled: Arc<AtomicBool>) -> Result<Self, Error> {
        Ok(Self {
            paths: Paths::for_runtime(
                &std::env::current_dir()?,
                std::env::var_os("USBGPU_ASSETS_ROOT")
                    .map(PathBuf::from)
                    .map_or_else(
                        || std::env::current_exe().map(|path| path.with_file_name("usbgpu-assets")),
                        Ok,
                    )?,
            )?,
            devices: hardware::SYSFS.into(),
            worker: std::env::current_exe()?.with_file_name("openpilot-usbgpu-worker"),
            cancelled,
        })
    }
    pub fn present(&self) -> Result<bool, Error> {
        Ok(openpilot_usbgpu::model_delivery::presence::present(
            &self.devices,
        ))
    }
}

/// Params that tell the screen, the web and selfdrived which model runs,
/// written in order by a thread of their own. Slow, full or broken storage
/// delays them, never the model that drives.
#[derive(Clone)]
pub struct Status(mpsc::Sender<(&'static str, String)>);
impl Status {
    #[must_use]
    pub fn new(params: Params) -> Self {
        let (send, receive) = mpsc::channel::<(&'static str, String)>();
        let writer = move || {
            if let Err(error) = background() {
                eprintln!("model status scheduling: {error}");
            }
            for (key, value) in receive {
                while let Err(error) = params.put(key, value.as_bytes()) {
                    eprintln!("{key} not written: {error}");
                    thread::sleep(Duration::from_secs(1));
                }
            }
        };
        let thread = thread::Builder::new().name("model-status".into());
        if let Err(error) = thread.spawn(writer) {
            eprintln!("model status unavailable: {error}");
        }
        Self(send)
    }
    pub fn put(&self, key: &'static str, value: String) {
        // Without the thread nobody is told; the model still drives.
        let _ = self.0.send((key, value));
    }
    pub fn flag(&self, key: &'static str, value: bool) {
        self.put(key, u8::from(value).to_string());
    }
    fn clear_activity(&self) {
        self.flag("UsbGpuActive", false);
        self.flag("UsbGpuLoading", false);
    }
    pub fn fail(&self) {
        self.clear_activity();
        self.flag("UsbGpuStartupFailed", true);
    }
    pub fn published(&self) {
        self.flag("UsbGpuActive", true);
        self.flag("UsbGpuLoading", false);
    }
}

/// Only the comma has the cores and the realtime frame thread to keep free.
fn background() -> std::io::Result<()> {
    if std::path::Path::new("/TICI").is_file() {
        crate::recovery_task::background_scheduling()?;
    }
    Ok(())
}

fn refresh_status(params: &Params, key: &str, value: bool) -> Result<(), Error> {
    let bytes = if value { b"1" } else { b"0" };
    // Read persisted bytes each time so external edits, deletion and failed writes
    // are retried, while unchanged status avoids durable Params synchronization.
    if params.get(key)?.as_deref() != Some(bytes.as_slice()) {
        params.put_bool(key, value)?;
    }
    Ok(())
}

/// Artifact admission hashes and parses the selected package. Keep both discovery
/// and periodic status refresh off the camera thread, including on first ignition.
pub fn monitor(
    config: Configuration,
    params: Params,
    status: Status,
    camera: [u32; 2],
) -> Result<Receiver<Recovery>, Error> {
    status.clear_activity();
    let (send, receive) = mpsc::channel();
    thread::Builder::new()
        .name("egpu-discovery".into())
        .spawn(move || {
            let run = || -> Result<(), Error> {
                background()?;
                let mut selected = false;
                while !config.cancelled.load(Ordering::Acquire) {
                    let present = config.present()?;
                    refresh_status(&params, "UsbGpuPresent", present)?;
                    if present {
                        refresh_status(&params, "UsbGpuHardwareSeen", true)?;
                    }
                    let path = model::compiled_path(&config.paths);
                    refresh_status(&params, "UsbGpuCompiled", path.is_some())?;
                    if present && !selected && !params.get_bool("UsbGpuStartupFailed")? {
                        if let Some(path) = path {
                            let preparation = Preparation::capture(
                                &path,
                                &config.worker,
                                &config.paths.assets,
                                &config.devices,
                                camera,
                            )?;
                            let mut recovery = Recovery::new(preparation)?;
                            recovery.policy.startup();
                            if send.send(recovery).is_err() {
                                return Ok(());
                            }
                            selected = true;
                        }
                    }
                    thread::sleep(Duration::from_secs(1));
                }
                Ok(())
            };
            if let Err(error) = run() {
                // The badge must not stay at "ready" when nothing will load.
                eprintln!("eGPU discovery failed: {error}");
                status.fail();
            }
        })?;
    Ok(receive)
}

#[test]
fn a_storage_that_cannot_be_written_only_delays_the_status() {
    let root = tempfile::tempdir().unwrap();
    let (stored, away) = (root.path().join("params"), root.path().join("away"));
    let params = Params::open(&stored, "d").unwrap();
    std::fs::rename(&stored, &away).unwrap();
    let status = Status::new(params);
    status.flag("UsbGpuStartupFailed", true);
    thread::sleep(Duration::from_millis(300));
    std::fs::rename(&away, &stored).unwrap();
    let read = |key: &str| std::fs::read_to_string(stored.join("d").join(key)).ok();
    for _ in 0..500 {
        if read("UsbGpuStartupFailed").is_some() {
            break;
        }
        thread::sleep(Duration::from_millis(10));
    }
    assert_eq!(read("UsbGpuStartupFailed").as_deref(), Some("1"));
}
