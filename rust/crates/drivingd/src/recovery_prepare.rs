//! Source-matched AMD-only preparation, called solely by the recovery worker.
use crate::{
    usb_model::{Controls, UsbModel},
    Error,
};
use openpilot_usbgpu::{
    client::Launch,
    model_delivery::{failure, presence},
    worker_artifact,
};
use std::{
    fs,
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex, PoisonError,
    },
    thread,
    time::{Duration, Instant},
};

/// Marks a load failure that every other load of this model would repeat.
pub const UNUSABLE: &str = "eGPU model unusable: ";

#[derive(Clone)]
pub struct Preparation {
    pub model: PathBuf,
    pub worker: PathBuf,
    pub assets: PathBuf,
    pub devices: PathBuf,
    pub camera: [u32; 2],
    pub identity_file: PathBuf,
    pub identity: serde_json::Value,
    pub asset_manifest_sha256: String,
    /// Where the running load is, for the line a user can read when it stops.
    step: Arc<Mutex<String>>,
}
impl Preparation {
    pub fn step(&self) -> String {
        self.step
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone()
    }
    fn at(&self, step: impl Into<String>) {
        *self.step.lock().unwrap_or_else(PoisonError::into_inner) = step.into();
    }
    pub fn capture(
        model: &Path,
        worker: &Path,
        assets: &Path,
        devices: &Path,
        camera: [u32; 2],
    ) -> Result<Self, Error> {
        let parent = model
            .parent()
            .ok_or(Error::Contract("recovery artifact has no parent"))?;
        let identity_file = if openpilot_usbgpu::local_artifact::is_local(model) {
            assets
                .join("local")
                .join(
                    model
                        .file_name()
                        .ok_or(Error::Contract("local model filename missing"))?,
                )
                .join("current.json")
        } else if parent.join("installed.json").exists() {
            parent.join("installed.json")
        } else {
            parent.join("native-provider.json")
        };
        let identity = serde_json::from_slice(&fs::read(&identity_file)?)
            .map_err(openpilot_usbgpu::Error::from)?;
        let binding = worker_artifact::bind(model, assets).map_err(|error| {
            openpilot_usbgpu::Error::Protocol(format!("native model assets: {error}"))
        })?;
        Ok(Self {
            model: model.to_owned(),
            worker: worker.to_owned(),
            assets: assets.to_owned(),
            devices: devices.to_owned(),
            camera,
            identity_file,
            identity,
            asset_manifest_sha256: binding.manifest_sha256().into(),
            step: Arc::default(),
        })
    }
    /// `startup`: the drive has not used the eGPU yet. carrot loads it at modeld
    /// start and uses whatever loads: the memory floor, the 50 ms limit and the
    /// AMD-only camera warp are its rules for background recovery only
    /// (egpu_recovery.py). The floor refused Light Speed 2 on the IONIQ 9 (comma
    /// four) on every drive. The other two refuse every model on a comma 3X,
    /// whose AMD warp takes 51 ms, and this load runs on the small cores.
    pub fn prepare(self, cancelled: Arc<AtomicBool>, startup: bool) -> Result<UsbModel, String> {
        let mut unusable = false;
        self.prepare_inner(cancelled, startup, &mut unusable)
            .map_err(|error| {
                if unusable {
                    format!("{UNUSABLE}{error}")
                } else {
                    error.to_string()
                }
            })
    }
    pub fn runtime_sha256(&self) -> &str {
        self.identity["runtime"]["sha256"]
            .as_str()
            .or_else(|| self.identity["runtime_archive_sha256"].as_str())
            .unwrap_or("")
    }
    fn prepare_inner(
        self,
        cancelled: Arc<AtomicBool>,
        startup: bool,
        unusable: &mut bool,
    ) -> Result<UsbModel, Error> {
        self.at("model files");
        let identity: serde_json::Value = serde_json::from_slice(&fs::read(&self.identity_file)?)
            .map_err(openpilot_usbgpu::Error::from)?;
        if identity != self.identity
            || self
                .model
                .parent()
                .is_none_or(|parent| parent.join("rejected").exists())
        {
            return Err(Error::Contract(
                "eGPU recovery artifact changed or rejected",
            ));
        }
        let available = mem_available(&fs::read_to_string("/proc/meminfo")?)
            .ok_or(Error::Contract("recovery MemAvailable missing"))?;
        if !startup && available < memory_floor(self.model.metadata()?.len()) {
            return Err(Error::Contract(
                "insufficient memory for background eGPU recovery",
            ));
        }
        let binding = worker_artifact::bind(&self.model, &self.assets).map_err(|error| {
            openpilot_usbgpu::Error::Protocol(format!("native model assets: {error}"))
        })?;
        if binding.manifest_sha256() != self.asset_manifest_sha256 {
            return Err(Error::Contract("eGPU recovery asset manifest changed"));
        }
        self.at("GPU load");
        let launch = Launch {
            worker: &self.worker,
            model: &self.model,
            camera: self.camera,
            timeout: if startup {
                openpilot_usbgpu::client::MAX_LOAD
            } else {
                openpilot_usbgpu::client::LOAD_INACTIVITY
            },
            cancelled: Arc::clone(&cancelled),
        };
        let mut model = if startup {
            UsbModel::launch_with_assets(launch, &binding)
        } else {
            UsbModel::launch_recovery_with_assets(launch, &binding)
        }
        .inspect_err(|error| {
            if let Error::UsbGpu(error) = error {
                if let Some(stage) = error.worker_snapshot().and_then(|v| v["stage"].as_str()) {
                    self.at(format!("GPU load ({stage})"));
                }
            }
            *unusable = matches!(error, Error::UsbGpu(error)
                if failure::load_rejects(error, self.runtime_sha256()));
        })?;
        // Not earlier: the load itself may reset the USB side.
        model.usb = presence::enumeration(&self.devices);
        let frames = vec![0; model.client.info.frame_size];
        let identity = [1., 0., 0., 0., 1., 0., 0., 0., 1.];
        let mut took = Vec::new();
        for index in 0..5 {
            self.at(format!("test calculation {}", index + 1));
            if cancelled.load(Ordering::Acquire) {
                return Err(openpilot_usbgpu::Error::Cancelled.into());
            }
            model.update(Controls {
                desire: 0,
                is_rhd: false,
                lateral_time: 0.2,
                longitudinal_time: 0.2,
                speed: 0.0,
            });
            // The client's limits are those of the drive: 20 s for the first
            // answer, 150 ms for every other. As there, the worker may hold
            // back one invalid output; it ends itself on the next one.
            let started = Instant::now();
            let held = model
                .infer_with_prepare([&frames, &frames], [identity, identity], false)?
                .is_none();
            took.push(started.elapsed().as_millis());
            let late = index >= 2 && started.elapsed() > Duration::from_millis(50);
            if !startup && (held || late) {
                return Err(Error::Contract("eGPU recovery probe was missing or late"));
            }
            let delay = Instant::now();
            while delay.elapsed() < Duration::from_millis(50) {
                if cancelled.load(Ordering::Acquire) {
                    return Err(openpilot_usbgpu::Error::Cancelled.into());
                }
                thread::sleep(Duration::from_millis(5));
            }
        }
        eprintln!("eGPU test calculations: {took:?} ms");
        model.reset_after_probe()?;
        self.at("waiting to take over");
        Ok(model)
    }
}
#[must_use]
pub fn memory_floor(model_bytes: u64) -> u64 {
    (2u64 << 30).max(model_bytes.saturating_mul(2).saturating_add(512 << 20))
}
#[must_use]
pub fn mem_available(value: &str) -> Option<u64> {
    let mut matches = value
        .lines()
        .filter_map(|line| line.strip_prefix("MemAvailable:"));
    let mut fields = matches.next()?.split_whitespace();
    let count = fields.next()?.parse::<u64>().ok()?;
    if fields.next() != Some("kB") || fields.next().is_some() || matches.next().is_some() {
        return None;
    }
    count.checked_mul(1024)
}
