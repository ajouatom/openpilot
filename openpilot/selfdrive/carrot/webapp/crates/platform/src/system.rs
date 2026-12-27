//! The host supplies the system, model storage and catalog roots. Reads never
//! initialize storage or accept a filename from an HTTP request.
use crate::{
    Directory, ReadError,
    models::{ModelFiles, internal_name},
};
use serde::Deserialize;
use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
};

pub struct SystemFiles {
    root: PathBuf,
    models: PathBuf,
    catalog: PathBuf,
}

#[derive(Deserialize)]
struct BootSelection {
    boot: String,
    selected: String,
}
#[derive(Deserialize)]
struct CatalogEntry {
    name: String,
}

fn text(bytes: &[u8]) -> Result<&str, ReadError> {
    let value = std::str::from_utf8(bytes)
        .map_err(|_| ReadError::Malformed)?
        .trim_end_matches('\0')
        .trim();
    if value.is_empty() || value.contains(char::is_control) {
        return Err(ReadError::Malformed);
    }
    Ok(value)
}

impl SystemFiles {
    pub fn new(root: &Path, models: &Path, catalog: &Path) -> Self {
        Self {
            root: root.into(),
            models: models.into(),
            catalog: catalog.into(),
        }
    }

    pub fn device_type(&self) -> Result<String, ReadError> {
        Self::device_type_at(&self.root)
    }

    pub fn device_type_at(root: &Path) -> Result<String, ReadError> {
        let data =
            Directory::open(&root.join("sys/firmware/devicetree/base"))?.read("model", 256)?;
        let name = text(&data)?
            .rsplit("comma ")
            .next()
            .unwrap_or_default()
            .trim();
        if name.is_empty() {
            return Err(ReadError::Malformed);
        }
        Ok(name.to_owned())
    }

    pub fn serial(&self) -> Result<Option<String>, ReadError> {
        let data = Directory::open(&self.root.join("proc"))?.read("cmdline", 16384)?;
        // Never return or log the rest of the boot command line.
        let line = std::str::from_utf8(&data).map_err(|_| ReadError::Malformed)?;
        line.split_ascii_whitespace()
            .find_map(|arg| arg.strip_prefix("androidboot.serialno="))
            .map(|serial| text(serial.as_bytes()).map(str::to_owned))
            .transpose()
    }

    pub fn uptime_seconds(&self) -> Result<u64, ReadError> {
        let data = Directory::open(&self.root.join("proc"))?.read("uptime", 128)?;
        let seconds = text(&data)?
            .split_ascii_whitespace()
            .next()
            .and_then(|v| v.parse::<f64>().ok())
            .and_then(|v| std::time::Duration::try_from_secs_f64(v).ok())
            .ok_or(ReadError::Malformed)?;
        Ok(seconds.as_secs())
    }

    pub fn boot_time(&self) -> Result<u64, ReadError> {
        let data = Directory::open(&self.root.join("proc"))?.read("stat", 64 * 1024)?;
        std::str::from_utf8(&data)
            .map_err(|_| ReadError::Malformed)?
            .lines()
            .find_map(|line| line.strip_prefix("btime "))
            .and_then(|value| value.trim().parse::<u64>().ok())
            // Unix seconds through year 9999. Never display an unset clock as 1970.
            .filter(|ts| (1..=253_402_300_799).contains(ts))
            .ok_or(ReadError::Malformed)
    }

    pub fn boot_id(root: &Path) -> Result<String, ReadError> {
        let mut dir = Directory::open(root)?;
        for child in ["proc", "sys", "kernel", "random"] {
            dir = dir.child(Path::new(child))?;
        }
        Ok(text(&dir.read("boot_id", 128)?)?.to_owned())
    }

    /// Same rule as modeld's usbgpu_present: the bridge at SuperSpeed.
    pub fn gpu_present(root: &Path) -> bool {
        let Ok(devices) = std::fs::read_dir(root.join("sys/bus/usb/devices")) else {
            return false;
        };
        devices.flatten().any(|device| {
            let read = |name| std::fs::read_to_string(device.path().join(name)).unwrap_or_default();
            let id = |name| u16::from_str_radix(read(name).trim(), 16).ok();
            matches!(
                (id("idVendor"), id("idProduct")),
                (Some(0xadd1 | 0x3801), Some(0x0001))
            ) && read("speed")
                .trim()
                .parse::<f64>()
                .is_ok_and(|mbps| mbps >= 5000.0)
        })
    }

    /// Whether the external model drives, or will. `gpu` is modeld's own flag for
    /// this drive. Without one, the attached hardware decides.
    pub fn external_model(&self, gpu: Option<bool>) -> bool {
        if gpu == Some(true) {
            return true;
        }
        let models = ModelFiles::new(&self.root, &self.models, &self.catalog);
        models.jetlink().is_some_and(|host| host.active)
            || gpu.is_none()
                && (Self::gpu_present(&self.root)
                    || models.library().is_ok_and(|library| library.jetson_fresh))
    }

    /// boot-selection.json is frozen at launch. Pending preferences can differ.
    pub fn boot_model(&self, external: bool) -> Result<Option<String>, ReadError> {
        if !external {
            // Known only after the first drive since the start of openpilot.
            let files = ModelFiles::new(&self.root, &self.models, &self.catalog);
            let (running, _) = files.internal_status();
            return Ok(running.map(|id| internal_name(&id).to_owned()));
        }
        let selection = Directory::open(&self.models)?.read("boot-selection.json", 64 * 1024)?;
        let selection: BootSelection =
            serde_json::from_slice(&selection).map_err(|_| ReadError::Malformed)?;
        if selection.boot != Self::boot_id(&self.root)? {
            return Ok(None);
        }
        let catalog = Directory::open(&self.catalog)?.read("catalog.json", 512 * 1024)?;
        let catalog: BTreeMap<String, CatalogEntry> =
            serde_json::from_slice(&catalog).map_err(|_| ReadError::Malformed)?;
        let model = catalog
            .get(&selection.selected)
            .ok_or(ReadError::Malformed)?;
        Ok(Some(text(model.name.as_bytes())?.to_owned()))
    }

    pub fn modem(root: &Path) -> Result<Vec<u8>, ReadError> {
        Directory::open(&root.join("dev/shm"))?.read("modem", 64 * 1024)
    }

    pub fn last_update(data_root: &Path) -> Result<Option<String>, ReadError> {
        // Written by git_state.py using atomic replacement. Do not lock unrelated settings.
        #[derive(Deserialize)]
        struct GitState {
            git_pull_time: Option<u64>,
        }
        let bytes = Directory::open(data_root)?
            .child(Path::new("state"))?
            .read("git.json", 512 * 1024)?;
        let state: GitState = serde_json::from_slice(&bytes).map_err(|_| ReadError::Malformed)?;
        Ok(state
            .git_pull_time
            .filter(|ts| *ts > 0)
            .map(|ts| ts.to_string()))
    }
}

#[test]
fn a_gpu_counts_only_at_full_speed() {
    use std::fs;
    let id = getrandom::u64().unwrap();
    let system = std::env::temp_dir().join(format!("carrot-usb-{id:016x}"));
    assert!(!SystemFiles::gpu_present(&system));
    let device = system.join("sys/bus/usb/devices/2-1");
    fs::create_dir_all(&device).unwrap();
    let put = |name, text| fs::write(device.join(name), text).unwrap();
    put("idVendor", "add1\n");
    put("idProduct", "0001\n");
    assert!(!SystemFiles::gpu_present(&system));
    for (speed, present) in [("480\n", false), ("5000\n", true), ("20000\n", true)] {
        put("speed", speed);
        assert_eq!(SystemFiles::gpu_present(&system), present, "{speed}");
    }
    put("idVendor", "1d6b\n");
    assert!(!SystemFiles::gpu_present(&system));
    fs::remove_dir_all(system).unwrap();
}
