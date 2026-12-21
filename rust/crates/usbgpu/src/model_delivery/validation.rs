//! Device-local validation receipts bound to the actual native execution provider.
use super::{sha256, Error};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::{fs, io::Write, path::Path};

#[derive(Serialize, Deserialize)]
pub struct Device {
    pub device: String,
    pub machine_id: String,
    pub os: String,
    pub kernel: String,
    pub machine: String,
}
impl Device {
    pub fn read(root: &Path) -> Result<Self, Error> {
        let device = fs::read_to_string(root.join("sys/firmware/devicetree/base/model"))?;
        Ok(Self {
            device: device
                .trim_matches('\0')
                .split("comma ")
                .last()
                .unwrap_or("")
                .to_owned(),
            machine_id: fs::read_to_string(root.join("etc/machine-id"))?
                .trim()
                .to_owned(),
            os: fs::read_to_string(root.join("VERSION"))?.trim().to_owned(),
            kernel: fs::read_to_string(root.join("proc/sys/kernel/osrelease"))?
                .trim()
                .to_owned(),
            machine: std::env::consts::ARCH.into(),
        })
    }
}

#[must_use]
pub fn cameras(device: &str) -> Vec<[u32; 2]> {
    match device {
        "mici" => vec![[1344, 760]],
        "tici" | "tizi" => vec![[1928, 1208]],
        _ => vec![[1928, 1208], [1344, 760]],
    }
}

const FRAME_SOURCES: [&str; 7] = [
    "precompiled_worker.py",
    "egpu_frame.py",
    "egpu_output_recovery.py",
    "egpu_worker_progress.py",
    "output_validation.py",
    "generic_model_runtime.py",
    "local_gpu_warp.py",
];

pub struct Provider<'a> {
    pub worker: &'a Path,
    pub runner: &'a Path,
    pub manifest_sha256: &'a str,
}

/// Unknown device/OS identity disables reuse, preserving the source fallback.
///
/// # Errors
/// Missing or unreadable provider inputs must not issue a reusable receipt.
pub fn key(
    model: &Path,
    device: &Device,
    provider: &Provider<'_>,
) -> Result<Option<String>, Error> {
    if !matches!(device.device.as_str(), "mici" | "tici" | "tizi")
        || device.machine_id.is_empty()
        || device.os.is_empty()
    {
        return Ok(None);
    }
    let catalog = if crate::local_artifact::is_local(model) {
        crate::local_artifact::validation::identity(model)?
    } else {
        super::packaged::identity(model)?
    };
    let mut identity = serde_json::json!({"schema":2,"catalog":catalog,"device":device,"camera_sizes":cameras(&device.device),
        "provider":{"kind":"native-usbgpu","worker_sha256":sha256(provider.worker)?,"runner_sha256":sha256(provider.runner)?,
            "assets_manifest_sha256":provider.manifest_sha256}});
    // A successful native probe cannot validate a different tinygrad adapter.
    if let Some((script, repository)) = crate::client::python_worker(provider.worker, model) {
        let backend = &mut identity["provider"];
        backend["kind"] = "pinned-tinygrad".into();
        backend["frame_bridge"] =
            sha256(&provider.worker.with_file_name("libcarrot_egpu.so"))?.into();
        for name in FRAME_SOURCES {
            backend[name] = sha256(&script.with_file_name(name))?.into();
        }
        backend["runtime_diagnostics"] =
            sha256(&repository.join("openpilot/common/runtime_diagnostics.py"))?.into();
    }
    Ok(Some(format!(
        "{:x}",
        Sha256::digest(serde_json::to_vec(&identity)?)
    )))
}

pub fn cached(model: &Path, key: Option<&str>) -> bool {
    let Some(key) = key else {
        return false;
    };
    if crate::local_artifact::is_local(model) {
        return crate::local_artifact::validation::cached(model, key);
    }
    let Some(root) = model.parent() else {
        return false;
    };
    if root.join("rejected").exists() {
        return false;
    }
    let Ok(bytes) = fs::read(root.join("boot_validation.json")) else {
        return false;
    };
    serde_json::from_slice::<serde_json::Value>(&bytes)
        .is_ok_and(|value| value == serde_json::json!({"key":key}))
}

pub fn save(model: &Path, key: Option<&str>) -> Result<(), Error> {
    let Some(key) = key else {
        return Ok(());
    };
    if crate::local_artifact::is_local(model) {
        return Ok(crate::local_artifact::validation::save(model, key)?);
    }
    let root = model
        .parent()
        .ok_or_else(|| Error::Invalid("installed model has no directory".into()))?;
    let mut staging = tempfile::Builder::new()
        .prefix("boot-validation-")
        .tempfile_in(root)?;
    serde_json::to_writer(&mut staging, &serde_json::json!({"key":key}))?;
    staging.flush()?;
    staging.as_file().sync_all()?;
    staging
        .persist(root.join("boot_validation.json"))
        .map_err(|error| error.error)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn changing_the_frame_bridge_requires_a_new_probe() -> Result<(), Error> {
        let root = tempfile::tempdir()?;
        let repository = root.path();
        let worker = repository.join("rust/bin/openpilot-usbgpu-worker");
        let adapter = repository.join("openpilot/selfdrive/modeld");
        let common = repository.join("openpilot/common");
        let model = repository.join("model.pkl");
        let bridge = worker.with_file_name("libcarrot_egpu.so");
        fs::create_dir_all(worker.parent().unwrap())?;
        fs::create_dir_all(&adapter)?;
        fs::create_dir_all(&common)?;
        fs::create_dir(repository.join("runtime-0000"))?;
        fs::write(&worker, b"test")?;
        fs::write(
            repository.join("installed.json"),
            br#"{"runtime_directory":"runtime-0000"}"#,
        )?;
        let device = Device {
            device: "mici".into(),
            machine_id: "fixture".into(),
            os: "test".into(),
            kernel: "test".into(),
            machine: "test".into(),
        };
        let provider = Provider {
            worker: &worker,
            runner: &worker,
            manifest_sha256: "manifest",
        };
        let probe = || key(&model, &device, &provider);
        let native = probe()?.unwrap();
        for name in FRAME_SOURCES {
            fs::write(adapter.join(name), b"test")?;
        }
        fs::write(common.join("runtime_diagnostics.py"), b"test")?;
        assert!(probe().is_err());
        fs::write(&bridge, b"first")?;
        let first = probe()?.unwrap();
        assert_ne!(native, first);
        fs::write(&bridge, b"second")?;
        assert_ne!(probe()?.unwrap(), first);
        Ok(())
    }
}
