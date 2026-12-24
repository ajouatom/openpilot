use super::{
    BUSY, Delivery, Directory, LIMIT, Manifest, ModelError, ModelFiles, ReadError, STATUS, Staged,
    active_file, json, lock_at, precompiled, valid_sha,
};
use crate::models::{DEFAULT_EXTERNAL, EXTERNAL_FILE, pending};
use serde_json::Value;
use sha2::{Digest, Sha256};
use std::{
    io::Write,
    os::unix::fs::MetadataExt,
    path::Path,
    time::{SystemTime, UNIX_EPOCH},
};

const WAITING: &str = "waiting_for_ignition";

struct Candidate {
    model: Manifest,
    revision: String,
    started_at: Option<f64>,
}

// A saved "compiled" phase can outlive the installation. Check the files
// used by precompiled_model.installed without loading the pickle or runtime.
fn installed(directory: &Directory, model: &Manifest) -> Result<bool, ReadError> {
    let info: Value = json(directory, "installed.json", LIMIT)?;
    let generic = match info["format"].as_str() {
        Some("comma-generic-onnx") => {
            if info["model_sha256"] != model.sha256 || info["pickle"]["sha256"] != model.sha256 {
                return Ok(false);
            }
            true
        }
        Some("comma-run-model") if info["onnx_sha256"] == model.sha256 => false,
        _ => return Ok(false),
    };
    if info["pickle"]["size"].as_u64() != Some(directory.open_regular("model.pkl")?.1.len()) {
        return Ok(false);
    }
    let hash = info["runtime"]["sha256"]
        .as_str()
        .filter(|value| valid_sha(value))
        .ok_or(ReadError::Malformed)?;
    let name = format!("runtime-{}", &hash[..16]);
    if info["runtime_directory"] != name {
        return Ok(false);
    }
    let runtime = directory.child(Path::new(&name))?;
    runtime
        .child(Path::new("tinygrad"))?
        .open_regular("__init__.py")?;
    if generic {
        runtime
            .child(Path::new("examples"))?
            .child(Path::new("openpilot"))?
            .open_regular("compile_warp.py")?;
    } else {
        runtime.open_regular("model_runtime.py")?;
    }
    Ok(true)
}

impl ModelFiles {
    fn compile_candidate(&self, cache: &Directory) -> Result<Candidate, ModelError> {
        let (model, payload) = active_file(cache).ok_or(ModelError::Conflict)?;
        let catalog = self.catalog()?;
        let selected = pending(Some(cache), EXTERNAL_FILE, DEFAULT_EXTERNAL, |id| {
            catalog.get(id).is_some_and(|entry| !entry.retired)
        })?;
        if catalog.get(&selected).map(|entry| &entry.egpu) != Some(&model) || self.recovering(true)
        {
            return Err(ModelError::Conflict);
        }

        let mut revision = Sha256::new().chain_update(
            json!([
                self.boot_id()?,
                selected,
                model.model_id,
                model.filename,
                model.size,
                model.sha256,
                payload.dev(),
                payload.ino(),
                payload.ctime(),
                payload.ctime_nsec()
            ])
            .to_string(),
        );
        let mut started_at = None;
        let mut retry_error = false;
        if let Some((status, raw)) = Delivery::read(cache)? {
            if status.sha256.as_deref() != Some(&model.sha256)
                || BUSY.contains(&status.state.as_str())
                || status.error_code.as_deref() == Some("rejected")
            {
                return Err(ModelError::Conflict);
            }
            if status.state == WAITING {
                started_at = status.started_at.filter(|time| *time > 0.0);
            }
            // Python permits retrying a same-model delivery error, even
            // when an older installation is still on disk.
            retry_error = status.state == "error";
            revision.update(raw);
        }
        match precompiled(cache, &model) {
            Ok(dir) => {
                if !matches!(dir.open_regular("rejected"), Err(ReadError::MissingFile)) {
                    return Err(ModelError::Conflict);
                }
                if !retry_error {
                    match installed(&dir, &model) {
                        Ok(true) => return Err(ModelError::Conflict),
                        Ok(false) | Err(ReadError::MissingFile) => (),
                        Err(error) => return Err(error.into()),
                    }
                }
            }
            Err(ReadError::MissingFile) => (),
            Err(error) => return Err(error.into()),
        }
        if !retry_error && model.filename.ends_with(".onnx") {
            // Legacy local builds live next to model_catalog in modeld/models.
            let parent = self.catalog.parent().ok_or(ReadError::InvalidPath)?;
            let name = format!(
                "big_driving_{}_tinygrad.pkl.chunkmanifest",
                &model.sha256[..16]
            );
            match Directory::open(&parent.join("models")).and_then(|dir| dir.open_regular(&name)) {
                Ok(_) => return Err(ModelError::Conflict),
                Err(ReadError::MissingFile) => (),
                Err(error) => return Err(error.into()),
            }
        }
        Ok(Candidate {
            model,
            revision: format!("{:x}", revision.finalize()),
            started_at,
        })
    }

    /// Opaque confirmation for this boot, next-boot selection and delivery.
    /// The caller checks live hardware power and driving state.
    pub fn compile_revision(&self) -> Result<String, ModelError> {
        Ok(self
            .compile_candidate(&Directory::open(&self.models)?)?
            .revision)
    }

    /// Publish the boot handoff only. The caller owns the reboot request.
    pub fn prepare_compile(&self, expected: &str) -> Result<(), ModelError> {
        let cache = Directory::open(&self.models)?;
        let _lock = lock_at(&cache)?;
        let candidate = self.compile_candidate(&cache)?;
        if candidate.revision != expected {
            return Err(ModelError::Conflict);
        }
        let model = candidate.model;
        let now = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_err(|_| ReadError::Io)?
            .as_secs_f64();
        let status = json!({
            "schema_version": 1, "state": WAITING, "model_id": model.model_id, "sha256": model.sha256,
            "downloaded_bytes": model.size, "total_bytes": model.size,
            "started_at": candidate.started_at.unwrap_or(now), "updated_at": now,
            "detail": "restart requested; compilation will begin during boot",
        });
        let bytes = format!("{status}\n");
        let mut staged = Staged::new(&cache, STATUS).map_err(ReadError::from)?;
        staged
            .file
            .write_all(bytes.as_bytes())
            .map_err(ReadError::from)?;
        staged.file.sync_all().map_err(ReadError::from)?;
        // Delivery can replace status.json without holding the selection lock.
        if self.compile_candidate(&cache)?.revision != expected {
            return Err(ModelError::Conflict);
        }
        staged.publish(true).map_err(ReadError::from)?;
        if cache.read(STATUS, LIMIT)? != bytes.as_bytes() {
            return Err(ModelError::Conflict);
        }
        Ok(())
    }
}
