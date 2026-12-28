//! Observe delivery and record requests for the boot installer.
//! No GPU work, marker removal, or model payload reads belong here.
mod compile;

use super::{
    MAX_MODEL_SIZE, Manifest, ModelError, ModelFiles, json, lock_at, monotonic, valid_sha,
};
use crate::{Directory, ReadError, transfer::Staged};
use serde::Deserialize;
use serde_json::{Value, json};
use sha2::{Digest, Sha256};
use std::{io::Write, path::Path};

const LIMIT: u64 = 64 * 1024;
const REQUEST: &str = "retry_request.json";
const STATUS: &str = "status.json";

#[derive(Debug, Default)]
pub struct GpuStatus {
    pub phase: Option<String>,
    pub model: Option<String>,
    pub downloaded_bytes: Option<u64>,
    pub total_bytes: Option<u64>,
    pub blocked: bool,
    pub retry_pending: bool,
    pub retry_key: Option<String>,
    pub failure_phase: Option<String>,
    /// Why delivery stopped or is waiting. Never free text.
    pub error: Option<&'static str>,
    pub retry_seconds: Option<u32>,
    pub recovery: Option<Recovery>,
    /// Why this boot's worker failed. The caller knows whether it still applies.
    pub runtime_error: Option<&'static str>,
    pub block: Option<Block>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Block {
    /// The next full reboot repeats verification on its own.
    Restart,
    /// Verification must be requested first.
    Verify,
    /// No matching evidence, so it cannot be cleared here.
    Unknown,
}

/// Match runtime_failure_code in egpu_worker_progress.py.
fn runtime_error(text: &str) -> &'static str {
    let text = text.to_lowercase();
    if text.contains("pcie link not up") {
        "pcie"
    } else if text.contains("precompiled egpu worker timed out") {
        "timeout"
    } else if ["libusb", "bulk out", "bulk in", "input/output error"]
        .iter()
        .any(|marker| text.contains(marker))
    {
        "usb"
    } else {
        "runtime"
    }
}

/// The link supervisor's current attempt. Reports expire after three seconds.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Recovery {
    pub state: &'static str,
    pub reason: Option<&'static str>,
    pub attempts: Option<u32>,
    pub limit: Option<u32>,
    pub retry_seconds: Option<u32>,
}

const ERRORS: &[&str] = &[
    "dns",
    "clock",
    "network",
    "server",
    "certificate",
    "download",
    "storage",
    "install",
    "rejected",
    "runtime",
    "pcie",
    "timeout",
    "usb",
];

fn wall_time() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0.0, |now| now.as_secs_f64())
}

fn one_of(value: Option<&str>, allowed: &[&'static str]) -> Option<&'static str> {
    allowed.iter().find(|name| value == Some(**name)).copied()
}

fn seconds(value: Option<f64>) -> Option<u32> {
    value
        .filter(|n| (0.0..=3600.0).contains(n))
        .map(|n| n.ceil() as u32)
}

#[derive(Deserialize)]
struct Delivery {
    schema_version: u32,
    state: String,
    sha256: Option<String>,
    downloaded_bytes: Option<u64>,
    total_bytes: Option<u64>,
    error_code: Option<String>,
    started_at: Option<f64>,
    retry_in_seconds: Option<f64>,
    updated_at: Option<f64>,
}

const BUSY: &[&str] = &[
    "checking",
    "downloading",
    "verifying",
    "compiling",
    "waiting_for_network",
    "installing",
];

impl Delivery {
    fn read(cache: &Directory) -> Result<Option<(Self, Vec<u8>)>, ReadError> {
        let bytes = match cache.read(STATUS, LIMIT) {
            Ok(bytes) => bytes,
            Err(ReadError::MissingFile) => return Ok(None),
            Err(error) => return Err(error),
        };
        let status: Self = serde_json::from_slice(&bytes).map_err(|_| ReadError::Malformed)?;
        if status.schema_version != 1
            || !(BUSY.contains(&status.state.as_str())
                || matches!(
                    status.state.as_str(),
                    "ready" | "compiled" | "installed" | "waiting_for_ignition" | "error"
                ))
        {
            return Err(ReadError::Malformed);
        }
        Ok(Some((status, bytes)))
    }
}

fn active(cache: &Directory) -> Option<Manifest> {
    active_file(cache).map(|(model, _)| model)
}

fn active_file(cache: &Directory) -> Option<(Manifest, std::fs::Metadata)> {
    #[derive(Deserialize)]
    struct State {
        active: Active,
        previous: Option<Active>,
    }
    #[derive(Deserialize)]
    struct Active {
        #[serde(flatten)]
        model: Manifest,
        url: String,
    }
    let state = json::<State>(cache, "state.json", LIMIT).ok()?;
    // The installer discards the whole state if either manifest is malformed.
    let valid = |entry: &Active| entry.url.starts_with("https://") && entry.model.valid();
    if !valid(&state.active) || !state.previous.as_ref().is_none_or(valid) {
        return None;
    }
    let model = state.active.model;
    let (_, meta) = cache.open_regular(&model.cache_filename()).ok()?;
    (meta.len() == model.size).then_some((model, meta))
}

fn precompiled(cache: &Directory, model: &Manifest) -> Result<Directory, ReadError> {
    cache
        .child(Path::new("precompiled"))?
        .child(Path::new(&model.sha256))
}

struct SavedFailure {
    installed: Value,
    raw: Vec<u8>,
    failure: Value,
}

fn saved_failure(
    directory: &Directory,
    model: &Manifest,
    limit: u64,
) -> Result<SavedFailure, ReadError> {
    let installed: Value = json(directory, "installed.json", limit)?;
    let pickle = installed["pickle"]["sha256"]
        .as_str()
        .filter(|s| valid_sha(s))
        .ok_or(ReadError::Malformed)?;
    // Only legacy ONNX directories can differ from their pickle hash.
    let source = if model.filename.ends_with(".pkl") {
        if pickle != model.sha256 {
            return Err(ReadError::MissingFile);
        }
        "model_sha256"
    } else {
        "onnx_sha256"
    };
    if installed
        .get(source)
        .is_some_and(|v| v != model.sha256.as_str())
    {
        return Err(ReadError::MissingFile);
    }
    let raw = directory.read("last_failure.json", limit)?;
    let failure: Value = serde_json::from_slice(&raw).map_err(|_| ReadError::Malformed)?;
    if failure["pickle_sha256"] != pickle {
        return Err(ReadError::MissingFile);
    }
    Ok(SavedFailure {
        installed,
        raw,
        failure,
    })
}

struct Retry {
    directory: Directory,
    bytes: Vec<u8>,
}

impl Retry {
    fn save(&self) -> Result<(), ReadError> {
        let mut staged = Staged::new(&self.directory, REQUEST)?;
        staged.file.write_all(&self.bytes)?;
        staged.file.sync_all()?;
        staged.publish(true)?;
        if self.directory.read(REQUEST, LIMIT)? != self.bytes {
            return Err(ReadError::Io);
        }
        Ok(())
    }
}

impl ModelFiles {
    /// Match saved_failure in egpu_worker_progress.py across boots, regardless
    /// of the pending selection, delivery status or current rejection marker.
    /// Callers must redact free text and worker details before exporting.
    pub fn egpu_report(&self) -> Result<Value, ReadError> {
        let cache = Directory::open(&self.models)?;
        let model = active(&cache).ok_or(ReadError::MissingFile)?;
        let directory = precompiled(&cache, &model)?;
        let mut failure = saved_failure(&directory, &model, 32 * 1024)?.failure;
        if !failure["error"].is_string() || active(&cache).as_ref() != Some(&model) {
            return Err(ReadError::MissingFile);
        }
        let fields = failure.as_object_mut().ok_or(ReadError::Malformed)?;
        fields.retain(|key, _| {
            matches!(
                key.as_str(),
                "time"
                    | "phase"
                    | "rejected"
                    | "classification"
                    | "pickle_sha256"
                    | "error"
                    | "boot_id"
                    | "worker"
            )
        });
        Ok(json!({"model_id": model.model_id, "sha256": model.sha256, "failure": failure}))
    }

    pub fn egpu(&self) -> Result<GpuStatus, ReadError> {
        match Directory::open(&self.models) {
            Ok(dir) => self.gpu_snapshot(&dir).map(|(status, _)| status),
            Err(ReadError::MissingFile) => Ok(GpuStatus::default()),
            Err(error) => Err(error),
        }
    }

    pub fn request_retry(&self, expected: &str) -> Result<(), ModelError> {
        let cache = Directory::open(&self.models)?;
        let _lock = lock_at(&cache)?;
        let (status, candidate) = self.gpu_snapshot(&cache)?;
        if status.retry_key.as_deref() != Some(expected) {
            return Err(ModelError::Conflict);
        }
        // Preserve an unconsumed request across boot changes.
        if !status.retry_pending {
            candidate.ok_or(ModelError::Conflict)?.save()?;
        }
        Ok(())
    }

    fn gpu_snapshot(&self, cache: &Directory) -> Result<(GpuStatus, Option<Retry>), ReadError> {
        let mut status = GpuStatus::default();
        // During delivery, state.json can still name the previous download.
        // Neither the boot selection nor a .part file establishes an active manifest.
        let active = active(cache);
        let delivery = Delivery::read(cache)?.map(|(status, _)| status);
        let sha = match &delivery {
            Some(d) => d.sha256.as_deref(),
            None => active.as_ref().map(|m| m.sha256.as_str()),
        };
        let catalog = self.catalog()?;
        let entry = catalog
            .values()
            .find(|e| Some(e.egpu.sha256.as_str()) == sha);
        status.model = entry.map(|e| e.name.clone());
        let target = active
            .as_ref()
            .filter(|m| entry.is_some_and(|e| e.egpu == **m));
        let size = target.map(|m| m.size);
        status.total_bytes = delivery
            .as_ref()
            .and_then(|d| d.total_bytes)
            .or(size)
            .filter(|n| (1..=MAX_MODEL_SIZE).contains(n));
        status.downloaded_bytes = delivery
            .as_ref()
            .and_then(|d| d.downloaded_bytes)
            .or(size)
            .filter(|n| *n <= status.total_bytes.unwrap_or(MAX_MODEL_SIZE));
        if let Some(report) = &delivery {
            if matches!(report.state.as_str(), "error" | "waiting_for_network") {
                status.error = one_of(report.error_code.as_deref(), ERRORS);
            }
            // The installer writes this once, when its wait starts.
            if report.state == "waiting_for_network" {
                let elapsed = report
                    .updated_at
                    .map(|at| wall_time() - at)
                    .filter(|n| *n >= 0.0);
                status.retry_seconds = seconds(
                    report
                        .retry_in_seconds
                        .zip(elapsed)
                        .map(|(wait, elapsed)| (wait - elapsed).max(0.0)),
                );
            }
        }
        status.recovery = self.recovery();
        status.phase = delivery
            .map(|d| d.state)
            .filter(|phase| target.is_some() || BUSY.contains(&phase.as_str()) || phase == "error");
        let retry = target.and_then(|model| self.diagnostics(cache, model, &mut status));
        if status.retry_key.is_some() || status.retry_pending {
            // Aliases may share a payload. Only that payload's installer can consume the request.
            let selected = super::pending(
                Some(cache),
                super::EXTERNAL_FILE,
                super::DEFAULT_EXTERNAL,
                |id| catalog.get(id).is_some_and(|entry| !entry.retired),
            )?;
            if catalog.get(&selected).map(|entry| &entry.egpu) != target {
                status.retry_key = None;
                status.retry_pending = false;
                return Ok((status, None));
            }
        }
        Ok((status, retry))
    }

    fn recovery(&self) -> Option<Recovery> {
        #[derive(Deserialize)]
        struct Report {
            state: String,
            updated: f64,
            reason: Option<String>,
            attempts: Option<u32>,
            limit: Option<u32>,
            retry_in_seconds: Option<f64>,
        }
        let report = Directory::open(&self.root.join("dev/shm"))
            .and_then(|dir| json::<Report>(&dir, "carrot-egpu-recovery.json", LIMIT))
            .ok()?;
        let age = monotonic() - report.updated;
        if !(0.0..3.0).contains(&age) {
            return None;
        }
        Some(Recovery {
            state: one_of(
                Some(&report.state),
                &["waiting", "recovering", "ready", "stopped"],
            )?,
            reason: one_of(
                report.reason.as_deref(),
                &[
                    "not_retryable",
                    "attempts_exhausted",
                    "internal_delayed",
                    "cleanup_timeout",
                    "probe_failed",
                ],
            ),
            attempts: report.attempts,
            limit: report.limit.filter(|n| *n > 0),
            retry_seconds: seconds(report.retry_in_seconds.map(|n| (n - age).max(0.0))),
        })
    }

    fn recovering(&self, include_stopped: bool) -> bool {
        self.recovery()
            .is_some_and(|r| include_stopped || r.state != "stopped")
    }

    fn diagnostics(
        &self,
        cache: &Directory,
        model: &Manifest,
        status: &mut GpuStatus,
    ) -> Option<Retry> {
        let sha = &model.sha256;
        let directory = precompiled(cache, model).ok()?;
        let marker = directory.read("rejected", LIMIT);
        status.blocked = !matches!(marker, Err(ReadError::MissingFile));
        status.block = status.blocked.then_some(Block::Unknown);
        let SavedFailure {
            installed,
            raw,
            failure,
        } = saved_failure(&directory, model, LIMIT).ok()?;
        let pickle = installed["pickle"]["sha256"].as_str()?;
        let boot = self.boot_id().ok();
        let rejected = status.blocked
            && marker.as_deref().ok() == Some(pickle.as_bytes())
            && failure["rejected"] == true;
        let this_boot = boot
            .as_ref()
            .is_some_and(|id| failure["boot_id"] == id.as_str());
        if this_boot {
            status.runtime_error = failure["error"].as_str().map(runtime_error);
        }
        if rejected || this_boot {
            status.failure_phase = failure["phase"]
                .as_str()
                .filter(|p| matches!(*p, "load" | "boot_validation" | "inference"))
                .map(str::to_owned);
        }
        let runtime = installed["runtime"]["sha256"].as_str()?;
        if !rejected || !valid_sha(runtime) {
            return None;
        }
        status.block = Some(if failure["classification"] == "device_restart_required" {
            Block::Restart
        } else {
            Block::Verify
        });
        // Match egpu_rejection._binding, including whitespace in the raw failure file.
        let binding = json!({
            "pickle_sha256": pickle,
            "runtime_sha256": runtime,
            "failure_sha256": format!("{:x}", Sha256::digest(&raw)),
        });
        match directory.read(REQUEST, LIMIT) {
            Ok(data) => {
                status.retry_pending = serde_json::from_slice::<Value>(&data).is_ok_and(|v| {
                    v["binding"] == binding
                        && v["boot_id"].as_str().is_some_and(|id| !id.is_empty())
                })
            }
            Err(ReadError::MissingFile) => (),
            Err(_) => return None,
        }
        if status.phase.as_deref().is_some_and(|s| BUSY.contains(&s)) || self.recovering(false) {
            return None;
        }
        let bytes = serde_json::to_vec(&json!({"binding": binding, "boot_id": boot?})).ok()?;
        let key = Sha256::new()
            .chain_update(sha.as_bytes())
            .chain_update(&bytes)
            .finalize();
        status.retry_key = Some(format!("{key:x}"));
        Some(Retry { directory, bytes })
    }
}

#[cfg(test)]
mod tests;
