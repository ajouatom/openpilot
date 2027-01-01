//! A previous boot's recoverable failure permits revalidation, never a receipt.
use super::{
    gpu_bootloader_timeout, gpu_mapping_timeout, gpu_restart_failure, gpu_transport_failure,
    gpu_unreachable, gpu_usb_link_failure,
};
use serde_json::{json, Value};
use sha2::{Digest, Sha256};
use std::{fs, io::Read, path::Path};

#[must_use]
pub fn retry_rejection(root: &Path, digest: &str, current_boot: &str) -> bool {
    let Some(failure) = fs::read(root.join("last_failure.json"))
        .ok()
        .and_then(|v| serde_json::from_slice::<Value>(&v).ok())
    else {
        return false;
    };
    let phase = failure["phase"].as_str().unwrap_or("");
    let boot = failure["boot_id"].as_str().unwrap_or("");
    let Some(detail) = failure["error"].as_str() else {
        return false;
    };
    if failure["rejected"] != true
        || failure["pickle_sha256"] != digest
        || !matches!(phase, "load" | "boot_validation" | "inference")
        || boot.is_empty()
        || current_boot.is_empty()
        || boot == current_boot
    {
        return false;
    }
    // An unreachable GPU (TLP Unsupported Request) was recorded as a model
    // defect before b88eed0c7; lift those quarantines on the next boot too.
    if gpu_transport_failure(detail)
        || gpu_bootloader_timeout(detail, phase)
        || gpu_mapping_timeout(detail, phase)
        || gpu_unreachable(detail)
    {
        return true;
    }
    let manifest = fs::read(root.join("installed.json"))
        .or_else(|error| {
            if error.kind() == std::io::ErrorKind::NotFound {
                fs::read(root.join("native-provider.json"))
            } else {
                Err(error)
            }
        })
        .ok()
        .and_then(|v| serde_json::from_slice::<Value>(&v).ok());
    if manifest.as_ref().is_some_and(|v| {
        let runtime = v["runtime"]["sha256"]
            .as_str()
            .or_else(|| v["runtime_archive_sha256"].as_str())
            .unwrap_or("");
        v["pickle"]["sha256"] == digest
            && (gpu_usb_link_failure(detail, runtime) || gpu_restart_failure(detail, runtime))
    }) {
        return true;
    }
    if phase != "inference" {
        return false;
    }
    let terminal = detail.trim_end().rsplit('\n').next().unwrap_or("");
    if matches!(
        terminal,
        "ValueError: invalid precompiled model output"
            | "ValueError: non-finite model output"
            | "non-finite model output"
    ) {
        return true;
    }
    let Some((name, message)) = terminal.split_once(": ") else {
        return false;
    };
    let mut parts = name.split('.').peekable();
    while let Some(part) = parts.next() {
        if parts.peek().is_none() {
            return !message.is_empty()
                && matches!(part, "NonFiniteModelOutput" | "RepeatedInvalidModelOutput");
        }
        let mut chars = part.chars();
        if !chars
            .next()
            .is_some_and(|v| v.is_ascii_alphabetic() || v == '_')
            || !chars.all(|v| v.is_alphanumeric() || v == '_')
        {
            return false;
        }
    }
    false
}

/// `egpu_rejection.py`: what a person asked for on the web, used once by the
/// installer of a later boot. Neither side removes a rejection marker here.
const REQUEST: &str = "retry_request.json";

fn read_small(path: &Path) -> Option<Vec<u8>> {
    let mut data = Vec::new();
    fs::File::open(path)
        .ok()?
        .take(65537)
        .read_to_end(&mut data)
        .ok()?;
    (data.len() <= 65536).then_some(data)
}

/// (binding, installed manifest, failure) of a matching rejection.
fn binding(root: &Path) -> Option<(Value, Value, Value)> {
    let manifest: Value =
        serde_json::from_slice(&read_small(&root.join("installed.json"))?).ok()?;
    let raw = read_small(&root.join("last_failure.json"))?;
    let failure: Value = serde_json::from_slice(&raw).ok()?;
    let sha = manifest["pickle"]["sha256"].as_str()?;
    if read_small(&root.join("rejected"))? != sha.as_bytes()
        || failure["pickle_sha256"] != sha
        || failure["rejected"] != true
    {
        return None;
    }
    let binding = json!({
        "pickle_sha256": sha,
        "runtime_sha256": manifest["runtime"]["sha256"].as_str()?,
        "failure_sha256": format!("{:x}", Sha256::digest(&raw)),
    });
    Some((binding, manifest, failure))
}

#[must_use]
pub fn rejection_status(root: &Path, current_boot: &str) -> Value {
    if !root.join("rejected").exists() {
        return json!({"blocked": false});
    }
    let mut result = json!({"blocked": true, "retry_pending": false, "can_request": false,
        "reason": "diagnostics_missing"});
    let Some((binding, manifest, failure)) = binding(root) else {
        return result;
    };
    let error = failure["error"].as_str().unwrap_or("");
    let runtime = manifest["runtime"]["sha256"].as_str().unwrap_or("");
    let automatic = failure["boot_id"].as_str().is_some_and(|v| !v.is_empty())
        && matches!(
            failure["phase"].as_str(),
            Some("load" | "boot_validation" | "inference")
        )
        && gpu_restart_failure(error, runtime);
    let summary = error.trim().lines().last().unwrap_or("");
    let start = summary
        .char_indices()
        .rev()
        .nth(599)
        .map_or(0, |(index, _)| index);
    result["can_request"] = json!(!current_boot.is_empty());
    result["phase"] = failure["phase"].clone();
    result["error"] = json!(&summary[start..]);
    result["reason"] = json!(if automatic {
        "device_restart_required"
    } else {
        "verification_required"
    });
    result["retry_pending"] = json!(read_small(&root.join(REQUEST))
        .and_then(|data| serde_json::from_slice::<Value>(&data).ok())
        .is_some_and(|request| request["binding"] == binding
            && request["boot_id"].as_str().is_some_and(|v| !v.is_empty())));
    result
}

pub fn request_retry(root: &Path, current_boot: &str) -> std::io::Result<()> {
    let Some((binding, _, _)) = binding(root) else {
        return Err(std::io::Error::other("rejection identity does not match"));
    };
    if current_boot.is_empty() {
        return Err(std::io::Error::other("current boot identity unavailable"));
    }
    let temporary = root.join("retry_request.json.tmp");
    fs::write(
        &temporary,
        json!({"binding": binding, "boot_id": current_boot}).to_string(),
    )?;
    fs::rename(temporary, root.join(REQUEST))
}

/// True once, on a later boot, for the artifacts the request was made for.
/// The request is removed before any download or GPU work.
#[must_use]
pub fn consume_retry_request(root: &Path, pickle: &str, runtime: &str, current_boot: &str) -> bool {
    let Some(request) =
        read_small(&root.join(REQUEST)).and_then(|v| serde_json::from_slice::<Value>(&v).ok())
    else {
        return false;
    };
    let Some((binding, _, _)) = binding(root) else {
        return false;
    };
    !current_boot.is_empty()
        && request["boot_id"]
            .as_str()
            .is_some_and(|boot| !boot.is_empty() && boot != current_boot)
        && request["binding"] == binding
        && binding["pickle_sha256"] == pickle
        && binding["runtime_sha256"] == runtime
        && fs::remove_file(root.join(REQUEST)).is_ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_web_request_allows_one_later_boot_to_verify_again() {
        let root = tempfile::tempdir().unwrap();
        let root = root.path();
        assert_eq!(rejection_status(root, "a"), json!({"blocked": false}));
        fs::write(root.join("rejected"), "p").unwrap();
        assert_eq!(rejection_status(root, "a")["reason"], "diagnostics_missing");
        assert!(request_retry(root, "a").is_err());
        fs::write(
            root.join("installed.json"),
            r#"{"pickle":{"sha256":"p"},"runtime":{"sha256":"r"}}"#,
        )
        .unwrap();
        fs::write(
            root.join("last_failure.json"),
            r#"{"pickle_sha256":"p","rejected":true,"phase":"load","boot_id":"a","error":"x\nValueError: bad"}"#,
        )
        .unwrap();
        let status = rejection_status(root, "a");
        assert_eq!(status["reason"], "verification_required");
        assert_eq!(status["error"], "ValueError: bad");
        assert_eq!(status["can_request"], true);
        assert_eq!(status["retry_pending"], false);
        request_retry(root, "a").unwrap();
        assert_eq!(rejection_status(root, "a")["retry_pending"], true);
        assert!(!consume_retry_request(root, "p", "r", "a"), "same boot");
        assert!(!consume_retry_request(root, "p", "other", "b"));
        assert!(consume_retry_request(root, "p", "r", "b"));
        assert!(!consume_retry_request(root, "p", "r", "c"), "only once");
        assert!(root.join("rejected").exists());
    }
}
