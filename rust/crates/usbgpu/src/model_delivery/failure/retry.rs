//! A previous boot's recoverable failure permits revalidation, never a receipt.
use super::{gpu_bootloader_timeout, gpu_transport_failure, gpu_unreachable, gpu_usb_link_failure};
use serde_json::Value;
use sha2::{Digest, Sha256};
use std::{fs, path::Path};

/// Carrot Web's one-shot request (`retry_request.json`): it names exactly this
/// failure and an earlier boot. Port of carrot's `consume_retry_request`.
fn requested(root: &Path, digest: &str, current_boot: &str) -> bool {
    let read = |name: &str| {
        fs::read(root.join(name))
            .ok()
            .filter(|bytes| bytes.len() <= 65536)
    };
    let json = |bytes: &[u8]| serde_json::from_slice::<Value>(bytes).ok();
    let check = || {
        let request = json(&read("retry_request.json")?)?;
        let installed = json(&read("installed.json")?)?;
        let failure = read("last_failure.json")?;
        let hash = format!("{:x}", Sha256::digest(&failure));
        let binding = &request["binding"];
        let boot = request["boot_id"].as_str()?;
        (!boot.is_empty()
            && !current_boot.is_empty()
            && boot != current_boot
            && installed["pickle"]["sha256"] == digest
            && binding["pickle_sha256"] == digest
            && installed["runtime"]["sha256"].is_string()
            && binding["runtime_sha256"] == installed["runtime"]["sha256"]
            && binding["failure_sha256"] == hash.as_str()
            && json(&failure)?["rejected"] == true)
            .then_some(())
    };
    // Consumed before any download or GPU work, so a failure is not repeated.
    check().is_some() && fs::remove_file(root.join("retry_request.json")).is_ok()
}

#[must_use]
pub fn retry_rejection(root: &Path, digest: &str, current_boot: &str) -> bool {
    if requested(root, digest, current_boot) {
        return true;
    }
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
        v["pickle"]["sha256"] == digest
            && gpu_usb_link_failure(
                detail,
                v["runtime"]["sha256"]
                    .as_str()
                    .or_else(|| v["runtime_archive_sha256"].as_str())
                    .unwrap_or(""),
            )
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_request_lifts_one_rejection_once_on_the_next_boot() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path();
        let failure = br#"{"rejected":true,"pickle_sha256":"aa","phase":"load","error":"bad model","boot_id":"one"}"#;
        fs::write(root.join("last_failure.json"), failure).unwrap();
        fs::write(
            root.join("installed.json"),
            r#"{"pickle":{"sha256":"aa"},"runtime":{"sha256":"bb"}}"#,
        )
        .unwrap();
        let ask = |hash: &str| {
            let request = serde_json::json!({
                "boot_id": "one",
                "binding": {"pickle_sha256": "aa", "runtime_sha256": "bb", "failure_sha256": hash},
            });
            fs::write(root.join("retry_request.json"), request.to_string()).unwrap();
        };
        assert!(!retry_rejection(root, "aa", "two"));
        ask("another failure");
        assert!(!retry_rejection(root, "aa", "two"));
        ask(&format!("{:x}", Sha256::digest(failure)));
        assert!(!retry_rejection(root, "aa", "one"));
        assert!(!retry_rejection(root, "cc", "two"));
        assert!(retry_rejection(root, "aa", "two"));
        assert!(!retry_rejection(root, "aa", "two"));
    }
}
