//! Recovery belongs to the driving selection. A restarted owner never
//! installs a different model just because it appears in the USB inventory.
use super::{AppSelection, Client, Transport};
use crate::{app_pick::AppPick, diag, jetson_pick, Deadline, Error};
use serde_json::{json, Value};
use std::{fs, io::Write, path::Path, time::Duration};

const PENDING: &str = "orin-build-pending";
const LEGACY_PENDING: &str = "ls2-install-boot";
const MEMORY_WAITS: [u64; 3] = [3, 5, 8];

impl AppSelection {
    pub(super) fn parked(&self) -> bool {
        (self.parked)() || crate::park::in_park()
    }

    pub(super) fn guard_parked_setup(&self) -> Result<(), Error> {
        if self.parked_setup {
            if !self.parked() {
                return Err(Error::Contract("park until the Orin model is ready"));
            }
            if Some(jetson_pick::read(&self.cache)?) != self.orin_key {
                return Err(Error::Contract("Orin model changed during preparation"));
            }
        }
        Ok(())
    }
}

// The host worker can start before the first reply and outlive both USB and
// the comma process. Persist the intent before issuing that ENGINE_REQ.
fn mark(cache: &Path, sha: &str) -> Result<(), Error> {
    fs::create_dir_all(cache)?;
    let mut file = tempfile::NamedTempFile::new_in(cache)?;
    file.write_all(sha.as_bytes())?;
    file.as_file().sync_all()?;
    file.persist(cache.join(PENDING)).map_err(|e| e.error)?;
    fs::File::open(cache)?.sync_all()?;
    Ok(())
}

fn memory_failure(state: &Value) -> bool {
    let Some(detail) = state["detail"].as_str() else {
        return false;
    };
    let detail = detail.to_ascii_lowercase();
    [
        "failed to deserialize engine",
        "out of memory",
        "outofmemory",
        "cuda_error_out_of_memory",
        "memoryerror",
        "memory allocation failed",
        "cudaerrormemoryallocation",
        "cannot allocate memory",
    ]
    .iter()
    .any(|reason| detail.contains(reason))
        || detail
            .split(|c: char| !c.is_ascii_alphanumeric())
            .any(|word| word == "oom")
}

fn healthy(telemetry: &Value) -> bool {
    matches!(
        telemetry["carrot_health"]["severity"].as_str(),
        Some("ok" | "warning")
    ) && !jetson_pick::unhealthy(telemetry)
}

/// A transient health hold is not an engine validation or a warmup failure.
pub(super) fn update_health(status: &mut Value, telemetry: &Value) {
    if jetson_pick::unhealthy(telemetry) {
        status["orin_health_hold"] = json!(true);
        if status["orin_error"].is_null() {
            status["orin_error"] = json!("orin_host_unhealthy");
        }
    } else if healthy(telemetry) && status["orin_health_hold"] == true {
        status["orin_health_hold"] = json!(false);
        if status["orin_error"] == "orin_host_unhealthy" {
            status["orin_error"] = Value::Null;
        }
    }
}

impl<T: Transport> Client<T> {
    pub(super) fn orin_choice(&mut self, hello: &Value) -> Result<Option<AppPick>, Error> {
        let app = self.app.as_mut().ok_or(Error::Closed)?;
        let key = jetson_pick::read(&app.cache)?;
        let springbok = jetson_pick::springbok_cached_on_peer(hello);
        let pending =
            app.cache.join(PENDING).try_exists()? || app.cache.join(LEGACY_PENDING).try_exists()?;
        if let Ok(mut status) = self.status.lock() {
            status["orin_springbok_cached"] = json!(springbok);
            status["orin_recovering"] = json!(pending);
            if jetson_pick::unhealthy(hello) {
                update_health(&mut status, hello);
            } else {
                update_health(&mut status, &hello["telemetry"]);
            }
        }
        if jetson_pick::unhealthy(hello) {
            diag::log_dedup(
                Some(&app.cache),
                "Orin host unhealthy; postponing engine selection",
            );
            return Err(Error::Contract("Orin host unhealthy"));
        }
        let selected = if key == jetson_pick::SPRINGBOK_ID && springbok {
            Some(jetson_pick::springbok_pick()?)
        } else {
            if key == jetson_pick::SPRINGBOK_ID {
                diag::log_dedup(
                    Some(&app.cache),
                    "Springbok unavailable; retaining the previous Orin choice",
                );
            }
            jetson_pick::resolve(&app.cache)?
        };
        app.orin_key = Some(key);
        if pending {
            if !app.parked() {
                return Err(Error::Contract("park before restoring the Orin model"));
            }
            app.parked_setup = true;
            diag::log(
                Some(&app.cache),
                "recovering interrupted Orin preparation with the saved selection",
            );
        }
        Ok(selected)
    }

    pub(super) fn begin_orin(&mut self, sha: &str) -> Result<bool, Error> {
        let app = self.app.as_mut().ok_or(Error::Closed)?;
        let recovering = app.parked_setup;
        app.parked_setup = true;
        self.require_setup()?;
        let app = self.app.as_ref().ok_or(Error::Closed)?;
        mark(&app.cache, sha)?;
        Ok(recovering)
    }

    pub(super) fn finish_orin(&mut self) -> Result<(), Error> {
        self.require_setup()?;
        let app = self.app.as_mut().ok_or(Error::Closed)?;
        if app.parked_setup {
            let old = app.cache.join(LEGACY_PENDING);
            if old.try_exists()? {
                fs::rename(old, app.cache.join("ls2-restored-boot"))?;
            }
            let pending = app.cache.join(PENDING);
            if pending.try_exists()? {
                fs::remove_file(pending)?;
            }
            fs::File::open(&app.cache)?.sync_all()?;
            app.parked_setup = false;
        }
        if let Ok(mut status) = self.status.lock() {
            status["orin_recovering"] = json!(false);
        }
        Ok(())
    }

    fn wait_for_memory(&self, seconds: u64, deadline: Deadline) -> Result<(), Error> {
        let wait = if cfg!(test) {
            Duration::from_millis(1)
        } else {
            Duration::from_secs(seconds)
        };
        self.require_setup()?;
        if deadline.remaining()? <= wait {
            return Err(Error::Deadline);
        }
        let until = Deadline::after(wait)?;
        while let Ok(left) = until.remaining() {
            std::thread::sleep(left.min(Duration::from_millis(100)));
            self.require_setup()?;
        }
        deadline.remaining()?;
        Ok(())
    }

    pub(super) fn retry_oom(
        &mut self,
        state: &Value,
        request: &Value,
        attempt: usize,
        until: Deadline,
    ) -> Result<Option<Value>, Error> {
        let Some(&wait) = MEMORY_WAITS.get(attempt) else {
            return Ok(None);
        };
        let app = self.app.as_ref().ok_or(Error::Closed)?;
        if !app.parked() || !memory_failure(state) || state["sha256"] != request["sha256"] {
            return Ok(None);
        }
        diag::log(
            Some(&app.cache),
            format!(
                "Orin engine memory failure; retry {} in {wait}s: {}",
                attempt + 1,
                diag::sanitize(state["detail"].as_str().unwrap_or(""))
            ),
        );
        if !app.parked_setup {
            self.begin_orin(request["sha256"].as_str().ok_or(Error::Closed)?)?;
        }
        self.wait_for_memory(wait, until)?;
        // A failed LS2 load can itself put the host into the error state.
        // Its original HELLO can no longer authorize another attempt.
        if request["sha256"] == jetson_pick::LS2_NAV_V2_A0_SHA {
            let deadline = Deadline(until.0.min(Deadline::after(Duration::from_secs(2))?.0));
            let seq = self.send(12, b"{}", deadline)?;
            let telemetry: Value =
                serde_json::from_slice(&self.expect_setup(13, seq, deadline)?.payload)?;
            if let Ok(mut status) = self.status.lock() {
                update_health(&mut status, &telemetry);
            }
            if !healthy(&telemetry) {
                return Err(Error::Contract(
                    "Orin host not healthy after memory failure",
                ));
            }
        }
        self.require_setup()?;
        let deadline = Deadline(until.0.min(Deadline::after(Duration::from_secs(2))?.0));
        let seq = self.send(3, &serde_json::to_vec(request)?, deadline)?;
        // Ignore unsolicited sequence-zero repeats of the previous failure.
        let reply_until = Deadline(until.0.min(Deadline::after(Duration::from_secs(60))?.0));
        let reply = self.expect_setup(4, seq, reply_until).map_err(|error| {
            // Preserve the original peer detail if the cable disappears
            // before a retry can report a new outcome.
            if matches!(error, Error::Closed)
                && self.app.as_ref().is_some_and(|app| (app.connected)())
            {
                Error::Peer(format!(
                    "engine failed: {} (retry interrupted: {error})",
                    diag::sanitize(state["detail"].as_str().unwrap_or(""))
                ))
            } else {
                error
            }
        })?;
        Ok(Some(serde_json::from_slice(&reply.payload)?))
    }

    // A queued build may have completed on the peer after the comma went
    // away. Check the resident engine and health again. HELLO clears the
    // server's request, so bind that exact engine before sending any frame.
    pub(super) fn rebind_orin(
        &mut self,
        payload: &[u8],
        request: &Value,
        model: Option<&AppPick>,
        until: Deadline,
    ) -> Result<Value, Error> {
        self.require_setup()?;
        let deadline = Deadline(until.0.min(Deadline::after(Duration::from_secs(2))?.0));
        let seq = self.send(1, payload, deadline)?;
        let hello: Value = serde_json::from_slice(&self.expect_setup(2, seq, deadline)?.payload)?;
        if hello["protocol"].as_u64() != Some(self.transport.version() as u64)
            || !crate::physical::legacy_usb_peer(&hello)
            || hello["carrot_boot_update_v1"] == true
            || hello["loaded"] != request["sha256"]
            || (self.transport.version() == crate::wire::Version::V2
                && model.is_some_and(|pick| {
                    hello["stateful_v2"] != true
                        || (pick.spec.navigation() && hello["carrot_nav_u8_v1"] != true)
                }))
            || jetson_pick::unhealthy(&hello)
            || (request["sha256"] == jetson_pick::SPRINGBOK_SHA
                && !jetson_pick::springbok_cached_on_peer(&hello))
        {
            return Err(Error::Contract("invalid Orin recovery HELLO"));
        }
        if let Some(check) = &self.hello_check {
            check(&hello)?;
        }
        self.require_setup()?;
        let seq = self.send(3, &serde_json::to_vec(request)?, deadline)?;
        let state: Value = serde_json::from_slice(&self.expect_setup(4, seq, deadline)?.payload)?;
        if state["state"] != "ready" || state["sha256"] != request["sha256"] {
            return Err(Error::Contract("Orin engine changed after recovery HELLO"));
        }
        Ok(state)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_fresh_recovery_clears_a_health_hold_and_never_clears_a_real_fault() {
        let mut status = json!({});
        update_health(&mut status, &json!({"carrot_health":{"severity":"error"}}));
        assert_eq!(status["orin_error"], "orin_host_unhealthy");
        for bad in [
            json!({}),
            json!({"carrot_health":{"severity":"ok","age_s":3.0}}),
            json!({"severity":"error","carrot_health":{"severity":"ok"}}),
        ] {
            update_health(&mut status, &bad);
            assert_eq!(status["orin_health_hold"], true);
        }
        let fresh = json!({"carrot_health":{"severity":"ok","age_s":0.2}});
        update_health(&mut status, &fresh);
        assert!(status["orin_error"].is_null());
        assert_eq!(status["orin_health_hold"], false);
        status["orin_error"] = json!("orin_warmup_failed");
        update_health(&mut status, &json!({"severity":"error"}));
        update_health(&mut status, &fresh);
        assert_eq!(status["orin_error"], "orin_warmup_failed");
    }

    #[test]
    fn memory_failure_recognition_and_backoff_are_bounded() {
        assert_eq!(MEMORY_WAITS, [3, 5, 8]);
        for detail in [
            "CUDA_ERROR_OUT_OF_MEMORY",
            "OutOfMemory",
            "TensorRT OOM",
            "failed to deserialize engine",
            "MemoryError",
            "cannot allocate memory",
        ] {
            assert!(memory_failure(&json!({"detail":detail})));
        }
        assert!(!memory_failure(&json!({"detail":"engine shape mismatch"})));
    }
}
