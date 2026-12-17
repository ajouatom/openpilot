//! Parked LS2 provisioning is independent of the saved driving model.
use super::{model_cache, Client, OrinEngine, Transport};
use crate::{
    jetson_pick::{self, LS2_NAME, LS2_SHA, LS2_URL},
    model_spec::ModelSpec,
    Deadline, Error,
};
use serde_json::{json, Value};
use std::{
    fs,
    io::{self, Write},
    path::{Path, PathBuf},
    sync::{mpsc, Arc},
    time::Duration,
};

// Older hosts only list models with valid sidecars. That inventory cannot
// reveal hidden .plan files, so also check the artifact count when offered.
const KEEP_PLANS: usize = 6;
const BUILD_TIMEOUT: Duration = Duration::from_secs(900);
// Keep the original marker name for builds interrupted before an upgrade.
const INSTALLING: &str = "ls2-install-boot";
const RESTORED: &str = "ls2-restored-boot";

/// Pauses before asking again for an engine the host had no memory for. On
/// the NX4 Orin three loads in the 3 s after a build all failed and the same
/// engine loaded 13 s later. Only used while parked.
#[cfg(not(test))]
pub(super) const MEMORY_WAITS: [Duration; 3] = [
    Duration::from_secs(3),
    Duration::from_secs(5),
    Duration::from_secs(8),
];
#[cfg(test)]
pub(super) const MEMORY_WAITS: [Duration; 3] = [Duration::from_millis(1); 3];

/// TensorRT reports a load it cannot allocate as a failed deserialization.
pub(super) fn memory_failure(state: &Value) -> bool {
    state["detail"].as_str().is_some_and(|detail| {
        let detail = detail.to_ascii_lowercase();
        detail.contains("failed to deserialize engine")
            || detail.contains("out of memory")
            || detail.contains("outofmemory")
            || detail.contains("memoryerror")
            || detail.contains("memory allocation failed")
            || detail.contains("cudaerrormemoryallocation")
            || detail.contains("cannot allocate memory")
    })
}

pub(super) fn healthy(telemetry: &Value) -> bool {
    let health = &telemetry["carrot_health"];
    telemetry["severity"] != "error"
        && matches!(health["severity"].as_str(), Some("ok" | "warning"))
        && health
            .get("age_s")
            .is_none_or(|age| age.as_f64().is_some_and(|age| (0.0..3.0).contains(&age)))
}

/// An unhealthy HELLO held back a plan the host lists. Offer it again once
/// the host itself reports that it recovered; any other LS2 outcome stands.
pub(super) fn release_health_hold(status: &mut Value) {
    if status["orin_ls2_health_hold"] != true || !healthy(&status["telemetry"]) {
        return;
    }
    if status["orin_ls2_error"] == "orin_warmup_failed" {
        // Restore the manual retry option only. The warmup fault still stands.
        status["orin_ls2_cached"] = json!(true);
        status["orin_ls2_health_hold"] = json!(false);
    } else if status["orin_ls2_error"] == "orin_engine_unavailable" {
        status["orin_ls2_cached"] = json!(true);
        status["orin_ls2_stage"] = json!("cached");
        status["orin_ls2_error"] = Value::Null;
        status["orin_ls2_health_hold"] = json!("released");
    }
}

/// jetlinkd holds the exclusive owner lock. Persist before ENGINE_REQ: the
/// server can build from its own ONNX and keeps building across disconnects.
fn first_attempt(cache: &Path, boot: &str, parked: bool) -> io::Result<bool> {
    if boot.is_empty() {
        return Err(io::Error::other("unknown Jetlink boot"));
    }
    let tag = format!("{boot} {LS2_SHA}");
    for marker in [INSTALLING, RESTORED] {
        match fs::read_to_string(cache.join(marker)) {
            Ok(old) if old == tag => return Ok(false),
            Err(err) if err.kind() != io::ErrorKind::NotFound => return Err(err),
            _ => {}
        }
    }
    if parked {
        fs::create_dir_all(cache)?;
        let mut file = tempfile::NamedTempFile::new_in(cache)?;
        file.write_all(tag.as_bytes())?;
        file.as_file().sync_all()?;
        file.persist(cache.join(INSTALLING))?;
        fs::File::open(cache)?.sync_all()?;
    }
    Ok(true)
}

/// Only a verified, warmed Orin session settles an outstanding attempt.
/// Renaming preserves its original boot ID for the one-attempt limit.
pub(super) fn finish_restore(cache: &Path) -> io::Result<()> {
    let pending = cache.join(INSTALLING);
    if pending.try_exists()? {
        fs::rename(pending, cache.join(RESTORED))?;
        fs::File::open(cache)?.sync_all()?;
    }
    Ok(())
}

#[test]
fn ls2_does_not_claim_an_attempt_while_moving_and_retries_on_a_new_boot() {
    let dir = tempfile::tempdir().unwrap();
    let cache = dir.path();
    assert!(first_attempt(cache, "first", false).unwrap());
    assert!(first_attempt(cache, "first", true).unwrap());
    assert!(!first_attempt(cache, "first", false).unwrap());
    assert!(!first_attempt(cache, "first", true).unwrap());
    finish_restore(cache).unwrap();
    assert!(!first_attempt(cache, "first", true).unwrap());
    assert!(first_attempt(cache, "next", true).unwrap());
    assert!(!first_attempt(cache, "next", true).unwrap());
    assert!(first_attempt(cache, "", true).is_err());
}

impl<T: Transport> Client<T> {
    /// The saved pick is LS2 but the HELLO was unhealthy, so another engine
    /// is driving. Rejoin once the host has recovered (parked callers only).
    pub(super) fn ls2_resumable(&self) -> bool {
        self.app.as_ref().is_some_and(|app| {
            app.orin_key.as_deref() == Some(jetson_pick::LS2_ID) && !app.ls2_retry && app.parked()
        }) && self
            .session
            .as_ref()
            .is_some_and(|session| session.spec.sha256 != LS2_SHA)
            && self.status.lock().is_ok_and(|status| {
                status["orin_ls2_health_hold"] == "released"
                    && status["orin_ls2_stage"] == "cached"
                    && status["orin_ls2_error"].is_null()
                    && healthy(&status["telemetry"])
            })
    }

    /// Keep the park guard through the retry, its reply and warmup. The
    /// owner must also be able to stop us within its two-second budget.
    pub(super) fn wait_for_memory(
        &mut self,
        wait: Duration,
        deadline: Deadline,
    ) -> Result<bool, Error> {
        self.app.as_mut().ok_or(Error::Closed)?.parked_setup = true;
        self.require_setup()?;
        if deadline.remaining()? <= wait {
            return Ok(false);
        }
        let until = Deadline::after(wait)?;
        while let Ok(left) = until.remaining() {
            std::thread::sleep(left.min(Duration::from_millis(100)));
            self.require_setup()?;
        }
        Ok(deadline.remaining().is_ok())
    }

    /// A Jetson build can outlive a comma reboot. Check for unfinished work
    /// before health or capability checks can skip the parked recovery guard.
    pub(super) fn ls2_restore_deadline(
        &mut self,
        hello: &Value,
    ) -> Result<Option<Deadline>, Error> {
        let app = self.app.as_mut().ok_or(Error::Closed)?;
        if hello["loaded"].as_str().is_some_and(super::valid_sha)
            || !app.cache.join(INSTALLING).try_exists()?
        {
            return Ok(None);
        }
        if !app.parked() {
            return Err(Error::Contract("park before restoring the Orin model"));
        }
        if !self.jetson_peer
            || hello["backend"] != "trt"
            || !crate::physical::legacy_usb_peer(hello)
            || !hello["cached_models"].is_array()
        {
            return Err(Error::Contract("invalid Orin recovery HELLO"));
        }
        app.parked_setup = true;
        self.ls2_stage("building");
        Ok(Some(Deadline::after(BUILD_TIMEOUT)?))
    }

    /// The worker reports the outcome for the queued driving model, even if
    /// LS2 failed. Only a fresh inventory tells us whether the plan landed.
    pub(super) fn refresh_ls2_cache(
        &mut self,
        payload: &[u8],
        spec: &ModelSpec,
        until: Deadline,
        held_on_hello: bool,
    ) -> Result<(), Error> {
        self.require_upload()?;
        let deadline = Deadline(until.0.min(Deadline::after(Duration::from_secs(2))?.0));
        let seq = self.send(1, payload, deadline)?;
        let hello: Value = serde_json::from_slice(&self.expect_setup(2, seq, deadline)?.payload)?;
        if hello["protocol"].as_u64() != Some(self.transport.version() as u64)
            || hello["carrot_host"] != "jetson"
            || hello["backend"] != "trt"
            || !crate::physical::legacy_usb_peer(&hello)
            || hello["carrot_boot_update_v1"] == true
            || hello["loaded"] != spec.sha256
            || !hello["cached_models"].is_array()
        {
            return Err(Error::Contract("invalid Orin recovery HELLO"));
        }
        if let Some(check) = &self.hello_check {
            check(&hello)?;
        }
        let cached = jetson_pick::ls2_cached_on_peer(&hello);
        if let Ok(mut status) = self.status.lock() {
            status["orin_ls2_cached"] = json!(cached);
            if status["orin_ls2_error"].is_null()
                || status["orin_ls2_error"] == "orin_warmup_failed"
            {
                status["orin_ls2_health_hold"] =
                    json!(!cached && jetson_pick::ls2_listed_on_peer(&hello));
            }
            if status["orin_ls2_error"].is_null() {
                if cached && held_on_hello {
                    status["orin_ls2_health_hold"] = json!("released");
                }
                status["orin_ls2_stage"] = json!(if cached { "cached" } else { "failed" });
                status["orin_ls2_error"] = json!((!cached).then_some("orin_engine_unavailable"));
            }
        }
        // Session._greet clears Session.request. Rebind only the confirmed
        // resident engine before the first warmup frame, never restart LS2.
        if spec.sha256 == LS2_SHA && !cached {
            return Err(Error::Contract("LS2 unavailable after recovery HELLO"));
        }
        let state = self.request_parked_engine(spec, Some(until))?;
        if !matches!(Self::verified_orin(state, spec)?, OrinEngine::Ready(_)) {
            return Err(Error::Contract("Orin model changed after recovery HELLO"));
        }
        Ok(())
    }

    pub(super) fn ls2_stage(&self, stage: &str) {
        if let Ok(mut status) = self.status.lock() {
            status["orin_ls2_stage"] = json!(stage);
            status["orin_ls2_error"] = Value::Null;
            status["orin_ls2_health_hold"] = json!(false);
            if stage == "ready" {
                status["orin_ls2_cached"] = json!(true);
            } else {
                status["preparation"] = json!({"stage":stage,"message":LS2_NAME});
            }
        }
    }

    pub(super) fn ls2_failed(&self, reason: &'static str) {
        if let Ok(mut status) = self.status.lock() {
            status["orin_ls2_stage"] = json!("failed");
            status["orin_ls2_error"] = json!(reason);
            if reason != "orin_warmup_failed" || status["orin_ls2_health_hold"] != true {
                status["orin_ls2_health_hold"] = json!(false);
            }
        }
    }

    /// Called only after the physical check and boot gate, on an Orin USB
    /// runtime. A cache hit costs no engine switch. A manual pick must still
    /// pass prepare_orin's full contract check and the normal session warmup.
    pub(super) fn ensure_ls2(
        &mut self,
        hello: &mut Value,
        parked: bool,
    ) -> Result<Option<Value>, Error> {
        let Some(models) = hello["cached_models"].as_array() else {
            return Ok(None);
        };
        if !self.transport.gadget()
            || !self.jetson_peer
            || hello["backend"] != "trt"
            || !crate::physical::legacy_usb_peer(hello)
            || hello["carrot_boot_update_v1"] == true
            || hello["stateful_v2"] != true
            || hello["carrot_nav_u8_v1"] != true
            || jetson_pick::health_error(hello)
        {
            return Ok(None);
        }
        let cache = &self.app.as_ref().ok_or(Error::Closed)?.cache;
        if jetson_pick::ls2_cached_on_peer(hello) {
            return Ok(None);
        }
        if models.len() >= KEEP_PLANS
            || hello
                .get("cached_artifact_count")
                .is_some_and(|n| n.as_u64().is_none_or(|count| count >= KEEP_PLANS as u64))
        {
            self.ls2_failed("orin_cache_full");
            return Ok(None);
        }
        if !models
            .iter()
            .all(|sha| sha.as_str().is_some_and(super::valid_sha))
        {
            self.ls2_failed("orin_engine_unavailable");
            return Ok(None);
        }
        let Ok(spec) = jetson_pick::ls2_spec() else {
            self.ls2_failed("orin_contract_unverified");
            return Ok(None);
        };
        if parked {
            // A malformed saved fallback must not leave the host on LS2.
            jetson_pick::resolve(cache)?;
            self.require_upload()?;
        }
        let app = self.app.as_mut().ok_or(Error::Closed)?;
        let attempt = fs::read_to_string("/proc/sys/kernel/random/boot_id")
            .and_then(|boot| first_attempt(&app.cache, boot.trim(), parked));
        if !matches!(attempt, Ok(true)) {
            self.ls2_failed("orin_engine_unavailable");
            return Ok(None);
        }
        if !parked {
            app.ls2_pending = true;
            return Ok(None);
        }
        app.parked_setup = true;
        // Never let the saved choice rely on a stale "loaded" after our probe.
        hello["loaded"] = Value::Null;
        self.ls2_stage("building");
        let result = self.install_ls2(&spec, LS2_URL);
        self.require_upload()?;
        match result {
            Ok(OrinEngine::Ready(state)) => {
                hello["loaded"] = json!(LS2_SHA);
                hello["cached_models"]
                    .as_array_mut()
                    .ok_or(Error::Closed)?
                    .push(json!(LS2_SHA));
                self.ls2_stage("ready");
                Ok(Some(state))
            }
            Ok(OrinEngine::Unavailable(reason)) => {
                self.ls2_failed(reason);
                Ok(None)
            }
            Err(Error::Contract("preparation peer error")) => {
                self.ls2_failed("orin_engine_error");
                Ok(None)
            }
            // A broken or partially written USB message requires a fresh HELLO.
            Err(err) => Err(err),
        }
    }

    fn request_parked_engine(
        &mut self,
        spec: &ModelSpec,
        until: Option<Deadline>,
    ) -> Result<Value, Error> {
        self.require_upload()?;
        let deadline = Deadline::after(Duration::from_secs(60))?;
        let deadline = until.map_or(deadline, |until| Deadline(until.0.min(deadline.0)));
        let request =
            json!({"sha256":spec.sha256,"nbytes":spec.nbytes,"frame_skip":spec.frame_skip});
        let seq = self.send(
            3,
            &serde_json::to_vec(&request)?,
            Deadline(deadline.0.min(Deadline::after(Duration::from_secs(2))?.0)),
        )?;
        let reply = self.expect_setup(4, seq, deadline)?;
        Ok(serde_json::from_slice(&reply.payload)?)
    }

    pub(super) fn install_ls2(&mut self, spec: &ModelSpec, url: &str) -> Result<OrinEngine, Error> {
        let mut state = self.request_parked_engine(spec, None)?;
        let mut downloaded = None;
        let mut deadline = Deadline::after(BUILD_TIMEOUT)?;
        loop {
            self.require_upload()?;
            if state["sha256"] != spec.sha256 {
                return Ok(OrinEngine::Unavailable("orin_engine_rejected"));
            }
            match state["state"].as_str() {
                Some("ready") => {
                    let engine = Self::verified_orin(state, spec)?;
                    if matches!(engine, OrinEngine::Ready(_)) {
                        if let Some(path) = downloaded {
                            let _ = fs::remove_file(path);
                        }
                    }
                    return Ok(engine);
                }
                Some("need_upload") if downloaded.is_none() => {
                    self.ls2_stage("downloading");
                    let path = match self.ls2_file(spec, url) {
                        Ok(path) => path,
                        Err(Error::Contract("LS2 download failed")) => {
                            return Ok(OrinEngine::Unavailable("orin_download_failed"))
                        }
                        Err(err) => return Err(err),
                    };
                    // Reconfirm after a long download. Never upload into a
                    // different request, or restart a build already in flight.
                    state = self.request_parked_engine(spec, None)?;
                    if state["sha256"] == spec.sha256 && state["state"] == "need_upload" {
                        self.ls2_stage("uploading");
                        state = self.upload_model(&path, spec, &state)?;
                    }
                    downloaded = Some(path);
                    self.ls2_stage("building");
                    deadline = Deadline::after(BUILD_TIMEOUT)?;
                }
                Some("building" | "loading") => {
                    // The worker publishes PROGRESS (7) and a final, unsolicited
                    // ENGINE_RESP (sequence 0). Neither extends the deadline.
                    let msg = self.receive_setup(deadline)?;
                    match msg.header.kind {
                        4 if msg.header.sequence == 0 => {
                            let next: Value = serde_json::from_slice(&msg.payload)?;
                            if next["sha256"] == spec.sha256 {
                                state = next;
                            }
                        }
                        7 => {
                            if let Ok(progress) = serde_json::from_slice::<Value>(&msg.payload) {
                                if let Some(fraction) = progress["frac"].as_f64() {
                                    if let Ok(mut status) = self.status.lock() {
                                        status["preparation"]["fraction"] =
                                            json!(fraction.clamp(0., 1.));
                                    }
                                }
                            }
                        }
                        14 => return Ok(OrinEngine::Unavailable("orin_engine_error")),
                        _ => {}
                    }
                }
                _ => return Ok(OrinEngine::Unavailable("orin_engine_unavailable")),
            }
        }
    }

    /// The installed host keeps its USB IN request pending while idle. Leave
    /// the transport with the owner and keep it cancellable even if a NAS
    /// connect/read blocks longer than the owner's two-second shutdown budget.
    fn ls2_file(&mut self, spec: &ModelSpec, url: &str) -> Result<PathBuf, Error> {
        self.require_upload()?;
        let cache = self.app.as_ref().ok_or(Error::Closed)?.cache.clone();
        let spec = spec.clone();
        let url = url.to_owned();
        let live = Arc::new(());
        let session = Arc::downgrade(&live);
        let (send, recv) = mpsc::channel();
        let status = Arc::clone(&self.status);
        std::thread::Builder::new()
            .name("jetlink-ls2".into())
            .spawn(move || {
                crate::platform::background();
                let result = model_cache::model_file_from(
                    &cache,
                    &spec,
                    &url,
                    || {
                        if session.strong_count() != 0 {
                            Ok(())
                        } else {
                            Err(Error::Closed)
                        }
                    },
                    |_, fraction| {
                        if let Ok(mut status) = status.lock() {
                            if session.strong_count() != 0
                                && status["orin_ls2_stage"] == "downloading"
                            {
                                status["preparation"]["fraction"] = json!(fraction);
                            }
                        }
                    },
                );
                // Do not forward HTTP errors (which may contain the private URL).
                let _ = send.send(result.map_err(|_| Error::Contract("LS2 download failed")));
            })?;
        let deadline = Deadline::after(Duration::from_secs(1800))?;
        loop {
            deadline.remaining()?;
            self.require_upload()?;
            self.provision_wifi(false)?;
            match recv.recv_timeout(Duration::from_millis(200)) {
                Ok(result) => return result,
                Err(mpsc::RecvTimeoutError::Timeout) => continue,
                Err(mpsc::RecvTimeoutError::Disconnected) => return Err(Error::Closed),
            }
        }
    }
}
