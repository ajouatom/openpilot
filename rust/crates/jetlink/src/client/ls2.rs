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

// EngineCache.prune on the installed Orin keeps six plans including the new
// one. We cannot tell which old plan would be evicted, so never displace one.
const KEEP_PLANS: usize = 6;
const BUILD_TIMEOUT: Duration = Duration::from_secs(900);

/// jetlinkd holds the exclusive owner lock. Persist before ENGINE_REQ: the
/// server can build from its own ONNX and keeps building across disconnects.
fn first_attempt(cache: &Path, boot: &str, parked: bool) -> io::Result<bool> {
    if boot.is_empty() {
        return Err(io::Error::other("unknown Jetlink boot"));
    }
    let path = cache.join("ls2-install-boot");
    let tag = format!("{boot} {LS2_SHA}");
    match fs::read_to_string(&path) {
        Ok(old) if old == tag => return Ok(false),
        Err(err) if err.kind() != io::ErrorKind::NotFound => return Err(err),
        _ => {}
    }
    if parked {
        fs::create_dir_all(cache)?;
        let mut file = tempfile::NamedTempFile::new_in(cache)?;
        file.write_all(tag.as_bytes())?;
        file.as_file().sync_all()?;
        file.persist(path)?;
    }
    Ok(true)
}

#[test]
fn ls2_does_not_claim_an_attempt_while_moving_and_retries_on_a_new_boot() {
    let dir = tempfile::tempdir().unwrap();
    let cache = dir.path();
    assert!(first_attempt(cache, "first", false).unwrap());
    assert!(first_attempt(cache, "first", true).unwrap());
    assert!(!first_attempt(cache, "first", false).unwrap());
    assert!(!first_attempt(cache, "first", true).unwrap());
    assert!(first_attempt(cache, "next", true).unwrap());
    assert!(!first_attempt(cache, "next", true).unwrap());
    assert!(first_attempt(cache, "", true).is_err());
}

impl<T: Transport> Client<T> {
    pub(super) fn ls2_stage(&self, stage: &str) {
        if let Ok(mut status) = self.status.lock() {
            status["orin_ls2_stage"] = json!(stage);
            status["orin_ls2_error"] = Value::Null;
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
            || hello["telemetry"]["carrot_health"]["severity"] == "error"
        {
            return Ok(None);
        }
        let cache = &self.app.as_ref().ok_or(Error::Closed)?.cache;
        // A build survives USB teardown and unloads the old engine. In that
        // window even the default Cinque request would queue a model switch.
        if !parked && hello["loaded"].is_null() && cache.join("ls2-install-boot").exists() {
            let boot = fs::read_to_string("/proc/sys/kernel/random/boot_id")?;
            if !first_attempt(cache, boot.trim(), false)? {
                return Err(Error::Contract("park before restoring the Orin model"));
            }
        }
        if jetson_pick::ls2_cached_on_peer(hello) {
            return Ok(None);
        }
        if models.len() >= KEEP_PLANS {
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

    fn request_ls2(&mut self, spec: &ModelSpec) -> Result<Value, Error> {
        self.require_upload()?;
        let request =
            json!({"sha256":spec.sha256,"nbytes":spec.nbytes,"frame_skip":spec.frame_skip});
        let seq = self.send(
            3,
            &serde_json::to_vec(&request)?,
            Deadline::after(Duration::from_secs(2))?,
        )?;
        let reply = self.expect_setup(4, seq, Deadline::after(Duration::from_secs(60))?)?;
        Ok(serde_json::from_slice(&reply.payload)?)
    }

    pub(super) fn install_ls2(&mut self, spec: &ModelSpec, url: &str) -> Result<OrinEngine, Error> {
        let mut state = self.request_ls2(spec)?;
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
                    state = self.request_ls2(spec)?;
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
