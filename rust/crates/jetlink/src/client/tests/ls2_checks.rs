use super::*;
use crate::{
    jetson_pick::{self, KR_V8_SHA, LS2_ID, LS2_SHA, SPRINGBOK_SHA, T6W5_SHA},
    model_spec::ModelSpec,
    selection,
};
use std::{fs, path::Path, sync::Arc};

fn usb(cache: &Path, hello: Value, parked: bool) -> Client<AppWire> {
    let wire = AppWire {
        version: wire::Version::from_u16(hello["protocol"].as_u64().unwrap() as u16).unwrap(),
        replies: VecDeque::from([json_reply(2, 1, hello)]),
        sent: vec![],
        closed: false,
    };
    let mut client = Client::app(wire, cache.to_owned());
    client.app.as_mut().unwrap().parked = Arc::new(move || parked);
    client
}

fn hello(loaded: &str, cached: &[&str]) -> Value {
    json!({"protocol":2,"carrot_host":"jetson","backend":"trt","device":"NVIDIA Orin",
        "stateful_v2":true,"carrot_nav_u8_v1":true,"loaded":loaded,"cached_models":cached})
}

fn ready(seq: u32, spec: &ModelSpec) -> Message {
    json_reply(
        4,
        seq,
        json!({"state":"ready","sha256":spec.sha256,"spec":spec}),
    )
}

fn warmup(client: &mut Client<AppWire>, seq: u32, spec: &ModelSpec, frames: u32) {
    client.transport.replies.push_back(ready(seq, spec));
    let output = vec![0.; spec.output_count().unwrap()];
    for frame in 0..frames {
        client
            .transport
            .replies
            .push_back(reply(seq + 1 + frame, frame, 0, &output));
    }
}

fn requested(client: &Client<AppWire>) -> Vec<String> {
    client
        .transport
        .sent
        .iter()
        .filter_map(|bytes| {
            let header =
                Header::decode_version(bytes[..32].try_into().unwrap(), client.transport.version)
                    .unwrap();
            (header.kind == 3).then(|| {
                let request: Value =
                    serde_json::from_slice(&bytes[32..32 + header.length as usize]).unwrap();
                request["sha256"].as_str().unwrap().to_owned()
            })
        })
        .collect()
}

fn link() -> Value {
    json!({"state":"ready","transport":"usb","orin_ls2_cached":true,"orin_ls2_stage":"ready",
        "orin_springbok_cached":true,"orin_t6w5_cached":true})
}

#[test]
fn ls2_auto_prepare_waits_for_build_and_restores_saved_t6w5_without_switching_the_pick() {
    let dir = tempfile::tempdir().unwrap();
    let cache = dir.path();
    let old = jetson_pick::t6w5_spec().unwrap();
    let spec = jetson_pick::ls2_spec().unwrap();
    jetson_pick::save(cache, "n16-kr-v8").unwrap();
    jetson_pick::save_t6w5(cache, &link()).unwrap();
    selection::remember(cache, &old).unwrap();
    let saved = fs::read(cache.join("orin-model")).unwrap();
    let mut client = usb(cache, hello(T6W5_SHA, &[T6W5_SHA, KR_V8_SHA]), true);
    client.transport.replies.extend([
        json_reply(4, 2, json!({"state":"building","sha256":LS2_SHA})),
        json_reply(7, 0, json!({"frac":0.4,"msg":"private detail"})),
        ready(0, &old),
        ready(0, &spec),
    ]);
    warmup(&mut client, 3, &old, 10);
    assert_eq!(client.connect().unwrap()["artifact_sha256"], T6W5_SHA);
    assert_eq!(requested(&client), [LS2_SHA, T6W5_SHA]);
    assert!(!cache.join("ls2-install-boot").exists());
    assert_eq!(selection::approved(cache).unwrap().unwrap(), old);
    assert_eq!(fs::read(cache.join("orin-model")).unwrap(), saved);
    let status = client.status.lock().unwrap();
    assert_eq!(status["orin_ls2_cached"], true);
    assert_eq!(status["orin_ls2_stage"], "ready");
    assert!(status["orin_ls2_error"].is_null());
    assert_eq!(status["sha256"], T6W5_SHA);
    assert!(!status.to_string().contains("private detail"));
}

#[test]
fn ls2_cache_hit_skips_auto_load_and_parked_manual_pick_rejoins_v2() {
    let dir = tempfile::tempdir().unwrap();
    let cache = dir.path();
    jetson_pick::save(cache, "n16-kr-v8").unwrap();
    let old = jetson_pick::resolve(cache).unwrap().unwrap().spec;
    let hello = hello(KR_V8_SHA, &[KR_V8_SHA, LS2_SHA]);
    let mut client = usb(cache, hello.clone(), true);
    warmup(&mut client, 2, &old, 10);
    assert_eq!(client.connect().unwrap()["artifact_sha256"], KR_V8_SHA);
    assert_eq!(requested(&client), [KR_V8_SHA]);
    assert_eq!(client.status.lock().unwrap()["orin_ls2_stage"], "cached");
    assert!(!cache.join("ls2-install-boot").exists());
    jetson_pick::save_ls2(cache, &link(), true).unwrap();
    client.idle_at = 0;
    assert!(client.idle().is_err());
    assert!(client.transport.closed);

    let spec = jetson_pick::ls2_spec().unwrap();
    for (version, parked, loaded) in [(2, true, KR_V8_SHA), (3, false, LS2_SHA)] {
        let mut peer = hello.clone();
        peer["loaded"] = json!(loaded);
        peer["protocol"] = json!(version);
        let mut client = usb(cache, peer, parked);
        warmup(&mut client, 2, &spec, 10);
        assert_eq!(client.connect().unwrap()["artifact_sha256"], LS2_SHA);
        assert_eq!(client.status.lock().unwrap()["orin_ls2_stage"], "ready");
        assert_eq!(selection::approved(cache).unwrap().unwrap(), spec);
        assert_eq!(client.session_contract().packed_count(), 59);
        assert_eq!(requested(&client), [LS2_SHA]);
        let flags = wire::word(&client.transport.sent[2], wire::HEADER_SIZE + 4);
        assert_eq!(flags & WANT_HIDDEN_FLAG != 0, version == 3);
        assert_eq!(flags & 2, 0, "no telemetry during warmup");
        if version == 2 {
            assert_eq!(flags & NAV_MAP_FLAG, NAV_MAP_FLAG);
        }
    }
}

#[test]
fn ls2_warmup_fault_restores_nested_springbok_and_explicit_retry_rejoins() {
    let dir = tempfile::tempdir().unwrap();
    let cache = dir.path();
    let old = jetson_pick::springbok_spec().unwrap();
    let spec = jetson_pick::ls2_spec().unwrap();
    jetson_pick::save_springbok(cache, &link(), true).unwrap();
    selection::remember(cache, &old).unwrap();
    jetson_pick::save_ls2(cache, &link(), true).unwrap();
    let cached = [SPRINGBOK_SHA, LS2_SHA];
    let mut cold = usb(cache, hello(SPRINGBOK_SHA, &cached), true);
    warmup(&mut cold, 2, &spec, 9);
    assert!(cold.connect().is_err());
    assert_ne!(cold.status.lock().unwrap()["state"], "ready");
    assert_eq!(selection::approved(cache).unwrap().unwrap(), old);
    let mut moving = usb(cache, hello(LS2_SHA, &cached), false);
    assert!(moving.connect().is_err());
    assert_eq!(moving.transport.sent.len(), 1);

    let mut recovery = usb(cache, hello(LS2_SHA, &cached), true);
    warmup(&mut recovery, 2, &old, 10);
    assert_eq!(
        recovery.connect().unwrap()["artifact_sha256"],
        SPRINGBOK_SHA
    );
    assert_eq!(requested(&recovery), [SPRINGBOK_SHA]);
    assert_eq!(jetson_pick::read(cache).unwrap(), LS2_ID);
    assert_eq!(
        recovery.status.lock().unwrap()["orin_ls2_error"],
        "orin_warmup_failed"
    );
    assert!(!recovery.app.as_ref().unwrap().orin_changed());
    jetson_pick::save_ls2(cache, &link(), true).unwrap();
    assert!(recovery.app.as_ref().unwrap().orin_changed());
}

#[test]
fn ls2_rejects_bad_sidecars_and_reuses_the_previous_approved_choice() {
    for cached in [false, true] {
        let dir = tempfile::tempdir().unwrap();
        let cache = dir.path();
        jetson_pick::save(cache, "n16-kr-v8").unwrap();
        let old = jetson_pick::resolve(cache).unwrap().unwrap().spec;
        selection::remember(cache, &old).unwrap();
        let mut bad = jetson_pick::ls2_spec().unwrap();
        bad.output_slices.remove("noo_aux");
        let mut models = vec![KR_V8_SHA];
        if cached {
            models.push(LS2_SHA);
            jetson_pick::save_ls2(cache, &link(), true).unwrap();
        }
        let mut client = usb(cache, hello(KR_V8_SHA, &models), true);
        client.transport.replies.push_back(ready(2, &bad));
        warmup(&mut client, 3, &old, 10);
        assert_eq!(client.connect().unwrap()["artifact_sha256"], KR_V8_SHA);
        assert_eq!(requested(&client), [LS2_SHA, KR_V8_SHA]);
        assert_eq!(
            client.status.lock().unwrap()["orin_ls2_error"],
            "orin_engine_rejected"
        );
        assert_eq!(selection::approved(cache).unwrap().unwrap(), old);
    }
}

#[test]
fn ls2_offroad_transition_schedules_once_and_a_shift_during_build_prevents_retry() {
    let dir = tempfile::tempdir().unwrap();
    let cache = dir.path();
    jetson_pick::save(cache, "n16-kr-v8").unwrap();
    let old = jetson_pick::resolve(cache).unwrap().unwrap().spec;
    let peer = hello(KR_V8_SHA, &[KR_V8_SHA]);
    let mut moving = usb(cache, peer.clone(), false);
    warmup(&mut moving, 2, &old, 10);
    moving.connect().unwrap();
    assert_eq!(requested(&moving), [KR_V8_SHA]);
    assert!(!cache.join("ls2-install-boot").exists());
    moving.app.as_mut().unwrap().parked = Arc::new(|| true);
    moving.idle_at = 0;
    assert!(matches!(
        moving.idle(),
        Err(Error::Contract("parked Orin model preparation requested"))
    ));

    let mut shifted = usb(cache, peer.clone(), true);
    shifted.transport.replies.extend([
        json_reply(4, 2, json!({"state":"building","sha256":LS2_SHA})),
        json_reply(7, 0, json!({"frac":0.5})),
        ready(0, &jetson_pick::ls2_spec().unwrap()),
    ]);
    let status = Arc::clone(&shifted.status);
    shifted.app.as_mut().unwrap().parked =
        Arc::new(move || status.lock().unwrap()["preparation"]["fraction"].is_null());
    assert!(shifted.connect().is_err());
    assert_eq!(requested(&shifted), [LS2_SHA]);
    assert_eq!(shifted.status.lock().unwrap()["orin_ls2_stage"], "failed");
    assert_eq!(selection::approved(cache).unwrap().unwrap(), old);
    let mut retry = usb(cache, peer, true);
    warmup(&mut retry, 2, &old, 10);
    retry.connect().unwrap();
    assert_eq!(requested(&retry), [KR_V8_SHA]);
    assert!(!retry.app.as_ref().unwrap().orin_changed());
}

#[test]
fn ls2_does_not_evict_a_full_cache_or_install_on_an_incompatible_or_unhealthy_peer() {
    let mut full = hello(KR_V8_SHA, &[]);
    full["cached_models"] = json!((0..6).map(|n| format!("{n:064x}")).collect::<Vec<_>>());
    for (key, value) in [
        ("cached_models", full["cached_models"].clone()),
        ("cached_models", Value::Null),
        ("cached_models", json!(["bad"])),
        ("severity", json!("error")),
        ("telemetry", json!({"carrot_health":{"severity":"error"}})),
        ("stateful_v2", json!(false)),
        ("carrot_nav_u8_v1", json!(false)),
        ("device", json!("NVIDIA RTX")),
    ] {
        let dir = tempfile::tempdir().unwrap();
        let mut peer = hello(KR_V8_SHA, &[]);
        peer[key] = value;
        let mut client = usb(dir.path(), peer.clone(), true);
        client.jetson_peer = true;
        assert!(client.ensure_ls2(&mut peer, true).unwrap().is_none());
        assert!(client.transport.sent.is_empty());
        assert!(!dir.path().join("ls2-install-boot").exists());
        if peer == full {
            assert_eq!(
                client.status.lock().unwrap()["orin_ls2_error"],
                "orin_cache_full"
            );
        }
    }
}

#[test]
fn ls2_error_hello_blocks_saved_cache_and_only_resumes_an_approved_resident_fallback() {
    let dir = tempfile::tempdir().unwrap();
    let cache = dir.path();
    jetson_pick::save_t6w5(cache, &link()).unwrap();
    jetson_pick::save_ls2(cache, &link(), true).unwrap();
    let ls2 = jetson_pick::ls2_spec().unwrap();
    let old = jetson_pick::t6w5_spec().unwrap();
    selection::remember(cache, &ls2).unwrap();
    let mut peer = hello(LS2_SHA, &[LS2_SHA, T6W5_SHA]);
    peer["telemetry"] = json!({"carrot_health":{"severity":"error"}});
    for loaded in [LS2_SHA, T6W5_SHA, crate::contract::SHA256] {
        peer["loaded"] = json!(loaded);
        let mut moving = usb(cache, peer.clone(), false);
        assert!(moving.connect().is_err());
        assert_eq!(moving.transport.sent.len(), 1, "HELLO only for {loaded}");
        assert_eq!(selection::approved(cache).unwrap().unwrap(), ls2);
    }
    for parked in [true, false] {
        peer["loaded"] = json!(if parked { LS2_SHA } else { T6W5_SHA });
        let mut fallback = usb(cache, peer.clone(), parked);
        warmup(&mut fallback, 2, &old, 10);
        assert_eq!(fallback.connect().unwrap()["artifact_sha256"], T6W5_SHA);
        assert_eq!(requested(&fallback), [T6W5_SHA]);
        assert_eq!(selection::approved(cache).unwrap().unwrap(), old);
        assert_eq!(jetson_pick::read(cache).unwrap(), LS2_ID);
        let mut status = fallback.status.lock().unwrap().clone();
        status["transport"] = json!("usb");
        assert_eq!(status["orin_ls2_cached"], false);
        assert_eq!(status["orin_ls2_stage"], "failed");
        assert!(!jetson_pick::can_verify_ls2(&status, true));
        assert!(jetson_pick::save_ls2(cache, &status, true).is_err());
    }
    peer["telemetry"]["carrot_health"]["severity"] = json!("ok");
    let mut healthy = usb(cache, peer, true);
    warmup(&mut healthy, 2, &ls2, 10);
    assert_eq!(healthy.connect().unwrap()["artifact_sha256"], LS2_SHA);
    assert_eq!(requested(&healthy), [LS2_SHA]);
}

#[test]
fn ls2_counts_hidden_plans_and_fails_closed_on_malformed_counts() {
    for count in [
        json!(5),
        json!(6),
        json!(7),
        json!(-1),
        json!("5"),
        Value::Null,
    ] {
        let dir = tempfile::tempdir().unwrap();
        let mut peer = hello(KR_V8_SHA, &[KR_V8_SHA]);
        peer["cached_artifact_count"] = count.clone();
        let mut client = usb(dir.path(), peer.clone(), false);
        client.jetson_peer = true;
        client.ensure_ls2(&mut peer, false).unwrap();
        assert_eq!(client.app.as_ref().unwrap().ls2_pending, count == 5);
        assert_eq!(
            client.status.lock().unwrap()["orin_ls2_error"] == "orin_cache_full",
            count != 5
        );
        assert!(client.transport.sent.is_empty());
        assert!(!dir.path().join("ls2-install-boot").exists());
    }
}

fn interrupted_build(cache: &Path, old: &ModelSpec) -> Value {
    let mut peer = hello(&old.sha256, &[&old.sha256]);
    let mut first = usb(cache, peer.clone(), true);
    first.transport.replies.push_back(json_reply(
        4,
        2,
        json!({"state":"building","sha256":LS2_SHA}),
    ));
    assert!(matches!(first.connect(), Err(Error::Closed)));
    assert_eq!(requested(&first), [LS2_SHA]);
    peer["loaded"] = Value::Null;
    peer
}

#[test]
fn ls2_comma_reboot_keeps_the_parked_build_budget_until_the_driving_engine_is_warm() {
    for t6w5 in [false, true] {
        let dir = tempfile::tempdir().unwrap();
        let cache = dir.path();
        let old = if t6w5 {
            jetson_pick::save_t6w5(cache, &link()).unwrap();
            jetson_pick::t6w5_spec().unwrap()
        } else {
            ModelSpec::parse(crate::model_spec::LEGACY_JSON.as_bytes()).unwrap()
        };
        selection::remember(cache, &old).unwrap();
        let mut peer = interrupted_build(cache, &old);
        let pending = cache.join("ls2-install-boot");
        assert!(pending.exists());
        fs::write(&pending, format!("previous-boot {LS2_SHA}")).unwrap();
        peer["telemetry"] = json!({"carrot_health":{"severity":"error"}});
        let mut moving = usb(cache, peer.clone(), false);
        assert!(matches!(
            moving.connect(),
            Err(Error::Contract("park before restoring the Orin model"))
        ));
        assert_eq!(moving.transport.sent.len(), 1);
        let mut probe = usb(cache, peer.clone(), true);
        probe.jetson_peer = true;
        let budget = probe
            .ls2_restore_deadline(&peer)
            .unwrap()
            .unwrap()
            .remaining()
            .unwrap();
        assert!(budget > Duration::from_secs(890) && budget <= Duration::from_secs(900));
        for frames in [9, 10] {
            let mut recovery = usb(cache, peer.clone(), true);
            recovery.transport.replies.extend([
                json_reply(4, 2, json!({"state":"building","sha256":old.sha256})),
                ready(0, &old),
                json_reply(2, 3, hello(&old.sha256, &[&old.sha256, LS2_SHA])),
            ]);
            warmup(&mut recovery, 4, &old, frames);
            let result = recovery.connect();
            assert_eq!(requested(&recovery), [old.sha256.as_str(); 2]);
            if frames == 9 {
                assert!(result.is_err());
                assert!(pending.exists());
            } else {
                assert_eq!(result.unwrap()["artifact_sha256"], old.sha256);
                assert!(!pending.exists());
            }
        }
        assert!(probe.ls2_restore_deadline(&peer).unwrap().is_none());
        assert_eq!(selection::approved(cache).unwrap().unwrap(), old);
    }
}

#[test]
fn ls2_recovery_error_hello_does_not_rebind_or_approve_the_cached_ls2_engine() {
    let dir = tempfile::tempdir().unwrap();
    let cache = dir.path();
    let old = jetson_pick::t6w5_spec().unwrap();
    jetson_pick::save_t6w5(cache, &link()).unwrap();
    selection::remember(cache, &old).unwrap();
    let mut peer = interrupted_build(cache, &old);
    jetson_pick::save_ls2(cache, &link(), true).unwrap();
    peer["cached_models"] = json!([T6W5_SHA, LS2_SHA]);
    let mut client = usb(cache, peer.clone(), true);
    peer["loaded"] = json!(LS2_SHA);
    peer["telemetry"] = json!({"carrot_health":{"severity":"error"}});
    client.transport.replies.extend([
        ready(2, &jetson_pick::ls2_spec().unwrap()),
        json_reply(2, 3, peer),
    ]);
    assert!(matches!(
        client.connect(),
        Err(Error::Contract("LS2 unavailable after recovery HELLO"))
    ));
    assert_eq!(requested(&client), [LS2_SHA]);
    assert_eq!(client.status.lock().unwrap()["orin_ls2_cached"], false);
    assert_eq!(selection::approved(cache).unwrap().unwrap(), old);
    assert!(cache.join("ls2-install-boot").exists());

    // The inverse transition also happens: health can recover while the
    // queued fallback is loading. Only a refreshed LS2 listing can rejoin.
    for listed in [false, true] {
        let mut peer = hello(T6W5_SHA, &[T6W5_SHA, LS2_SHA]);
        peer["loaded"] = Value::Null;
        peer["telemetry"] = json!({"carrot_health":{"severity":"error"}});
        let mut client = usb(cache, peer, true);
        let mut fresh = hello(T6W5_SHA, &[T6W5_SHA]);
        if listed {
            fresh["cached_models"] = json!([T6W5_SHA, LS2_SHA]);
        }
        client
            .transport
            .replies
            .extend([ready(2, &old), json_reply(2, 3, fresh)]);
        warmup(&mut client, 4, &old, 10);
        assert_eq!(client.connect().unwrap()["artifact_sha256"], T6W5_SHA);
        client.report(
            "ready",
            "ready",
            None,
            Some(&json!({"carrot_health":{"severity":"ok"}})),
        );
        assert_eq!(client.ls2_resumable(), listed);
        assert_eq!(requested(&client), [T6W5_SHA; 2]);
        if !listed {
            fs::rename(
                cache.join("ls2-restored-boot"),
                cache.join("ls2-install-boot"),
            )
            .unwrap();
        }
    }
}

#[test]
fn ls2_reconnect_keeps_the_queued_pick_and_refreshes_inventory_after_success_or_failure() {
    for (t6w5, cached) in [(true, true), (true, false), (false, true), (false, false)] {
        let dir = tempfile::tempdir().unwrap();
        let cache = dir.path();
        let old = if t6w5 {
            jetson_pick::save(cache, "n16-kr-v8").unwrap();
            jetson_pick::save_t6w5(cache, &link()).unwrap();
            jetson_pick::t6w5_spec().unwrap()
        } else {
            ModelSpec::parse(crate::model_spec::LEGACY_JSON.as_bytes()).unwrap()
        };
        selection::remember(cache, &old).unwrap();
        let peer = interrupted_build(cache, &old);
        let mut client = usb(cache, peer, true);
        let mut fresh = hello(&old.sha256, &[&old.sha256]);
        if cached {
            fresh["cached_models"] = json!([old.sha256, LS2_SHA]);
        }
        // EngineHost answers for the requested SHA even during the other
        // build, then sends sequence zero when the queued engine loads.
        client.transport.replies.extend([
            json_reply(4, 2, json!({"state":"building","sha256":old.sha256})),
            json_reply(7, 0, json!({"frac":0.8})),
            json_reply(4, 0, json!({"state":"building","sha256":old.sha256})),
            ready(0, &old),
            json_reply(2, 3, fresh),
        ]);
        warmup(&mut client, 4, &old, 10);
        assert_eq!(client.connect().unwrap()["artifact_sha256"], old.sha256);
        assert_eq!(requested(&client), [old.sha256.as_str(); 2]);
        assert_eq!(
            Header::decode(client.transport.sent[2][..32].try_into().unwrap())
                .unwrap()
                .kind,
            1
        );
        assert_eq!(selection::approved(cache).unwrap().unwrap(), old);
        assert_eq!(
            jetson_pick::read(cache).unwrap(),
            if t6w5 {
                jetson_pick::T6W5_ID
            } else {
                "default"
            }
        );
        let status = client.status.lock().unwrap();
        assert_eq!(status["orin_ls2_cached"], cached);
        assert_eq!(
            status["orin_ls2_stage"],
            if cached { "cached" } else { "failed" }
        );
        assert_eq!(status["orin_ls2_error"].is_null(), cached);
    }
}

#[test]
fn ls2_reconnect_has_one_build_budget_and_aborts_the_wait_on_shift() {
    use std::sync::atomic::{AtomicBool, Ordering};
    struct Shift(AppWire, Arc<AtomicBool>);
    impl Transport for Shift {
        fn send(&mut self, bytes: &[u8], deadline: Deadline) -> Result<(), Error> {
            self.0.send(bytes, deadline)
        }
        fn receive(&mut self, deadline: Deadline) -> Result<Message, Error> {
            let msg = self.0.receive(deadline)?;
            if msg.header.kind == 7 {
                self.1.store(false, Ordering::Release);
            }
            Ok(msg)
        }
        fn close(&mut self) {
            self.0.close();
        }
    }
    let dir = tempfile::tempdir().unwrap();
    let cache = dir.path();
    jetson_pick::save_t6w5(cache, &link()).unwrap();
    let old = jetson_pick::t6w5_spec().unwrap();
    selection::remember(cache, &old).unwrap();
    let peer = interrupted_build(cache, &old);
    let mut probe = usb(cache, peer.clone(), true);
    probe.jetson_peer = true;
    let remaining = probe
        .ls2_restore_deadline(&peer)
        .unwrap()
        .unwrap()
        .remaining()
        .unwrap();
    assert!(remaining > Duration::from_secs(890) && remaining <= Duration::from_secs(900));
    let parked = Arc::new(AtomicBool::new(true));
    let mut wire = probe.transport;
    wire.replies.extend([
        json_reply(4, 2, json!({"state":"building","sha256":T6W5_SHA})),
        json_reply(7, 0, json!({"frac":0.3})),
        ready(0, &old),
    ]);
    let mut client = Client::app(Shift(wire, Arc::clone(&parked)), cache.to_owned());
    client.app.as_mut().unwrap().parked = Arc::new(move || parked.load(Ordering::Acquire));
    assert!(matches!(
        client.connect(),
        Err(Error::Contract("park until the Jetson model is prepared"))
    ));
    assert!(client.transport.0.closed);
    assert_eq!(client.transport.0.sent.len(), 2);
    assert_eq!(client.transport.0.replies.len(), 1);
    assert_eq!(selection::approved(cache).unwrap().unwrap(), old);
}

#[test]
fn ls2_timeout_closes_the_transport_and_reconnect_restores_the_default_without_rebuilding() {
    struct Timeout(AppWire);
    impl Transport for Timeout {
        fn send(&mut self, bytes: &[u8], deadline: Deadline) -> Result<(), Error> {
            self.0.send(bytes, deadline)?;
            if Header::decode(bytes[..32].try_into().unwrap())?.kind == 3 {
                assert!(deadline.remaining()? <= Duration::from_secs(2));
                return Err(Error::Deadline);
            }
            Ok(())
        }
        fn receive(&mut self, deadline: Deadline) -> Result<Message, Error> {
            self.0.receive(deadline)
        }
        fn close(&mut self) {
            self.0.close();
        }
    }
    let dir = tempfile::tempdir().unwrap();
    let cache = dir.path();
    let old = ModelSpec::parse(crate::model_spec::LEGACY_JSON.as_bytes()).unwrap();
    let peer = hello(&old.sha256, &[&old.sha256]);
    let wire = usb(cache, peer.clone(), true).transport;
    let mut timed = Client::app(Timeout(wire), cache.to_owned());
    timed.app.as_mut().unwrap().parked = Arc::new(|| true);
    assert!(matches!(timed.connect(), Err(Error::Deadline)));
    assert!(timed.transport.0.closed);
    assert_eq!(
        timed.status.lock().unwrap()["orin_ls2_error"],
        "orin_engine_timeout"
    );
    for cached in [vec![], vec![LS2_SHA]] {
        let mut busy = hello(&old.sha256, &cached);
        busy["loaded"] = Value::Null;
        for (field, value) in [
            ("loaded", Value::Null),
            ("telemetry", json!({"carrot_health":{"severity":"error"}})),
            ("cached_models", Value::Null),
            ("cached_models", json!("bad")),
            ("stateful_v2", json!(false)),
            ("carrot_nav_u8_v1", json!(false)),
            ("device", Value::Null),
            ("carrot_host", Value::Null),
            ("backend", Value::Null),
        ] {
            let mut peer = busy.clone();
            peer[field] = value;
            let mut moving = usb(cache, peer, false);
            assert!(moving.connect().is_err());
            assert_eq!(
                moving.transport.sent.len(),
                1,
                "moving fallback after bad {field}"
            );
        }
    }
    let mut reconnect = usb(cache, peer, true);
    warmup(&mut reconnect, 2, &old, 10);
    assert_eq!(reconnect.connect().unwrap()["artifact_sha256"], old.sha256);
    assert_eq!(requested(&reconnect), [old.sha256]);
    assert_eq!(jetson_pick::read(cache).unwrap(), "default");
}

#[test]
fn ls2_manual_activation_aborts_if_park_is_lost_before_warmup() {
    let dir = tempfile::tempdir().unwrap();
    let cache = dir.path();
    let old = jetson_pick::t6w5_spec().unwrap();
    jetson_pick::save_t6w5(cache, &link()).unwrap();
    selection::remember(cache, &old).unwrap();
    jetson_pick::save_ls2(cache, &link(), true).unwrap();
    let mut client = usb(cache, hello(T6W5_SHA, &[T6W5_SHA, LS2_SHA]), true);
    warmup(&mut client, 2, &jetson_pick::ls2_spec().unwrap(), 10);
    let status = Arc::clone(&client.status);
    client.app.as_mut().unwrap().parked =
        Arc::new(move || status.lock().unwrap()["preparation"]["stage"] != "warmup");
    assert!(client.connect().is_err());
    assert_eq!(client.transport.sent.len(), 2);
    assert_ne!(client.status.lock().unwrap()["state"], "ready");
    assert_eq!(selection::approved(cache).unwrap().unwrap(), old);
    assert!(!jetson_pick::ls2_warmup_blocked(cache).unwrap());
}

#[test]
fn an_app_cannot_request_ls2_as_its_own_model() {
    let dir = tempfile::tempdir().unwrap();
    let spec = serde_json::to_value(jetson_pick::ls2_spec().unwrap()).unwrap();
    let mut client = Client::app(app_wire(&spec, 3), dir.path().to_owned());
    assert!(client.connect().is_err());
    assert_eq!(client.transport.sent.len(), 1);
    assert!(selection::approved(dir.path()).unwrap().is_none());
}

fn transfer(cache: &Path, data: &[u8]) -> (Client<AppWire>, ModelSpec) {
    use sha2::{Digest, Sha256};
    let mut spec = jetson_pick::ls2_spec().unwrap();
    spec.sha256 = format!("{:x}", Sha256::digest(data));
    spec.nbytes = data.len() as u64;
    let mut client = usb(cache, hello(T6W5_SHA, &[T6W5_SHA]), true);
    client.jetson_peer = true;
    client.app.as_mut().unwrap().parked_setup = true;
    client.transport.replies = (1..=2)
        .map(|seq| {
            json_reply(
                4,
                seq,
                json!({"sha256":spec.sha256,"state":"need_upload","chunk":4}),
            )
        })
        .collect();
    (client, spec)
}

#[test]
fn ls2_download_checks_size_and_sha_then_uploads_once_and_waits_for_ready() {
    use std::{
        io::{Read, Write},
        net::TcpListener,
        thread,
    };
    let bytes = b"abcdefgh";
    for valid in [false, true] {
        let dir = tempfile::tempdir().unwrap();
        let (mut client, spec) = transfer(dir.path(), bytes);
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let url = format!(
            "http://{}/fixture?private=example",
            listener.local_addr().unwrap()
        );
        let server = thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            stream
                .set_read_timeout(Some(Duration::from_secs(2)))
                .unwrap();
            let mut request = Vec::new();
            let mut byte = [0];
            while !request.ends_with(b"\r\n\r\n") {
                stream.read_exact(&mut byte).unwrap();
                request.push(byte[0]);
            }
            stream
                .write_all(b"HTTP/1.1 200 OK\r\nContent-Length: 8\r\nConnection: close\r\n\r\n")
                .unwrap();
            stream
                .write_all(if valid { bytes } else { b"bad-data" })
                .unwrap();
        });
        client.transport.replies.extend([
            json_reply(7, 0, json!({"stage":"upload","frac":1.0})),
            json_reply(4, 5, json!({"state":"building","sha256":spec.sha256})),
            ready(0, &spec),
        ]);
        let engine = client.install_ls2(&spec, &url).unwrap();
        server.join().unwrap();
        let packets = &client.transport.sent;
        if valid {
            assert!(matches!(engine, OrinEngine::Ready(_)));
            let kinds: Vec<_> = packets
                .iter()
                .map(|data| Header::decode(data[..32].try_into().unwrap()).unwrap().kind)
                .collect();
            assert_eq!(kinds, [3, 3, 5, 5, 6]);
            for (i, packet) in packets[2..4].iter().enumerate() {
                assert_eq!(
                    u64::from_le_bytes(packet[32..40].try_into().unwrap()),
                    i as u64 * 4
                );
                assert_eq!(&packet[40..44], &bytes[i * 4..i * 4 + 4]);
            }
        } else {
            assert!(matches!(
                engine,
                OrinEngine::Unavailable("orin_download_failed")
            ));
            assert_eq!(packets.len(), 1);
        }
        assert!(!client
            .status
            .lock()
            .unwrap()
            .to_string()
            .contains("private"));
        assert_eq!(fs::read_dir(dir.path()).unwrap().count(), 0);
    }
}

#[test]
fn ls2_verified_local_cache_rechecks_the_peer_and_never_finishes_an_interrupted_upload() {
    let data = b"abcdefgh";
    for scenario in ["peer_ready", "wrong_sha", "shift"] {
        let dir = tempfile::tempdir().unwrap();
        let (mut client, spec) = transfer(dir.path(), data);
        let path = dir.path().join(format!("{}.onnx", spec.sha256));
        fs::write(&path, data).unwrap();
        match scenario {
            "peer_ready" => client.transport.replies[1] = ready(2, &spec),
            "wrong_sha" => {
                client.transport.replies[1] =
                    json_reply(4, 2, json!({"sha256":T6W5_SHA, "state":"need_upload"}))
            }
            _ => {
                let status = Arc::clone(&client.status);
                client.app.as_mut().unwrap().parked =
                    Arc::new(move || status.lock().unwrap()["preparation"]["stage"] != "upload");
            }
        }
        let result = client.install_ls2(&spec, "");
        match scenario {
            "peer_ready" => assert!(matches!(result, Ok(OrinEngine::Ready(_)))),
            "wrong_sha" => assert!(matches!(
                result,
                Ok(OrinEngine::Unavailable("orin_engine_rejected"))
            )),
            _ => assert!(matches!(
                result,
                Err(Error::Contract("park until the Jetson model is prepared"))
            )),
        }
        assert_eq!(path.exists(), scenario != "peer_ready");
        assert_eq!(
            client.transport.sent.len(),
            if scenario == "shift" { 3 } else { 2 }
        );
    }
}

const OOM: &str = "RuntimeError: failed to deserialize engine /cache/springbok.plan";

#[test]
fn parked_engine_out_of_memory_retries_the_saved_model_before_any_fallback() {
    let dir = tempfile::tempdir().unwrap();
    let cache = dir.path();
    let saved = jetson_pick::springbok_spec().unwrap();
    jetson_pick::save_springbok(cache, &link(), true).unwrap();
    selection::remember(cache, &saved).unwrap();
    let pick = fs::read(cache.join("orin-model")).unwrap();
    let failed = |seq| {
        json_reply(
            4,
            seq,
            json!({"state":"failed","sha256":SPRINGBOK_SHA,"detail":OOM}),
        )
    };
    let peer = hello(LS2_SHA, &[SPRINGBOK_SHA, LS2_SHA, KR_V8_SHA]);
    let mut client = usb(cache, peer.clone(), true);
    client.transport.replies.extend([
        json_reply(4, 2, json!({"state":"building","sha256":SPRINGBOK_SHA})),
        failed(0),
        failed(0), // old completion repeated before the new request's reply
        failed(2),
        json_reply(4, 3, json!({"state":"building","sha256":SPRINGBOK_SHA})),
        failed(0),
        failed(0),
    ]);
    warmup(&mut client, 4, &saved, 10);
    assert_eq!(client.connect().unwrap()["artifact_sha256"], SPRINGBOK_SHA);
    assert_eq!(requested(&client), [SPRINGBOK_SHA; 3]);
    assert!(client.status.lock().unwrap()["orin_springbok_error"].is_null());
    assert_eq!(fs::read(cache.join("orin-model")).unwrap(), pick);

    // Bounded, and any other failure keeps the immediate fallback.
    for (detail, attempts) in [
        (OOM, 4),
        ("CUDA out of memory", 4),
        ("RuntimeError: memory layout mismatch", 1),
        ("RuntimeError: bad shape", 1),
    ] {
        let mut client = usb(cache, peer.clone(), true);
        for seq in 0..attempts {
            client.transport.replies.push_back(json_reply(
                4,
                2 + seq,
                json!({"state":"failed","sha256":SPRINGBOK_SHA,"detail":detail}),
            ));
        }
        assert!(client.connect().is_err());
        let sent = requested(&client);
        let tried = sent.iter().filter(|sha| *sha == SPRINGBOK_SHA).count();
        assert_eq!(tried, attempts as usize);
        assert_ne!(sent.last().unwrap(), SPRINGBOK_SHA);
    }
}

#[test]
fn ls2_memory_retry_requires_new_healthy_telemetry_and_keeps_a_real_failure() {
    let dir = tempfile::tempdir().unwrap();
    let cache = dir.path();
    let old = jetson_pick::t6w5_spec().unwrap();
    let ls2 = jetson_pick::ls2_spec().unwrap();
    jetson_pick::save_t6w5(cache, &link()).unwrap();
    jetson_pick::save_ls2(cache, &link(), true).unwrap();
    for severity in ["error", "unknown", "ok", "warning"] {
        selection::remember(cache, &old).unwrap();
        let mut client = usb(cache, hello(T6W5_SHA, &[T6W5_SHA, LS2_SHA]), true);
        client.transport.replies.extend([
            json_reply(
                4,
                2,
                json!({"state":"failed","sha256":LS2_SHA,"detail":OOM}),
            ),
            json_reply(
                13,
                3,
                json!({"carrot_health":{"severity":severity,"age_s":0.1}}),
            ),
        ]);
        let healthy = matches!(severity, "ok" | "warning");
        let selected = if healthy { &ls2 } else { &old };
        warmup(&mut client, 4, selected, 10);
        assert_eq!(
            client.connect().unwrap()["artifact_sha256"],
            selected.sha256
        );
        assert_eq!(requested(&client), [LS2_SHA, selected.sha256.as_str()]);
        if !healthy {
            let recovered = json!({"carrot_health":{"severity":"ok","age_s":0.1}});
            client.report("ready", "ready", None, Some(&recovered));
            assert!(!client.ls2_resumable());
            assert_eq!(
                client.status.lock().unwrap()["orin_ls2_error"],
                "orin_engine_unavailable"
            );
        }
    }
}

#[test]
fn memory_wait_rechecks_park_and_cancellation_after_the_last_sleep_and_respects_deadlines() {
    use std::sync::atomic::{AtomicUsize, Ordering};
    let dir = tempfile::tempdir().unwrap();
    let mut client = usb(dir.path(), hello(T6W5_SHA, &[T6W5_SHA]), true);
    let deadline = Deadline::after(Duration::from_secs(1)).unwrap();
    assert!(!client
        .wait_for_memory(Duration::from_secs(2), deadline)
        .unwrap());
    let checks = AtomicUsize::new(0);
    client.app.as_mut().unwrap().parked =
        Arc::new(move || checks.fetch_add(1, Ordering::Relaxed) == 0);
    assert!(matches!(
        client.wait_for_memory(Duration::from_millis(1), deadline),
        Err(Error::Contract("park until the Jetson model is prepared"))
    ));
    client.app.as_mut().unwrap().parked = Arc::new(|| true);
    let checks = AtomicUsize::new(0);
    client.set_connected_check(Arc::new(move || {
        checks.fetch_add(1, Ordering::Relaxed) == 0
    }));
    assert!(matches!(
        client.wait_for_memory(Duration::from_millis(1), deadline),
        Err(Error::Closed)
    ));
    assert!(client.transport.sent.is_empty());
}

#[test]
fn engine_out_of_memory_is_never_retried_after_leaving_park() {
    use std::sync::atomic::{AtomicBool, Ordering};
    struct Shift(AppWire, Arc<AtomicBool>);
    impl Transport for Shift {
        fn send(&mut self, bytes: &[u8], deadline: Deadline) -> Result<(), Error> {
            self.0.send(bytes, deadline)
        }
        fn receive(&mut self, deadline: Deadline) -> Result<Message, Error> {
            let msg = self.0.receive(deadline)?;
            if msg.header.kind == 4 {
                self.1.store(false, Ordering::Release);
            }
            Ok(msg)
        }
        fn close(&mut self) {
            self.0.close();
        }
    }
    let dir = tempfile::tempdir().unwrap();
    let cache = dir.path();
    let saved = jetson_pick::springbok_spec().unwrap();
    jetson_pick::save_springbok(cache, &link(), true).unwrap();
    selection::remember(cache, &saved).unwrap();
    for start_parked in [true, false] {
        let mut wire = usb(cache, hello(SPRINGBOK_SHA, &[SPRINGBOK_SHA]), true).transport;
        wire.replies.push_back(json_reply(
            4,
            2,
            json!({"state":"failed","sha256":SPRINGBOK_SHA,"detail":OOM}),
        ));
        let parked = Arc::new(AtomicBool::new(start_parked));
        let mut client = Client::app(Shift(wire, Arc::clone(&parked)), cache.to_owned());
        client.app.as_mut().unwrap().parked = Arc::new(move || parked.load(Ordering::Acquire));
        assert!(client.connect().is_err());
        assert!(client.transport.0.replies.is_empty());
        assert_eq!(client.transport.0.sent.len(), 2, "HELLO and one ENGINE_REQ");
    }
}

#[test]
fn ls2_held_by_a_past_host_error_is_offered_again_once_the_host_recovers() {
    let dir = tempfile::tempdir().unwrap();
    let cache = dir.path();
    let old = jetson_pick::t6w5_spec().unwrap();
    jetson_pick::save_t6w5(cache, &link()).unwrap();
    selection::remember(cache, &old).unwrap();
    let health = |severity: &str| json!({"carrot_health":{"severity":severity,"age_s":0.1}});
    let connect = |cached: &[&str], health: Value| {
        let mut peer = hello(T6W5_SHA, cached);
        peer["telemetry"] = health;
        let mut client = usb(cache, peer, true);
        warmup(&mut client, 2, &old, 10);
        client.connect().unwrap();
        client
    };
    let view = |client: &Client<AppWire>| {
        let mut status = client.status.lock().unwrap().clone();
        status["transport"] = json!("usb");
        status
    };
    let mut client = connect(&[T6W5_SHA, LS2_SHA], health("error"));
    // Missing, unknown and still-failing health must not release the plan.
    for state in [
        json!({}),
        health("unknown"),
        health("error"),
        json!({"carrot_health":{"severity":"ok","age_s":3.1}}),
    ] {
        client.report("ready", "ready", None, Some(&state));
        let status = view(&client);
        assert_eq!(status["orin_ls2_stage"], "failed");
        assert!(!jetson_pick::can_verify_ls2(&status, true));
    }
    client.report("ready", "ready", None, Some(&health("ok")));
    let status = view(&client);
    assert_eq!(status["orin_ls2_cached"], true);
    assert_eq!(status["orin_ls2_stage"], "cached");
    assert!(status["orin_ls2_error"].is_null());
    assert!(jetson_pick::can_verify_ls2(&status, true));
    assert!(!client.ls2_resumable(), "T6w5 is the saved choice");

    // A plan that is not there, and a real LS2 failure, both stay failed.
    let client = connect(&[T6W5_SHA], health("error"));
    client.report("ready", "ready", None, Some(&health("ok")));
    assert_eq!(view(&client)["orin_ls2_cached"], false);
    assert_eq!(view(&client)["orin_ls2_stage"], "failed");
    let client = connect(&[T6W5_SHA, LS2_SHA], health("error"));
    client.ls2_failed("orin_warmup_failed");
    client.report("ready", "ready", None, Some(&health("ok")));
    assert_eq!(view(&client)["orin_ls2_error"], "orin_warmup_failed");

    // With LS2 saved, the parked link rejoins to verify it; moving never does.
    jetson_pick::save_ls2(cache, &link(), true).unwrap();
    let mut client = connect(&[T6W5_SHA, LS2_SHA], health("error"));
    assert!(!client.ls2_resumable());
    client.report("ready", "ready", None, Some(&health("ok")));
    assert!(client.ls2_resumable());
    client.transport.replies.extend([
        json_reply(13, 13, health("error")),
        json_reply(13, 14, health("warning")),
    ]);
    client.idle_at = 0;
    client.idle().unwrap();
    assert!(!client.ls2_resumable());
    client.report("ready", "ready", None, Some(&health("warning")));
    client.app.as_mut().unwrap().parked = Arc::new(|| false);
    assert!(!client.ls2_resumable());
    client.app.as_mut().unwrap().parked = Arc::new(|| true);
    client.idle_at = 0;
    assert!(matches!(
        client.idle(),
        Err(Error::Contract("parked Orin model preparation requested"))
    ));

    // A new Client is constructed after every USB rejoin. A second bad
    // greeting followed by good telemetry must keep the fallback connected.
    let mut retry = connect(&[T6W5_SHA, LS2_SHA], health("error"));
    retry.report("ready", "ready", None, Some(&health("ok")));
    retry.transport.replies.extend([
        json_reply(13, 13, health("ok")),
        json_reply(13, 14, health("ok")),
    ]);
    retry.idle_at = 0;
    retry.idle().unwrap();
    assert!(!retry.transport.closed);
    jetson_pick::request_ls2_verification(cache, &view(&retry), true).unwrap();
    retry.idle_at = 0;
    assert!(matches!(
        retry.idle(),
        Err(Error::Contract("parked Orin model preparation requested"))
    ));

    jetson_pick::ls2_warmup_failed(cache).unwrap();
    let blocked = connect(&[T6W5_SHA, LS2_SHA], health("error"));
    blocked.report("ready", "ready", None, Some(&health("ok")));
    assert!(!blocked.ls2_resumable());
    let status = view(&blocked);
    assert_eq!(status["orin_ls2_error"], "orin_warmup_failed");
    assert_eq!(status["orin_ls2_stage"], "failed");
    assert!(jetson_pick::save_ls2(cache, &status, true).is_ok());
    assert!(blocked.app.as_ref().unwrap().orin_changed());
}
