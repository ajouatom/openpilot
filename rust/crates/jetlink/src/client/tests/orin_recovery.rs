use super::*;
use crate::{jetson_pick as picks, model_spec::ModelSpec};
use std::{path::Path, sync::Arc};

fn hello(loaded: Option<&str>) -> Value {
    json!({"protocol":2, "carrot_host":"jetson", "backend":"trt","device":"NVIDIA Orin",
        "loaded":loaded, "stateful_v2":true, "carrot_nav_u8_v1":true,
        "cached_models":[picks::KR_V9_SHA,picks::LS2_NAV_V2_A0_SHA]})
}

fn client(cache: &Path, greeting: Value, parked: bool) -> Client<AppWire> {
    let wire = AppWire {
        version: wire::Version::V2,
        replies: [json_reply(2, 1, greeting)].into(),
        sent: vec![],
        closed: false,
    };
    let mut c = Client::app(wire, cache.into());
    c.app.as_mut().unwrap().parked = Arc::new(move || parked);
    c
}

fn ready(seq: u32, spec: &ModelSpec) -> Message {
    json_reply(
        4,
        seq,
        json!({"state":"ready","sha256":spec.sha256,"spec":spec}),
    )
}

fn warmup(c: &mut Client<AppWire>, seq: u32, spec: &ModelSpec, frames: u32) {
    let values = vec![0.; spec.output_count().unwrap()];
    c.transport
        .replies
        .extend((0..frames).map(|frame| reply(seq + frame, frame, 0, &values)));
}

fn requests(c: &Client<AppWire>) -> Vec<String> {
    c.transport
        .sent
        .iter()
        .filter_map(|bytes| {
            let h = Header::decode(bytes[..32].try_into().unwrap()).unwrap();
            if h.kind != 3 {
                return None;
            }
            let body: Value = serde_json::from_slice(&bytes[32..32 + h.length as usize]).unwrap();
            Some(body["sha256"].as_str().unwrap().into())
        })
        .collect()
}

#[test]
fn oom_retries_only_the_same_parked_engine_and_skips_duplicate_failure_notifications() {
    for success in [false, true] {
        let dir = tempfile::tempdir().unwrap();
        picks::save(dir.path(), "n16-kr-v9").unwrap();
        let spec = picks::resolve(dir.path()).unwrap().unwrap().spec;
        let mut c = client(dir.path(), hello(None), true);
        let failed = |seq| {
            json_reply(
                4,
                seq,
                json!({"state":"failed","sha256":spec.sha256,"detail":"TensorRT OOM"}),
            )
        };
        c.transport
            .replies
            .extend([failed(2), failed(0), failed(3), failed(4)]);
        if success {
            c.transport.replies.push_back(ready(5, &spec));
            warmup(&mut c, 6, &spec, 10);
        } else {
            c.transport.replies.push_back(failed(5));
        }
        let result = c.connect();
        assert_eq!(result.is_ok(), success, "{result:?}");
        assert_eq!(requests(&c), vec![picks::KR_V9_SHA; 4]);
        assert_eq!(dir.path().join("orin-build-pending").exists(), !success);
        assert_eq!(
            crate::selection::approved(dir.path()).unwrap().is_some(),
            success
        );
    }
}

#[test]
fn moving_non_memory_and_wrong_identity_errors_never_trigger_another_request() {
    for (parked, sha, detail) in [
        (false, picks::KR_V9_SHA, "out of memory"),
        (true, picks::KR_V9_SHA, "bad plan"),
        (true, picks::KR_V8_SHA, "out of memory"),
    ] {
        let dir = tempfile::tempdir().unwrap();
        picks::save(dir.path(), "n16-kr-v9").unwrap();
        let mut c = client(dir.path(), hello(Some(picks::KR_V9_SHA)), parked);
        c.transport.replies.push_back(json_reply(
            4,
            2,
            json!({"state":"failed","sha256":sha,"detail":detail}),
        ));
        assert!(c.connect().is_err());
        assert_eq!(requests(&c), [picks::KR_V9_SHA]);
    }
}

#[test]
fn unhealthy_hello_and_expired_or_bad_ls2_health_block_retries() {
    for severity in ["ok", "warning", "error", "stale"] {
        let dir = tempfile::tempdir().unwrap();
        picks::save(dir.path(), "ls2-nav-v2-a0").unwrap();
        let spec = picks::resolve(dir.path()).unwrap().unwrap().spec;
        let mut bad = hello(Some(&spec.sha256));
        bad["telemetry"] = json!({"carrot_health":{"severity":"error"}});
        let mut blocked = client(dir.path(), bad, true);
        assert!(blocked.connect().is_err());
        assert!(requests(&blocked).is_empty());
        let mut c = client(dir.path(), hello(None), true);
        let health = if severity == "stale" {
            json!({"severity":"ok","age_s":3})
        } else {
            json!({"severity":severity,"age_s":0.1})
        };
        c.transport.replies.extend([
            json_reply(4,2,json!({"state":"failed","sha256":spec.sha256,"detail":"failed to deserialize engine"})),
            json_reply(13,3,json!({"carrot_health":health})), ready(4,&spec)
        ]);
        warmup(&mut c, 5, &spec, 10);
        let valid = matches!(severity, "ok" | "warning");
        assert_eq!(c.connect().is_ok(), valid);
        assert_eq!(requests(&c).len(), if valid { 2 } else { 1 });
    }
}

#[test]
fn a_new_owner_waits_for_park_and_rebinds_the_current_selection_until_warm() {
    let dir = tempfile::tempdir().unwrap();
    let cache = dir.path();
    picks::save(cache, "ls2-nav-v2-a0").unwrap();
    let mut first = client(cache, hello(None), true);
    first.transport.replies.push_back(json_reply(
        4,
        2,
        json!({"state":"building","sha256":picks::LS2_NAV_V2_A0_SHA}),
    ));
    assert!(first.connect().is_err());
    assert!(cache.join("orin-build-pending").exists());
    picks::save(cache, "n16-kr-v9").unwrap();
    let spec = picks::resolve(cache).unwrap().unwrap().spec;
    let mut moving = client(cache, hello(None), false);
    assert!(moving.connect().is_err());
    assert!(requests(&moving).is_empty());
    for (fault, frames) in [
        ("severity", 10),
        ("stateful_v2", 10),
        ("carrot_nav_u8_v1", 10),
        ("", 9),
        ("", 10),
    ] {
        let mut c = client(cache, hello(None), true);
        let mut live = hello(Some(&spec.sha256));
        if !fault.is_empty() {
            live[fault] = if fault == "severity" {
                json!("error")
            } else {
                json!(false)
            };
        }
        c.transport.replies.extend([
            json_reply(4, 2, json!({"state":"building","sha256":spec.sha256})),
            json_reply(
                4,
                0,
                json!({"state":"failed","sha256":picks::LS2_NAV_V2_A0_SHA}),
            ),
            ready(0, &spec),
            json_reply(2, 3, live),
            ready(4, &spec),
        ]);
        warmup(&mut c, 5, &spec, frames);
        let ok = fault.is_empty() && frames == 10;
        assert_eq!(c.connect().is_ok(), ok);
        assert_eq!(
            requests(&c),
            vec![picks::KR_V9_SHA; if fault.is_empty() { 2 } else { 1 }]
        );
        assert_eq!(crate::selection::approved(cache).unwrap().is_some(), ok);
        assert_eq!(cache.join("orin-build-pending").exists(), !ok);
        assert_eq!(picks::read(cache).unwrap(), "n16-kr-v9");
    }
}

#[test]
fn legacy_pending_marker_is_respected_and_a_pick_change_cancels_preparation() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path();
    std::fs::write(path.join("ls2-install-boot"), "old-boot").unwrap();
    let mut c = client(path, hello(None), false);
    assert!(c.connect().is_err());
    assert!(requests(&c).is_empty());
    let mut c = client(path, hello(None), true);
    c.orin_choice(&hello(None)).unwrap();
    c.require_setup().unwrap();
    picks::save(path, "n16-kr-v8").unwrap();
    assert!(c.require_setup().is_err());
    assert!(path.join("ls2-install-boot").exists());
}

#[test]
fn springbok_is_cache_only_and_uses_twelve_scalars_without_a_nav_channel() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path();
    picks::save(path, "n16-kr-v9").unwrap();
    picks::save_springbok(
        path,
        &json!({"state":"ready","transport":"usb","orin_springbok_cached":true}),
        true,
    )
    .unwrap();
    let spec = picks::springbok_spec().unwrap();
    let mut peer = hello(None);
    peer["cached_models"] = json!([spec.sha256]);
    peer["carrot_nav_u8_v1"] = json!(false);
    let mut c = client(path, peer.clone(), true);
    c.transport.replies.push_back(ready(2, &spec));
    warmup(&mut c, 3, &spec, 10);
    c.connect().unwrap();
    assert_eq!(requests(&c), [picks::SPRINGBOK_SHA]);
    assert_eq!(c.session_contract().packed_count(), 12);
    assert_eq!(wire::word(&c.transport.sent[2], 36) & NAV_MAP_FLAG, 0);
    let mut missing = client(path, peer, true);
    missing.transport.replies.push_back(json_reply(
        4,
        2,
        json!({"state":"need_upload","sha256":spec.sha256}),
    ));
    assert!(missing
        .connect()
        .unwrap_err()
        .to_string()
        .contains("cached Orin engine"));
    assert_eq!(missing.transport.sent.len(), 2);
    let mut fallback = client(path, hello(None), true);
    assert!(fallback.connect().is_err());
    assert_eq!(requests(&fallback), [picks::KR_V9_SHA]);
    assert_eq!(picks::read(path).unwrap(), picks::SPRINGBOK_ID);
}

#[test]
fn missing_springbok_must_not_start_a_default_cold_load_while_moving() {
    let dir = tempfile::tempdir().unwrap();
    let link = json!({"state":"ready","transport":"usb","orin_springbok_cached":true});
    let mut held = link.clone();
    held["orin_health_hold"] = json!(true);
    assert!(picks::save_springbok(dir.path(), &held, true).is_err());
    picks::save_springbok(dir.path(), &link, true).unwrap();
    let mut c = client(dir.path(), hello(None), false);
    assert!(c.connect().is_err());
    assert!(requests(&c).is_empty());
    assert!(!dir.path().join("orin-build-pending").exists());
}
