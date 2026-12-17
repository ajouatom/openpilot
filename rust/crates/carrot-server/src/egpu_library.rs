//! Model library API and offroad maintenance from carrot's
//! `server/features/egpu_model.py` (`api_library`, `library_maintenance`).
use crate::http::{Body, RequestBody};
use http_body_util::BodyExt;
use hyper::{Method, Request, Response, StatusCode};
use openpilot_jetlink::{jetson_pick, status as jetlink_status};
use openpilot_params::Params;
use openpilot_usbgpu::library::Library;
use std::path::Path;

pub const ROUTE: &str = "/api/egpu/model/library";

pub fn monotonic() -> f64 {
    let t = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
    t.tv_sec as f64 + t.tv_nsec as f64 * 1e-9
}

/// jetlinkd's model cache (`JETLINK_MODEL_CACHE`), where the App pick lives.
fn jetlink_cache() -> std::path::PathBuf {
    std::env::var_os("JETLINK_MODEL_CACHE")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|| std::path::PathBuf::from("/data/jetlink"))
}

/// A Jetlink App switches models whenever asked, so a choice made here is
/// handed to it as a pick at the next connection while parked instead of
/// waiting for a reboot (the eGPU keeps its next-boot rule).
fn pick_for_app(library: &Library, key: &str) -> Result<(), String> {
    let at = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_err(|e| e.to_string())?
        .as_secs_f64();
    write_pick(library, key, at)
}

/// The pick an untouched model library stands for: the card shows its
/// choice (N16 by default) as the model, but no pick was sent until one was
/// made here, so an App with no model loaded waited forever ("No such file
/// or directory" from the missing link socket). Dated 1970, it is older than
/// any pick made in the App, so a model chosen there still wins.
pub fn ensure_default_app_pick(repository: &Path) {
    let cache = jetlink_cache();
    if cache.join(openpilot_jetlink::app_pick::FILE).exists() {
        return;
    }
    let library = Library::for_runtime(repository);
    let result = library
        .preferred()
        .map_err(|e| e.to_string())
        .and_then(|key| write_pick(&library, &key, 1.));
    if let Err(error) = result {
        eprintln!("model library: default App pick not saved: {error}");
    }
}

fn write_pick(library: &Library, key: &str, at: f64) -> Result<(), String> {
    let catalog = library.catalog().map_err(|e| e.to_string())?;
    let spec = library.model_spec(key).map_err(|e| e.to_string())?;
    let spec = openpilot_jetlink::model_spec::ModelSpec::parse(
        &serde_json::to_vec(&spec).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let pick = openpilot_jetlink::app_pick::AppPick {
        model: key.into(),
        name: catalog[key]["name"].as_str().unwrap_or(key).into(),
        url: library.onnx_url(key).map_err(|e| e.to_string())?,
        at,
        spec,
    };
    openpilot_jetlink::app_pick::write(&jetlink_cache(), &pick).map_err(|e| e.to_string())
}

/// The comma's own driving model (explicit, stable InternalDrivingModel values).
/// drivingd reads it when it starts, so a change applies from the next drive.
/// Index 5 is retired and must never select another model.
const INTERNAL_KEY: &str = "InternalDrivingModel";
const SCARAB_ROOT: &str = "driving-models-scarab";
const INTERNAL_MODELS: [(usize, &str, &str, &str); 6] = [
    (0, "cd210", "CD210", "driving-models"),
    (1, "cheddar", "Cheddar", "driving-models-cheddar"),
    (2, "popv2", "POPv2", "driving-models-popv2"),
    (3, "nd", "North Dakota", "driving-models-nd"),
    (4, "dtr6", "DTR6", "driving-models-dtr6"),
    (6, "scarab", "Scarab 1.0", SCARAB_ROOT),
];

fn internal_status(repository: &Path, params: Option<&Params>) -> serde_json::Value {
    let read = |key| params.and_then(|params| params.get(key).ok().flatten());
    let value = read(INTERNAL_KEY).unwrap_or_default();
    let index = std::str::from_utf8(value.trim_ascii())
        .ok()
        .and_then(|text| text.parse::<usize>().ok())
        .unwrap_or(0);
    let selected = INTERNAL_MODELS
        .iter()
        .find(|model| model.0 == index)
        .unwrap_or(&INTERNAL_MODELS[0]);
    // What drivingd actually loaded on the last start: {selected, running,
    // error}. Missing until the first drive after the comma starts.
    let last = read("InternalDrivingModelStatus")
        .and_then(|bytes| serde_json::from_slice::<serde_json::Value>(&bytes).ok())
        .filter(|last| {
            [
                jetson_pick::T6W5_ID,
                jetson_pick::SPRINGBOK_ID,
                jetson_pick::LS2_ID,
            ]
            .iter()
            .all(|key| last["selected"] != *key && last["running"] != *key)
        })
        .unwrap_or(serde_json::Value::Null);
    let models: Vec<_> = INTERNAL_MODELS
        .iter()
        .map(|&(_, id, name, directory)| {
            let root = repository.join("rust/bin").join(directory);
            if id == "scarab" {
                let available = openpilot_model_runtime::catalog::scarab_available(&root, false);
                return serde_json::json!({
                    "id": id, "name": name, "available": available, "noo": false,
                    "blocked_reason": (!available).then_some("scarab_qcom_unavailable"),
                });
            }
            let available = root.join("current.json").is_file();
            serde_json::json!({"id": id, "name": name, "available": available})
        })
        .collect();
    serde_json::json!({
        "selected": selected.1,
        "models": models,
        "last": last,
    })
}

fn select_internal(repository: &Path, key: &str) -> Result<(), String> {
    if key == jetson_pick::LS2_ID {
        return Err("ls2_jetson_only".into());
    }
    if key == jetson_pick::SPRINGBOK_ID {
        return Err("springbok_jetson_only".into());
    }
    if key == jetson_pick::T6W5_ID {
        return Err("t6w5_jetson_only".into());
    }
    let &(index, _, _, directory) = INTERNAL_MODELS
        .iter()
        .find(|model| model.1 == key)
        .ok_or("unknown internal model")?;
    if key == "scarab"
        && !openpilot_model_runtime::catalog::scarab_available(
            &repository.join("rust/bin").join(directory),
            true,
        )
    {
        return Err("scarab_qcom_unavailable".into());
    }
    Params::for_runtime()
        .and_then(|params| params.put(INTERNAL_KEY, index.to_string().as_bytes()))
        .map_err(|error| error.to_string())
}

fn fresh_jetlink_status() -> serde_json::Value {
    jetlink_status::read_fresh(Path::new(jetlink_status::LINK_STATUS), monotonic())
}

fn orin_parked() -> bool {
    openpilot_jetlink::park::offroad() || openpilot_jetlink::park::in_park()
}

fn add_model_choices(value: &mut serde_json::Value, repository: &Path, cache: &Path) {
    let params = Params::for_runtime().ok();
    value["internal_model"] = internal_status(repository, params.as_ref());
    value["orin_model"] = serde_json::json!(jetson_pick::read(cache).ok());
    value["orin_models"] = orin_models(&fresh_jetlink_status(), orin_parked());
}

fn orin_models(link: &serde_json::Value, parked: bool) -> serde_json::Value {
    let blocked_reason = jetson_pick::t6w5_blocked_reason(link);
    let pending = jetson_pick::springbok_blocked_reason(link, parked);
    let ls2 = jetson_pick::ls2_blocked_reason(link, parked);
    serde_json::json!([
        {"id": "default", "available": true},
        {"id": "n16", "name": "N16 Nav", "sha256": jetson_pick::N16_SHA, "available": true, "noo": true},
        {"id": "n16-kr-v8", "name": "N16 KR v8", "sha256": jetson_pick::KR_V8_SHA, "available": true, "noo": true},
        {"id": jetson_pick::T6W5_ID, "name": jetson_pick::T6W5_NAME, "sha256": jetson_pick::T6W5_SHA,
         "available": blocked_reason.is_none(), "blocked_reason": blocked_reason},
        {"id":jetson_pick::SPRINGBOK_ID, "name":jetson_pick::SPRINGBOK_NAME,
          "sha256":jetson_pick::SPRINGBOK_SHA, "noo":false, "available":pending.is_none(),"blocked_reason":pending},
        {"id": jetson_pick::LS2_ID, "name": jetson_pick::LS2_NAME,
         "sha256": jetson_pick::LS2_SHA, "noo": true, "available": ls2.is_none(),
         "blocked_reason": ls2, "stage": link["orin_ls2_stage"],
         "can_verify": jetson_pick::can_verify_ls2(link, parked),
         "preparation_error": link["orin_ls2_error"].as_str().filter(|reason|
             matches!(*reason, "orin_cache_full" | "orin_download_failed" | "orin_warmup_failed"))},
    ])
}

fn save_orin(
    cache: &Path,
    key: &str,
    link: &serde_json::Value,
    parked: bool,
) -> Result<(), String> {
    match key {
        jetson_pick::LS2_ID => jetson_pick::save_ls2(cache, link, parked),
        jetson_pick::SPRINGBOK_ID => jetson_pick::save_springbok(cache, link, parked),
        jetson_pick::T6W5_ID => jetson_pick::save_t6w5(cache, link),
        _ => return jetson_pick::save(cache, key).map_err(|error| error.to_string()),
    }
    .map_err(|error| match error {
        openpilot_jetlink::Error::Contract(reason) => reason.to_owned(),
        _ => error.to_string(),
    })
}

/// `model_library.status()` for the status payload, with the App pick.
pub fn status(repository: &Path) -> serde_json::Value {
    let mut value = Library::for_runtime(repository)
        .status(monotonic())
        .unwrap_or_else(|error| serde_json::json!({"error": error.to_string()}));
    let cache = jetlink_cache();
    add_model_choices(&mut value, repository, &cache);
    if let Some(pick) = openpilot_jetlink::app_pick::read(&cache) {
        let failed = openpilot_jetlink::app_pick::current(&cache).is_none();
        value["app_pick"] =
            serde_json::json!({"model": pick.model, "sha256": pick.spec.sha256, "failed": failed});
    }
    value
}

fn reply(code: StatusCode, value: serde_json::Value) -> Response<Body> {
    let mut response = Response::new(Body::from(value.to_string()));
    *response.status_mut() = code;
    response.headers_mut().insert(
        hyper::header::CONTENT_TYPE,
        hyper::header::HeaderValue::from_static("application/json; charset=utf-8"),
    );
    response
}

pub async fn handle(request: Request<RequestBody>, repository: &Path) -> Response<Body> {
    if request.method() != Method::POST {
        return reply(
            StatusCode::METHOD_NOT_ALLOWED,
            serde_json::json!({"ok": false, "error": "405"}),
        );
    }
    let Ok(collected) = request.into_body().collect().await else {
        return reply(
            StatusCode::CONFLICT,
            serde_json::json!({"ok": false, "error": "invalid body"}),
        );
    };
    let bytes = collected.to_bytes();
    let repository = repository.to_owned();
    let result = tokio::task::spawn_blocking(move || -> Result<serde_json::Value, String> {
        let body: serde_json::Value =
            serde_json::from_slice(&bytes).map_err(|_| "invalid model action")?;
        let fields = body.as_object().ok_or("invalid model action")?;
        if fields.len() != 2 || !fields.contains_key("action") || !fields.contains_key("model") {
            return Err("invalid model action".into());
        }
        let library = Library::for_runtime(&repository);
        let key = body["model"].as_str().unwrap_or_default();
        if body["action"] == "verify_ls2" && key == jetson_pick::LS2_ID {
            jetson_pick::request_ls2_verification(
                &jetlink_cache(),
                &fresh_jetlink_status(),
                orin_parked(),
            )
            .map_err(|e| match e {
                openpilot_jetlink::Error::Contract(reason) => reason.to_owned(),
                _ => e.to_string(),
            })?;
            return Ok(serde_json::json!({"ok": true, "library": status(&repository)}));
        }
        if body["action"] == "orin" {
            save_orin(
                &jetlink_cache(),
                key,
                &fresh_jetlink_status(),
                orin_parked(),
            )?;
            return Ok(serde_json::json!({"ok": true, "library": status(&repository)}));
        }
        if body["action"] == "internal" {
            select_internal(&repository, key)?;
            let mut status = library.status(monotonic()).map_err(|e| e.to_string())?;
            add_model_choices(&mut status, &repository, &jetlink_cache());
            return Ok(serde_json::json!({"ok": true, "library": status}));
        }
        let available = library.available().map_err(|e| e.to_string())?;
        if body["action"] != "select"
            || matches!(
                key,
                jetson_pick::T6W5_ID | jetson_pick::SPRINGBOK_ID | jetson_pick::LS2_ID
            )
            || !available.contains_key(key)
        {
            return Err("unknown model action".into());
        }
        library.select(key).map_err(|e| e.to_string())?;
        let app_pick = pick_for_app(&library, key);
        if let Err(error) = &app_pick {
            eprintln!("model library: App pick not saved: {error}");
        }
        let mut status = library.status(monotonic()).map_err(|e| e.to_string())?;
        add_model_choices(&mut status, &repository, &jetlink_cache());
        if app_pick.is_ok() {
            status["app_pick"] = serde_json::json!({"model": key});
        }
        Ok(serde_json::json!({"ok": true, "library": status, "app_pick_error": app_pick.err()}))
    })
    .await;
    match result {
        Ok(Ok(value)) => reply(StatusCode::OK, value),
        Ok(Err(error)) => reply(
            StatusCode::CONFLICT,
            serde_json::json!({"ok": false, "error": error}),
        ),
        Err(error) => reply(
            StatusCode::CONFLICT,
            serde_json::json!({"ok": false, "error": error.to_string()}),
        ),
    }
}

/// `library_maintenance`: apply catalog retirements every 30 s offroad.
pub fn start_maintenance(repository: &Path, params: Option<openpilot_params::Params>) {
    let Some(params) = params else {
        return;
    };
    openpilot_jetlink::park::spawn();
    let library = Library::for_runtime(repository);
    let _ = std::thread::Builder::new()
        .name("model-library".into())
        .spawn(move || loop {
            let offroad = || {
                params.get_bool("IsOffroad").unwrap_or(false)
                    && !params.get_bool("IsOnroad").unwrap_or(false)
            };
            library.reconcile_retired(&offroad);
            std::thread::sleep(std::time::Duration::from_secs(30));
        });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn retired_internal_t6w5_selection_reports_cd210() {
        let repository = tempfile::tempdir().unwrap();
        let params = Params::open(repository.path(), "params").unwrap();
        params.put(INTERNAL_KEY, b"5").unwrap();
        params
            .put(
                "InternalDrivingModelStatus",
                br#"{"selected":"n16-kr-t6w5","running":"n16-kr-t6w5"}"#,
            )
            .unwrap();

        let status = internal_status(repository.path(), Some(&params));
        assert_eq!(status["selected"], "cd210");
        assert!(status["last"].is_null());
        let models = status["models"].as_array().unwrap();
        let ids: Vec<_> = models.iter().map(|model| model["id"].as_str()).collect();
        assert_eq!(
            ids,
            ["cd210", "cheddar", "popv2", "nd", "dtr6", "scarab"].map(Some)
        );
    }

    #[test]
    fn scarab_keeps_index_six_and_rejects_missing_or_incomplete_qcom_packages() {
        let repository = tempfile::tempdir().unwrap();
        let params = Params::open(repository.path(), "params").unwrap();
        params.put(INTERNAL_KEY, b"6").unwrap();
        params
            .put(
                "InternalDrivingModelStatus",
                br#"{"selected":"scarab","running":"cd210","error":"missing"}"#,
            )
            .unwrap();
        let root = repository.path().join("rust/bin").join(SCARAB_ROOT);
        std::fs::create_dir_all(&root).unwrap();
        for pointer in [None, Some("{}")] {
            if let Some(contents) = pointer {
                std::fs::write(root.join("current.json"), contents).unwrap();
            }
            let status = internal_status(repository.path(), Some(&params));
            assert_eq!(status["selected"], "scarab");
            assert_eq!(status["last"]["running"], "cd210");
            let model = &status["models"][5];
            assert_eq!(model["id"], "scarab");
            assert_eq!(model["available"], false);
            assert_eq!(model["noo"], false);
            assert_eq!(model["blocked_reason"], "scarab_qcom_unavailable");
            assert_eq!(
                select_internal(repository.path(), "scarab").unwrap_err(),
                "scarab_qcom_unavailable"
            );
        }
    }

    #[test]
    fn ls2_preparation_preserves_v8_and_post_rechecks_usb_and_park() {
        let cache = tempfile::tempdir().unwrap();
        let dir = cache.path();
        let id = jetson_pick::LS2_ID;
        let mut link = serde_json::json!({"state":"ready","transport":"usb",
            "orin_ls2_cached":false,"orin_ls2_stage":"downloading"});
        save_orin(dir, "n16-kr-v8", &link, true).unwrap();
        let entry = |state: &serde_json::Value| {
            orin_models(state, true)
                .as_array()
                .unwrap()
                .iter()
                .find(|m| m["id"] == id)
                .unwrap()
                .clone()
        };
        assert_eq!(entry(&link)["stage"], "downloading");
        assert_eq!(entry(&link)["available"], false);
        assert!(save_orin(dir, id, &link, true).is_err());
        let mut full = link.clone();
        full["orin_ls2_stage"] = serde_json::json!("failed");
        full["orin_ls2_error"] = serde_json::json!("orin_cache_full");
        assert_eq!(entry(&full)["preparation_error"], "orin_cache_full");
        assert!(save_orin(dir, id, &full, true).is_err());
        full["orin_ls2_error"] = serde_json::json!("orin_download_failed");
        assert_eq!(entry(&full)["preparation_error"], "orin_download_failed");
        link["orin_ls2_cached"] = serde_json::json!(true);
        link["orin_ls2_stage"] = serde_json::json!("cached");
        assert_eq!(entry(&link)["available"], false);
        assert_eq!(entry(&link)["can_verify"], true);
        assert!(save_orin(dir, id, &link, true).is_err());
        assert!(jetson_pick::request_ls2_verification(dir, &link, false).is_err());
        let mut error = link.clone();
        error["orin_ls2_error"] = serde_json::json!("orin_engine_error");
        assert!(jetson_pick::request_ls2_verification(dir, &error, true).is_err());
        assert_eq!(jetson_pick::read(dir).unwrap(), "n16-kr-v8");
        let pending = tempfile::tempdir().unwrap();
        jetson_pick::request_ls2_verification(pending.path(), &link, true).unwrap();
        assert_eq!(jetson_pick::read(pending.path()).unwrap(), id);
        link["orin_ls2_stage"] = serde_json::json!("ready");
        assert_eq!(entry(&link)["available"], true);
        assert_eq!(entry(&link)["sha256"], jetson_pick::LS2_SHA);
        assert!(save_orin(dir, id, &link, false).is_err());
        let mut stale = link.clone();
        stale["transport"] = serde_json::json!("tcp");
        assert!(save_orin(dir, id, &stale, true).is_err());
        assert_eq!(select_internal(dir, id).unwrap_err(), "ls2_jetson_only");
        assert_eq!(jetson_pick::read(dir).unwrap(), "n16-kr-v8");
        save_orin(dir, id, &link, true).unwrap();
        assert_eq!(jetson_pick::read(dir).unwrap(), id);
    }

    #[test]
    fn springbok_listing_and_post_require_park_and_recheck_the_live_usb_engine() {
        let cache = tempfile::tempdir().unwrap();
        let dir = cache.path();
        let id = jetson_pick::SPRINGBOK_ID;
        let link = serde_json::json!({"state":"ready","transport":"usb",
            "orin_t6w5_cached":true,"orin_springbok_cached":true});
        save_orin(dir, jetson_pick::T6W5_ID, &link, true).unwrap();
        let entry = |state: &serde_json::Value, parked| {
            orin_models(state, parked)
                .as_array()
                .unwrap()
                .iter()
                .find(|m| m["id"] == id)
                .unwrap()
                .clone()
        };
        let choice = entry(&link, true);
        assert_eq!(choice["available"], true);
        assert_eq!(choice["noo"], false);
        assert_eq!(choice["sha256"], jetson_pick::SPRINGBOK_SHA);
        let mut unhealthy = link.clone();
        unhealthy["telemetry"]["carrot_health"]["severity"] = serde_json::json!("error");
        let mut timeout = link.clone();
        timeout["orin_springbok_error"] = serde_json::json!("orin_engine_timeout");
        for (state, parked, reason) in [
            (&link, false, "orin_park_required"),
            (&serde_json::Value::Null, true, "orin_engine_unavailable"),
            (&unhealthy, true, "orin_engine_unavailable"),
            (&timeout, true, "orin_engine_timeout"),
        ] {
            assert_eq!(entry(state, parked)["blocked_reason"], reason);
            assert_eq!(save_orin(dir, id, state, parked).unwrap_err(), reason);
            assert_eq!(jetson_pick::read(dir).unwrap(), jetson_pick::T6W5_ID);
        }
        save_orin(dir, id, &link, true).unwrap();
        assert_eq!(jetson_pick::read(dir).unwrap(), id);
        assert_eq!(
            select_internal(cache.path(), id).unwrap_err(),
            "springbok_jetson_only"
        );
        save_orin(dir, jetson_pick::T6W5_ID, &link, true).unwrap();
        assert_eq!(jetson_pick::read(dir).unwrap(), jetson_pick::T6W5_ID);
    }

    #[test]
    fn internal_action_rejects_t6w5() {
        assert_eq!(
            select_internal(Path::new("."), jetson_pick::T6W5_ID).unwrap_err(),
            "t6w5_jetson_only"
        );
    }
}
