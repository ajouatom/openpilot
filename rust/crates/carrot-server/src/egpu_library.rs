//! Model library API and offroad maintenance from carrot's
//! `server/features/egpu_model.py` (`api_library`, `library_maintenance`).
use crate::http::{Body, RequestBody};
use http_body_util::BodyExt;
use hyper::{Method, Request, Response, StatusCode};
use openpilot_usbgpu::library::Library;
use std::path::Path;

pub const ROUTE: &str = "/api/egpu/model/library";

pub fn monotonic() -> f64 {
    let t = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
    t.tv_sec as f64 + t.tv_nsec as f64 * 1e-9
}

/// jetlinkd's model cache (`JETLINK_MODEL_CACHE`), where the Orin pick lives.
fn jetlink_cache() -> std::path::PathBuf {
    std::env::var_os("JETLINK_MODEL_CACHE")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|| std::path::PathBuf::from("/data/jetlink"))
}

/// The comma's own driving model (`InternalDrivingModel` = index here).
/// drivingd reads it when it starts, so a change applies from the next drive.
/// Keep in the order of drivingd's `internal_model::MODELS`.
const INTERNAL_KEY: &str = "InternalDrivingModel";
const INTERNAL_MODELS: [(&str, &str, &str); 7] = [
    ("cd210", "CD210", "driving-models"),
    ("cheddar", "Cheddar", "driving-models-cheddar"),
    ("popv2", "POPv2", "driving-models-popv2"),
    ("nd", "North Dakota", "driving-models-nd"),
    ("dtr6", "DTR6", "driving-models-dtr6"),
    ("scarab", "Scarab", "driving-models-scarab"),
    ("k-model", "K-model Nav", "driving-models-k-model"),
];

fn internal_status(repository: &Path) -> serde_json::Value {
    let params = openpilot_params::Params::for_runtime().ok();
    let read = |key| {
        params
            .as_ref()
            .and_then(|params| params.get(key).ok().flatten())
    };
    let value = read(INTERNAL_KEY).unwrap_or_default();
    let index = std::str::from_utf8(value.trim_ascii())
        .ok()
        .and_then(|text| text.parse::<usize>().ok())
        .filter(|index| *index < INTERNAL_MODELS.len())
        .unwrap_or(0);
    // What drivingd actually loaded on the last start: {selected, running,
    // error}. Missing until the first drive after the comma starts.
    let last = read("InternalDrivingModelStatus")
        .and_then(|bytes| serde_json::from_slice::<serde_json::Value>(&bytes).ok())
        .unwrap_or(serde_json::Value::Null);
    let models: Vec<_> = INTERNAL_MODELS
        .iter()
        .map(|(id, name, directory)| {
            // A bundle that failed to unpack cannot run; the web marks it.
            let available = repository
                .join("rust/bin")
                .join(directory)
                .join("current.json")
                .is_file();
            serde_json::json!({"id": id, "name": name, "available": available})
        })
        .collect();
    serde_json::json!({
        "selected": INTERNAL_MODELS[index].0,
        "models": models,
        "last": last,
    })
}

fn select_internal(key: &str) -> Result<(), String> {
    let index = INTERNAL_MODELS
        .iter()
        .position(|(id, _, _)| *id == key)
        .ok_or("unknown internal model")?;
    openpilot_params::Params::for_runtime()
        .and_then(|params| params.put(INTERNAL_KEY, index.to_string().as_bytes()))
        .map_err(|error| error.to_string())
}

/// `model_library.status()` for the status payload, with the Orin pick. The
/// library is the eGPU's: a Jetlink App runs the model picked in the App.
pub fn status(repository: &Path) -> serde_json::Value {
    let mut value = Library::for_runtime(repository)
        .status(monotonic())
        .unwrap_or_else(|error| serde_json::json!({"error": error.to_string()}));
    value["internal_model"] = internal_status(repository);
    value["orin_model"] =
        serde_json::json!(openpilot_jetlink::jetson_pick::read(&jetlink_cache()).ok());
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
        if body["action"] == "orin" {
            openpilot_jetlink::jetson_pick::save(&jetlink_cache(), key)
                .map_err(|e| e.to_string())?;
            return Ok(serde_json::json!({"ok": true, "library": status(&repository)}));
        }
        if body["action"] == "internal" {
            select_internal(key)?;
            let mut status = library.status(monotonic()).map_err(|e| e.to_string())?;
            status["internal_model"] = internal_status(&repository);
            status["orin_model"] =
                serde_json::json!(openpilot_jetlink::jetson_pick::read(&jetlink_cache()).ok());
            return Ok(serde_json::json!({"ok": true, "library": status}));
        }
        let available = library.available().map_err(|e| e.to_string())?;
        if body["action"] != "select" || !available.contains_key(key) {
            return Err("unknown model action".into());
        }
        library.select(key).map_err(|e| e.to_string())?;
        let mut status = library.status(monotonic()).map_err(|e| e.to_string())?;
        status["internal_model"] = internal_status(&repository);
        status["orin_model"] =
            serde_json::json!(openpilot_jetlink::jetson_pick::read(&jetlink_cache()).ok());
        Ok(serde_json::json!({"ok": true, "library": status}))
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
