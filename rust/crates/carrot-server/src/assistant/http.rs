//! Same-origin CarrotAssist routes: carrot
//! `server/features/assistant_{settings,drive,tools,connection}.py`.
use super::{
    permissions::{invalid, Fault},
    services::{move_grants, proof, Device, Drive, Jobs, Settings, Tools},
    speeds,
};
use crate::{
    http::{Application, Body, RequestBody},
    http_response::{error_response, json_response, text},
    param_changes::Change,
};
use http_body_util::BodyExt;
use hyper::{header, Method, Request, Response, StatusCode};
use serde_json::{json, Map, Value};
use std::{
    collections::BTreeMap,
    path::Path,
    sync::{mpsc, Arc, Mutex, MutexGuard},
    time::{Duration, SystemTime, UNIX_EPOCH},
};

const PREFIX: &str = "/api/assistant/";
const ROLES: [&str; 4] = ["settings", "drive", "tools", "connection"];

pub fn matches(path: &str) -> bool {
    path.strip_prefix(PREFIX)
        .and_then(|rest| rest.split_once('/'))
        .is_some_and(|(role, operation)| {
            ROLES.contains(&role) && !operation.is_empty() && !operation.contains('/')
        })
}

/// Grant stores and their pending work, loaded on first use like the
/// original `request.app[STATE]`.
#[derive(Default)]
pub struct Services {
    settings: Mutex<Option<Settings>>,
    drive: Mutex<Option<Drive>>,
    tools: Mutex<Option<Tools>>,
    speeds: Mutex<Option<mpsc::Sender<speeds::Ask>>>,
}

impl Services {
    async fn speeds(&self) -> Value {
        let (ask, answer) = tokio::sync::oneshot::channel();
        let sent = lock(&self.speeds)
            .is_ok_and(|mut reader| reader.get_or_insert_with(speeds::start).send(ask).is_ok());
        speeds::reply(if sent {
            answer.await.ok().flatten()
        } else {
            None
        })
    }
}

struct Call<'a> {
    operation: &'a str,
    origin: &'a str,
    token: &'a str,
    body: &'a Map<String, Value>,
    /// Unix milliseconds: relay expiry is a cross-host timestamp.
    now: f64,
}

fn lock<T>(mutex: &Mutex<T>) -> Result<MutexGuard<'_, T>, Fault> {
    mutex
        .lock()
        .map_err(|_| invalid("Voice permission lock poisoned"))
}

fn loaded<'a, T>(
    slot: &'a mut Option<T>,
    path: &Path,
    load: fn(&Path) -> Result<T, Fault>,
) -> Result<&'a mut T, Fault> {
    if slot.is_none() {
        *slot = Some(load(path)?);
    }
    slot.as_mut()
        .ok_or_else(|| invalid("Voice permission store unavailable"))
}

fn fault(error: impl std::fmt::Display) -> Fault {
    invalid(&error.to_string())
}

/// `Origin` must be `{scheme}://{host}` of this plain-HTTP server, and the body JSON.
fn gate(
    origin: &str,
    host: &str,
    site: &str,
    content_type: &str,
) -> Option<(StatusCode, &'static str)> {
    if host.is_empty() || origin != format!("http://{host}") || site == "cross-site" {
        return Some((StatusCode::FORBIDDEN, "Same-origin requests only"));
    }
    let media = content_type.split(';').next().unwrap_or("").trim();
    (!media.eq_ignore_ascii_case("application/json"))
        .then_some((StatusCode::UNSUPPORTED_MEDIA_TYPE, "JSON required"))
}

fn confirmed(body: &Map<String, Value>, message: &str) -> Result<(), Fault> {
    if body.get("confirmed") == Some(&Value::Bool(true)) {
        Ok(())
    } else {
        Err(invalid(message))
    }
}

/// The command, refused unless its Unix-ms `expires_at` lies within (0, window] from now.
fn command<'a>(call: &Call<'a>, window: f64, expired: &str) -> Result<&'a Value, Fault> {
    let command = call
        .body
        .get("command")
        .filter(|command| command.is_object())
        .ok_or_else(|| invalid("Command required"))?;
    let left = command
        .get("expires_at")
        .and_then(Value::as_f64)
        .filter(|expiry| expiry.is_finite())
        .map(|expiry| expiry - call.now);
    if left.is_some_and(|left| 0. < left && left <= window) {
        Ok(command)
    } else {
        Err(invalid(expired))
    }
}

async fn read(mut body: RequestBody, limit: usize) -> Result<Vec<u8>, Response<Body>> {
    let mut bytes = Vec::new();
    while let Some(frame) = body.frame().await {
        let frame =
            frame.map_err(|error| text(StatusCode::BAD_REQUEST, &error.to_string(), false))?;
        if let Ok(data) = frame.into_data() {
            if bytes.len() + data.len() > limit {
                let message = format!(
                    "Maximum request body size {limit} exceeded, actual body size {}",
                    limit + 1
                );
                return Err(text(StatusCode::PAYLOAD_TOO_LARGE, &message, false));
            }
            bytes.extend_from_slice(&data);
        }
    }
    Ok(bytes)
}

fn object(bytes: &[u8]) -> Result<Map<String, Value>, Fault> {
    match serde_json::from_slice(bytes) {
        Ok(Value::Object(body)) => Ok(body),
        Ok(_) => Err(invalid("Object required")),
        Err(error) => Err(fault(error)),
    }
}

fn reply(result: Result<Value, Fault>) -> Response<Body> {
    let (status, payload) = match result {
        Ok(Value::Object(mut fields)) => {
            fields.insert("ok".into(), Value::Bool(true));
            (StatusCode::OK, Value::Object(fields))
        }
        Ok(_) => (StatusCode::OK, json!({"ok": true})),
        Err(error) => (
            if matches!(error, Fault::Permission(_)) {
                StatusCode::FORBIDDEN
            } else {
                StatusCode::BAD_REQUEST
            },
            json!({"ok": false, "error": error.to_string()}),
        ),
    };
    let response = crate::Value::parse(&payload.to_string())
        .map_err(crate::Error::from)
        .and_then(|payload| json_response(status, payload, false, ""));
    match response {
        Ok(mut response) => {
            if status == StatusCode::OK {
                response.headers_mut().insert(
                    header::CACHE_CONTROL,
                    header::HeaderValue::from_static("no-store"),
                );
            }
            response
        }
        Err(error) => error_response(error.to_string(), false),
    }
}

pub async fn handle(
    request: Request<RequestBody>,
    app: Arc<Application>,
    path: &str,
) -> Response<Body> {
    let (role, operation) = path
        .strip_prefix(PREFIX)
        .and_then(|rest| rest.split_once('/'))
        .unwrap_or_default();
    if request.method() != Method::POST {
        let head = request.method() == Method::HEAD;
        let mut response = text(
            StatusCode::METHOD_NOT_ALLOWED,
            "405: Method Not Allowed",
            head,
        );
        response
            .headers_mut()
            .insert(header::ALLOW, header::HeaderValue::from_static("POST"));
        return response;
    }
    let (origin, authorization, refused) = {
        let header = |name: &str| {
            request
                .headers()
                .get(name)
                .and_then(|value| value.to_str().ok())
                .unwrap_or("")
                .to_owned()
        };
        let origin = header("origin");
        let refused = gate(
            &origin,
            &header("host"),
            &header("sec-fetch-site"),
            &header("content-type"),
        );
        (origin, header("authorization"), refused)
    };
    if let Some((status, message)) = refused {
        return text(status, message, false);
    }
    let limit = if role == "drive" { 2048 } else { 4096 };
    let bytes = match read(request.into_body(), limit).await {
        Ok(bytes) => bytes,
        Err(response) => return response,
    };
    let body = match object(&bytes) {
        Ok(body) => body,
        Err(error) => return reply(Err(error)),
    };
    let call = Call {
        operation,
        origin: &origin,
        token: authorization
            .strip_prefix("Bearer ")
            .unwrap_or(&authorization),
        body: &body,
        now: SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0., |elapsed| elapsed.as_secs_f64() * 1000.),
    };
    reply(match role {
        "settings" => settings(&app, &call),
        "drive" => drive(&app, &call).await,
        "tools" => tools(&app, &call),
        _ => connection(&app, &call),
    })
}

fn settings(app: &Application, call: &Call<'_>) -> Result<Value, Fault> {
    let mut slot = lock(&app.assistant.settings)?;
    let path = app.config.state.join("assistant_grants.json");
    let service = loaded(&mut slot, &path, Settings::new)?;
    settings_op(service, &Params(app), app.bluetooth_http.stationary(), call)
}

fn settings_op(
    service: &mut Settings,
    device: &dyn Device,
    stationary: bool,
    call: &Call<'_>,
) -> Result<Value, Fault> {
    match call.operation {
        "enable" => {
            confirmed(call.body, "Explicit local permission confirmation required")?;
            Ok(json!({"token": service.permissions.enable(call.origin, stationary)?}))
        }
        "disable" => {
            service.revoke(call.token, call.origin)?;
            Ok(json!({"revoked": true}))
        }
        "execute" => {
            let command = command(call, 30000., "Voice request expired; ask again")?;
            service.execute(device, call.token, call.origin, command)
        }
        _ => Err(invalid("Unknown operation")),
    }
}

async fn drive(app: &Application, call: &Call<'_>) -> Result<Value, Fault> {
    let path = app.config.state.join("assistant_drive_grants.json");
    let with = |run: &mut dyn FnMut(&mut Drive) -> Result<Value, Fault>| {
        let mut slot = lock(&app.assistant.drive)?;
        run(loaded(&mut slot, &path, Drive::new)?)
    };
    match call.operation {
        "enable" => {
            confirmed(call.body, "Explicit driving permission required")?;
            let stationary = app.bluetooth_http.stationary();
            with(&mut |drive| {
                Ok(json!({"token": drive.permissions.enable(call.origin, stationary)?}))
            })
        }
        "disable" => with(&mut |drive| {
            drive.revoke(call.token, call.origin)?;
            Ok(json!({"revoked": true}))
        }),
        "speeds" => {
            with(&mut |drive| {
                drive
                    .permissions
                    .authorize(call.token, call.origin)
                    .map(Value::String)
            })?;
            Ok(app.assistant.speeds().await)
        }
        "execute" => {
            let command = command(
                call,
                5000.,
                "Driving request expired; do not retry it automatically",
            )?;
            let mut result = with(&mut |drive| drive.execute(call.token, call.origin, command))?;
            // One tool call can include the local controller acknowledgement.
            let mut status = command.clone();
            status["operation"] = json!("status");
            for _ in 0..4 {
                if result["status"] != "waiting" {
                    break;
                }
                tokio::time::sleep(Duration::from_millis(50)).await;
                result = with(&mut |drive| drive.execute(call.token, call.origin, &status))?;
            }
            Ok(result)
        }
        _ => Err(invalid("Unknown operation")),
    }
}

fn tools(app: &Arc<Application>, call: &Call<'_>) -> Result<Value, Fault> {
    let mut slot = lock(&app.assistant.tools)?;
    let path = app.config.state.join("assistant_tools_grants.json");
    let service = loaded(&mut slot, &path, Tools::new)?;
    tools_op(
        service,
        &ToolJobs { app, call },
        app.bluetooth_http.stationary(),
        call,
    )
}

fn tools_op(
    service: &mut Tools,
    jobs: &dyn Jobs,
    stationary: bool,
    call: &Call<'_>,
) -> Result<Value, Fault> {
    match call.operation {
        "enable" => {
            confirmed(call.body, "Explicit local permission required")?;
            Ok(json!({"token": service.permissions.enable(call.origin, stationary)?}))
        }
        "disable" => {
            service.revoke(call.token, call.origin)?;
            Ok(json!({"revoked": true}))
        }
        "execute" => {
            let command = command(
                call,
                30000.,
                "Voice request expired; do not retry automatically",
            )?;
            service.execute(jobs, stationary, call.token, call.origin, command)
        }
        _ => Err(invalid("Unknown operation")),
    }
}

fn connection(app: &Application, call: &Call<'_>) -> Result<Value, Fault> {
    let state = &app.config.state;
    let mut settings = lock(&app.assistant.settings)?;
    let mut drive = lock(&app.assistant.drive)?;
    let mut tools = lock(&app.assistant.tools)?;
    connection_op(
        loaded(
            &mut settings,
            &state.join("assistant_grants.json"),
            Settings::new,
        )?,
        loaded(
            &mut drive,
            &state.join("assistant_drive_grants.json"),
            Drive::new,
        )?,
        loaded(
            &mut tools,
            &state.join("assistant_tools_grants.json"),
            Tools::new,
        )?,
        call,
    )
}

fn connection_op(
    settings: &mut Settings,
    drive: &mut Drive,
    tools: &mut Tools,
    call: &Call<'_>,
) -> Result<Value, Fault> {
    let field = |name: &str| call.body.get(name).unwrap_or(&Value::Null);
    match call.operation {
        "proof" => proof(
            &BTreeMap::from([
                ("settings", &settings.permissions),
                ("drive", &drive.permissions),
                ("tools", &tools.permissions),
            ]),
            call.origin,
            field("previous_origin"),
            field("nonce"),
            field("identifiers"),
        ),
        "move" => {
            let (moved, owners) = move_grants(
                &mut BTreeMap::from([
                    ("settings", &mut settings.permissions),
                    ("drive", &mut drive.permissions),
                    ("tools", &mut tools.permissions),
                ]),
                call.origin,
                field("previous_origin"),
                field("credentials"),
            )?;
            for (role, owner) in owners {
                match role.as_str() {
                    "settings" => settings.forget(&owner),
                    "drive" => drive.cancel(&owner),
                    _ => tools.forget(&owner),
                }
            }
            Ok(json!({"moved": moved}))
        }
        _ => Err(invalid("Unknown operation")),
    }
}

fn backend(app: &Application) -> Result<MutexGuard<'_, crate::params::Backend>, Fault> {
    app.params
        .lock()
        .map_err(|_| invalid("Params lock poisoned"))
}

/// The device side of a voice setting edit: `_read`, `_write` and `append_param_change`.
struct Params<'a>(&'a Application);

impl Device for Params<'_> {
    fn setting(&self, name: &str) -> Result<Option<Value>, Fault> {
        let params = backend(self.0)?;
        let meta = self
            .0
            .catalog(&params)
            .map_err(fault)?
            .by_name
            .get(name)
            .clone();
        if matches!(meta, crate::Value::Null) {
            return Ok(None);
        }
        serde_json::from_str(&meta.encode().map_err(fault)?)
            .map(Some)
            .map_err(fault)
    }

    fn read(&self, name: &str) -> Result<Option<i64>, Fault> {
        let params = backend(self.0)?;
        let native = params
            .native_params()
            .ok_or_else(|| invalid("Device Params unavailable"))?;
        // Params.get(): a missing or empty value is no live value.
        if native
            .get(name)
            .map_err(fault)?
            .is_none_or(|raw| raw.is_empty())
        {
            return Ok(None);
        }
        let value = params
            .get(name, &crate::Value::Null)
            .float()
            .map_err(fault)?;
        if !value.is_finite() || value.fract() != 0. {
            return Err(invalid("Invalid current device value"));
        }
        Ok(Some(value as i64))
    }

    fn write(&self, name: &str, value: i64) -> Result<(), Fault> {
        let mut params = backend(self.0)?;
        if !params.has_params() {
            return Err(invalid("Device Params unavailable"));
        }
        let setting = self
            .0
            .catalog(&params)
            .map_err(fault)?
            .by_name
            .get(name)
            .clone();
        params
            .put(name, &crate::Value::integer(value), Some(&setting))
            .map_err(fault)
    }

    fn record(&self, name: &str, before: i64, after: i64) {
        self.0.history.append(Change {
            name: &crate::Value::text(name),
            previous: &crate::Value::integer(before),
            next: &crate::Value::integer(after),
            source: &crate::Value::text("voice_assistant"),
            engaged: self.0.drive_engaged(),
        });
    }
}

/// The Tools dispatcher behind a confirmed voice action (`make_service`).
struct ToolJobs<'a> {
    app: &'a Arc<Application>,
    call: &'a Call<'a>,
}

impl ToolJobs<'_> {
    fn service(&self) -> Result<&Arc<crate::tools::service::Service>, Fault> {
        self.app
            .tools
            .as_ref()
            .ok_or_else(|| invalid("Tools service unavailable"))
    }
}

impl Jobs for ToolJobs<'_> {
    fn running(&self) -> bool {
        let jobs = self
            .service()
            .ok()
            .and_then(|tools| tools.jobs.snapshots(usize::MAX).ok());
        matches!(jobs, Some(crate::Value::Array(jobs))
            if jobs.iter().any(|job| job.get("status").text_eq("running")))
    }

    fn start(&self, body: Value) -> Result<String, Fault> {
        let body = crate::Value::parse(&body.to_string()).map_err(fault)?;
        let (app, token, origin) = (
            Arc::clone(self.app),
            self.call.token.to_owned(),
            self.call.origin.to_owned(),
        );
        // assistant_tools.py start(…, guard): the job runs a little later than
        // the confirmation, and the car may have left in between.
        let guard = move || {
            lock(&app.assistant.tools)?
                .as_ref()
                .ok_or_else(|| invalid("Voice permission store unavailable"))?
                .may_run(&token, &origin, app.bluetooth_http.stationary())
        };
        let reply = self
            .service()?
            .start(
                body,
                Some(Box::new(move || guard().map_err(|error| error.to_string()))),
            )
            .map_err(fault)?;
        if reply.status != 200 {
            return Err(invalid("Unknown tool action"));
        }
        reply.value.get("job_id").string().map_err(fault)
    }

    fn snapshot(&self, id: &str) -> Option<Value> {
        let job = self.service().ok()?.jobs.get(id).ok().flatten()?;
        let log = job.get("log").string().unwrap_or_default();
        // The deletion dispatcher reports success even with per-file errors.
        if log.contains("delete error:") || log.contains("error removing ") {
            return Some(json!({"status": "failed"}));
        }
        serde_json::from_str(&job.encode().ok()?).ok()
    }

    fn record(&self, enabled: bool) -> Result<(), Fault> {
        let params = backend(self.app)?;
        let native = params
            .native_params()
            .ok_or_else(|| invalid("Device Params unavailable"))?;
        native.put_bool("ScreenRecord", enabled).map_err(fault)?;
        if native.get_bool("ScreenRecord").map_err(fault)? != enabled {
            return Err(invalid("화면 녹화 설정 저장을 확인하지 못했습니다."));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    //! Scenarios of carrot server/tests/test_assistant_{settings,tools,connection}_http.py.
    use super::*;
    use std::cell::{Cell, RefCell};

    const ORIGIN: &str = "http://192.168.0.2:7000";
    const NOW: f64 = 1_000_000.;

    fn call<'a>(operation: &'a str, token: &'a str, body: &'a Map<String, Value>) -> Call<'a> {
        Call {
            operation,
            origin: ORIGIN,
            token,
            body,
            now: NOW,
        }
    }

    fn body(value: Value) -> Map<String, Value> {
        value.as_object().cloned().unwrap_or_default()
    }

    fn execute(id: &str, fields: Value) -> Map<String, Value> {
        let mut command = body(fields);
        command.insert("id".into(), json!(id.repeat(43)));
        command.insert("expires_at".into(), json!(NOW + 20000.));
        body(json!({ "command": command }))
    }

    #[test]
    fn routes_are_one_operation_of_four_roles() {
        assert!(matches("/api/assistant/drive/execute"));
        assert!(matches("/api/assistant/connection/bind"));
        for path in [
            "/api/assistant/drive",
            "/api/assistant/drive/",
            "/api/assistant/drive/a/b",
            "/api/assistant/other/execute",
        ] {
            assert!(!matches(path), "{path}");
        }
    }

    #[test]
    fn same_origin_json_only() {
        let refused = |origin, host, site, kind| gate(origin, host, site, kind).map(|r| r.0);
        let json = "application/json; charset=utf-8";
        assert_eq!(
            refused("http://h:7000", "h:7000", "same-origin", json),
            None
        );
        for (origin, host, site) in [
            ("", "h:7000", ""),
            ("http://evil.test", "h:7000", ""),
            ("http://h:7000", "h:7000", "cross-site"),
            ("http://", "", ""),
        ] {
            assert_eq!(
                refused(origin, host, site, json),
                Some(StatusCode::FORBIDDEN)
            );
        }
        assert_eq!(
            refused("http://h:7000", "h:7000", "", "text/plain; charset=utf-8"),
            Some(StatusCode::UNSUPPORTED_MEDIA_TYPE)
        );
    }

    #[test]
    fn commands_expire_inside_their_window() {
        let fresh = |expires: Value, window| {
            let request = body(json!({"command": {"expires_at": expires}}));
            command(&call("execute", "", &request), window, "expired").is_ok()
        };
        assert!(fresh(json!(NOW + 4000.), 5000.));
        assert!(fresh(json!(NOW as i64 + 20000), 30000.));
        for (expires, window) in [
            (json!(NOW + 5001.), 5000.),
            (json!(NOW), 5000.),
            (json!(NOW - 1.), 30000.),
            (json!(true), 30000.),
            (json!(0), 30000.),
            (json!(NOW + 60000.), 30000.),
        ] {
            assert!(!fresh(expires.clone(), window), "{expires}");
        }
        let request = body(json!({"command": "x"}));
        let missing = command(&call("execute", "", &request), 1., "expired");
        assert!(matches!(missing, Err(Fault::Invalid(message)) if message == "Command required"));
        assert!(
            matches!(object(b"[]"), Err(Fault::Invalid(message)) if message == "Object required")
        );
    }

    struct Brightness {
        value: Cell<i64>,
        records: RefCell<Vec<(String, i64, i64)>>,
    }

    impl Device for Brightness {
        fn setting(&self, name: &str) -> Result<Option<Value>, Fault> {
            Ok((name == "ShowCustomBrightness").then(|| json!({"min": 0, "max": 100, "unit": 1})))
        }
        fn read(&self, _: &str) -> Result<Option<i64>, Fault> {
            Ok(Some(self.value.get()))
        }
        fn write(&self, _: &str, value: i64) -> Result<(), Fault> {
            self.value.set(value);
            Ok(())
        }
        fn record(&self, name: &str, before: i64, after: i64) {
            self.records.borrow_mut().push((name.into(), before, after));
        }
    }

    #[test]
    fn settings_prepare_commit_readback_and_revoke() -> Result<(), Fault> {
        let dir = tempfile::tempdir().map_err(fault)?;
        let mut service = Settings::new(&dir.path().join("grants.json"))?;
        let device = Brightness {
            value: Cell::new(50),
            records: RefCell::default(),
        };
        let mut run = |stationary, operation: &str, token: &str, body: &Map<String, Value>| {
            settings_op(
                &mut service,
                &device,
                stationary,
                &call(operation, token, body),
            )
        };
        let refused = body(json!({"confirmed": false}));
        let allowed = body(json!({"confirmed": true}));
        assert!(run(true, "enable", "", &refused).is_err());
        assert!(run(false, "enable", "", &allowed).is_err());
        let granted = run(true, "enable", "", &allowed)?;
        let token = granted["token"].as_str().unwrap_or_default().to_owned();
        let read = execute(
            "r",
            json!({"operation": "read", "name": "ShowCustomBrightness"}),
        );
        assert!(matches!(
            run(true, "execute", "wrong", &read),
            Err(Fault::Permission(_))
        ));
        let mut stale = read.clone();
        stale["command"]["expires_at"] = json!(NOW - 1.);
        assert!(run(true, "execute", &token, &stale).is_err());
        let prepare = execute(
            "p",
            json!({"operation": "prepare", "name": "ShowCustomBrightness", "mode": "percent", "value": 10}),
        );
        let proposed = run(true, "execute", &token, &prepare)?;
        assert_eq!(proposed["proposed"], 55);
        let commit = execute(
            "c",
            json!({"operation": "commit", "proposal_id": proposed["proposal_id"]}),
        );
        let applied = run(false, "execute", &token, &commit)?;
        assert_eq!(
            (&applied["status"], &applied["current"]),
            (&json!("applied"), &json!(55))
        );
        assert!(run(true, "bind", &token, &Map::new()).is_err());
        assert_eq!(run(true, "disable", &token, &Map::new())?["revoked"], true);
        assert!(matches!(
            run(true, "execute", &token, &read),
            Err(Fault::Permission(_))
        ));
        assert_eq!(device.value.get(), 55);
        assert_eq!(
            *device.records.borrow(),
            [("ShowCustomBrightness".to_owned(), 50, 55)]
        );
        Ok(())
    }

    #[derive(Default)]
    struct Recorder {
        starts: RefCell<Vec<Value>>,
        records: RefCell<Vec<bool>>,
    }

    impl Jobs for Recorder {
        fn running(&self) -> bool {
            false
        }
        fn start(&self, body: Value) -> Result<String, Fault> {
            self.starts.borrow_mut().push(body);
            Ok("a".repeat(12))
        }
        fn snapshot(&self, _: &str) -> Option<Value> {
            Some(json!({"status": "done", "result": {"ok": true}}))
        }
        fn record(&self, enabled: bool) -> Result<(), Fault> {
            self.records.borrow_mut().push(enabled);
            Ok(())
        }
    }

    #[test]
    fn a_confirmed_tool_may_run_only_while_permitted_and_standing() -> Result<(), Fault> {
        let dir = tempfile::tempdir().map_err(fault)?;
        let mut service = Tools::new(&dir.path().join("grants.json"))?;
        let token = service.permissions.enable(ORIGIN, true)?;
        assert!(service.may_run(&token, ORIGIN, true).is_ok());
        assert!(matches!(
            service.may_run(&token, ORIGIN, false),
            Err(Fault::Invalid(_))
        ));
        service.revoke(&token, ORIGIN)?;
        assert!(matches!(
            service.may_run(&token, ORIGIN, true),
            Err(Fault::Permission(_))
        ));
        Ok(())
    }

    #[test]
    fn tools_run_once_after_confirmation_and_never_upload_diagnostics() -> Result<(), Fault> {
        let dir = tempfile::tempdir().map_err(fault)?;
        let mut service = Tools::new(&dir.path().join("grants.json"))?;
        let jobs = Recorder::default();
        let mut run = |stationary, operation: &str, token: &str, body: &Map<String, Value>| {
            tools_op(
                &mut service,
                &jobs,
                stationary,
                &call(operation, token, body),
            )
        };
        assert!(run(true, "enable", "", &body(json!({"confirmed": false}))).is_err());
        let granted = run(true, "enable", "", &body(json!({"confirmed": true})))?;
        let token = granted["token"].as_str().unwrap_or_default().to_owned();
        let pull = execute("p", json!({"operation": "prepare", "action": "git_pull"}));
        assert!(run(false, "execute", &token, &pull).is_err());
        let prepared = run(true, "execute", &token, &pull)?;
        assert_eq!(prepared["status"], "prepared");
        let commit = execute(
            "c",
            json!({"operation": "commit", "proposal_id": prepared["proposal_id"]}),
        );
        assert_eq!(run(true, "execute", &token, &commit)?["status"], "running");
        assert_eq!(run(true, "execute", &token, &commit)?["status"], "running");
        let status = execute(
            "s",
            json!({"operation": "status", "job_id": "a".repeat(12)}),
        );
        assert_eq!(
            run(true, "execute", &token, &status)?["status"],
            "completed"
        );
        let upload = execute(
            "u",
            json!({"operation": "prepare", "action": "server_tmux_log"}),
        );
        assert!(run(true, "execute", &token, &upload).is_err());
        let record = execute(
            "v",
            json!({"operation": "prepare", "action": "record_start"}),
        );
        let prepared = run(false, "execute", &token, &record)?;
        let commit = execute(
            "w",
            json!({"operation": "commit", "proposal_id": prepared["proposal_id"]}),
        );
        assert_eq!(
            run(false, "execute", &token, &commit)?["status"],
            "requested"
        );
        assert_eq!(run(true, "disable", &token, &Map::new())?["revoked"], true);
        assert!(matches!(
            run(true, "execute", &token, &status),
            Err(Fault::Permission(_))
        ));
        assert_eq!(*jobs.starts.borrow(), [json!({"action": "git_pull"})]);
        assert_eq!(*jobs.records.borrow(), [true]);
        Ok(())
    }

    #[test]
    fn an_existing_grant_moves_to_the_new_address() -> Result<(), Fault> {
        let dir = tempfile::tempdir().map_err(fault)?;
        let mut settings = Settings::new(&dir.path().join("settings.json"))?;
        let mut drive = Drive::new(&dir.path().join("drive.json"))?;
        let mut tools = Tools::new(&dir.path().join("tools.json"))?;
        let old = "http://10.225.84.19:7000";
        let token = settings.permissions.enable(old, true)?;
        let identifier =
            super::super::services::proof_id(&super::super::permissions::digest(&token));
        let mut run = |operation: &str, request: Value| {
            let request = body(request);
            connection_op(
                &mut settings,
                &mut drive,
                &mut tools,
                &call(operation, "", &request),
            )
        };
        let proofs = run(
            "proof",
            json!({"previous_origin": old, "nonce": "n".repeat(43), "identifiers": {"settings": identifier}}),
        )?;
        assert_eq!(
            proofs["proofs"]
                .as_object()
                .map(|p| p.keys().cloned().collect::<Vec<_>>()),
            Some(vec!["settings".to_owned()])
        );
        let credentials = json!({"previous_origin": old, "credentials": {"settings": token}});
        assert_eq!(run("move", credentials)?["moved"], json!(["settings"]));
        let other = json!({"previous_origin": old, "credentials": {"drive": token}});
        assert!(matches!(run("move", other), Err(Fault::Permission(_))));
        assert!(matches!(run("bind", json!({})), Err(Fault::Invalid(_))));
        assert!(settings.permissions.authorize(&token, ORIGIN).is_ok());
        assert!(settings.permissions.authorize(&token, old).is_err());
        Ok(())
    }
}
