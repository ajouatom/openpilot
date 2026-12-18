//! Carrot Web > Tools > OBD 진단기(시험중): the HTTP front of obdd's file queue (server/features/obd_diag.py).
//!
//! obdd owns the BLE dongle (one central only), so this never opens it: requests go to DIAG_DIR and obdd answers
//! between its polls. Requests are diag::check()-ed here and again in obdd: reads only, never a DTC clear.
use crate::{
    http::{Body, RequestBody},
    http_response::{error_response, json_response, text},
};
use http_body_util::BodyExt;
use hyper::{header, Method, Request, Response, StatusCode};
use openpilot_obdd::{
    diag::{self, ECUS},
    diag_decode::{self, dids, DIAG_DIR, IDENT_DIDS, MODE01_ECU, QUICK_DIDS},
    queue,
};
use serde_json::{json, Map, Value};
use std::{
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

const LIVE_STALE_S: f64 = 5.0;
const TIMEOUT_S: f64 = 20.0;
const LIVE: &str = "/api/obd/live";
const REQUEST: &str = "/api/obd/request";
/// shortcut: the original took aiohttp's 1 MiB; a request is a few dozen bytes.
const BODY_LIMIT: usize = 4096;

pub fn matches(path: &str) -> bool {
    [LIVE, REQUEST].contains(&path)
}

/// An HTTP error: status and its plain-text body.
type Failure = (StatusCode, String);

fn bad(message: impl Into<String>) -> Failure {
    (StatusCode::BAD_REQUEST, message.into())
}

fn conflict(message: impl Into<String>) -> Failure {
    (StatusCode::CONFLICT, message.into())
}

pub struct Service {
    /// One request at a time, like the original's app lock.
    lock: tokio::sync::Mutex<()>,
    dir: PathBuf,
    params: Option<openpilot_params::Params>,
}

impl Service {
    pub fn original(params: Option<openpilot_params::Params>) -> Self {
        Self::at(DIAG_DIR.into(), params)
    }

    pub fn at(dir: PathBuf, params: Option<openpilot_params::Params>) -> Self {
        Self {
            lock: tokio::sync::Mutex::new(()),
            dir,
            params,
        }
    }

    /// Whether obdd is running (live.json fresh), and why not.
    fn state(&self) -> Map<String, Value> {
        let flag = |key: &str| {
            self.params
                .as_ref()
                .is_some_and(|params| params.get_bool(key).unwrap_or(false))
        };
        let (enabled, onroad) = (flag("ObdBleDongle"), flag("IsOnroad"));
        let live = read_json(&self.dir.join("live.json")).filter(Value::is_object);
        // obdd writes wall time
        let stamp = live.as_ref().and_then(|live| live.get("time")?.as_f64());
        let running =
            stamp.is_some_and(|stamp| (0.0..LIVE_STALE_S).contains(&(queue::wall() - stamp)));
        let message = if running {
            ""
        } else if !enabled {
            "차량·하드웨어 › 기기 하드웨어 › OBD 동글(BLE) 수집·타이어 표시를 켜세요"
        } else if !onroad {
            "시동을 켜세요"
        } else {
            "obdd 시작 대기 중"
        };
        let live = live.filter(|_| running).unwrap_or_else(|| json!({}));
        let state = json!({"enabled": enabled, "onroad": onroad, "running": running, "message": message,
            "live": live});
        state.as_object().cloned().unwrap_or_default()
    }

    /// GET /api/obd/live[?watch=ECU]: obdd's snapshot, and the open ECU tab's DIDs (which also keeps obdd reading
    /// them: watch.json is its heartbeat).
    fn live(&self, watch: Option<u16>) -> Value {
        let mut state = self.state();
        let running = state.get("running") == Some(&Value::Bool(true));
        let watch_path = self.dir.join("watch.json");
        match watch.filter(|ecu| running && !dids(*ecu).is_empty()) {
            Some(ecu) => {
                if let Err(error) = write_json(&watch_path, &json!({"ecu": ecu})) {
                    eprintln!("OBD diag watch.json: {error}");
                }
                let rows: Vec<Value> = dids(ecu)
                    .iter()
                    .map(|did| {
                        let raw = &state["live"]["dids"][format!("{ecu:03X}:{did:04X}")];
                        let hex = raw[0].as_str();
                        let decoded = hex.and_then(|hex| {
                            diag_decode::decode(ecu, &format!("22{did:04X}"), &diag::unhex(hex))
                        });
                        json!({"did": format!("{did:04X}"), "hex": hex, "age": raw[1], "decoded": decoded})
                    })
                    .collect();
                state.insert("ecuData".into(), Value::Array(rows));
            }
            None => {
                let _ = std::fs::remove_file(&watch_path);
            }
        }
        if let Some(Value::Object(live)) = state.get_mut("live") {
            live.remove("dids");
        }
        state.insert("meta".into(), meta());
        Value::Object(state)
    }

    /// Queue one request for obdd and wait for its result, plus `decoded` when diag_decode knows the reply.
    async fn ask(&self, ecu: u16, req: &str) -> Result<Value, Failure> {
        let state = self.state();
        if state.get("running") != Some(&Value::Bool(true)) {
            return Err(conflict(state["message"].as_str().unwrap_or_default()));
        }
        // sortable: obdd serves the oldest first
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |elapsed| elapsed.as_nanos());
        let salt = uuid::Uuid::new_v4().simple().to_string();
        let id = format!("{nanos:016x}{}", &salt[..4]);
        let request = self.dir.join(format!("req_{id}.json"));
        let result = self.dir.join(format!("res_{id}.json"));
        write_json(&request, &json!({"ecu": ecu, "req": req}))
            .map_err(|error| (StatusCode::INTERNAL_SERVER_ERROR, error.to_string()))?;
        let end = Instant::now() + Duration::from_secs_f64(TIMEOUT_S);
        let mut answer = loop {
            if let Some(answer) = read_json(&result) {
                break answer;
            }
            if Instant::now() > end {
                // obdd may have taken it already: a late result file stays in /dev/shm (tiny)
                let _ = std::fs::remove_file(&request);
                return Err((StatusCode::GATEWAY_TIMEOUT, "obdd 응답 시간 초과".into()));
            }
            tokio::time::sleep(Duration::from_millis(100)).await;
        };
        let _ = std::fs::remove_file(&result);
        if answer["ok"] == true {
            let data = diag::unhex(answer["hex"].as_str().unwrap_or_default());
            let decoded = diag_decode::decode(ecu, req, &data);
            if let Some(fields) = answer.as_object_mut() {
                fields.insert("decoded".into(), decoded.unwrap_or(Value::Null));
            }
        }
        Ok(answer)
    }

    async fn request_one(&self, body: &Map<String, Value>) -> Result<Value, Failure> {
        let ecu = parse_ecu(body.get("ecu"));
        let req = request_text(body.get("req"));
        let ecu = check(ecu, &req).map_err(bad)?;
        let _one = self.lock.lock().await;
        self.ask(ecu, &req).await
    }
}

/// diag.check with the original's handling of a missing or unknown ECU.
fn check(ecu: Option<u16>, req: &str) -> Result<u16, String> {
    let ecu = ecu.ok_or("unknown ECU None")?;
    diag::check(ecu, req)?;
    Ok(ecu)
}

/// `int(str(value), 16)` when it names a known ECU.
fn parse_ecu(value: Option<&Value>) -> Option<u16> {
    let text = match value? {
        Value::String(text) => text.clone(),
        Value::Number(number) => number.to_string(),
        _ => return None,
    };
    let text = text.trim();
    let digits = text
        .strip_prefix("0x")
        .or_else(|| text.strip_prefix("0X"))
        .unwrap_or(text);
    let ecu = u16::from_str_radix(digits, 16).ok()?;
    ECUS.iter().any(|entry| entry.0 == ecu).then_some(ecu)
}

/// `str(body.get('req') or '').upper()`.
fn request_text(value: Option<&Value>) -> String {
    match value {
        Some(Value::String(text)) => text.to_uppercase(),
        Some(Value::Number(number)) if number.as_f64() != Some(0.0) => number.to_string(),
        _ => String::new(),
    }
}

/// What the dialog needs to know about the ECUs.
fn meta() -> Value {
    let ecus: Vec<Value> = ECUS
        .iter()
        .map(|(address, name, desc)| {
            let known: Vec<String> = dids(*address)
                .iter()
                .map(|did| format!("{did:04X}"))
                .collect();
            json!({"ecu": format!("{address:03X}"), "name": name, "desc": desc, "dids": known})
        })
        .collect();
    let ident: Map<String, Value> = IDENT_DIDS
        .iter()
        .map(|(did, name)| (format!("{did:04X}"), json!(name)))
        .collect();
    let quick: Vec<String> = QUICK_DIDS.iter().map(|did| format!("{did:04X}")).collect();
    json!({"ecus": ecus, "ident": ident, "quickIdent": quick, "mode01Ecu": format!("{MODE01_ECU:03X}")})
}

fn read_json(path: &Path) -> Option<Value> {
    serde_json::from_slice(&std::fs::read(path).ok()?).ok()
}

fn write_json(path: &Path, value: &Value) -> std::io::Result<()> {
    let temporary = path.with_extension("json.tmp");
    std::fs::write(&temporary, serde_json::to_vec(value)?)?;
    std::fs::rename(temporary, path)
}

/// Same-origin requests only (the original's guard), then a JSON object.
async fn body_of(request: Request<RequestBody>) -> Result<Map<String, Value>, Failure> {
    let header = |name: &str| {
        request
            .headers()
            .get(name)
            .and_then(|value| value.to_str().ok())
            .unwrap_or("")
            .to_owned()
    };
    let origin = header("origin");
    let foreign = !origin.is_empty()
        && crate::xiaoge::origin_netloc(&origin).map_or(true, |netloc| netloc != header("host"));
    if foreign || header("sec-fetch-site") == "cross-site" {
        return Err((StatusCode::FORBIDDEN, "same-origin requests only".into()));
    }
    let mut body = request.into_body();
    let mut bytes = Vec::new();
    while let Some(frame) = body.frame().await {
        let frame = frame.map_err(|error| bad(error.to_string()))?;
        if let Ok(data) = frame.into_data() {
            if bytes.len() + data.len() > BODY_LIMIT {
                return Err((
                    StatusCode::PAYLOAD_TOO_LARGE,
                    "request body too large".into(),
                ));
            }
            bytes.extend_from_slice(&data);
        }
    }
    match serde_json::from_slice(&bytes) {
        Ok(Value::Object(body)) => Ok(body),
        Ok(_) => Err(bad("object required")),
        Err(_) => Err(bad("invalid json")),
    }
}

fn watch_query(query: Option<&str>) -> Option<u16> {
    let watch = url::form_urlencoded::parse(query?.as_bytes())
        .find(|(name, _)| name == "watch")?
        .1;
    parse_ecu(Some(&Value::String(watch.into_owned())))
}

pub async fn handle(request: Request<RequestBody>, service: &Service) -> Response<Body> {
    let head = request.method() == Method::HEAD;
    let path = request.uri().path().to_owned();
    let (allowed, methods) = if path == LIVE {
        (
            matches!(*request.method(), Method::GET | Method::HEAD),
            "GET,HEAD",
        )
    } else {
        (request.method() == Method::POST, "POST")
    };
    if !allowed {
        let mut response = text(
            StatusCode::METHOD_NOT_ALLOWED,
            "405: Method Not Allowed",
            head,
        );
        response
            .headers_mut()
            .insert(header::ALLOW, header::HeaderValue::from_static(methods));
        return response;
    }
    let result = if path == LIVE {
        Ok(service.live(watch_query(request.uri().query())))
    } else {
        match body_of(request).await {
            Ok(body) => service.request_one(&body).await,
            Err(failure) => Err(failure),
        }
    };
    match result {
        Ok(value) => crate::Value::parse(&value.to_string())
            .map_err(crate::Error::from)
            .and_then(|payload| json_response(StatusCode::OK, payload, head, ""))
            .unwrap_or_else(|error| error_response(error.to_string(), head)),
        Err((status, message)) => text(status, &message, head),
    }
}

#[cfg(test)]
mod tests {
    //! server/features/obd_diag.py behaviour that needs no obdd.
    use super::*;

    fn scratch(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("obd-diag-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    fn fresh_live(dir: &Path) {
        let live = json!({"time": queue::wall(), "state": "polling",
            "dids": {"7B3:0100": ["00000000006E64", 1.5]}});
        write_json(&dir.join("live.json"), &live).unwrap();
    }

    #[test]
    fn ecu_names_and_requests_as_the_original_reads_them() {
        assert_eq!(parse_ecu(Some(&json!("7E4"))), Some(0x7E4));
        assert_eq!(parse_ecu(Some(&json!(" 7e4 "))), Some(0x7E4));
        assert_eq!(parse_ecu(Some(&json!("123"))), None); // not an ECU of this car
        assert_eq!(parse_ecu(Some(&json!(2020))), None); // str(2020) read as hex: 0x2020
        assert_eq!(parse_ecu(Some(&Value::Null)), None);
        assert_eq!(parse_ecu(None), None);
        assert_eq!(request_text(Some(&json!("1902ff"))), "1902FF");
        assert_eq!(request_text(Some(&Value::Null)), "");
        assert_eq!(check(None, "220101"), Err("unknown ECU None".into()));
        assert!(check(Some(0x7E4), "14FFFFFF").is_err()); // read-only: no DTC clear
        assert!(matches(REQUEST) && !matches("/api/obd/clear"));
        assert_eq!(watch_query(Some("watch=7D1&x=1")), Some(0x7D1));
        assert_eq!(watch_query(Some("x=1")), None);
    }

    #[test]
    fn meta_lists_every_ecu_with_its_dids() {
        let meta = meta();
        assert_eq!(meta["ecus"].as_array().unwrap().len(), 15);
        let bms = &meta["ecus"][3];
        assert!(bms["ecu"] == "7E4" && bms["name"] == "BMS" && bms["desc"] == "고전압 배터리");
        assert_eq!(bms["dids"].as_array().unwrap().len(), 23);
        assert!(meta["ecus"][0]["dids"].as_array().unwrap().is_empty()); // ECM: Mode 01 only
        assert_eq!(meta["ident"]["F190"], "차대번호");
        assert!(
            meta["quickIdent"] == json!(["F187", "F189", "F18B", "F190", "F191"])
                && meta["mode01Ecu"] == "7E3"
        );
    }

    #[test]
    fn live_says_why_obdd_is_not_running() {
        let dir = scratch("stopped");
        let service = Service::at(dir.clone(), None);
        std::fs::write(dir.join("watch.json"), "{}").unwrap();
        let state = service.live(Some(0x7D1));
        assert!(
            state["running"] == false
                && state["message"]
                    == "차량·하드웨어 › 기기 하드웨어 › OBD 동글(BLE) 수집·타이어 표시를 켜세요"
        );
        assert!(state["live"] == json!({}) && state.get("ecuData").is_none());
        assert!(!dir.join("watch.json").exists()); // the tab's watch is dropped at once
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn live_watches_the_open_ecu_and_decodes_its_dids() {
        let dir = scratch("watch");
        fresh_live(&dir);
        let service = Service::at(dir.clone(), None);
        let state = service.live(Some(0x7B3));
        assert!(state["running"] == true && state["live"]["state"] == "polling");
        assert!(state["live"].get("dids").is_none() && state["meta"]["ecus"].is_array());
        assert_eq!(
            read_json(&dir.join("watch.json")),
            Some(json!({"ecu": 0x7B3}))
        );
        let rows = state["ecuData"].as_array().unwrap();
        assert_eq!(rows.len(), 8);
        assert_eq!(
            rows[0]["decoded"],
            json!({"indoorTemp": 15.0, "outdoorTemp": 10.0})
        );
        assert!(rows[0]["age"] == 1.5 && rows[1]["hex"].is_null() && rows[1]["decoded"].is_null());
        assert!(service.live(Some(0x7E0)).get("ecuData").is_none()); // no DID list
        assert!(!dir.join("watch.json").exists());
        std::fs::remove_dir_all(&dir).ok();
    }

    #[tokio::test]
    async fn a_request_goes_through_obdd_and_comes_back_decoded() {
        let dir = scratch("ask");
        fresh_live(&dir);
        let service = Service::at(dir.clone(), None);
        let obdd = {
            let dir = dir.clone();
            std::thread::spawn(move || {
                for _ in 0..200 {
                    if let Some(name) = queue::oldest(&dir) {
                        let request = read_json(&dir.join(&name)).unwrap();
                        std::fs::remove_file(dir.join(&name)).unwrap();
                        assert_eq!(request, json!({"ecu": 0x7E4, "req": "1902FF"}));
                        let id = &name[4..name.len() - 5];
                        let result = json!({"id": id, "ok": true, "raw": "5902FF...", "hex": "FFC101002FD18A0108"});
                        write_json(&dir.join(format!("res_{id}.json")), &result).unwrap();
                        return;
                    }
                    std::thread::sleep(Duration::from_millis(20));
                }
            })
        };
        let body = json!({"ecu": "7e4", "req": "1902ff"})
            .as_object()
            .cloned()
            .unwrap();
        let answer = service.request_one(&body).await.unwrap();
        obdd.join().unwrap();
        assert!(answer["ok"] == true && answer["decoded"]["dtcs"][0]["code"] == "U0101");
        assert!(queue::oldest(&dir).is_none() && std::fs::read_dir(&dir).unwrap().count() == 1); // live.json
                                                                                                 // read-only: a DTC clear (UDS 14 FF FF FF, OBD Mode 04) or a write is refused before it is queued
        for req in ["14FFFFFF", "04", "2E0101AA"] {
            let body = json!({"ecu": "7E4", "req": req})
                .as_object()
                .cloned()
                .unwrap();
            assert_eq!(
                service.request_one(&body).await.unwrap_err().0,
                StatusCode::BAD_REQUEST
            );
        }
        assert!(queue::oldest(&dir).is_none());
        std::fs::remove_dir_all(&dir).ok();
    }

    #[tokio::test]
    async fn stopped_obdd_refuses_before_anything_is_queued() {
        let dir = scratch("refuse");
        let service = Service::at(dir.clone(), None);
        let body = json!({"ecu": "7E4", "req": "1902FF"})
            .as_object()
            .cloned()
            .unwrap();
        assert_eq!(
            service.request_one(&body).await.unwrap_err().0,
            StatusCode::CONFLICT
        );
        assert!(queue::oldest(&dir).is_none());
        std::fs::remove_dir_all(&dir).ok();
    }
}
