//! Carrot Web > Tools > 가상 변속 모드(시험중): `/api/virtual-shift`, and the car picked on the Bluetooth page.
//!
//! Params only. soundd plays the comma speaker, car_audio the car and `web_sound/engine.rs` a phone; all follow these params,
//! and whoever plays a listen request (EngineSoundPreview) writes 0 when it ends or the car moves. The switch, the sound and
//! the output may change while driving, like any setting; listening and the Bluetooth part need the page's stationary guard.
use super::{bad, obd, Failure, Service, Value};
use crate::Error;
use openpilot_bluetooth::{bluez::Device, Address};
use openpilot_engine_sound::{
    gears::{Gears, AVANTE_N},
    Tone, PRESETS,
};
use openpilot_obdd::{link::classic_radio, rest};
use openpilot_params::Params;
use serde_json::json;
use std::{sync::atomic::AtomicBool, time::Duration};

const ROUTE: &str = "/api/virtual-shift";
const ENABLED: &str = "VirtualShiftTest";
const SOUND: &str = "VirtualShiftSound";
const OUTPUT: &str = "VirtualShiftOutput";
const PREVIEW: &str = "EngineSoundPreview";
const RANGE: &str = "VirtualShiftRange";
const FEEL: &str = "VirtualShiftFeel";
const GEARS: &str = "VirtualShiftGears";
const TONE: &str = "VirtualShiftTone";
const CAR: &str = "CarAudioAddress";
/// car_audio writes its status once a second.
const AUDIO_STALE_S: f64 = 5.;

/// "" asks for the status, "/enable" and so on change something; None is another path.
pub(super) fn operation(path: &str) -> Option<&str> {
    let operation = path.strip_prefix(ROUTE)?;
    [
        "",
        "/enable",
        "/sound",
        "/output",
        "/range",
        "/feel",
        "/gears",
        "/tone",
        "/preview",
        "/stop",
        "/search",
        "/search-end",
    ]
    .contains(&operation)
    .then_some(operation)
}

/// Only what touches the radio or makes a sound needs the car stopped; what ends it must always work.
pub(super) fn needs_stationary(operation: &str) -> bool {
    ["/preview", "/search"].contains(&operation)
}

/// The page looks for or pairs the car: obdd lets the radio go (obdd `rest.rs`) and gives BR/EDR back, which a car needs.
/// The dongle gets the radio back when the page is done, or by itself after two minutes.
async fn search(service: &Service) -> Result<(), Failure> {
    let now = json!({"time": service.now()});
    openpilot_bluetooth::atomic_json(&service.runtime.join(rest::SEARCH), &now)?;
    let sudo = service.command.clone();
    // obdd may be 15 s into looking for its dongle when it is asked.
    let radio = move || classic_radio(&sudo, Duration::from_secs(20), &AtomicBool::new(false));
    match tokio::task::spawn_blocking(radio).await {
        Ok(Ok(())) => Ok(()),
        Ok(Err(error)) => Err(Error::Source(error.to_string()).into()),
        Err(error) => Err(Error::Source(error.to_string()).into()),
    }
}

fn search_end(service: &Service) -> Result<(), Failure> {
    match std::fs::remove_file(service.runtime.join(rest::SEARCH)) {
        Err(error) if error.kind() != std::io::ErrorKind::NotFound => Err(error.into()),
        _ => Ok(()),
    }
}

/// The picked car's MAC in upper case; empty when none is picked.
pub(super) fn car(params: Option<&Params>) -> String {
    obd::picked(params, CAR)
}

/// "차 스피커로 사용": the search is over and the sound goes to the car.
pub(super) fn select_scanned(
    service: &Service,
    mac: &Address,
    devices: &[Device],
) -> Result<(), Failure> {
    select(service.params.as_ref(), mac, devices)?;
    search_end(service)
}

fn select(params: Option<&Params>, mac: &Address, devices: &[Device]) -> Result<(), Failure> {
    match devices
        .iter()
        .find(|device| device.address.as_deref() == Some(mac.as_str()))
    {
        None => return Err(bad("Scan for the car first")),
        Some(device) if !device.paired => return Err(bad("Pair the car first")),
        Some(_) => {}
    }
    let params = obd::store(params)?;
    params
        .put(CAR, mac.as_str().as_bytes())
        .and_then(|()| params.put(OUTPUT, b"1"))
        .map_err(Error::from)?;
    Ok(())
}

/// Without a car the sound comes back to the comma, so the mode never goes silent by itself. A phone plays on.
pub(super) fn forget(params: Option<&Params>) -> Result<(), Error> {
    obd::clear(params, CAR)?;
    let params = obd::store(params)?;
    if params.get(OUTPUT)?.as_deref() != Some(b"2") {
        params.put(OUTPUT, b"0")?;
    }
    Ok(())
}

/// Deleting a device's saved connection drops the car pick too, when the pick is that device.
pub(super) fn forget_device(params: Option<&Params>, mac: &Address) -> Result<(), Error> {
    if car(params) == mac.as_str() {
        forget(params)?;
    }
    Ok(())
}

pub(super) async fn status(service: &Service) -> Result<Value, Failure> {
    let params = service.params.as_ref();
    let number = |key: &str| {
        params.map_or(0, |params| {
            openpilot_beepd::volume_setting(params, key).unwrap_or(0)
        })
    };
    let address = car(params);
    let mut audio: serde_json::Value = std::fs::read(service.runtime.join("car_audio.json"))
        .ok()
        .and_then(|bytes| serde_json::from_slice(&bytes).ok())
        .unwrap_or_default();
    if audio["address"] != address.as_str() {
        audio = json!({}); // of the car picked before
    }
    let running = audio["time"]
        .as_f64()
        .is_some_and(|time| (0. ..AUDIO_STALE_S).contains(&(service.now() - time)));
    let state = match audio["state"].as_str() {
        _ if address.is_empty() => "none",
        Some(state) if running => state,
        _ => "off",
    };
    let name = match audio["name"].as_str().filter(|name| !name.is_empty()) {
        Some(name) => name.to_owned(),
        None if address.is_empty() => String::new(),
        // car_audio has not run yet: BlueZ knows the name, but this page must not wait for it.
        None => tokio::time::timeout(Duration::from_secs(1), service.snapshot())
            .await
            .ok()
            .and_then(Result::ok)
            .and_then(|snapshot| {
                let mut devices = snapshot.devices.into_iter();
                devices.find(|device| device.address.as_deref() == Some(&address))
            })
            .map_or_else(String::new, |device| device.name),
    };
    let sounds: Vec<_> = PRESETS
        .iter()
        .map(|sound| json!({"id": sound.id, "ko": sound.ko, "en": sound.en, "zh": sound.zh}))
        .collect();
    // As card reads them (`virtual_shift`): what makes no gearbox is the Avante N.
    let gears = params.and_then(|params| params.get(GEARS).ok().flatten());
    let gears = gears.and_then(|text| Gears::parse(std::str::from_utf8(&text).ok()?));
    let Gears { ratios, finals } = gears.unwrap_or(AVANTE_N);
    let read = |key: &str| -> Option<u8> {
        let text = params?.get(key).ok()??;
        std::str::from_utf8(&text).ok()?.trim().parse().ok()
    };
    // As card reads them: anything else is the first feel and the normal range.
    let (range, feel) = (
        read(RANGE),
        read(FEEL).filter(|feel| (1..=3).contains(feel)),
    );
    let tone = params.and_then(|params| params.get(TONE).ok().flatten());
    let tone = tone.and_then(|text| Tone::parse(std::str::from_utf8(&text).ok()?));
    let Tone { pops, low, rough } = tone.unwrap_or_default();
    super::value(&json!({
        "tone": {"pops": pops, "low": low, "rough": rough},
        "range": range.map_or(1, |range| range.min(2)),
        "feel": feel.unwrap_or(1),
        "gears": {"ratios": ratios, "finals": finals, "standard": gears.is_none()},
        "enabled": params.is_some_and(|params| params.get_bool(ENABLED).unwrap_or(false)),
        "sound": number(SOUND),
        // Without a car the comma plays, whatever a restored backup says.
        "output": match number(OUTPUT) {
            1 if address.is_empty() => 0,
            output => output,
        },
        "sounds": sounds,
        "preview": number(PREVIEW),
        "stationary": service.stationary(),
        "car": {
            "address": address,
            "name": name,
            "state": state,
            "error": audio["error"].as_str().unwrap_or(""),
            "sent": audio["sent"].as_u64().unwrap_or(0),
            "dropped": audio["dropped"].as_u64().unwrap_or(0),
        },
    }))
}

/// The request's integer `name` as the param's text, when it is an allowed one.
fn number(body: &Value, name: &str, allowed: impl Fn(u8) -> bool) -> Result<String, Failure> {
    let value = match body.get(name) {
        Value::Integer(value) => u8::try_from(value).ok(),
        _ => None,
    };
    value
        .filter(|value| allowed(*value))
        .map(|value| value.to_string())
        .ok_or_else(|| bad(&format!("invalid {name}")))
}

/// The request's ratios and final drives, as the param holds them. "" is the Avante N.
fn gears(body: &Value) -> Result<String, Failure> {
    let value = body.get("gears");
    matches!(value, Value::Text(_))
        .then(|| value.string().ok())
        .flatten()
        .filter(|text| text.is_empty() || Gears::parse(text).is_some())
        .ok_or_else(|| bad("invalid gears"))
}

pub(super) async fn change(
    service: &Service,
    operation: &str,
    body: &Value,
) -> Result<(), Failure> {
    if !matches!(body, Value::Object(_)) {
        return Err(bad("object required"));
    }
    match operation {
        "/search" => return search(service).await,
        "/search-end" => return search_end(service),
        _ => {}
    }
    let params = obd::store(service.params.as_ref())?;
    let known = |sound: u8| PRESETS.iter().any(|preset| preset.id == sound);
    let (key, value) = match operation {
        "/enable" => match body.get("enabled") {
            Value::Bool(on) => (ENABLED, u8::from(*on).to_string()),
            _ => return Err(bad("enabled must be boolean")),
        },
        "/sound" => (SOUND, number(body, "sound", |id| id == 0 || known(id))?),
        "/output" => {
            let output = number(body, "output", |output| output <= 2)?;
            if output == "1" && car(Some(params)).is_empty() {
                return Err(bad("pick the car first"));
            }
            (OUTPUT, output)
        }
        "/range" => (RANGE, number(body, "range", |range| range <= 2)?),
        "/feel" => (FEEL, number(body, "feel", |feel| (1..=3).contains(&feel))?),
        "/gears" => (GEARS, gears(body)?),
        "/tone" => {
            let part = |name| number(body, name, |percent| percent <= 100);
            (
                TONE,
                [part("pops")?, part("low")?, part("rough")?].join(","),
            )
        }
        "/preview" => (PREVIEW, number(body, "sound", known)?),
        _ => (PREVIEW, "0".to_owned()),
    };
    params.put(key, value.as_bytes()).map_err(Error::from)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use hyper::{body::Incoming, server::conn::http1, service::service_fn, Request};
    use hyper_util::rt::TokioIo;
    use std::{convert::Infallible, sync::Arc};
    use tokio::{
        io::{AsyncReadExt, AsyncWriteExt},
        net::{TcpListener, TcpStream},
    };

    const MAC: &str = "AA:BB:CC:DD:EE:FF";
    const OTHER: &str = "00:11:22:33:44:55";
    const NOW: f64 = 100.;

    struct Page {
        root: tempfile::TempDir,
        params: Params,
        service: Arc<Service>,
    }

    impl Page {
        /// No BlueZ answers at this bus address, and `true` stands in for sudo.
        fn new() -> Self {
            let root = tempfile::tempdir().unwrap();
            let params = Params::for_runtime_at(&root.path().join("params")).unwrap();
            std::fs::create_dir(root.path().join("runtime")).unwrap();
            let service = Service {
                params: Some(params.clone()),
                ..Service::fields(
                    root.path().join("config.json"),
                    root.path().join("runtime"),
                    "true".into(),
                    Some("unix:path=/nonexistent".into()),
                    Some(NOW),
                )
            };
            Self {
                root,
                params,
                service: Arc::new(service),
            }
        }

        fn write(&self, name: &str, value: &serde_json::Value) {
            let path = self.root.path().join("runtime").join(name);
            std::fs::write(path, value.to_string()).unwrap();
        }

        fn stationary(&self, stationary: bool) {
            self.write(
                "status.json",
                &json!({"time": NOW - 0.5, "stationary": stationary}),
            );
        }

        fn stored(&self, key: &str) -> String {
            String::from_utf8(self.params.get(key).unwrap().unwrap_or_default()).unwrap()
        }

        /// One request through the real HTTP handler: its status and body.
        async fn ask(&self, first: &str, headers: &str, body: &str) -> (u16, String) {
            let listener = TcpListener::bind(("127.0.0.1", 0)).await.unwrap();
            let address = listener.local_addr().unwrap();
            let serve = async {
                let (socket, _) = listener.accept().await.unwrap();
                let handler = service_fn(|request: Request<Incoming>| {
                    let service = Arc::clone(&self.service);
                    let request = crate::http::decode_request(request);
                    async move {
                        Ok::<_, Infallible>(crate::bluetooth_http::handle(request, service).await)
                    }
                });
                let connection =
                    http1::Builder::new().serve_connection(TokioIo::new(socket), handler);
                connection.await.unwrap();
            };
            let talk = async {
                let mut client = TcpStream::connect(address).await.unwrap();
                let length = body.len();
                let request = format!("{first} HTTP/1.1\r\nHost: comma:7000\r\nConnection: close\r\n{headers}Content-Length: {length}\r\n\r\n{body}");
                client.write_all(request.as_bytes()).await.unwrap();
                let mut reply = String::new();
                client.read_to_string(&mut reply).await.unwrap();
                reply
            };
            let ((), reply) = tokio::join!(serve, talk);
            let (head, body) = reply.split_once("\r\n\r\n").unwrap();
            (head[9..12].parse().unwrap(), body.to_owned())
        }

        async fn post(&self, operation: &str, body: &str) -> u16 {
            let first = format!("POST /api/virtual-shift/{operation}");
            self.ask(&first, "Content-Type: application/json\r\n", body)
                .await
                .0
        }

        async fn get(&self) -> serde_json::Value {
            let (status, body) = self.ask("GET /api/virtual-shift", "", "").await;
            assert_eq!(status, 200, "{body}");
            serde_json::from_str(&body).unwrap()
        }
    }

    fn device(address: &str, paired: bool) -> Device {
        Device {
            address: Some(address.into()),
            name: "IONIQ 5".into(),
            paired,
            connected: false,
            trusted: false,
            uuids: Vec::new(),
            rssi: None,
            battery: None,
        }
    }

    #[tokio::test]
    async fn choices_are_range_checked_and_need_no_stationary_car() {
        let page = Page::new();
        for (operation, body, key, value) in [
            ("sound", r#"{"sound": 3}"#, SOUND, "3"),
            ("sound", r#"{"sound": 0}"#, SOUND, "0"),
            (
                "tone",
                r#"{"pops": 20, "low": 60, "rough": 0}"#,
                TONE,
                "20,60,0",
            ),
            ("range", r#"{"range": 2}"#, RANGE, "2"),
            ("range", r#"{"range": 0}"#, RANGE, "0"),
            ("feel", r#"{"feel": 1}"#, FEEL, "1"),
            ("feel", r#"{"feel": 3}"#, FEEL, "3"),
            (
                "gears",
                r#"{"gears": "3.6,2.1,1.4,1,0.8,0.6,0,0,3.9,3.9"}"#,
                GEARS,
                "3.6,2.1,1.4,1,0.8,0.6,0,0,3.9,3.9",
            ),
            ("gears", r#"{"gears": ""}"#, GEARS, ""),
            ("enable", r#"{"enabled": true}"#, ENABLED, "1"),
            ("enable", r#"{"enabled": false}"#, ENABLED, "0"),
            ("output", r#"{"output": 2}"#, OUTPUT, "2"),
            ("output", r#"{"output": 0}"#, OUTPUT, "0"),
        ] {
            assert_eq!(page.post(operation, body).await, 200, "{operation} {body}");
            assert_eq!(page.stored(key), value, "{operation} {body}");
        }
        for (operation, body) in [
            ("range", r#"{"range": 3}"#),
            ("feel", r#"{"feel": 0}"#),
            ("feel", r#"{"feel": 4}"#),
            ("tone", r#"{"pops": 20, "low": 101, "rough": 50}"#),
            ("tone", r#"{"pops": 20, "low": 60}"#),
            ("gears", r#"{"gears": "3.6,2.1"}"#),
            ("gears", r#"{"gears": "1,2,3,4,5,6,7,8,3.9,3.9"}"#),
            ("gears", "{}"),
            ("sound", r#"{"sound": 7}"#),
            ("sound", r#"{"sound": -1}"#),
            ("sound", r#"{"sound": "3"}"#),
            ("sound", "{}"),
            ("sound", "[3]"),
            ("enable", r#"{"enabled": 1}"#),
            ("output", r#"{"output": 3}"#),
        ] {
            assert_eq!(page.post(operation, body).await, 400, "{operation} {body}");
        }
        assert_eq!(page.stored(SOUND), "0");
    }

    #[tokio::test]
    async fn listening_needs_a_stationary_car_and_stopping_does_not() {
        let page = Page::new();
        assert_eq!(page.post("preview", r#"{"sound": 2}"#).await, 409); // no word from the Bluetooth daemon
        page.stationary(false);
        assert_eq!(page.post("preview", r#"{"sound": 2}"#).await, 409);
        assert_eq!(page.stored(PREVIEW), "");
        page.stationary(true);
        assert_eq!(page.post("preview", r#"{"sound": 0}"#).await, 400);
        assert_eq!(page.post("preview", r#"{"sound": 2}"#).await, 200);
        assert_eq!(page.stored(PREVIEW), "2");
        assert_eq!(page.get().await["preview"], 2);
        assert_eq!(page.stored(SOUND), ""); // listening is not choosing
        page.stationary(false);
        assert_eq!(page.post("stop", "{}").await, 200);
        assert_eq!(page.stored(PREVIEW), "0");
        let excluded = crate::params::backup_excluded;
        assert!(excluded(PREVIEW) && !excluded(SOUND)); // a restored backup presses no button
    }

    #[tokio::test]
    async fn the_dongle_rests_only_while_the_page_looks_for_the_car() {
        let page = Page::new();
        let runtime = page.root.path().join("runtime");
        let rests = |now| rest::resting(&page.params, &runtime, now);
        assert_eq!(page.post("search", "{}").await, 409); // driving, or no word from the daemon
        assert!(!rests(NOW));
        page.stationary(true);
        assert_eq!(page.post("search", "{}").await, 200);
        assert!(rests(NOW) && rests(NOW + 119.) && !rests(NOW + 120.));
        page.stationary(false); // the car drives off: closing the page still gives the radio back
        assert_eq!(page.post("search-end", "{}").await, 200);
        assert!(!rests(NOW));
        assert_eq!(page.post("search-end", "{}").await, 200); // twice is fine

        page.stationary(true);
        assert_eq!(page.post("search", "{}").await, 200);
        let mac = Address::parse(MAC).unwrap();
        assert!(select_scanned(&page.service, &mac, &[device(MAC, false)]).is_err());
        assert!(rests(NOW)); // still pairing
        select_scanned(&page.service, &mac, &[device(MAC, true)]).unwrap();
        assert!(!rests(NOW)); // picked, and the mode is off
    }

    #[tokio::test]
    async fn the_page_may_only_be_this_devices_own() {
        let page = Page::new();
        page.stationary(true);
        let json = "Content-Type: application/json\r\n";
        let foreign = format!("{json}Origin: http://evil.example\r\n");
        let first = "POST /api/virtual-shift/sound";
        let body = r#"{"sound": 2}"#;
        assert_eq!(page.ask(first, &foreign, body).await.0, 403);
        assert_eq!(page.ask(first, "", body).await.0, 415);
        assert_eq!(
            page.ask("GET /api/virtual-shift/sound", json, "").await.0,
            405
        );
        assert_eq!(page.ask("POST /api/virtual-shift", json, "{}").await.0, 405);
        assert_eq!(page.stored(SOUND), "");
        assert!(operation("/api/virtual-shift/other").is_none());
        assert!(operation("/api/virtual-shifts").is_none());
    }

    #[tokio::test]
    async fn the_car_speaker_needs_a_picked_car_and_forgetting_it_brings_the_sound_back() {
        let page = Page::new();
        let params = Some(&page.params);
        assert_eq!(page.post("output", r#"{"output": 1}"#).await, 400);
        let mac = |text: &str| Address::parse(text).unwrap();
        let scanned = [device(MAC, false), device(OTHER, true)];
        for (address, why) in [
            ("12:34:56:78:9A:BC", "Scan for the car first"),
            (MAC, "Pair the car first"),
        ] {
            let refused = select(params, &mac(address), &scanned);
            assert!(matches!(refused, Err(Failure::Http(_, text)) if text == why));
        }
        assert_eq!(
            (car(params).as_str(), page.stored(OUTPUT)),
            ("", String::new())
        );

        select(params, &mac(MAC), &[device(MAC, true)]).unwrap();
        assert_eq!(
            (car(params).as_str(), page.stored(OUTPUT).as_str()),
            (MAC, "1")
        );
        assert_eq!(page.post("output", r#"{"output": 0}"#).await, 200);
        assert_eq!(page.post("output", r#"{"output": 1}"#).await, 200);
        forget_device(params, &mac(OTHER)).unwrap(); // another device was deleted
        assert_eq!(
            (car(params).as_str(), page.stored(OUTPUT).as_str()),
            (MAC, "1")
        );
        forget_device(params, &mac(MAC)).unwrap();
        assert_eq!(
            (car(params).as_str(), page.stored(OUTPUT).as_str()),
            ("", "0")
        );
        forget(params).unwrap(); // nothing picked: still fine
        assert_eq!(page.post("output", r#"{"output": 2}"#).await, 200); // a phone needs no car
        assert_eq!(page.get().await["output"], 2);
        forget(params).unwrap();
        assert_eq!(page.stored(OUTPUT), "2");
        assert!(forget(None).is_err());
        forget_device(None, &mac(MAC)).unwrap();
    }

    #[tokio::test]
    async fn status_lists_the_sounds_and_follows_car_audio_while_it_runs() {
        let page = Page::new();
        page.stationary(true);
        let status = page.get().await;
        assert_eq!(status["enabled"], false);
        assert_eq!((&status["range"], &status["feel"]), (&json!(1), &json!(1)));
        for (stored, feel) in [("3", 3), ("9", 1), ("x", 1), ("2", 2)] {
            page.params.put(FEEL, stored.as_bytes()).unwrap();
            assert_eq!(page.get().await["feel"], feel, "{stored}");
        }
        assert_eq!(status["tone"], json!({"pops": 50, "low": 50, "rough": 50}));
        page.params.put(TONE, b"20,60,0").unwrap();
        let tone = json!({"pops": 20, "low": 60, "rough": 0});
        assert_eq!(page.get().await["tone"], tone);
        assert_eq!(status["gears"]["ratios"].as_array().unwrap().len(), 8);
        assert_eq!(
            (&status["gears"]["ratios"][0], &status["gears"]["finals"][1]),
            (&json!(3.714), &json!(2.714))
        );
        assert_eq!(status["gears"]["standard"], true);
        let six = b"3.6,2.1,1.4,1,0.8,0.6,0,0,3.9,3.9";
        page.params.put(GEARS, six).unwrap();
        page.params.put(RANGE, b"2").unwrap();
        let status = page.get().await;
        assert_eq!(
            (&status["range"], &status["gears"]["standard"]),
            (&json!(2), &json!(false))
        );
        assert_eq!(status["gears"]["ratios"][7], 0.);
        assert_eq!(status["output"], 0);
        assert_eq!(status["stationary"], true);
        assert_eq!(status["sounds"].as_array().unwrap().len(), 6);
        assert_eq!(
            status["sounds"][0],
            json!({"id": 1, "ko": "4기통 터보", "en": "Turbo four", "zh": "四缸涡轮"})
        );
        assert_eq!(
            status["car"],
            json!({"address": "", "name": "", "state": "none", "error": "", "sent": 0, "dropped": 0})
        );

        page.params.put(OUTPUT, b"1").unwrap();
        assert_eq!(page.get().await["output"], 0); // no car picked
        page.params.put(CAR, MAC.as_bytes()).unwrap();
        assert_eq!(page.get().await["output"], 1);
        let audio = |time: f64, address: &str| {
            json!({"time": time, "address": address, "name": "IONIQ 5", "state": "connected",
                "error": "", "sent": 1200, "dropped": 3})
        };
        page.write("car_audio.json", &audio(NOW - 1., MAC));
        assert_eq!(
            page.get().await["car"],
            json!({"address": MAC, "name": "IONIQ 5", "state": "connected", "error": "", "sent": 1200, "dropped": 3})
        );
        page.write("car_audio.json", &audio(NOW - 60., MAC)); // stopped
        assert_eq!(page.get().await["car"]["state"], "off");
        page.write("car_audio.json", &audio(NOW - 1., OTHER)); // of the car picked before
        let other = page.get().await;
        assert_eq!(
            (&other["car"]["state"], &other["car"]["name"]),
            (&json!("off"), &json!(""))
        );
    }

    /// Every field the Bluetooth page had, in order, and nothing more until a car is picked.
    #[tokio::test]
    async fn the_bluetooth_answer_only_changes_once_a_car_is_picked() {
        let page = Page::new();
        let fields = || async {
            let (status, body) = page.ask("GET /api/bluetooth", "", "").await;
            assert_eq!(status, 200, "{body}");
            let Value::Object(fields) = Value::parse(&body).unwrap() else {
                panic!("{body}");
            };
            let name = |points: Vec<u32>| points.into_iter().filter_map(char::from_u32).collect();
            fields
                .into_iter()
                .map(|(key, _)| name(key))
                .collect::<Vec<String>>()
        };
        let known = [
            "runtime",
            "config",
            "actions",
            "defaults",
            "radioEnabled",
            "obd",
            "available",
            "error",
            "devices",
            "adapters",
        ];
        assert_eq!(fields().await, known);
        page.params.put(CAR, MAC.as_bytes()).unwrap();
        let mut picked = known.to_vec();
        picked.insert(6, "car");
        assert_eq!(fields().await, picked);
    }
}
