use super::*;
use crate::{
    http::{Access, router_with_services},
    jobs::Submission,
};
use carrot_protocol::{jobs::JobKind, stream::Reading};
use futures_util::StreamExt;
use serde_json::{Value, json};
use std::net::SocketAddr;
use tokio::net::{TcpListener, TcpStream};
use tokio_tungstenite::{
    MaybeTlsStream, WebSocketStream, connect_async,
    tungstenite::{Error, client::IntoClientRequest},
};

type Socket = WebSocketStream<MaybeTlsStream<TcpStream>>;

async fn start(source: Telemetry, jobs: JobStore) -> SocketAddr {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let router = router_with_services(Access::new(addr), jobs, None, None, source);
    tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });
    addr
}

async fn open(addr: SocketAddr, query: &str, origin: Option<String>) -> Result<Socket, u16> {
    let mut req = format!("ws://{addr}{STREAM}{query}")
        .into_client_request()
        .unwrap();
    if let Some(origin) = origin {
        req.headers_mut().insert("Origin", origin.parse().unwrap());
    }
    match connect_async(req).await {
        Ok((socket, _)) => Ok(socket),
        Err(Error::Http(resp)) => Err(resp.status().as_u16()),
        Err(err) => panic!("{err}"),
    }
}

async fn read(socket: &mut Socket, kind: &str) -> Value {
    let msg = timeout(Duration::from_secs(3), socket.next())
        .await
        .unwrap()
        .unwrap()
        .unwrap();
    let text = msg.to_text().unwrap();
    serde_json::from_str::<StreamFrame>(text).unwrap();
    let value: Value = serde_json::from_str(text).unwrap();
    assert_eq!(value["kind"], kind);
    value
}

async fn join(addr: SocketAddr, query: &str) -> (Socket, Value, Value) {
    let mut client = open(addr, query, Some(format!("http://{addr}")))
        .await
        .unwrap();
    let hello = read(&mut client, "hello").await;
    let snapshot = read(&mut client, "snapshot").await;
    assert_eq!(hello["protocol_version"], PROTOCOL_VERSION);
    assert_eq!(hello["stream_epoch"], snapshot["stream_epoch"]);
    assert_eq!(snapshot["seq"], 0);
    (client, hello, snapshot)
}

#[tokio::test]
async fn upgrade_requires_origin_and_known_topics_and_never_invents_readings() {
    let addr = start(Telemetry::default(), JobStore::memory()).await;
    for origin in [None, Some("http://localhost".into())] {
        assert_eq!(open(addr, "", origin).await.unwrap_err(), 403);
    }
    for query in [
        "?topics=",
        "?topics=jobs,unknown",
        "?topics=jobs&topics=carState",
    ] {
        assert_eq!(
            open(addr, query, Some(format!("http://{addr}")))
                .await
                .unwrap_err(),
            400
        );
    }
    let (_, hello, snapshot) = join(addr, "").await;
    assert_eq!(hello["supported_features"], json!(["jobs"]));
    assert_eq!(snapshot["states"], json!([]));
    assert_eq!(snapshot["jobs"], json!({"jobs":[]}));
    let other = start(Telemetry::default(), JobStore::memory()).await;
    assert_ne!(
        hello["stream_epoch"],
        join(other, "").await.1["stream_epoch"]
    );
}

fn countdown(countdown: i32) -> Reading {
    Reading::CarrotMan {
        countdown,
        speed_limit_kph: None,
        desired_speed_kph: None,
        desired_source: None,
        traffic_light: 0,
    }
}

#[tokio::test]
async fn road_geometry_is_bounded_and_clears_when_the_model_stops() {
    use carrot_protocol::stream::{RoadLine, VisionLead};
    let source = Telemetry::new(&[StateTopic::ModelV2, StateTopic::RadarState]);
    let line = |points: usize| RoadLine {
        x: vec![-99.999; points],
        y: vec![-99.999; points],
        z: vec![-99.999; points],
    };
    let model = |path: RoadLine, lanes: usize| Reading::Model {
        frame_id: u32::MAX,
        path,
        lane_lines: vec![line(RoadLine::MAX_POINTS); lanes],
        lane_line_probs: vec![0.999; lanes],
        road_edges: vec![line(RoadLine::MAX_POINTS); 2],
        road_edge_stds: vec![0.999; 2],
        lead: Some(VisionLead { prob: 0.5, x: 40. }),
    };
    let uneven = RoadLine {
        z: vec![],
        ..line(2)
    };
    let infinite = RoadLine {
        y: vec![f32::INFINITY],
        ..line(1)
    };
    for bad in [
        model(line(RoadLine::MAX_POINTS + 1), 4),
        model(uneven, 4),
        model(infinite, 4),
        model(line(1), 5),
    ] {
        assert!(!source.publish(1, 1, true, bad));
    }
    // The largest accepted road still fits one browser frame.
    assert!(source.publish(1, 1, true, model(line(RoadLine::MAX_POINTS), 4)));
    let addr = start(source.clone(), JobStore::memory()).await;
    let (mut client, _, snapshot) = join(addr, "?topics=modelV2,radarState").await;
    assert_eq!(snapshot["states"].as_array().unwrap().len(), 1);
    assert_eq!(snapshot["states"][0]["payload"]["frameId"], u32::MAX);
    assert_eq!(snapshot["states"][0]["ttl_ms"], 500);
    let expired = read(&mut client, "state").await;
    assert_eq!(expired["states"][0]["stale"], true);
    assert!(expired["states"][0]["payload"].is_null());
}

#[tokio::test]
async fn drive_tool_subscription_exposes_only_recording_and_sound_fields() {
    let topics = [
        StateTopic::UiDebug,
        StateTopic::SelfdriveState,
        StateTopic::CarrotMan,
    ];
    let source = Telemetry::new(&topics);
    for value in [
        Reading::UiDebug { recording: false },
        Reading::SelfdriveState {
            alert: 5,
            enabled: true,
            prompt_sequence: 3,
            gap: None,
        },
        countdown(0),
    ] {
        assert!(source.publish(1, 1, true, value));
    }
    let addr = start(source.clone(), JobStore::memory()).await;
    let (mut client, hello, snapshot) =
        join(addr, "?topics=uiDebug,selfdriveState,carrotMan").await;
    assert_eq!(
        hello["supported_features"],
        json!(["jobs", "uiDebug", "selfdriveState", "carrotMan"])
    );
    let states = &snapshot["states"];
    assert_eq!(states[0]["payload"], json!({"recording": false}));
    assert_eq!(
        states[1]["payload"],
        json!({"alert": 5, "enabled": true, "promptSequence": 3, "gap": null})
    );
    assert_eq!(
        states[2]["payload"],
        json!({
            "countdown": 0, "speedLimitKph": null, "desiredSpeedKph": null, "desiredSource": null, "trafficLight": 0
        })
    );
    assert!(source.publish(2, 2, false, Reading::UiDebug { recording: true }));
    assert!(source.publish(1_000_000_002, 2_000_000_002, true, countdown(4)));
    let update = read(&mut client, "state").await;
    let states = &update["states"];
    assert_eq!(states[0]["valid"], false);
    assert!(states[0]["payload"].is_null());
    assert_eq!(states[1]["ttl_ms"], 5000);
    assert_eq!(states[2]["stale"], true);
    assert!(states[2]["payload"].is_null());
}

#[tokio::test(start_paused = true)]
async fn loss_warning_tracks_receipt_without_reviving_expired_state() {
    let topics = [StateTopic::SelfdriveState];
    let source = Telemetry::new(&topics);
    let mut view = View::default();
    let publish = |stamp, lag, valid, enabled| {
        assert!(source.publish(
            stamp,
            stamp + lag,
            valid,
            Reading::SelfdriveState {
                alert: 0,
                enabled,
                prompt_sequence: 0,
                gap: None,
            },
        ));
    };
    let tick = |ms| tokio::time::advance(Duration::from_millis(ms));
    let next = |view: &mut View| source.snapshot(&topics, view, false).unwrap().remove(0);
    assert!(source.snapshot(&topics, &mut view, false).is_none());
    publish(1, 100_000_000, true, true);
    assert!(next(&mut view).payload.is_some());
    tick(4900).await;
    let expired = next(&mut view);
    assert!(expired.stale && expired.payload.is_none() && expired.warning_until_age_ms.is_none());
    tick(100).await;
    assert!(source.snapshot(&topics, &mut view, false).is_none());
    tick(1).await;
    let warning = next(&mut view);
    assert!(warning.valid && warning.stale && warning.payload.is_none());
    assert_eq!(warning.warning_until_age_ms, Some(15_100));
    tick(9998).await;
    assert!(source.snapshot(&topics, &mut view, false).is_none());
    let snapshot = source.snapshot(&topics, &mut view, true).unwrap();
    assert_eq!(snapshot[0].warning_until_age_ms, Some(15_100));
    tick(1).await;
    assert!(next(&mut view).warning_until_age_ms.is_none());

    for (stamp, valid, enabled, lag) in [
        (200_000_000, false, true, 0),
        (300_000_000, true, false, 0),
        (400_000_000, true, true, 5_000_000_000),
    ] {
        publish(stamp, lag, valid, enabled);
        tick(5001).await;
        let sample = next(&mut view);
        assert!(sample.stale && sample.payload.is_none() && sample.warning_until_age_ms.is_none());
    }
    publish(6_000_000_000, 0, true, true);
    tick(5001).await;
    assert!(next(&mut view).warning_until_age_ms.is_some());
    publish(7_000_000_000, 0, true, false);
    let recovered = next(&mut view);
    assert!(recovered.payload.is_some() && recovered.warning_until_age_ms.is_none());
}

#[tokio::test]
async fn frame_subscription_keeps_nanoseconds_and_reports_calibration_status() {
    let source = Telemetry::new(&[
        StateTopic::CarState,
        StateTopic::RoadCameraState,
        StateTopic::LiveCalibration,
    ]);
    let ns = 9_007_199_254_740_995;
    let camera = |sof: u64, eof: u64| Reading::RoadCamera {
        frame_id: 0,
        timestamp_sof: sof.to_string(),
        timestamp_eof: eof.to_string(),
        sensor: None,
    };
    assert!(!source.publish(ns, ns, true, camera(0, ns)));
    assert!(!source.publish(ns, ns, true, camera(ns, ns - 1)));
    assert!(!source.publish(ns, ns, true, camera(ns, ns + 1)));
    assert!(source.publish(ns, ns, true, camera(ns - 2, ns - 1)));
    let calibration = |pitch| Reading::LiveCalibration {
        out_of_range: false,
        calibrated: false,
        rpy_calib: [0., pitch, 0.],
    };
    assert!(!source.publish(ns, ns, true, calibration(f32::INFINITY)));
    assert!(source.publish(ns, ns, true, calibration(-0.02)));
    assert!(source.publish(ns, ns, true, Reading::speed_only(5.)));
    let addr = start(source, JobStore::memory()).await;
    let (_, hello, snapshot) = join(
        addr,
        "?topics=roadCameraState,liveCalibration,roadCameraState",
    )
    .await;
    assert_eq!(
        hello["supported_features"],
        json!(["jobs", "carState", "roadCameraState", "liveCalibration"])
    );
    let states = snapshot["states"].as_array().unwrap();
    assert_eq!(states.len(), 2);
    assert_eq!(states[0]["ttl_ms"], 500);
    assert_eq!(
        states[0]["payload"],
        json!({
            "frameId": 0, "timestampSof": "9007199254740993", "timestampEof": "9007199254740994"
        })
    );
    assert_eq!(states[1]["ttl_ms"], 2500);
    assert_eq!(
        states[1]["payload"],
        json!({"calibrated": false, "rpyCalib": [0., -0.02, 0.]})
    );
}

#[tokio::test]
async fn projected_samples_match_compact_fields_and_preserve_zero() {
    let source = Telemetry::new(&[StateTopic::DeviceState, StateTopic::ObdData]);
    let ns = 9_007_199_254_740_993;
    assert!(source.publish(
        ns,
        ns,
        true,
        Reading::Device {
            memory_usage_percent: Some(64),
            free_space_percent: Some(37.5),
            cpu_temp_c: vec![Some(35.), Some(45.5)],
            device_type: "mici".into(),
            started: true
        }
    ));
    let obd = |connected, power| Reading::Obd {
        connected,
        tires: vec![],
        batt_temp_max: Some(f32::NAN),
        pack_voltage: Some(360.5),
        pack_power: Some(power),
        avail_discharge_power: Some(123.5),
        avail_charge_power: Some(50.),
    };
    assert!(source.publish(ns, ns, true, obd(true, 0.)));
    let addr = start(source.clone(), JobStore::memory()).await;
    let (mut client, _, snapshot) = join(addr, "?topics=deviceState%2CobdData,obdData").await;
    let states = &snapshot["states"];
    assert_eq!(states.as_array().unwrap().len(), 2);
    assert!(snapshot["jobs"].is_null());
    assert_eq!(states[0]["source_monotonic_time"], ns.to_string());
    assert_eq!(states[0]["payload"]["deviceType"], "mici");
    assert_eq!(states[1]["payload"]["battTempMax"], Value::Null);
    assert_eq!(states[1]["payload"]["packPower"], 0.0);
    if let Some(path) = std::env::var_os("CARROT_WEB_SAMPLE_JSON") {
        std::fs::write(path, serde_json::to_vec(states).unwrap()).unwrap();
    }
    assert!(source.publish(ns + 1, ns + 1, true, obd(true, -3.5)));
    let next = read(&mut client, "state").await;
    assert_eq!(next["seq"], 1);
    assert_eq!(next["states"][1]["payload"]["packPower"], -3.5);
    assert!(source.publish(ns + 2, ns + 2, true, obd(false, -3.5)));
    let offline = read(&mut client, "state").await;
    assert_eq!(offline["states"][1]["payload"]["connected"], false);
    assert!(offline["states"][1]["payload"]["packVoltage"].is_null());
}

#[tokio::test(start_paused = true)]
async fn latest_only_rejects_clock_regression_and_expires_without_another_packet() {
    let topics = [StateTopic::CarState, StateTopic::ControlsState];
    let source = Telemetry::new(&topics);
    let car = Reading::speed_only;
    for n in 1..=1000 {
        assert!(source.publish(n, n, true, car(n as f32)));
    }
    assert!(!source.publish(999, 1001, true, car(1.)));
    assert!(!source.publish(1001, 1000, true, car(1.)));
    assert!(source.publish(
        10,
        10,
        false,
        Reading::Controls {
            curvature: Some(-0.125),
            lateral_output: None,
            active_lane_line: None,
        }
    ));
    let mut view = View::default();
    let first = source.snapshot(&topics, &mut view, false).unwrap();
    assert_eq!(first.len(), 2);
    assert_eq!(first[0].payload, Some(car(1000.)));
    assert!(!first[1].valid && !first[1].stale && first[1].payload.is_none());
    tokio::time::advance(Duration::from_millis(99)).await;
    assert!(source.snapshot(&topics, &mut view, false).is_none());
    tokio::time::advance(Duration::from_millis(1)).await;
    let expired = source.snapshot(&topics, &mut view, false).unwrap();
    assert!(expired.iter().all(|s| s.stale && s.payload.is_none()));
    assert!(expired[0].valid);
    assert!(!source.publish(1000, 1000, true, car(1.)));
    assert!(source.publish(1001, 100_001_001, true, car(1.)));
    assert!(source.snapshot(&topics, &mut view, false).unwrap()[0].stale);
}

#[tokio::test]
async fn event_gap_resnapshots_atomically_and_reconnect_starts_at_latest_cursor() {
    let store = JobStore::memory();
    let addr = start(Telemetry::default(), store.clone()).await;
    let (mut client, hello, first) = join(addr, "?topics=jobs").await;
    assert_eq!(first["cursor"], 0);
    let id = store
        .submit(Submission {
            request_id: 1,
            key: 1,
            total: 50,
            kind: JobKind::Diagnostics,
            cancelable: true,
        })
        .unwrap()
        .job
        .job_id;
    let event = read(&mut client, "event").await;
    assert_eq!(
        event["event_id"],
        format!("{}:1", hello["stream_epoch"].as_str().unwrap())
    );
    assert_eq!(event["cursor"], 1);
    // Current-thread runtime: overflow the bounded ledger before yielding to the writer.
    for n in 1..=40 {
        store.progress(&id, n, 0).unwrap();
    }
    assert_eq!(read(&mut client, "gap").await["cursor"], 1);
    let recovered = read(&mut client, "snapshot").await;
    assert_eq!(recovered["cursor"], 41);
    assert_eq!(recovered["jobs"]["jobs"][0]["succeeded"], 40);
    store.finish(&id, 50, 0).unwrap();
    let last = read(&mut client, "event").await;
    assert_eq!(last["cursor"], 42);
    drop(client);
    let (_, again, latest) = join(addr, "?topics=jobs").await;
    assert_eq!(again, hello);
    assert_eq!(latest["cursor"], 42);
    assert_eq!(latest["jobs"], last["payload"]);
}

#[tokio::test]
async fn clients_share_latest_values_with_a_stalled_peer_and_bounded_slots() {
    for size in [1, 4, CLIENTS] {
        let source = Telemetry::new(&[StateTopic::CarState]);
        let addr = start(source.clone(), JobStore::memory()).await;
        let mut clients = vec![];
        while clients.len() < size {
            clients.push(join(addr, "?topics=carState").await.0);
        }
        // Leave the final peer unread. Other subscriptions still receive the latest value.
        for n in 1..=100 {
            let stamp = size as u64 * 100 + n;
            source.publish(stamp, stamp, true, Reading::speed_only(12.5));
        }
        for client in clients.iter_mut().take(size.min(CLIENTS - 1)) {
            let frame = read(client, "state").await;
            assert_eq!(
                frame["states"][0]["source_monotonic_time"],
                (size * 100 + 100).to_string()
            );
        }
        if size < CLIENTS {
            continue;
        }
        assert_eq!(
            open(addr, "", Some(format!("http://{addr}")))
                .await
                .unwrap_err(),
            503
        );
        tokio::time::pause();
        tokio::time::advance(HEARTBEAT * 4).await;
        tokio::task::yield_now().await;
        tokio::time::resume();
        // Idle connections release the permits despite clients retaining their sockets.
        let _ = join(addr, "?topics=jobs").await;
    }
}

#[tokio::test(start_paused = true)]
async fn full_send_buffer_cuts_off_the_writer_before_the_next_heartbeat() {
    use tokio::io::{AsyncReadExt, DuplexStream, duplex};

    // A deterministic 64-byte send buffer, smaller than a single hello frame.
    struct Pipe(Option<DuplexStream>);
    impl axum::serve::Listener for Pipe {
        type Io = DuplexStream;
        type Addr = ();
        async fn accept(&mut self) -> (DuplexStream, ()) {
            match self.0.take() {
                Some(io) => (io, ()),
                None => std::future::pending().await,
            }
        }
        fn local_addr(&self) -> std::io::Result<()> {
            Ok(())
        }
    }
    let (server, client) = duplex(64);
    let addr = "127.0.0.1:8080".parse().unwrap();
    let router = crate::http::router(Access::new(addr));
    tokio::spawn(async move { axum::serve(Pipe(Some(server)), router).await.unwrap() });
    let mut req = format!("ws://{addr}{STREAM}?topics=carState")
        .into_client_request()
        .unwrap();
    req.headers_mut()
        .insert("Origin", format!("http://{addr}").parse().unwrap());
    let (mut socket, _) = tokio_tungstenite::client_async(req, client).await.unwrap();
    tokio::time::sleep(WRITE_LIMIT * 2).await;
    let mut data = Vec::new();
    timeout(WRITE_LIMIT, socket.get_mut().read_to_end(&mut data))
        .await
        .unwrap()
        .unwrap();
    assert_eq!(data.len(), 64);
}
