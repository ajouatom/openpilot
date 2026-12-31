use super::{http, options::Options, session::Route, wire};
use crate::{json::Value, manifest::MapConfig, receiver::Receiver};
use openpilot_cereal::log_capnp::event;

#[tokio::test]
async fn completed_connections_are_reaped_while_live_connections_remain_owned() {
    let shared =
        super::shared::Shared::new(Receiver::new(Value::integer(7714), MapConfig::default()));
    let (release, waiting) = tokio::sync::oneshot::channel::<()>();
    shared
        .spawn(async move {
            waiting.await.unwrap();
        })
        .unwrap();
    for _ in 0..128 {
        let (completed, completion) = tokio::sync::oneshot::channel();
        shared
            .spawn(async move {
                completed.send(()).unwrap();
            })
            .unwrap();
        completion.await.unwrap();
        assert_eq!(shared.tasks.lock().unwrap().len(), 2);
    }
    release.send(()).unwrap();
    let mut tasks = std::mem::take(&mut *shared.tasks.lock().unwrap());
    while let Some(result) = tasks.join_next().await {
        result.unwrap();
    }
}

#[test]
fn wall_milliseconds_floor_integer_nanoseconds_near_second_boundary() {
    let time = rustix::time::Timespec {
        tv_sec: 1_700_000_000,
        tv_nsec: 999_999_999,
    };
    assert_eq!(super::clock::wall_millis(time), 1_700_000_000_999);
}

#[test]
fn absent_upgrade_header_keeps_original_http_error_text() {
    assert_eq!(
        http::handshake_error(&hyper::HeaderMap::new()).unwrap(),
        "No WebSocket UPGRADE hdr: None\n Can \"Upgrade\" only to \"WebSocket\"."
    );
}

#[test]
fn encoded_route_parameters_preserve_decoded_slashes_and_unicode() {
    let Some(Route::Item {
        kind,
        session,
        name,
    }) = http::route("/api/navi/ws/v2/json/a%2Fb/%ED%95%9C%EA%B8%80")
    else {
        panic!("route rejected");
    };
    assert_eq!(
        (kind, session.as_str(), name.as_str()),
        ("json", "a/b", "한글")
    );
    let Some(Route::Control(version)) = http::route("/api/navi/ws/v2/control/%é") else {
        panic!("route rejected");
    };
    assert_eq!(version, "%é");
}

#[test]
fn default_options_and_advertisement_match_registered_main() {
    let options = Options::parse(Vec::new()).unwrap().unwrap();
    assert_eq!(
        (
            options.host.as_str(),
            options.port,
            options.beacon,
            options.cereal
        ),
        ("0.0.0.0", 7714, true, true)
    );
    assert_eq!(options.advertised(), None);
    let options = Options::parse(["--host".into(), "127.0.0.1".into(), "--no-cereal".into()])
        .unwrap()
        .unwrap();
    assert_eq!(options.advertised(), Some("127.0.0.1"));
    assert!(!options.cereal);
}

#[test]
fn state_wire_contains_full_empty_projection_and_valid_event() {
    let receiver = Receiver::new(Value::integer(7714), MapConfig::default());
    let bytes = wire::state(&receiver.cereal_snapshot()).unwrap();
    let message =
        capnp::serialize::read_message(&mut bytes.as_slice(), capnp::message::ReaderOptions::new())
            .unwrap();
    let event = message.get_root::<event::Reader<'_>>().unwrap();
    assert!(event.get_valid());
    assert!(event.get_log_mono_time() > 0);
    let event::Which::CarrotNavi(body) = event.which().unwrap() else {
        panic!("wrong event union");
    };
    let body = body.unwrap();
    assert_eq!(body.get_schema_version(), 1);
    assert_eq!(body.get_generation(), 0);
    assert!(!body.get_connected());
    assert_eq!(body.get_guidance_current().unwrap().get_turn_type(), -1);
    assert_eq!(body.get_lane_current().unwrap().get_current_lane(), -1);
    assert_eq!(body.get_speed().unwrap().get_sdi_type(), -1);
    assert_eq!(body.get_lane_ahead().unwrap().len(), 0);
    assert_eq!(body.get_route().unwrap().get_polyline().unwrap().len(), 0);
}

#[test]
fn state_wire_carries_a_stated_road_category() {
    let snapshot = Value::parse(
        r#"{"items": {"lane_current": {"present": true, "value": {"road_category": 1}}}}"#,
    )
    .unwrap();
    let bytes = wire::state(&snapshot).unwrap();
    let message =
        capnp::serialize::read_message(&mut bytes.as_slice(), capnp::message::ReaderOptions::new())
            .unwrap();
    let event = message.get_root::<event::Reader<'_>>().unwrap();
    let event::Which::CarrotNavi(body) = event.which().unwrap() else {
        panic!("wrong event union");
    };
    let lane = body.unwrap().get_lane_current().unwrap();
    assert_eq!(lane.get_road_category(), 1);
    assert!(lane.get_road_category_valid());
}

/// The app keeps its control socket alive by itself: that is no navigation yet.
#[tokio::test]
async fn a_phone_without_data_is_not_connected_and_has_to_start_again() {
    use futures_util::{SinkExt, StreamExt};
    use tokio_tungstenite::tungstenite::Message;
    let shared =
        super::shared::Shared::new(Receiver::new(Value::integer(7714), MapConfig::default()));
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let address = listener.local_addr().unwrap();
    let phone = async {
        let stream = tokio::net::TcpStream::connect(address).await.unwrap();
        let url = format!("ws://{address}/api/navi/ws/v2/control/1");
        let (mut phone, _) = tokio_tungstenite::client_async(url, stream).await.unwrap();
        let streams = crate::manifest::CATALOG
            .iter()
            .map(|(kind, name)| {
                format!(r#"{{"kind":"{kind}","name":"{name}","schema_version":1}}"#)
            })
            .collect::<Vec<_>>()
            .join(",");
        let query = format!(
            r#"{{"type":"requirements_query","protocol_version":2,"catalog_revision":1,"streams":[{streams}]}}"#
        );
        phone.send(Message::Text(query.into())).await.unwrap();
        let manifest = phone.next().await.unwrap().unwrap();
        assert!(manifest.to_text().unwrap().contains("session_id"));
        let state = shared.with(|receiver| receiver.cereal_snapshot()).unwrap();
        assert!(!state.get("connected").truth());
        loop {
            match phone.next().await {
                Some(Ok(Message::Close(Some(frame)))) => break u16::from(frame.code),
                Some(Ok(_)) => {}
                other => panic!("{other:?}"),
            }
        }
    };
    let ended = tokio::time::timeout(std::time::Duration::from_secs(10), async {
        tokio::select! {
            code = phone => code,
            _ = super::server::connections(listener, &shared) => 0,
        }
    });
    assert_eq!(ended.await.unwrap(), 1012);
}
