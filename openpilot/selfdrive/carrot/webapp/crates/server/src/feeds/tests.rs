use super::*;
use crate::{
    http::{Access, HostSources, SettingsRoot, router_with_sources},
    jobs::JobStore,
    telemetry::Telemetry,
};
use futures_util::StreamExt;
use std::{net::SocketAddr, os::unix::fs::DirBuilderExt, path::PathBuf};
use tokio::net::{TcpListener, TcpStream};
use tokio_tungstenite::{
    MaybeTlsStream, WebSocketStream, connect_async,
    tungstenite::{Error, Message as Received},
};

type Socket = WebSocketStream<MaybeTlsStream<TcpStream>>;

struct Fixture {
    root: PathBuf,
    addr: SocketAddr,
    hub: FeedHub,
    collector: UnixStream,
    _stop: watch::Sender<bool>,
}

impl Drop for Fixture {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.root);
    }
}

fn place(name: &str) -> usize {
    FEEDS.iter().position(|feed| feed.name == name).unwrap()
}

impl Fixture {
    async fn new() -> Self {
        let root = std::env::temp_dir().join(format!("feeds-{:016x}", getrandom::u64().unwrap()));
        std::fs::DirBuilder::new()
            .mode(0o700)
            .create(&root)
            .unwrap();
        let socket = root.join("feeds.sock");
        let (stop, signal) = watch::channel(false);
        let (hub, run) = FeedHub::supervised(UnixListener::bind(&socket).unwrap(), signal);
        tokio::spawn(run);
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let app = router_with_sources(
            Access::new(addr),
            JobStore::memory(),
            None,
            SettingsRoot::read_only(root.join("params"), "d".into()),
            Telemetry::default(),
            HostSources {
                feeds: Some(hub.clone()),
                ..HostSources::default()
            },
        );
        tokio::spawn(async move { axum::serve(listener, app).await.unwrap() });
        Self {
            collector: UnixStream::connect(&socket).await.unwrap(),
            root,
            addr,
            hub,
            _stop: stop,
        }
    }

    async fn open(&self, path: &str) -> Result<(Socket, String), (u16, String)> {
        match connect_async(format!("ws://{}{path}", self.addr)).await {
            Ok((mut socket, _)) => {
                let hello = next(&mut socket).await.into_text().unwrap().to_string();
                Ok((socket, hello))
            }
            Err(Error::Http(refused)) => {
                let text = refused.body().clone().unwrap_or_default();
                Err((refused.status().as_u16(), String::from_utf8(text).unwrap()))
            }
            Err(error) => panic!("{error}"),
        }
    }

    async fn asked(&mut self) -> u64 {
        timeout(LINGER * 2, self.collector.read_u64())
            .await
            .unwrap()
            .unwrap()
    }

    async fn publish(&mut self, name: &str, event: &[u8]) {
        self.collector.write_u32(1).await.unwrap();
        self.collector.write_u32(event.len() as u32).await.unwrap();
        self.collector.write_u8(place(name) as u8).await.unwrap();
        self.collector.write_all(event).await.unwrap();
    }
}

async fn next(socket: &mut Socket) -> Received {
    let message = timeout(Duration::from_secs(5), socket.next()).await;
    message.unwrap().unwrap().unwrap()
}

#[tokio::test]
async fn old_addresses_greet_and_refuse_word_for_word() {
    let fixture = Fixture::new().await;
    for (path, hello) in [
        (
            "/ws/compact_state?services=carState,%20deviceState,carState,",
            r#"{"mode":"carrot-state-v1","services":["carState","deviceState"]}"#,
        ),
        (
            "/ws/raw/carState",
            r#"{"type":"hello","service":"carState","protocolVersion":1,"mode":"raw-capnp-relay","wireFormat":"cereal-event-capnp"}"#,
        ),
        (
            "/ws/raw_multiplex?services=carState%2CcarState",
            r#"{"type":"hello","services":["carState","carState"],"protocolVersion":1,"mode":"raw-capnp-multiplex-relay","wireFormat":"service-name+capnp-frame"}"#,
        ),
        (
            "/ws/camera/road",
            r#"{"type":"hello","camera":"road","mode":"direct-encode-relay"}"#,
        ),
    ] {
        assert_eq!(fixture.open(path).await.unwrap().1, hello);
    }
    for (path, status, text) in [
        ("/ws/compact_state", 400, "missing compact state services"),
        (
            "/ws/compact_state?services=a,carState,gyroscope",
            404,
            "unknown compact state services: a,gyroscope",
        ),
        ("/ws/raw/carParams", 404, "unknown raw service: carParams"),
        ("/ws/raw_multiplex?services=,", 400, "missing raw services"),
        (
            "/ws/raw_multiplex?services=initData,roadEncodeData",
            404,
            "unknown raw services: initData,roadEncodeData",
        ),
        ("/ws/camera/driver", 404, "unknown camera: driver"),
    ] {
        assert_eq!(fixture.open(path).await.err(), Some((status, text.into())));
    }
}

#[tokio::test]
async fn new_address_says_what_it_sends_and_refuses_the_rest() {
    let fixture = Fixture::new().await;
    let (_socket, hello) = fixture
        .open("/api/v1/data?services=carState,gyroscope,carState&hz=5")
        .await
        .unwrap();
    let hello: serde_json::Value = serde_json::from_str(&hello).unwrap();
    assert_eq!(
        hello,
        serde_json::json!({"type":"hello","protocol_version":1,"format":"json","services":["carState","gyroscope"]})
    );
    for query in [
        "",
        "?services=",
        "?services=carParams",
        "?services=roadEncodeData",
        "?services=carState&format=xml",
        "?services=carState&hz=0",
        "?services=carState&hz=101",
        "?services=carState&hz=x",
    ] {
        let refused = fixture.open(&format!("/api/v1/data{query}")).await;
        assert_eq!(refused.err().unwrap().0, 400, "{query}");
    }
}

#[tokio::test]
async fn a_feed_has_one_reader_until_the_last_program_leaves() {
    let mut fixture = Fixture::new().await;
    let car = 1 << place("carState");
    let device = 1 << place("deviceState");
    let (first, _) = fixture.open("/ws/raw/carState").await.unwrap();
    assert_eq!(fixture.asked().await, car);
    let (second, _) = fixture
        .open("/ws/raw_multiplex?services=carState,deviceState")
        .await
        .unwrap();
    assert_eq!(fixture.asked().await, car | device);
    drop(first);
    drop(second);
    // A program that comes back at once keeps the readers.
    let (third, _) = fixture.open("/ws/raw/carState").await.unwrap();
    assert_eq!(fixture.asked().await, car);
    drop(third);
    assert_eq!(fixture.asked().await, 0);
    // Another collector learns what is wanted as soon as it connects.
    let (_fourth, _) = fixture.open("/ws/raw/deviceState").await.unwrap();
    assert_eq!(fixture.asked().await, device);
    fixture.collector = UnixStream::connect(fixture.root.join("feeds.sock"))
        .await
        .unwrap();
    assert_eq!(fixture.asked().await, device);
}

#[tokio::test]
async fn every_program_gets_the_same_event_in_its_own_form() {
    let mut fixture = Fixture::new().await;
    let (mut raw, _) = fixture.open("/ws/raw/gyroscope").await.unwrap();
    let (mut named, _) = fixture
        .open("/ws/raw_multiplex?services=gyroscope")
        .await
        .unwrap();
    let (mut data, _) = fixture
        .open("/api/v1/data?services=gyroscope&format=raw")
        .await
        .unwrap();
    while fixture.hub.clients.lock().unwrap().len() < 3 {
        tokio::task::yield_now().await;
    }
    fixture.publish("gyroscope", b"event").await;
    fixture.publish("carState", b"nobody asked").await;
    assert_eq!(&next(&mut raw).await.into_data()[..], b"event");
    assert_eq!(
        &next(&mut named).await.into_data()[..],
        b"\x09gyroscopeevent"
    );
    assert_eq!(
        &next(&mut data).await.into_data()[..],
        b"\x09gyroscopeevent"
    );
}

#[tokio::test]
async fn a_program_too_many_is_refused_and_a_seat_is_given_back() {
    let fixture = Fixture::new().await;
    let mut sockets = Vec::new();
    for _ in 0..CLIENTS {
        sockets.push(fixture.open("/ws/raw/carState").await.unwrap());
    }
    assert_eq!(fixture.open("/ws/raw/carState").await.err().unwrap().0, 503);
    sockets.pop();
    let again = async {
        while fixture.open("/ws/raw/carState").await.is_err() {
            sleep(Duration::from_millis(10)).await;
        }
    };
    timeout(Duration::from_secs(5), again).await.unwrap();
}

#[tokio::test]
async fn a_stuck_program_is_cut_off_and_never_holds_another() {
    let mut fixture = Fixture::new().await;
    // This one never reads.
    let (stuck, _) = fixture.open("/ws/raw/modelV2").await.unwrap();
    let (mut live, _) = fixture.open("/ws/raw/carState").await.unwrap();
    while fixture.hub.clients.lock().unwrap().len() < 2 {
        tokio::task::yield_now().await;
    }
    let large = vec![1; 1024 * 1024];
    let started = Instant::now();
    while fixture.hub.clients.lock().unwrap().len() == 2 {
        assert!(started.elapsed() < Duration::from_secs(10));
        fixture.publish("modelV2", &large).await;
        fixture.publish("carState", b"live").await;
        assert_eq!(&next(&mut live).await.into_data()[..], b"live");
        sleep(Duration::from_millis(20)).await;
    }
    drop(stuck);
}

#[tokio::test(start_paused = true)]
async fn a_slow_program_gets_the_newest_reading_but_pictures_in_order() {
    let frame = |text: &'static str| Message::text(text);
    let readings = Client::new(&[0, 1], Format::Json, None);
    for (index, text) in [(0, "old"), (1, "other"), (0, "new")] {
        readings.put(index, frame(text));
    }
    assert_eq!(readings.take(), Some(frame("other")));
    assert_eq!(readings.take(), Some(frame("new")));
    assert_eq!(readings.take(), None);
    let pictures = Client::new(&[0], Format::Road, None);
    for text in ["1", "2", "3", "4", "5", "6", "7", "8", "9"] {
        pictures.put(0, frame(text));
    }
    assert_eq!(pictures.take(), Some(frame("2")));
    assert_eq!(pictures.take(), Some(frame("3")));

    let capped = Client::new(&[0], Format::Json, Some(5));
    let mut sent = 0;
    for _ in 0..100 {
        sent += u8::from(capped.due(0, Instant::now()));
        tokio::time::advance(Duration::from_millis(16)).await;
    }
    // 1.6 seconds, with the first at once.
    assert_eq!(sent, 8);
}

#[test]
fn a_picture_unit_is_found_like_before() {
    use road::{codec, key_picture};
    let header = [
        0, 0, 0, 1, 0x67, 0x42, 0xc0, 0x1e, 0xda, 0x0a, 0, 0, 1, 0x65, 1, 2, 3,
    ];
    assert_eq!(codec(&header).as_deref(), Some("avc1.42C01E"));
    assert!(key_picture(&header));
    assert!(!key_picture(&header[..12]));
    assert_eq!(codec(&[0, 0, 1, 0x67, 0x42]), None);
}
