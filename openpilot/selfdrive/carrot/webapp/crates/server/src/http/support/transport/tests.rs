use super::*;
use crate::http::stream::HEARTBEAT;
use axum::Router;
use carrot_protocol::support::SupportMode;
use futures_util::{SinkExt, StreamExt};
use std::{net::SocketAddr, path::Path};
use tokio::{net::TcpStream, time::sleep};
use tokio_tungstenite::{
    MaybeTlsStream, WebSocketStream, connect_async,
    tungstenite::{Error, Message as Frame},
};

type Socket = WebSocketStream<MaybeTlsStream<TcpStream>>;

fn support() -> Support {
    Support::new(Terminal::new(|| Terminal::command(Path::new("/bin/cat"))))
}

async fn listen(app: Router) -> SocketAddr {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let app = app.layer(middleware::from_fn(response_headers));
    tokio::spawn(async move { axum::serve(listener, app).await.unwrap() });
    addr
}

async fn owners() -> SocketAddr {
    let support = support();
    let open = |Extension(id): Extension<RequestId>, ws: WebSocketUpgrade| async move {
        support.owner(id, ws)
    };
    listen(Router::new().route("/", get(open))).await
}

/// The guest socket without the page around it, which needs a built web bundle.
async fn guests() -> (Support, SocketAddr, String) {
    let support = support();
    let start = OwnerCommand::Start {
        ttl_seconds: 900,
        permission_mode: SupportMode::ApproveEach,
        command_timeout_seconds: 30,
        note: String::new(),
    };
    let session = Session::start(start, Instant::now()).unwrap();
    let OwnerEvent::Active { pin: Some(pin), .. } = session.snapshot("", true, Instant::now())
    else {
        panic!("session is not active");
    };
    let (stop, stopped) = watch::channel(None);
    let guest = Guest {
        host: Arc::downgrade(&support.0),
        id: session.id().to_owned(),
        slots: Arc::new(Semaphore::new(8)),
        stopped,
    };
    *support.0.active.lock().await = Some(Room {
        session,
        url: String::new(),
        guests: HashMap::new(),
        stop,
        server: tokio::spawn(async { Ok(()) }),
    });
    let app = Router::new()
        .route("/", get(guest_stream))
        .layer(Extension(guest));
    (support, listen(app).await, pin)
}

async fn open(addr: SocketAddr) -> Result<Socket, u16> {
    match connect_async(format!("ws://{addr}/")).await {
        Ok((socket, _)) => Ok(socket),
        Err(Error::Http(resp)) => Err(resp.status().as_u16()),
        Err(err) => panic!("{err}"),
    }
}

async fn next(socket: &mut Socket) -> Frame {
    timeout(Duration::from_secs(5), socket.next())
        .await
        .expect("no message")
        .expect("closed")
        .unwrap()
}

/// Sockets nobody reads any more must give their places back.
async fn vanish(addr: SocketAddr, lost: Vec<Socket>) {
    assert_eq!(open(addr).await.unwrap_err(), 503);
    tokio::time::pause();
    for _ in 0..4 {
        tokio::time::advance(HEARTBEAT).await;
        tokio::task::yield_now().await;
    }
    tokio::time::resume();
    timeout(Duration::from_secs(5), async {
        while open(addr).await.is_err() {
            sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .expect("vanished sockets kept every place");
    drop(lost);
}

/// A browser that answers stays connected, and its answers cause no other message.
async fn stay(socket: &mut Socket) {
    for _ in 0..5 {
        tokio::time::pause();
        tokio::time::advance(HEARTBEAT).await;
        tokio::time::resume();
        assert!(next(socket).await.is_ping());
        socket.flush().await.unwrap();
        sleep(Duration::from_millis(20)).await;
    }
}

#[tokio::test]
async fn owners_that_vanished_give_their_places_back() {
    let addr = owners().await;
    let mut lost = vec![];
    while lost.len() < 8 {
        let mut socket = open(addr).await.unwrap();
        assert!(next(&mut socket).await.is_text());
        lost.push(socket);
    }
    vanish(addr, lost).await;
}

#[tokio::test]
async fn guests_that_vanished_give_their_places_back() {
    let (support, addr, pin) = guests().await;
    let mut lost = vec![];
    while lost.len() < 8 {
        lost.push(join(addr, &pin).await);
    }
    vanish(addr, lost).await;
    let active = support.0.active.lock().await;
    let room = active.as_ref().unwrap();
    assert!(matches!(
        room.session.snapshot("", false, Instant::now()),
        OwnerEvent::Active { guest_count: 0, .. }
    ));
}

async fn join(addr: SocketAddr, pin: &str) -> Socket {
    let mut socket = open(addr).await.unwrap();
    let auth = format!(r#"{{"type":"auth","pin":"{pin}"}}"#);
    socket.send(Frame::Text(auth.into())).await.unwrap();
    assert!(next(&mut socket).await.to_text().unwrap().contains("ready"));
    socket
}

#[tokio::test]
async fn sockets_that_answer_stay_open() {
    let mut owner = open(owners().await).await.unwrap();
    assert!(next(&mut owner).await.is_text());
    stay(&mut owner).await;
    let (_support, addr, pin) = guests().await;
    stay(&mut join(addr, &pin).await).await;
}
