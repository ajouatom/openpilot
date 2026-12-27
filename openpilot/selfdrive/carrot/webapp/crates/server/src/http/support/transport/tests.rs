use super::*;
use crate::http::stream::HEARTBEAT;
use axum::Router;
use carrot_protocol::support::SupportMode;
use futures_util::{SinkExt, StreamExt};
use serde_json::{Value, json};
use std::{net::SocketAddr, path::Path};
use tokio::{net::TcpStream, time::sleep};
use tokio_tungstenite::{
    MaybeTlsStream, WebSocketStream, connect_async,
    tungstenite::{Error, Message as Frame},
};

type Socket = WebSocketStream<MaybeTlsStream<TcpStream>>;

fn support() -> Support {
    Support::new(
        Terminal::new(|| Terminal::command(Path::new("/bin/cat"))),
        None,
    )
}

async fn listen(app: Router) -> SocketAddr {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let app = app.layer(middleware::from_fn(response_headers));
    tokio::spawn(async move { axum::serve(listener, app).await.unwrap() });
    addr
}

async fn owners(support: Support) -> SocketAddr {
    let open = |Extension(id): Extension<RequestId>, ws: WebSocketUpgrade| async move {
        support.owner(id, ws)
    };
    listen(Router::new().route("/", get(open))).await
}

/// The guest socket without the page around it, which needs a built web bundle.
async fn guests(mode: SupportMode) -> (Support, SocketAddr, String) {
    let support = support();
    let start = OwnerCommand::Start {
        ttl_seconds: 900,
        permission_mode: mode,
        command_timeout_seconds: 30,
        note: String::new(),
    };
    let plan = Plan::new(start).unwrap();
    let session = Session::start(plan, String::new(), SupportNotice::Off, Instant::now()).unwrap();
    let pin = session.pin().to_owned();
    let (stop, stopped) = watch::channel(None);
    let guest = Guest {
        host: Arc::downgrade(&support.0),
        id: session.id().to_owned(),
        slots: Arc::new(Semaphore::new(8)),
        stopped,
    };
    *support.0.stage.lock().await = Stage::Active(Room {
        session,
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
    let addr = owners(support()).await;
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
    let (support, addr, pin) = guests(SupportMode::ApproveEach).await;
    let mut lost = vec![];
    while lost.len() < 8 {
        lost.push(join(addr, &pin).await);
    }
    vanish(addr, lost).await;
    let Stage::Active(room) = &*support.0.stage.lock().await else {
        panic!("session is not active");
    };
    assert!(matches!(
        room.session.snapshot(Instant::now()),
        OwnerEvent::Active { guest_count: 0, .. }
    ));
}

async fn say(socket: &mut Socket, message: Value) {
    socket
        .send(Frame::Text(message.to_string().into()))
        .await
        .unwrap();
}

/// The next message of this type. Others belong to the same moment and are left out.
async fn hear(socket: &mut Socket, kind: &str) -> Value {
    loop {
        if let Frame::Text(text) = next(socket).await {
            let value: Value = serde_json::from_str(&text).unwrap();
            if value["type"] == kind {
                return value;
            }
        }
    }
}

/// Read the terminal until it shows this.
async fn shows(socket: &mut Socket, text: &str) {
    let mut seen = Vec::new();
    while !String::from_utf8_lossy(&seen).contains(text) {
        if let Frame::Binary(bytes) = next(socket).await {
            seen.extend_from_slice(&bytes);
        }
    }
}

async fn join(addr: SocketAddr, pin: &str) -> Socket {
    let mut socket = open(addr).await.unwrap();
    say(&mut socket, json!({"type": "auth", "pin": pin})).await;
    hear(&mut socket, "ready").await;
    assert_eq!(hear(&mut socket, "screen").await["cols"], 100);
    socket
}

fn run(command: &str) -> Value {
    json!({"type": "request", "request": {"kind": "run", "command": command}})
}

#[tokio::test]
async fn sockets_that_answer_stay_open() {
    let mut owner = open(owners(support()).await).await.unwrap();
    assert!(next(&mut owner).await.is_text());
    stay(&mut owner).await;
    let (_support, addr, pin) = guests(SupportMode::ApproveEach).await;
    stay(&mut join(addr, &pin).await).await;
}

#[tokio::test]
async fn an_approved_command_reaches_the_terminal_and_the_guest_sees_it() {
    let (support, addr, pin) = guests(SupportMode::ApproveEach).await;
    let mut owner = open(owners(support.clone()).await).await.unwrap();
    let id = hear(&mut owner, "active").await["session_id"].clone();
    let mut guest = join(addr, &pin).await;
    say(
        &mut guest,
        json!({"type": "typing", "text": "echo he\u{1b}"}),
    )
    .await;
    assert_eq!(hear(&mut owner, "typing").await["text"], "echo he");

    say(&mut guest, run("hello there")).await;
    let request = hear(&mut guest, "pending").await["request_id"].clone();
    let pending = loop {
        let state = hear(&mut owner, "active").await;
        if state["pending"][0].is_object() {
            break state["pending"][0].clone();
        }
    };
    assert_eq!(pending["request_id"], request);
    assert_eq!(pending["request"]["command"], "hello there");
    let decide =
        json!({"type": "decide", "session_id": id, "request_id": request, "approve": true});
    say(&mut owner, decide).await;
    assert_eq!(hear(&mut guest, "result").await["outcome"], "approved");
    shows(&mut guest, "hello there").await;

    // Keystrokes and hidden characters never pass a session that asks each time.
    say(&mut guest, json!({"type": "input", "data": "x"})).await;
    assert_eq!(hear(&mut guest, "error").await["code"], "forbidden");
    say(&mut guest, run("ls\nreboot")).await;
    assert_eq!(hear(&mut guest, "error").await["code"], "invalid");
    say(&mut guest, run(&"가".repeat(4000))).await;
    hear(&mut guest, "pending").await;
}

#[tokio::test]
async fn a_trusted_guest_types_only_while_the_owner_is_there() {
    let (support, addr, pin) = guests(SupportMode::AllowAll).await;
    let mut owner = open(owners(support.clone()).await).await.unwrap();
    hear(&mut owner, "active").await;
    let mut guest = join(addr, &pin).await;
    say(&mut guest, json!({"type": "input", "data": "typed\r"})).await;
    shows(&mut guest, "typed").await;
    say(&mut owner, json!({"type": "typing", "text": "own\u{1b}"})).await;
    assert_eq!(hear(&mut guest, "typing").await["text"], "own");
    say(&mut guest, run("whole line")).await;
    assert_eq!(hear(&mut guest, "result").await["outcome"], "approved");
    shows(&mut guest, "whole line").await;

    owner.close(None).await.unwrap();
    drop(owner);
    assert_eq!(hear(&mut guest, "ready").await["owner_present"], false);
    say(&mut guest, json!({"type": "input", "data": "x"})).await;
    assert_eq!(hear(&mut guest, "error").await["code"], "conflict");
    say(&mut guest, run("x")).await;
    assert_eq!(hear(&mut guest, "error").await["code"], "conflict");
}

#[tokio::test]
async fn a_guest_can_clear_the_screen_and_end_the_session() {
    let (support, addr, pin) = guests(SupportMode::AllowAll).await;
    let mut owner = open(owners(support.clone()).await).await.unwrap();
    let mut guest = join(addr, &pin).await;
    say(&mut guest, json!({"type": "input", "data": "earlier\r"})).await;
    // Once as it is typed and once from the program that reads it.
    shows(&mut guest, "earlier\r\nearlier").await;
    let key = json!({"type": "request", "request": {"kind": "key", "key": "clear"}});
    say(&mut guest, key).await;
    assert_eq!(hear(&mut guest, "result").await["outcome"], "approved");
    shows(&mut guest, "clear").await;
    let tab = support.0.terminal.attach(100, 30).await.unwrap();
    assert!(!String::from_utf8_lossy(&tab.history).contains("earlier"));

    let mut stranger = open(addr).await.unwrap();
    say(&mut stranger, json!({"type": "stop"})).await;
    assert_eq!(hear(&mut stranger, "error").await["code"], "forbidden");
    say(&mut guest, json!({"type": "stop"})).await;
    hear(&mut owner, "idle").await;
}

#[tokio::test]
async fn a_shell_that_ended_is_opened_again_for_the_guest() {
    let (support, addr, pin) = guests(SupportMode::AllowAll).await;
    let _owner = open(owners(support.clone()).await).await.unwrap();
    let mut guest = join(addr, &pin).await;
    support
        .0
        .terminal
        .attach(80, 24)
        .await
        .unwrap()
        .end()
        .await
        .unwrap();
    hear(&mut guest, "screen").await;
    say(&mut guest, json!({"type": "input", "data": "again\r"})).await;
    shows(&mut guest, "again").await;
}

#[tokio::test]
async fn a_start_without_a_guest_page_names_the_step_that_failed() {
    let support = support();
    let mut owner = open(owners(support.clone()).await).await.unwrap();
    assert!(hear(&mut owner, "idle").await["failed"].is_null());
    let start = json!({"type": "start", "ttl_seconds": 900, "permission_mode": "approve_each",
        "command_timeout_seconds": 30, "note": ""});
    say(&mut owner, start).await;
    assert_eq!(hear(&mut owner, "starting").await["step"], "page");
    assert_eq!(hear(&mut owner, "idle").await["failed"], "page");
    support.shutdown().await;
}

#[test]
fn a_new_guest_starts_at_a_whole_line() {
    assert_eq!(recent(b"short"), b"short");
    let mut long = vec![b'a'; HISTORY];
    long.extend(b"\nlast");
    long.splice(..0, *b"first\n");
    assert_eq!(recent(&long), b"last");
    assert_eq!(recent(&vec![b'a'; HISTORY + 5]).len(), HISTORY);
}
