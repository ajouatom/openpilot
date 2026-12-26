use super::{TERMINAL_STREAM, linux::CLIENTS};
use crate::{
    http::{Access, HostSources, SettingsRoot, Terminal, router_with_sources, stream::HEARTBEAT},
    jobs::JobStore,
};
use futures_util::{SinkExt, StreamExt};
use std::{net::SocketAddr, path::Path, time::Duration};
use tokio::{
    net::{TcpListener, TcpStream},
    time::{sleep, timeout},
};
use tokio_tungstenite::{
    MaybeTlsStream, WebSocketStream, connect_async,
    tungstenite::{Error, Message, client::IntoClientRequest},
};

type Socket = WebSocketStream<MaybeTlsStream<TcpStream>>;

async fn start() -> SocketAddr {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let router = router_with_sources(
        Access::new(addr),
        JobStore::memory(),
        None,
        SettingsRoot::read_only(std::env::temp_dir(), "d".into()),
        Default::default(),
        HostSources {
            terminal: Some(Terminal::new(|| Terminal::command(Path::new("/bin/cat")))),
            ..Default::default()
        },
    );
    tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });
    addr
}

async fn open(addr: SocketAddr) -> Result<Socket, u16> {
    let mut req = format!("ws://{addr}{TERMINAL_STREAM}")
        .into_client_request()
        .unwrap();
    req.headers_mut()
        .insert("Origin", format!("http://{addr}").parse().unwrap());
    let mut socket = match connect_async(req).await {
        Ok((socket, _)) => socket,
        Err(Error::Http(resp)) => return Err(resp.status().as_u16()),
        Err(err) => panic!("{err}"),
    };
    let attach = r#"{"type":"attach","cols":80,"rows":24}"#;
    socket.send(Message::Text(attach.into())).await.unwrap();
    let ready = timeout(Duration::from_secs(5), socket.next()).await;
    assert!(ready.unwrap().unwrap().unwrap().is_text());
    Ok(socket)
}

#[tokio::test]
async fn phones_that_vanished_give_their_places_back() {
    let addr = start().await;
    let mut lost = vec![];
    while lost.len() < CLIENTS {
        lost.push(open(addr).await.unwrap());
    }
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
    .expect("idle sockets kept every place");
}
