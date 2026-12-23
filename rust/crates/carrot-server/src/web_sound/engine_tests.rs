//! `/ws/engine_sound` with real carState queues, sockets and params.
use super::{
    force_tests::{child, cleanup, error, isolated, setup},
    Shutdown,
};
use crate::{web_sound_http::Sessions, Error};
use futures_util::{FutureExt, SinkExt, StreamExt};
use hyper_util::rt::TokioIo;
use openpilot_cereal::log_capnp::event;
use openpilot_messaging::runtime::PubMaster;
use std::{convert::Infallible, path::Path, sync::Arc, time::Duration};
use tokio::{
    net::{TcpSocket, TcpStream},
    sync::watch,
    task::{JoinSet, LocalSet},
    time::{sleep, timeout, Instant},
};
use tokio_tungstenite::{tungstenite::Message, WebSocketStream};

type Phone = WebSocketStream<TcpStream>;

/// A hard pull in the engine mode, as card sends it: every 10 ms.
async fn drive() -> Result<(), Error> {
    let mut publisher = PubMaster::for_runtime(&["carState"]).map_err(error)?;
    loop {
        let mut message = capnp::message::Builder::new_default();
        let mut root = message.init_root::<event::Builder<'_>>();
        root.set_valid(true);
        let mut car = root.init_car_state();
        car.set_v_ego(20.);
        car.set_gas(0.9);
        car.set_virtual_gear(3);
        car.set_virtual_rpm(5200.);
        let bytes = capnp::serialize::write_message_to_words(&message);
        publisher.send("carState", &bytes).map_err(error)?;
        sleep(Duration::from_millis(10)).await;
    }
}

/// The pieces of sound that come until `end`.
async fn pieces(phone: &mut Phone, end: Instant) -> Result<usize, Error> {
    let mut count = 0;
    while let Ok(message) = tokio::time::timeout_at(end, phone.next()).await {
        match message.ok_or_else(|| error("closed"))?.map_err(error)? {
            Message::Binary(piece) => {
                assert_eq!(piece.len(), 960);
                count += 1;
            }
            other => return Err(error(format!("{other:?}"))),
        }
    }
    Ok(count)
}

#[tokio::test(flavor = "current_thread")]
async fn a_phone_that_takes_nothing_holds_nobody_up_and_misses_the_past() -> Result<(), Error> {
    let Some(prefix) = child() else {
        let test =
            "web_sound::engine_tests::a_phone_that_takes_nothing_holds_nobody_up_and_misses_the_past";
        return tokio::task::spawn_blocking(move || isolated(test))
            .await
            .map_err(error)?;
    };
    LocalSet::new()
        .run_until(async {
            let ipc = Path::new("/dev/shm").join(format!("msgq_{prefix}"));
            let (owned, app) = setup(ipc.clone())?;
            {
                let params = app.params.lock().map_err(error)?;
                let params = params.native_params().ok_or_else(|| error("params"))?;
                params.put("VirtualShiftOutput", b"2")?;
                params.put("VirtualShiftSound", b"1")?;
            }
            // A slow link: little fits between the server and a phone that does not listen.
            let listener = TcpSocket::new_v4()?;
            listener.set_send_buffer_size(8192)?;
            listener.bind(([127, 0, 0, 1], 0).into())?;
            let listener = listener.listen(8)?;
            let address = listener.local_addr()?;
            let (shutdown, receiver) = watch::channel(Shutdown::Running);
            let (sessions, mut launches) = Sessions::channel(receiver);
            let mut tasks = JoinSet::new();
            tasks.spawn_local(drive());
            tasks.spawn_local(async move {
                loop {
                    let (socket, _) = listener.accept().await?;
                    let (app, sessions) = (Arc::clone(&app), sessions.clone());
                    let service = hyper::service::service_fn(move |request| {
                        let response = crate::web_sound_http::handle(request, &app, &sessions);
                        async move { Ok::<_, Infallible>(response) }
                    });
                    let connection = hyper::server::conn::http1::Builder::new()
                        .serve_connection(TokioIo::new(socket), service)
                        .with_upgrades();
                    tokio::task::spawn_local(connection);
                }
            });
            let mut running = JoinSet::new();
            let mut phones = Vec::new();
            for _ in 0..3 {
                let socket = TcpSocket::new_v4()?;
                socket.set_recv_buffer_size(4096)?;
                let socket = socket.connect(address).await?;
                let url = format!("ws://{address}/ws/engine_sound");
                let (mut phone, _) = tokio_tungstenite::client_async(url, socket)
                    .await
                    .map_err(error)?;
                phone.send(Message::text("230")).await.map_err(error)?;
                running.spawn_local(crate::web_sound_http::run(
                    launches.recv().await.ok_or_else(|| error("no launch"))?,
                ));
                phones.push(phone);
            }
            let (gone, mut deaf, mut playing) = (
                phones.remove(0),
                phones.remove(0),
                phones.remove(0),
            );
            drop(gone);
            let start = Instant::now();
            let heard = pieces(&mut playing, start + Duration::from_secs(2)).await?;
            assert!((180..=212).contains(&heard), "{heard} pieces in 2 s");
            let ended = timeout(Duration::from_secs(1), running.join_next()).await;
            assert!(matches!(ended, Ok(Some(Ok(_)))), "the gone phone's session goes on");
            assert_eq!(running.len(), 2);
            // What waited on the way comes at once, the sound of now after it; the time between is left out.
            let late = std::iter::from_fn(|| deaf.next().now_or_never()).count();
            let since = start.elapsed();
            let more = pieces(&mut deaf, Instant::now() + Duration::from_millis(500)).await?;
            println!("heard {heard} in 2 s; {late} + {more} of the {since:?} and 0.5 s the deaf phone was there");
            assert!(late + more < 120 && more >= 45, "{late} late, then {more}");
            shutdown.send(Shutdown::Force).map_err(error)?;
            while running.join_next().await.is_some() {}
            tasks.shutdown().await;
            cleanup(ipc, owned)?;
            Ok(())
        })
        .await
}
