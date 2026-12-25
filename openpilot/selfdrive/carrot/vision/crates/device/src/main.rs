//! 카메라 장면을 압축하고, 그 장면에 그릴 값과 묶어 웹 서버로 보낸다. 보는 사람이 있을 때만 서버가 띄운다.
//!
//! ```text
//! 카메라 ─ Eyes ─→ Press(압축 칩) ─→ Engine ─→ Outbox ─(소켓)→ 서버
//! 메시지·설정 ─ Feed ───────────────┘ ↑
//!                          Orders ←──┴──────────(소켓)─ 서버
//! ```
//!
//! 카메라 · 메시지 · 압축 칩은 이 프로그램의 첫 스레드만 만진다. 소켓은 다른 두 스레드가 맡아, 받는 쪽이 늦어도
//! 첫 스레드는 기다리지 않는다.

mod brightness;
mod engine;
mod eyes;
mod feed;
mod numbers;
mod options;
mod orders;
mod outbox;
mod press;
mod system;

use std::error::Error;
use std::os::unix::net::UnixStream;
use std::process::ExitCode;
use std::sync::Arc;

use engine::Engine;
use options::Options;
use orders::Orders;
use outbox::Outbox;
use press::Press;

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("vision: {error}");
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<(), Box<dyn Error>> {
    let options = Options::read(std::env::args_os().skip(1))?;
    // 막은 신호는 뒤에 만드는 스레드에도 이어진다. 끝내라는 신호는 Orders 가 꺼내 읽는다.
    ingest::block_stop_signals();
    system::step_back();
    let socket = UnixStream::connect(&options.socket)
        .map_err(|error| format!("cannot connect to the web server: {error}"))?;
    let orders = Arc::new(Orders::default());
    let listener = orders::listen(&socket, Arc::clone(&orders))?;
    let (outbox, writer) = Outbox::open(&socket, Arc::clone(&orders))?;
    let device = options.device.unwrap_or_else(system::device);
    let result = Engine::open(options.camera, device, Press::new(recorder::open_live), outbox)
        .map(|mut engine| engine.run(&orders));
    // 두 스레드는 소켓이 닫히면 끝난다. 이미 닫혔으면 더 할 일이 없다.
    let _ = socket.shutdown(std::net::Shutdown::Both);
    for thread in [listener, writer] {
        let _ = thread.join();
    }
    result
}
