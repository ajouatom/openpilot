//! A stand-in controller proves ownership and lifetime without a radio or a vehicle.
use super::{board::Board, *};
use carrot_protocol::bluetooth::B1Lamps;
use std::{fs, os::unix::fs::PermissionsExt, sync::Arc, time::Duration};
use tokio::{sync::watch, time::sleep};

const MONITOR: &str = r#"
import asyncio, json, os
class Monitor:
  def __init__(self):
    self.state, self.firmware_state, self.next_discovery = 'idle', 'waiting', 30.
  def log(self, text):
    with open('log', 'a') as out:
      out.write(text + '\n')
  async def run(self):
    print('library noise')
    self.log('start')
    try:
      while True:
        if self.next_discovery == 0.:
          self.next_discovery = 30.
          self.log('discover')
        if os.path.exists('crash'):
          os.unlink('crash')
          raise RuntimeError('lost adapter')
        if os.path.exists('report'):
          self.state, self.firmware_state = json.load(open('report'))
        await asyncio.sleep(.02)
    finally:
      self.log('release')
"#;
const UPDATE: &str = "import asyncio\nasync def run(monitor):\n  await asyncio.Event().wait()\n";

struct Checkout(PathBuf);

impl Drop for Checkout {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

impl Checkout {
    fn new() -> Self {
        let root = std::env::temp_dir().join(format!("cw-board-{}", getrandom::u64().unwrap()));
        for (dir, name, text) in [
            (
                "openpilot/selfdrive/carrot/bluetooth",
                "b1_monitor.py",
                MONITOR,
            ),
            ("tools/carrot_b1", "auto_update.py", UPDATE),
        ] {
            fs::create_dir_all(root.join(dir)).unwrap();
            fs::write(root.join(dir).join(name), text).unwrap();
        }
        let bin = root.join("rust/bin");
        fs::create_dir_all(&bin).unwrap();
        let program = bin.join("openpilot-carrot-server");
        fs::write(&program, include_str!("board_stand_in.py")).unwrap();
        fs::set_permissions(&program, fs::Permissions::from_mode(0o755)).unwrap();
        Self(root)
    }

    fn board(&self) -> Arc<Board> {
        Arc::new(Board::new(self.0.clone(), &self.0.join("runtime")))
    }

    fn report(&self, state: &str, firmware: &str) {
        let temp = self.0.join("temp");
        fs::write(&temp, serde_json::json!([state, firmware]).to_string()).unwrap();
        fs::rename(temp, self.0.join("report")).unwrap();
    }

    fn count(&self, event: &str) -> usize {
        let log = fs::read_to_string(self.0.join("log")).unwrap_or_default();
        log.lines().filter(|line| *line == event).count()
    }
}

fn describe(board: &Board, address: Option<&str>, state: &str) -> (String, String) {
    let mut status = B1Status {
        address: address.map(Into::into),
        selected: None,
        state: state.into(),
        firmware: "uploaded".into(),
        lamps: None,
    };
    board.describe(&mut status);
    (status.state, status.firmware)
}

async fn until(ready: impl Fn() -> bool) {
    for _ in 0..3000 {
        if ready() {
            return;
        }
        sleep(Duration::from_millis(10)).await;
    }
    panic!("the controller did not reach the expected state");
}

#[tokio::test]
async fn one_controller_reports_restarts_and_releases_the_board() {
    let checkout = Checkout::new();
    let (shutdown, stop) = watch::channel(false);
    let board = checkout.board();
    let owner = tokio::spawn({
        let (board, stop) = (board.clone(), stop.clone());
        async move { board.run(stop).await }
    });
    // Before the first report the page must not claim that a search is running.
    assert_eq!(describe(&board, None, "idle").0, "stopped");
    until(|| describe(&board, None, "idle").0 == "idle").await;

    let second = checkout.board();
    let (other_shutdown, other_stop) = watch::channel(false);
    let other = tokio::spawn({
        let second = second.clone();
        async move { second.run(other_stop).await }
    });
    sleep(Duration::from_millis(600)).await;
    assert_eq!(checkout.count("start"), 1, "a second host must stay out");
    assert_eq!(describe(&second, None, "idle").0, "stopped");
    assert_eq!(describe(&second, None, "disabled").0, "disabled");
    other_shutdown.send(true).unwrap();
    other.await.unwrap();

    checkout.report("scanning for Carrot-B1", "waiting");
    until(|| describe(&board, None, "pending").0 == "searching").await;
    // The shared files prove the newer state. Do not replace it with the controller's text.
    assert_eq!(
        describe(&board, Some("board"), "ready"),
        ("ready".into(), "uploaded".into())
    );
    for (firmware, expected) in [
        ("updating", "updating"),
        ("version conflict", "conflict"),
        ("TimeoutError", "failed"),
    ] {
        checkout.report("ready · L=1 R=0", firmware);
        until(|| describe(&board, Some("board"), "ready").1 == expected).await;
        assert_eq!(describe(&board, None, "idle").1, "uploaded");
    }
    board.search();
    until(|| checkout.count("discover") == 1).await;

    fs::write(checkout.0.join("crash"), "").unwrap();
    until(|| describe(&board, None, "idle").0 == "stopped").await;
    assert_eq!(checkout.count("release"), 1);
    until(|| checkout.count("start") == 2).await;

    shutdown.send(true).unwrap();
    tokio::time::timeout(Duration::from_secs(20), owner)
        .await
        .unwrap()
        .unwrap();
    assert_eq!(checkout.count("release"), 2);
    assert_eq!(describe(&board, None, "idle").0, "stopped");
}

#[tokio::test]
async fn a_controller_that_ignores_shutdown_is_killed() {
    let checkout = Checkout::new();
    let path = "openpilot/selfdrive/carrot/bluetooth/b1_monitor.py";
    let stuck = MONITOR.replace(
        "    self.log('start')",
        "    self.log('start')\n    import time\n    time.sleep(60)",
    );
    fs::write(checkout.0.join(path), stuck).unwrap();
    let (shutdown, stop) = watch::channel(false);
    let board = checkout.board();
    let owner = tokio::spawn(async move { board.run(stop).await });
    until(|| checkout.count("start") == 1).await;
    shutdown.send(true).unwrap();
    tokio::time::timeout(Duration::from_secs(20), owner)
        .await
        .unwrap()
        .unwrap();
    let lock = fs::File::open(checkout.0.join("runtime/b1-monitor.lock")).unwrap();
    lock.try_lock().unwrap();
}

#[test]
fn lamps_are_only_shown_from_a_fresh_board_report() {
    let checkout = Checkout::new();
    let files = Storage::new(
        checkout.0.join("bluetooth.json"),
        checkout.0.join("runtime"),
    );
    let write = |name: &str, value: serde_json::Value| {
        fs::write(checkout.0.join(name), value.to_string()).unwrap();
    };
    write(
        "b1-monitor.json",
        serde_json::json!({"address":"02:11:22:33:44:66", "key":"ab".repeat(32)}),
    );
    let now = storage::now();
    for (state, time, expected) in [
        (
            "waiting",
            now,
            Some(B1Lamps {
                left: false,
                right: true,
            }),
        ),
        ("auth", now, None),
        ("updating", now, None),
        ("waiting", now - 3., None),
    ] {
        write(
            "carrot-b1-link.json",
            serde_json::json!({"time":time, "state":state, "lamps":2}),
        );
        assert_eq!(files.b1_status().unwrap().lamps, expected, "{state} {time}");
    }
}
