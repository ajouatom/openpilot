//! `tools/jetlink/hud_navi.py` (comma half): bounded, ordered navigation media
//! fragments alongside Jetlink inference. Only this worker waits; the USB
//! owner takes one ready fragment at a time and never waits for one.
use super::{fragment_channel, scheduling::DisplayScheduler, Shared};
use openpilot_cereal::log_capnp::event;
use serde_json::json;
use std::{
    sync::{atomic::Ordering, mpsc, Arc},
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

pub const CAPABILITY: &str = "carrot_navi_v1";
pub const PUMP_CAPABILITY: &str = "carrot_navi_pump_v1";
/// `hud_navi.MESSAGE`: one fragment of a `carrotNaviMedia` event.
pub const MESSAGE: u16 = 0x4001;
/// `<QQII`: publisher epoch, event id, offset, event length.
pub const HEADER_SIZE: usize = 24;
pub const CHUNK: usize = 32 * 1024;
pub const MAX_EVENT: usize = 1024 * 1024;
/// Fallback deadline compatible with the receiver's one-fragment cadence.
const EVENT_SEND_TIMEOUT: Duration = Duration::from_millis(1800);
const STATUS: &str = "/dev/shm/carrot-jetlink-navi-status.json";
/// About what carrot's SOCK_SEQPACKET socket pair buffered (~208 KiB).
const QUEUE: usize = 6;

pub fn fragments(raw: &[u8], epoch: u64, sequence: u64) -> Vec<Vec<u8>> {
    if raw.is_empty() || raw.len() > MAX_EVENT {
        return Vec::new();
    }
    raw.chunks(CHUNK)
        .enumerate()
        .map(|(index, chunk)| {
            let mut packet = Vec::with_capacity(HEADER_SIZE + chunk.len());
            packet.extend(epoch.to_le_bytes());
            packet.extend(sequence.to_le_bytes());
            packet.extend(((index * CHUNK) as u32).to_le_bytes());
            packet.extend((raw.len() as u32).to_le_bytes());
            packet.extend(chunk);
            packet
        })
        .collect()
}

pub(super) struct Pump {
    receiver: mpsc::Receiver<Vec<u8>>,
    thread: Option<JoinHandle<()>>,
    shared: Arc<Shared>,
}
impl Pump {
    pub(super) fn spawn(shared: Arc<Shared>) -> std::io::Result<Self> {
        let (sender, receiver) = fragment_channel(QUEUE);
        let worker = Arc::clone(&shared);
        let thread = thread::Builder::new()
            .name("jetlink-navi".into())
            .spawn(move || run(&worker, &sender))?;
        Ok(Self {
            receiver,
            thread: Some(thread),
            shared,
        })
    }
    pub(super) fn next(&self) -> Option<Vec<u8>> {
        self.receiver.try_recv().ok()
    }
}
impl Drop for Pump {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::Release);
        // Unblock a sender waiting on a full queue.
        while self.receiver.try_recv().is_ok() {}
        if let Some(thread) = self.thread.take() {
            if let Err(error) = thread.join() {
                eprintln!("jetlink navigation worker panicked: {error:?}");
            }
        }
        let _ = std::fs::remove_file(STATUS);
    }
}

fn log_mono_time(raw: &[u8]) -> Option<u64> {
    let reader = capnp::serialize::read_message(
        std::io::Cursor::new(raw),
        capnp::message::ReaderOptions {
            traversal_limit_in_words: Some(raw.len() / 8 + 1),
            nesting_limit: 64,
        },
    )
    .ok()?;
    let event: event::Reader<'_> = reader.get_root().ok()?;
    Some(event.get_log_mono_time())
}

/// Retain an unsent fragment across backpressure, with one event deadline.
/// A stopped consumer still expires this bounded, display-only transaction.
fn send_event(shared: &Shared, sender: &mpsc::SyncSender<Vec<u8>>, packets: Vec<Vec<u8>>) -> bool {
    let deadline = Instant::now() + EVENT_SEND_TIMEOUT;
    for packet in packets {
        let mut packet = packet;
        loop {
            if shared.stopped() || Instant::now() >= deadline {
                return false;
            }
            match sender.try_send(packet) {
                Ok(()) => break,
                Err(mpsc::TrySendError::Full(back)) => {
                    packet = back;
                    thread::sleep(Duration::from_millis(5));
                }
                Err(mpsc::TrySendError::Disconnected(_)) => return false,
            }
        }
    }
    true
}

fn run(shared: &Shared, sender: &mpsc::SyncSender<Vec<u8>>) {
    let mut scheduler = DisplayScheduler::new();
    scheduler.update();
    let capacity = openpilot_messaging::services::lookup("carrotNaviMedia")
        .map_or(10 << 20, |service| service.queue_size);
    let mut source = loop {
        match openpilot_msgq::Subscriber::for_runtime("carrotNaviMedia", false, capacity) {
            Ok(source) => break source,
            Err(error) => {
                eprintln!("jetlink navigation media unavailable: {error}");
                super::pause(shared, Duration::from_secs(2));
                if shared.stopped() {
                    return;
                }
            }
        }
    };
    let epoch = crate::now_ns();
    let mut sequence = 0u64;
    let (mut received, mut sent, mut stale, mut abandoned) = (0u64, 0u64, 0u64, 0u64);
    let mut send_max_ms = 0f64;
    let mut next_status = 0f64;
    while !shared.stopped() {
        let now = super::monotonic();
        if now >= next_status {
            // Diagnostics must not stop navigation delivery.
            let _ = crate::status::write(
                std::path::Path::new(STATUS),
                &json!({"updated":now,"pid":std::process::id(),"received":received,"sent":sent,
                        "stale":stale,"abandoned":abandoned,"send_max_ms":send_max_ms}),
            );
            next_status = now + 1.;
        }
        scheduler.update();
        let raw = match source.receive(Duration::from_millis(100)) {
            Ok(Some(raw)) => raw,
            Ok(None) => continue,
            Err(error) => {
                eprintln!("jetlink navigation media receive: {error}");
                super::pause(shared, Duration::from_millis(500));
                continue;
            }
        };
        sequence += 1;
        received += 1;
        let fresh = log_mono_time(&raw).is_some_and(|mono| {
            crate::now_ns()
                .checked_sub(mono)
                .is_some_and(|age| age < 1_000_000_000)
        });
        if !fresh {
            stale += 1;
            continue;
        }
        let started = Instant::now();
        if send_event(shared, sender, fragments(&raw, epoch, sequence)) {
            sent += 1;
        } else {
            abandoned += 1;
        }
        send_max_ms = send_max_ms.max(started.elapsed().as_secs_f64() * 1000.);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fragments_carry_carrots_header_and_split_at_32_kib() {
        let raw = vec![7u8; CHUNK + 10];
        let parts = fragments(&raw, 5, 9);
        assert_eq!(parts.len(), 2);
        assert_eq!(&parts[1][..8], &5u64.to_le_bytes());
        assert_eq!(&parts[1][8..16], &9u64.to_le_bytes());
        assert_eq!(&parts[1][16..20], &(CHUNK as u32).to_le_bytes());
        assert_eq!(&parts[1][20..24], &((CHUNK + 10) as u32).to_le_bytes());
        assert_eq!(parts[1].len(), HEADER_SIZE + 10);
        assert!(fragments(&[], 1, 1).is_empty());
        assert!(fragments(&vec![0; MAX_EVENT + 1], 1, 1).is_empty());
    }
}
