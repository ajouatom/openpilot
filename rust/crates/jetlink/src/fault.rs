//! Short-lived source-compatible disengagement notice after active link loss.
use crate::Error;
use serde::Serialize;
use std::{
    fs::{self, OpenOptions},
    io::Write,
    os::unix::fs::OpenOptionsExt,
    path::Path,
    sync::mpsc::{self, SyncSender},
    thread,
};
pub fn write(path: &Path, monotonic_seconds: f64) -> Result<(), Error> {
    if !monotonic_seconds.is_finite() || monotonic_seconds < 0. {
        return Err(Error::Contract("fault timestamp"));
    }
    let parent = path.parent().ok_or(Error::Contract("fault path"))?;
    let mut staging = tempfile::NamedTempFile::new_in(parent)?;
    write!(staging, "{monotonic_seconds:.17}")?;
    staging.flush()?;
    staging.persist(path).map_err(|error| error.error)?;
    Ok(())
}

const MAX_LOG_BYTES: u64 = 512 * 1024;

/// Fixed-size, monotonic timing samples shared by the owner and model workers.
/// Only stage names and numeric counters enter the local log.
#[doc(hidden)]
#[derive(Clone, Copy, Serialize)]
pub struct FrameTrace {
    frame_id: u32,
    started_ns: u64,
    failed_ns: Option<u64>,
    stages: [Option<(&'static str, u64)>; 14],
    #[serde(skip)]
    count: usize,
    pub(crate) aux_in_flight: Option<u64>,
    pub(crate) aux_last_tx_us: Option<u64>,
    pub(crate) aux_messages: u32,
    pub(crate) aux_bytes: usize,
    aux_first_receive_us: Option<u64>,
    aux_last_receive_us: Option<u64>,
    pub(crate) aux_dispatch_us: u64,
    pub(crate) aux_ack_timeout: bool,
    pub(crate) aux_deferred: bool,
    pub(crate) aux_tx: Option<(u16, usize)>,
    pub(crate) peer_us: Option<[u32; 3]>,
    /// Type (if its header arrived), bytes buffered, and payload bytes announced.
    pub(crate) partial_receive: Option<(Option<u16>, usize, Option<u32>)>,
}

impl FrameTrace {
    pub(crate) fn new(frame_id: u32) -> Self {
        Self {
            frame_id,
            started_ns: crate::now_ns(),
            failed_ns: None,
            stages: [None; 14],
            count: 0,
            aux_in_flight: None,
            aux_last_tx_us: None,
            aux_messages: 0,
            aux_bytes: 0,
            aux_first_receive_us: None,
            aux_last_receive_us: None,
            aux_dispatch_us: 0,
            aux_ack_timeout: false,
            aux_deferred: false,
            aux_tx: None,
            peer_us: None,
            partial_receive: None,
        }
    }

    pub(crate) fn stage(&mut self, name: &'static str) {
        if let Some(slot) = self.stages.get_mut(self.count) {
            *slot = Some((name, (crate::now_ns() - self.started_ns) / 1_000));
            self.count += 1;
        }
    }

    pub(crate) fn aux_received(&mut self, bytes: usize) {
        let us = (crate::now_ns() - self.started_ns) / 1_000;
        self.aux_first_receive_us.get_or_insert(us);
        self.aux_last_receive_us = Some(us);
        self.aux_messages += 1;
        self.aux_bytes += bytes;
    }

    pub(crate) fn mark_failed(&mut self) {
        self.failed_ns.get_or_insert_with(crate::now_ns);
    }
}

#[derive(Serialize)]
struct Record {
    at_ns: u64,
    outcome: &'static str,
    error: Option<&'static str>,
    #[serde(flatten)]
    frame: FrameTrace,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_full_local_diagnostic_queue_leaves_inference_free_and_omits_peer_text() {
        let (tx, rx) = mpsc::sync_channel(1);
        let diagnostics = Diagnostics(Some(tx));
        let mut trace = FrameTrace::new(12861);
        trace.stage("usb_receive");
        trace.aux_received(1234);
        diagnostics.record(
            trace,
            "primary_failed",
            Some(&Error::Peer("untrusted detail".into())),
        );
        diagnostics.record(trace, "primary_failed", Some(&Error::Deadline));
        let event = serde_json::to_value(rx.try_recv().unwrap()).unwrap();
        assert_eq!(event["frame_id"], 12861);
        assert_eq!(event["stages"][0][0], "usb_receive");
        assert_eq!(event["aux_bytes"], 1234);
        assert!(event["aux_first_receive_us"].as_u64().is_some());
        assert_eq!(event["error"], "peer");
        assert!(!event.to_string().contains("untrusted detail"));
        assert!(matches!(rx.try_recv(), Err(mpsc::TryRecvError::Empty)));
    }
}

fn error_kind(error: &Error) -> &'static str {
    match error {
        Error::Deadline => "deadline",
        Error::Closed => "closed",
        Error::Io(error)
            if matches!(
                error.kind(),
                std::io::ErrorKind::TimedOut | std::io::ErrorKind::WouldBlock
            ) =>
        {
            "io_timeout"
        }
        Error::Io(_) => "io",
        Error::Contract(_) => "contract",
        Error::Peer(_) => "peer",
        Error::Json(_) => "json",
        Error::Parse(_) => "parse",
        Error::Native(_) => "native",
    }
}

#[derive(Clone)]
pub(crate) struct Diagnostics(Option<SyncSender<Record>>);

impl Diagnostics {
    pub(crate) fn start(socket: &Path, name: &str) -> Self {
        let (tx, rx) = mpsc::sync_channel(32);
        let path = socket.with_file_name(name);
        let previous = path.with_extension("previous.jsonl");
        let worker = thread::Builder::new()
            .name("jetlink-diagnostics".into())
            .spawn(move || {
                for event in rx {
                    if fs::metadata(&path).is_ok_and(|metadata| metadata.len() >= MAX_LOG_BYTES)
                        && fs::rename(&path, &previous).is_err()
                    {
                        continue;
                    }
                    if let (Ok(mut file), Ok(mut bytes)) = (
                        OpenOptions::new()
                            .append(true)
                            .create(true)
                            .mode(0o600)
                            .open(&path),
                        serde_json::to_vec(&event),
                    ) {
                        bytes.push(b'\n');
                        let _ = file.write_all(&bytes);
                    }
                }
            });
        Self(worker.ok().map(|_| tx))
    }

    pub(crate) fn record(
        &self,
        mut trace: FrameTrace,
        outcome: &'static str,
        error: Option<&Error>,
    ) {
        if let Some(tx) = &self.0 {
            if error.is_some() {
                trace.mark_failed();
            }
            let _ = tx.try_send(Record {
                at_ns: crate::now_ns(),
                outcome,
                error: error.map(error_kind),
                frame: trace,
            });
        }
    }
}
