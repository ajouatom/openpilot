//! Short-lived source-compatible disengagement notice after active link loss.
use crate::Error;
use openpilot_logging::{log_site, producer::Factory, record::Record as LogRecord, Fields, Value};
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

/// FunctionFS syscall boundaries, on the comma's CLOCK_MONOTONIC only. The
/// reader may already be waiting when the owner submits the first write.
#[derive(Clone, Copy, Default, Serialize)]
pub(crate) struct UsbTrace {
    pub write_first_submit_ns: u64,
    pub write_first_done_ns: u64,
    pub write_last_submit_ns: u64,
    pub write_last_done_ns: u64,
    pub write_attempts: u32,
    pub write_retries: u32,
    pub write_short: u32,
    pub write_cpu_ns: u64,
    pub write_runqueue_wait_ns: Option<u64>,
    pub read_first_submit_ns: Option<u64>,
    pub read_first_ns: Option<u64>,
    pub read_done_ns: Option<u64>,
    pub read_chunks: u32,
    pub read_retries: u32,
    /// Retries of an unfinished endpoint read on disconnect or timeout.
    /// These cannot yet be attributed to a message kind or sequence.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub read_pending_retries: Option<u32>,
    pub read_cpu_ns: Option<u64>,
    pub read_runqueue_wait_ns: Option<u64>,
    pub owner_receive_ns: Option<u64>,
    pub owner_response_ns: Option<u64>,
}

/// Fixed-size, monotonic timing samples shared by the owner and model workers.
/// Only stage names and numeric counters enter the local log.
#[doc(hidden)]
#[derive(Clone, Copy, Serialize)]
pub struct FrameTrace {
    frame_id: u32,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(crate) wire_seq: Option<u32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(crate) usb: Option<UsbTrace>,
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
            wire_seq: None,
            usb: None,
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

    pub(crate) fn context(&self) -> Fields {
        let mut context = Fields::new();
        context.insert("frame_id".into(), Value::Integer(self.frame_id.into()));
        if let Some(seq) = self.wire_seq {
            context.insert("wire_seq".into(), Value::Integer(seq.into()));
        }
        if let Some(usb) = &self.usb {
            // Share a numeric schema with the local diagnostic record.
            if let Some(value) = serde_json::to_value(usb)
                .ok()
                .and_then(|v| Value::from_json(v).ok())
            {
                context.insert("usb".into(), value);
            }
            context.insert("started_ns".into(), Value::Integer(self.started_ns.into()));
            context.insert(
                "aux_messages".into(),
                Value::Integer(self.aux_messages.into()),
            );
            context.insert(
                "aux_dispatch_us".into(),
                Value::Integer(self.aux_dispatch_us.into()),
            );
        }
        context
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

impl Record {
    // A disconnect can end an interval before runtimeTiming publishes its
    // peak. Mirror slow/failed USB frames from the bounded diagnostic worker.
    fn usb_event(&self) -> Option<LogRecord> {
        if self.frame.wire_seq.is_none() || self.outcome == "aux_deferred" {
            return None;
        }
        let Value::Object(mut fields) = Value::from_json(serde_json::to_value(self).ok()?).ok()?
        else {
            return None;
        };
        // The logging API interprets any top-level "error" as an error log.
        fields.shift_remove("error");
        if let Some(kind) = self.error {
            fields.insert("error_kind".into(), Value::Text(kind.into()));
        }
        LogRecord::event("jetlinkUsbFrame", Vec::new(), fields).ok()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn runtime_peak_preserves_the_same_usb_frame_as_the_local_record() {
        use openpilot_logging::{diagnostics::Diagnostics as Timing, Number};

        let mut diagnostics =
            Timing::new("jetlinkd", 1.0, 0.0, None, None, 7).with_peak_metric("usb_exchange_ms");
        let mut slow = FrameTrace::new(123);
        slow.wire_seq = Some(789);
        slow.usb = Some(UsbTrace {
            write_first_submit_ns: 9_007_199_254_740_993,
            read_done_ns: Some(9_007_199_310_740_993),
            ..UsbTrace::default()
        });
        let metrics = |ms| [("usb_exchange_ms".to_owned(), Number::Float(ms))];
        assert!(diagnostics
            .record_with(metrics(56.), slow.context(), || 0.4, || None)
            .unwrap()
            .is_none());
        let event = diagnostics
            .record_with(
                metrics(30.),
                FrameTrace::new(124).context(),
                || 1.1,
                || None,
            )
            .unwrap()
            .unwrap();
        let json: serde_json::Value = serde_json::from_str(&event.to_json().unwrap()).unwrap();
        let peak = &json["peak_sample"]["context"];
        assert_eq!(json["frame_id"], 124);
        assert_eq!(peak["frame_id"], 123);
        assert_eq!(peak["wire_seq"], 789);
        assert_eq!(peak["usb"], serde_json::to_value(slow).unwrap()["usb"]);
        assert!(peak["usb"]["read_runqueue_wait_ns"].is_null());
    }

    #[test]
    fn a_full_local_diagnostic_queue_leaves_inference_free_and_omits_peer_text() {
        let (tx, rx) = mpsc::sync_channel(1);
        let diagnostics = Diagnostics(Some(tx));
        let mut trace = FrameTrace::new(12861);
        trace.wire_seq = Some(77);
        trace.usb = Some(UsbTrace::default());
        trace.stage("usb_receive");
        trace.aux_received(1234);
        diagnostics.record(
            trace,
            "primary_failed",
            Some(&Error::Peer("untrusted detail".into())),
        );
        diagnostics.record(trace, "primary_failed", Some(&Error::Deadline));
        let local = rx.try_recv().unwrap();
        let Value::Object(message) = local.usb_event().unwrap().message else {
            panic!("missing USB event");
        };
        assert_eq!(message["event"], Value::Text("jetlinkUsbFrame".into()));
        assert_eq!(message["wire_seq"], Value::Integer(77));
        assert_eq!(message["error_kind"], Value::Text("peer".into()));
        assert!(!message.to_json().unwrap().contains("untrusted detail"));
        let event = serde_json::to_value(local).unwrap();
        assert_eq!(event["frame_id"], 12861);
        assert_eq!(event["stages"][0][0], "usb_receive");
        assert_eq!(event["aux_bytes"], 1234);
        assert!(event["aux_first_receive_us"].as_u64().is_some());
        assert_eq!(event["error"], "peer");
        assert!(!event.to_string().contains("untrusted detail"));
        assert!(matches!(rx.try_recv(), Err(mpsc::TryRecvError::Empty)));
        drop(rx);
        diagnostics.record(trace, "primary_slow", None);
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
        let (tx, rx) = mpsc::sync_channel::<Record>(32);
        let path = socket.with_file_name(name);
        let previous = path.with_extension("previous.jsonl");
        let worker = thread::Builder::new()
            .name("jetlink-diagnostics".into())
            .spawn(move || {
                let mut logger = Factory::for_runtime().ok().map(|factory| factory.logger());
                for event in rx {
                    if let (Some(logger), Some(record)) = (&mut logger, event.usb_event()) {
                        let _ = logger.emit(log_site!(), record);
                    }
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
