//! `OnnxComputeMode` 3: the Jetlink App's device runs the model. The same
//! prepared input tensor goes to jetlinkd's local socket (`openpilot_jetlink::aux`)
//! and the model's outputs come back to be decoded here exactly as the CPU's
//! are. Only the legacy tablet path automatically falls back. Visual BSD
//! requires a live Jetson epoch and an explicit fallback decision.
use openpilot_opencv_runtime::{Tensor, TensorView};
use serde_json::{json, Value};
use std::{
    io::{Read, Write},
    os::unix::net::UnixStream,
    path::Path,
    time::{Duration, Instant},
};

/// jetlinkd's socket (`openpilot_jetlink::aux::SOCKET`).
pub const SOCKET: &str = "/dev/shm/carrot-jetlink-aux.sock";
/// After a failed connect: jetlinkd is not running (Jetlink off).
const RETRY: Duration = Duration::from_secs(5);
/// Longest wait for one frame: the input and outputs ride in the gaps after
/// driving replies (~50 ms apart), plus the App's run.
pub const TIMEOUT: Duration = Duration::from_millis(350);
const MAX_REPLY: usize = 16 << 20;

#[derive(Default)]
pub struct Remote {
    stream: Option<UnixStream>,
    retry_at: Option<Instant>,
    /// The App's last answer, for the status page.
    pub last: Value,
    pub frames: u64,
    pub fallbacks: u64,
    pub last_error: String,
}

fn encode(head: &Value, blob: &[u8]) -> Vec<u8> {
    let json = serde_json::to_vec(head).unwrap_or_else(|_| b"{}".to_vec());
    let mut bytes = Vec::with_capacity(8 + json.len() + blob.len());
    bytes.extend(((4 + json.len() + blob.len()) as u32).to_le_bytes());
    bytes.extend((json.len() as u32).to_le_bytes());
    bytes.extend(json);
    bytes.extend_from_slice(blob);
    bytes
}

/// The reply's tensors, in the order the App lists them.
fn tensors(head: &Value, mut blob: &[u8]) -> Result<Vec<Tensor>, String> {
    let outputs = head["outputs"].as_array().ok_or("reply without outputs")?;
    let mut tensors = Vec::with_capacity(outputs.len());
    for output in outputs {
        let shape: Vec<i32> = output["shape"]
            .as_array()
            .ok_or("output without a shape")?
            .iter()
            .map(|dim| {
                dim.as_i64()
                    .and_then(|d| i32::try_from(d).ok())
                    .ok_or("bad dimension")
            })
            .collect::<Result<_, _>>()?;
        let count = shape
            .iter()
            .try_fold(1usize, |n, &d| {
                usize::try_from(d).ok().and_then(|d| n.checked_mul(d))
            })
            .ok_or("bad shape")?;
        let bytes = count.checked_mul(4).ok_or("bad shape")?;
        if blob.len() < bytes {
            return Err(format!(
                "reply has {} bytes for an output of {bytes}",
                blob.len()
            ));
        }
        let values = blob[..bytes]
            .chunks_exact(4)
            .map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]]))
            .collect();
        blob = &blob[bytes..];
        tensors.push(Tensor::from_parts(shape, values).map_err(|e| e.to_string())?);
    }
    if !blob.is_empty() {
        return Err(format!("{} bytes past the outputs", blob.len()));
    }
    Ok(tensors)
}

/// Bundled v_asm_model.onnx has one named, three-class output. Unlike
/// OpenCV's default-output shorthand, the Jetson server requires its name.
const BSD_OUTPUT: &str = "output0";

#[derive(Debug)]
pub enum BsdReply {
    Detection(f64),
    CpuOnBusy,
}

fn bsd_reply(head: &Value, blob: &[u8], cpu_on_busy: bool) -> Result<BsdReply, String> {
    if head["ok"] != true {
        return if head["ok"] == false
            && head["error"] == "slot_busy"
            && cpu_on_busy
            && blob.is_empty()
        {
            Ok(BsdReply::CpuOnBusy)
        } else {
            Err(head["error"]
                .as_str()
                .unwrap_or("invalid BSD response")
                .chars()
                .take(64)
                .collect())
        };
    }
    let outputs = head["outputs"].as_array().ok_or("missing BSD output")?;
    if outputs.len() != 1
        || outputs[0]["name"] != BSD_OUTPUT
        || outputs[0]["shape"] != json!([1, 3])
        || blob.len() != 12
    {
        return Err("unexpected BSD output".into());
    }
    let values = tensors(head, blob)?;
    let output = values[0].view();
    if !output
        .values()
        .iter()
        .all(|x| x.is_finite() && (0.0..=1.0).contains(x))
    {
        return Err("invalid BSD confidence".into());
    }
    crate::vasm::confidence(output.shape(), output.values())
        .map(BsdReply::Detection)
        .map_err(|e| e.to_string())
}

fn split_reply(reply: &[u8]) -> Result<(Value, &[u8]), String> {
    let len = reply
        .get(..4)
        .and_then(|n| n.try_into().ok())
        .map(u32::from_le_bytes)
        .ok_or("short reply")? as usize;
    let raw = reply.get(4..).ok_or("short reply")?;
    let head = raw
        .get(..len)
        .and_then(|json| serde_json::from_slice(json).ok())
        .ok_or("bad reply")?;
    Ok((head, &raw[len..]))
}

impl Remote {
    fn connect(&mut self) -> Result<&mut UnixStream, String> {
        if self.stream.is_none() {
            if self.retry_at.is_some_and(|at| Instant::now() < at) {
                return Err("jetlinkd is not running".into());
            }
            match UnixStream::connect(SOCKET) {
                Ok(stream) => {
                    self.retry_at = None;
                    self.stream = Some(stream);
                }
                Err(error) => {
                    self.retry_at = Some(Instant::now() + RETRY);
                    return Err(format!("jetlinkd is not running: {error}"));
                }
            }
        }
        self.stream.as_mut().ok_or_else(|| "no socket".into())
    }

    fn exchange(
        &mut self,
        request: &[u8],
        timeout: Duration,
        slack: Duration,
    ) -> Result<Vec<u8>, String> {
        let stream = self.connect()?;
        let io = (|| -> std::io::Result<Vec<u8>> {
            stream.set_write_timeout(Some(timeout))?;
            // jetlinkd answers within `timeout`; the margin covers its own work.
            stream.set_read_timeout(Some(timeout + slack))?;
            stream.write_all(request)?;
            let mut size = [0; 4];
            stream.read_exact(&mut size)?;
            let size = u32::from_le_bytes(size) as usize;
            if !(4..=MAX_REPLY).contains(&size) {
                return Err(std::io::Error::other("reply size"));
            }
            let mut reply = vec![0; size];
            stream.read_exact(&mut reply)?;
            Ok(reply)
        })();
        io.map_err(|error| {
            // A half-read reply leaves the stream out of step: start again.
            self.stream = None;
            format!("jetlinkd socket: {error}")
        })
    }

    /// Whether jetlinkd has negotiated a live auxiliary inference peer.
    pub fn available(&mut self) -> bool {
        const PROBE: Duration = Duration::from_millis(20);
        let Ok(reply) = self.exchange(
            &encode(&json!({"op":"available"}), &[]),
            PROBE,
            Duration::ZERO,
        ) else {
            return false;
        };
        reply
            .get(4..)
            .and_then(|json| serde_json::from_slice::<Value>(json).ok())
            .is_some_and(|head| head["live"] == true)
    }

    /// The local owner only supplies this for a Jetson with compact auxiliary
    /// inference. An Android app or an older daemon is not a BSD target.
    pub fn jetson_epoch(&mut self) -> Option<u64> {
        self.probe(json!({"op":"available"}))
    }

    /// Only the independent modelV2 watcher renews this permission. The
    /// inference thread can check the lease but cannot extend it.
    pub fn watch_primary(&mut self, active: Option<(&str, u64)>) -> Option<u64> {
        let (generation, sample) = active.unwrap_or_default();
        self.probe(json!({"op":"bsd_primary","generation":generation,"sample_ns":sample}))
    }

    fn probe(&mut self, request: Value) -> Option<u64> {
        let reply = self
            .exchange(
                &encode(&request, &[]),
                Duration::from_millis(20),
                Duration::ZERO,
            )
            .ok()?;
        let (head, blob) = split_reply(&reply).ok()?;
        head["jetson_epoch"]
            .as_u64()
            .filter(|epoch| *epoch != 0 && head["live"] == true && blob.is_empty())
    }

    pub fn run_bsd(
        &mut self,
        model: &Path,
        input: TensorView<'_>,
        epoch: u64,
        cpu_on_busy: bool,
        expires_ns: u64,
    ) -> Result<BsdReply, String> {
        let started = Instant::now();
        let result: Result<BsdReply, String> = (|| {
            if input.shape() != [1, 3, 352, 352] || epoch == 0 {
                return Err("invalid BSD request".into());
            }
            let reply = self.infer(
                json!({
                    "model":model.to_string_lossy(),"outputs":[BSD_OUTPUT],"shape":input.shape(),
                    "timeout_ms":TIMEOUT.as_millis() as u64,"jetson_epoch":epoch,
                    "cpu_on_busy":cpu_on_busy,"expires_ns":expires_ns
                }),
                input,
                TIMEOUT,
                Duration::from_millis(30),
            )?;
            if started.elapsed() > TIMEOUT {
                return Err("expired BSD response".into());
            }
            let (head, blob) = split_reply(&reply)?;
            let outcome = bsd_reply(&head, blob, cpu_on_busy)?;
            if self.jetson_epoch() != Some(epoch) {
                return Err("Jetson session changed".into());
            }
            self.last = json!({"device":head["device"],"run_us":head["run_us"],"round_ms":head["round_ms"]});
            Ok(outcome)
        })();
        match &result {
            Ok(BsdReply::Detection(_)) => {
                self.frames += 1;
                self.last_error.clear();
            }
            Ok(BsdReply::CpuOnBusy) => {
                self.fallbacks += 1;
                self.last_error = "slot_busy".into();
            }
            Err(e) => {
                self.last_error = e.chars().take(100).collect();
            }
        }
        result
    }

    fn infer(
        &mut self,
        head: Value,
        input: TensorView<'_>,
        timeout: Duration,
        slack: Duration,
    ) -> Result<Vec<u8>, String> {
        let mut blob = Vec::with_capacity(input.values().len() * 4);
        for value in input.values() {
            blob.extend(value.to_le_bytes());
        }
        self.exchange(&encode(&head, &blob), timeout, slack)
    }

    /// Runs `model` on the App, or says why not.
    pub fn run(
        &mut self,
        model: &Path,
        input: TensorView<'_>,
        names: &[String],
    ) -> Result<Vec<Tensor>, String> {
        self.run_with_timeout(model, input, names, TIMEOUT)
    }

    /// Run a model with a request timeout and the standard socket margin.
    pub fn run_with_timeout(
        &mut self,
        model: &Path,
        input: TensorView<'_>,
        names: &[String],
        timeout: Duration,
    ) -> Result<Vec<Tensor>, String> {
        self.run_timed(model, input, names, timeout, Duration::from_millis(250))
    }

    /// A bounded remote exchange. The caller owns any fallback policy.
    pub fn run_timed(
        &mut self,
        model: &Path,
        input: TensorView<'_>,
        names: &[String],
        timeout: Duration,
        slack: Duration,
    ) -> Result<Vec<Tensor>, String> {
        let result = (|| {
            let reply = self.infer(
                json!({
                    "model": model.to_string_lossy(),
                    "outputs": names,
                    "shape": input.shape(),
                    "timeout_ms": timeout.as_millis() as u64,
                }),
                input,
                timeout,
                slack,
            )?;
            let (head, blob) = split_reply(&reply)?;
            if head["ok"] != true {
                return Err(format!(
                    "{}: {}",
                    head["error"].as_str().unwrap_or("failed"),
                    head["detail"].as_str().unwrap_or_default()
                ));
            }
            let outputs = tensors(&head, blob)?;
            self.last = json!({
                "device": head["device"], "run_us": head["run_us"],
                "queue_us": head["queue_us"], "round_ms": head["round_ms"],
            });
            Ok(outputs)
        })();
        match &result {
            Ok(_) => {
                self.frames += 1;
                self.last_error.clear();
            }
            Err(error) => {
                self.fallbacks += 1;
                self.last_error = error.chars().take(200).collect();
            }
        }
        result
    }

    pub fn device(&self) -> Option<&str> {
        self.last["device"].as_str()
    }

    pub fn status(&self) -> Value {
        json!({"frames": self.frames, "fallbacks": self.fallbacks,
            "last": self.last, "last_error": self.last_error})
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_busy_allows_explicit_fallback_and_bad_outputs_fail_closed() {
        for err in [
            "primary_busy",
            "loading",
            "unavailable",
            "slot_busy",
            "timeout",
            "stale",
            "infer",
        ] {
            let head = json!({"ok":false,"error":err});
            assert!(bsd_reply(&head, &[], false).is_err());
            assert_eq!(
                matches!(bsd_reply(&head, &[], true), Ok(BsdReply::CpuOnBusy)),
                err == "slot_busy"
            );
        }
        let good = json!({"ok":true,"outputs":[{"name":"output0","shape":[1,3]}]});
        let buf = |n: f32| [0.0, n, 0.0].map(f32::to_le_bytes).concat();
        assert!(matches!(bsd_reply(&good,&buf(1.0),false),Ok(BsdReply::Detection(v)) if v==1.0));
        for bad in [f32::NAN, f32::INFINITY, -1.0, 1.01] {
            assert!(bsd_reply(&good, &buf(bad), true).is_err());
        }
        assert!(bsd_reply(&good, &[0; 11], true).is_err());
        for invalid in [
            json!({"name":"wrong","shape":[1,3]}),
            json!({"name":"output0","shape":[3,1]}),
        ] {
            assert!(bsd_reply(&json!({"ok":true,"outputs":[invalid]}), &buf(1.), true).is_err());
        }
    }

    #[test]
    fn reply_tensors_follow_their_shapes() {
        let head =
            json!({"outputs": [{"name": "a", "shape": [1, 2]}, {"name": "b", "shape": [1]}]});
        let mut blob = Vec::new();
        for v in [1.0f32, 2.0, 3.0] {
            blob.extend(v.to_le_bytes());
        }
        let out = tensors(&head, &blob).unwrap();
        assert_eq!(out[0].view().shape(), [1, 2]);
        assert_eq!(out[0].view().values(), [1.0, 2.0]);
        assert_eq!(out[1].view().values(), [3.0]);
        assert!(tensors(&head, &blob[..8]).is_err());
        let mut long = blob.clone();
        long.extend([0; 4]);
        assert!(tensors(&head, &long).is_err());
    }

    #[test]
    fn request_framing_counts_the_json_and_the_blob() {
        let bytes = encode(&json!({"a": 1}), &[9, 9]);
        let total = u32::from_le_bytes(bytes[..4].try_into().unwrap()) as usize;
        assert_eq!(total, bytes.len() - 4);
        let json = u32::from_le_bytes(bytes[4..8].try_into().unwrap()) as usize;
        assert_eq!(&bytes[8..8 + json], br#"{"a":1}"#);
        assert_eq!(&bytes[8 + json..], [9, 9]);
    }
}
