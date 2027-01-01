use super::raw_video;
use crate::Error;
use std::{
    io::Write,
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
    sync::{
        atomic::{AtomicBool, AtomicUsize, Ordering},
        mpsc::{self, SyncSender, TrySendError},
        Arc,
    },
    thread::JoinHandle,
    time::{Duration, Instant},
};
#[derive(Clone, Debug)]
pub struct Encoding {
    pub width: i32,
    pub height: i32,
    pub fps: i32,
    pub capture_every: u64,
    pub speed: u32,
    pub quality: u8,
    pub bitrate: String,
    pub preset: &'static str,
    pub capacity: usize,
    /// Every picture carries the time it was drawn. A slow screen or a busy
    /// encoder skips pictures, and at a fixed rate the rest would play too fast.
    pub timed: bool,
}
impl Encoding {
    pub fn arguments(&self, output: &Path) -> Result<Vec<String>, Error> {
        if self.width <= 0 || self.height <= 0 || self.fps <= 0 {
            return Err(Error::Contract(
                "recording dimensions and fps must be positive",
            ));
        }
        let output_fps = u32::try_from(self.fps)
            .map_err(|_| Error::Contract("invalid fps"))?
            .checked_mul(self.speed)
            .ok_or(Error::Contract("recording fps overflow"))?;
        let mut args = vec!["-v".into(), "warning".into(), "-nostats".into()];
        if self.timed {
            args.extend(["-f".into(), "matroska".into()]);
        } else {
            args.extend([
                "-f".into(),
                "rawvideo".into(),
                "-pix_fmt".into(),
                "rgba".into(),
                "-s".into(),
                format!("{}x{}", self.width, self.height),
                "-r".into(),
                capture_rate(f64::from(self.fps) / self.capture_every.max(1) as f64),
            ]);
        }
        args.extend([
            "-i".into(),
            "pipe:0".into(),
            "-vf".into(),
            "vflip,format=yuv420p".into(),
        ]);
        if self.timed {
            // Never encode a picture again to fill a pause.
            args.extend(["-vsync".into(), "vfr".into(), "-g".into(), "50".into()]);
        } else {
            args.extend(["-r".into(), output_fps.to_string()]);
        }
        args.extend([
            "-c:v".into(),
            "libx264".into(),
            "-preset".into(),
            self.preset.into(),
            "-crf".into(),
            self.quality.to_string(),
        ]);
        if !self.bitrate.is_empty() {
            for key in ["-b:v", "-maxrate", "-bufsize"] {
                args.push(key.into());
                args.push(self.bitrate.clone());
            }
        }
        args.extend([
            "-y".into(),
            "-f".into(),
            "mp4".into(),
            output
                .to_str()
                .ok_or(Error::Contract("recording path is not UTF-8"))?
                .into(),
        ]);
        Ok(args)
    }
}
// Python's default :g rate uses six significant digits and a locale-independent
// decimal point. Generate the rounded scientific digits once, then place the
// decimal according to the same general-format exponent rule.
fn capture_rate(value: f64) -> String {
    let scientific = format!("{value:.5e}");
    let (mantissa, exponent) = scientific.split_once('e').expect("finite positive rate");
    let exponent: i32 = exponent.parse().expect("scientific exponent");
    if !(-4..6).contains(&exponent) {
        return format!(
            "{}e{exponent:+03}",
            mantissa.trim_end_matches('0').trim_end_matches('.')
        );
    }
    let mut digits = mantissa.replace('.', "");
    let position = exponent + 1;
    if position <= 0 {
        digits = format!("0.{}{}", "0".repeat((-position) as usize), digits);
    } else if position < digits.len() as i32 {
        digits.insert(position as usize, '.');
    } else {
        digits.push_str(&"0".repeat(position as usize - digits.len()));
    }
    if digits.contains('.') {
        digits
            .trim_end_matches('0')
            .trim_end_matches('.')
            .to_owned()
    } else {
        digits
    }
}
pub struct Recorder {
    child: Child,
    sender: Option<SyncSender<(Vec<u8>, Vec<u8>)>>,
    done: mpsc::Receiver<Result<(), std::io::Error>>,
    worker: Option<JoinHandle<()>>,
    stop: Arc<AtomicBool>,
    expected_bytes: usize,
    timed: bool,
    first: Option<Instant>,
    pending: Arc<AtomicUsize>,
    capacity: usize,
    pub output: PathBuf,
    pub accepted: u64,
    pub dropped: u64,
}
impl Recorder {
    pub fn child_pid(&self) -> u32 {
        self.child.id()
    }
    pub fn start(encoding: &Encoding, output: &Path) -> Result<Self, Error> {
        let args = encoding.arguments(output)?;
        let mut child = Command::new("ffmpeg")
            .args(args)
            .stdin(Stdio::piped())
            .spawn()?;
        let mut input = child
            .stdin
            .take()
            .ok_or(Error::Contract("ffmpeg stdin missing"))?;
        let start = if encoding.timed {
            let dimension = |value: i32| {
                u32::try_from(value).map_err(|_| Error::Contract("invalid recording dimension"))
            };
            raw_video::header(dimension(encoding.width)?, dimension(encoding.height)?, {
                let fps = u64::from(dimension(encoding.fps)?);
                (1_000_000_000 + fps / 2) / fps.max(1)
            })
        } else {
            Vec::new()
        };
        let (sender, receiver) = mpsc::sync_channel::<(Vec<u8>, Vec<u8>)>(encoding.capacity);
        let (done_sender, done) = mpsc::sync_channel(1);
        let stop = Arc::new(AtomicBool::new(false));
        let worker_stop = stop.clone();
        let pending = Arc::new(AtomicUsize::new(0));
        let worker_pending = pending.clone();
        let worker = std::thread::Builder::new()
            .name("ui-ffmpeg".into())
            .spawn(move || {
                let result = (|| {
                    input.write_all(&start)?;
                    loop {
                        match receiver.recv_timeout(Duration::from_secs(1)) {
                            Ok((prefix, bytes)) => {
                                worker_pending.fetch_sub(1, Ordering::Relaxed);
                                input.write_all(&prefix)?;
                                input.write_all(&bytes)?;
                            }
                            Err(mpsc::RecvTimeoutError::Disconnected) => break,
                            Err(mpsc::RecvTimeoutError::Timeout) => {
                                if worker_stop.load(Ordering::Relaxed) {
                                    break;
                                }
                            }
                        }
                    }
                    input.flush()
                })();
                drop(input);
                if done_sender.send(result).is_err() {
                    eprintln!("UI recording completion receiver closed");
                }
            });
        let worker = match worker {
            Ok(worker) => worker,
            Err(error) => {
                if let Err(kill) = child.kill() {
                    eprintln!("UI recording child cleanup: {kill}");
                }
                if let Err(wait) = child.wait() {
                    eprintln!("UI recording child wait: {wait}");
                }
                return Err(error.into());
            }
        };
        let expected_bytes = usize::try_from(encoding.width)
            .ok()
            .and_then(|width| {
                usize::try_from(encoding.height)
                    .ok()
                    .and_then(|height| width.checked_mul(height))
            })
            .and_then(|pixels| pixels.checked_mul(4))
            .ok_or(Error::Contract("recording image size overflow"))?;
        Ok(Self {
            child,
            sender: Some(sender),
            done,
            worker: Some(worker),
            stop,
            expected_bytes,
            timed: encoding.timed,
            first: None,
            pending,
            capacity: encoding.capacity,
            output: output.into(),
            accepted: 0,
            dropped: 0,
        })
    }
    pub fn can_accept(&self) -> bool {
        self.sender.is_some() && self.pending.load(Ordering::Relaxed) < self.capacity
    }
    pub fn submit(&mut self, bytes: Vec<u8>) -> Result<(), Error> {
        if bytes.len() != self.expected_bytes {
            return Err(Error::Contract("recording frame byte length mismatch"));
        }
        let prefix = if self.timed {
            let first = *self.first.get_or_insert_with(Instant::now);
            let elapsed = u64::try_from(first.elapsed().as_millis())
                .map_err(|_| Error::Contract("recording time overflow"))?;
            raw_video::picture(elapsed, bytes.len())
        } else {
            Vec::new()
        };
        let sender = self
            .sender
            .as_ref()
            .ok_or(Error::Contract("recording already closed"))?;
        self.pending.fetch_add(1, Ordering::Relaxed);
        match sender.try_send((prefix, bytes)) {
            Ok(()) => self.accepted = self.accepted.saturating_add(1),
            Err(TrySendError::Full(_)) => {
                self.pending.fetch_sub(1, Ordering::Relaxed);
                self.dropped = self.dropped.saturating_add(1);
            }
            Err(TrySendError::Disconnected(_)) => {
                self.pending.fetch_sub(1, Ordering::Relaxed);
                return Err(Error::Contract("ffmpeg writer disconnected"));
            }
        }
        Ok(())
    }
    pub fn close(&mut self) -> Result<(), Error> {
        if self.worker.is_none() {
            return Ok(());
        }
        self.stop.store(true, Ordering::Relaxed);
        self.sender.take();
        let writer = self.done.recv_timeout(Duration::from_secs(30));
        if matches!(writer, Err(mpsc::RecvTimeoutError::Timeout)) {
            self.child.kill()?;
        }
        if let Some(worker) = self.worker.take() {
            worker
                .join()
                .map_err(|_| Error::Contract("recording writer panicked"))?;
        }
        let deadline = Instant::now() + Duration::from_secs(10);
        let status = loop {
            if let Some(status) = self.child.try_wait()? {
                break status;
            }
            if Instant::now() >= deadline {
                self.child.kill()?;
                break self.child.wait()?;
            }
            std::thread::sleep(Duration::from_millis(10));
        };
        match writer {
            Ok(result) => result?,
            Err(mpsc::RecvTimeoutError::Timeout) => {
                return Err(Error::Contract("ffmpeg writer timed out"));
            }
            Err(mpsc::RecvTimeoutError::Disconnected) => {
                return Err(Error::Contract("ffmpeg completion lost"));
            }
        }
        if !status.success() {
            return Err(Error::Contract("ffmpeg encoding failed"));
        }
        Ok(())
    }
}
impl Drop for Recorder {
    fn drop(&mut self) {
        if let Err(error) = self.close() {
            eprintln!("UI recording close: {error}");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_paused_screen_keeps_its_real_duration() {
        let encoding = Encoding {
            width: 64,
            height: 48,
            fps: 20,
            capture_every: 3,
            speed: 1,
            quality: 23,
            bitrate: String::new(),
            preset: "ultrafast",
            capacity: 8,
            timed: true,
        };
        if Command::new("ffprobe").arg("-version").output().is_err() {
            return;
        }
        let directory = tempfile::tempdir().unwrap();
        let output = directory.path().join("screen.mp4");
        let mut recorder = Recorder::start(&encoding, &output).unwrap();
        for pause in [0, 100, 700] {
            std::thread::sleep(Duration::from_millis(pause));
            recorder.submit(vec![128; 64 * 48 * 4]).unwrap();
        }
        recorder.close().unwrap();
        let probe = Command::new("ffprobe")
            .args(["-v", "error", "-select_streams", "v", "-show_entries"])
            .args(["packet=pts_time", "-of", "csv=p=0"])
            .arg(&output)
            .output()
            .unwrap();
        let text = String::from_utf8(probe.stdout).unwrap();
        let times: Vec<f64> = text
            .split_whitespace()
            .map(|line| line.trim_end_matches(',').parse().unwrap())
            .collect();
        assert_eq!(times.len(), 3, "{text}");
        assert!((0.75..1.2).contains(&(times[2] - times[0])), "{text}");
        assert!((0.08..0.3).contains(&(times[1] - times[0])), "{text}");
    }
}
