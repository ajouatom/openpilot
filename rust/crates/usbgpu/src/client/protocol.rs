use crate::Error;
use rustix::event::{poll, PollFd, PollFlags, Timespec};
use std::{
    io::{BufRead, BufReader, ErrorKind},
    process::ChildStdout,
    sync::atomic::{AtomicBool, Ordering},
    time::{Duration, Instant},
};

const MAX_LINE: usize = 128 << 10;

pub(super) struct Responses {
    reader: BufReader<ChildStdout>,
    line: Vec<u8>,
}

impl Responses {
    pub(super) fn new(stdout: ChildStdout) -> Self {
        Self {
            reader: BufReader::new(stdout),
            line: Vec::new(),
        }
    }

    pub(super) fn receive_reset(
        &mut self,
        python: bool,
        cancelled: &AtomicBool,
    ) -> Result<(), Error> {
        let expected = if python { b"Z\n" } else { b"1\n" };
        if self.receive(Duration::from_secs(5), cancelled)? != expected {
            return Err(Error::Contract("invalid worker reset response"));
        }
        Ok(())
    }

    pub(super) fn receive(
        &mut self,
        timeout: Duration,
        cancelled: &AtomicBool,
    ) -> Result<&[u8], Error> {
        self.receive_bounded(timeout, timeout, cancelled, || None)
    }

    pub(super) fn receive_bounded(
        &mut self,
        inactivity: Duration,
        limit: Duration,
        cancelled: &AtomicBool,
        mut progress: impl FnMut() -> Option<u64>,
    ) -> Result<&[u8], Error> {
        let started = Instant::now();
        let mut last_progress = started;
        let mut generation = None;
        let mut next_sample = Duration::ZERO;
        self.line.clear();
        loop {
            if cancelled.load(Ordering::Relaxed) {
                return Err(Error::Cancelled);
            }
            let elapsed = started.elapsed();
            if limit > inactivity && elapsed >= next_sample {
                next_sample = elapsed + Duration::from_secs(1);
                if let Some(current) = progress() {
                    if generation != Some(current) {
                        generation = Some(current);
                        last_progress = Instant::now();
                    }
                }
            }
            let remaining = limit
                .saturating_sub(elapsed)
                .min(inactivity.saturating_sub(last_progress.elapsed()));
            if remaining.is_zero() {
                return Err(Error::Contract("precompiled eGPU worker timed out"));
            }
            // A previous read may already contain the next reply. Only poll before a kernel read.
            if self.reader.buffer().is_empty() {
                let mut descriptors = [PollFd::new(self.reader.get_ref(), PollFlags::IN)];
                let interval_duration = remaining.min(Duration::from_millis(100));
                let interval = Timespec {
                    tv_sec: i64::try_from(interval_duration.as_secs())
                        .map_err(|_| Error::Contract("worker timeout overflow"))?,
                    tv_nsec: i64::from(interval_duration.subsec_nanos()),
                };
                match poll(&mut descriptors, Some(&interval)) {
                    Ok(0) | Err(rustix::io::Errno::INTR) => continue,
                    Ok(_) => {}
                    Err(error) => return Err(std::io::Error::from(error).into()),
                }
            }
            // read_until could block past the deadline on a partial line.
            let bytes = match self.reader.fill_buf() {
                Ok([]) => return Err(Error::Contract("precompiled eGPU worker exited")),
                Ok(bytes) => bytes,
                Err(error) if error.kind() == ErrorKind::Interrupted => continue,
                Err(error) => return Err(error.into()),
            };
            let end = bytes.iter().position(|&b| b == b'\n');
            let count = end.map_or(bytes.len(), |index| index + 1);
            if self.line.len() + count > MAX_LINE {
                return Err(Error::Contract("worker response size limit"));
            }
            self.line.extend_from_slice(&bytes[..count]);
            self.reader.consume(count);
            if end.is_some() {
                break;
            }
        }
        if let Some(error) = self.line.strip_prefix(b"ERROR ") {
            return Err(Error::Protocol(serde_json::from_slice::<String>(error)?));
        }
        Ok(&self.line)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{
        io::Write,
        os::{fd::OwnedFd, unix::net::UnixStream},
    };

    fn channel() -> (UnixStream, Responses) {
        let (writer, reader) = UnixStream::pair().unwrap();
        (
            writer,
            Responses::new(ChildStdout::from(OwnedFd::from(reader))),
        )
    }

    #[test]
    fn buffered_replies_keep_their_boundaries_and_reset_dialect() {
        let (mut writer, mut replies) = channel();
        let cancelled = AtomicBool::new(false);
        writer
            .write_all(b"Z\n1\n1\nZ\nERROR \"failed\"\n0\n")
            .unwrap();
        replies.receive_reset(true, &cancelled).unwrap();
        replies.receive_reset(false, &cancelled).unwrap();
        assert!(replies.receive_reset(true, &cancelled).is_err());
        assert!(replies.receive_reset(false, &cancelled).is_err());
        assert!(
            matches!(replies.receive(Duration::from_secs(1), &cancelled), Err(Error::Protocol(msg)) if msg == "failed")
        );
        assert!(matches!(
            replies.receive(Duration::from_secs(1), &AtomicBool::new(true)),
            Err(Error::Cancelled)
        ));
        assert_eq!(
            replies.receive(Duration::from_secs(1), &cancelled).unwrap(),
            b"0\n"
        );
    }

    #[test]
    fn partial_reply_respects_the_deadline_and_eof() {
        let (mut writer, mut replies) = channel();
        let cancelled = AtomicBool::new(false);
        writer.write_all(b"1").unwrap();
        assert!(matches!(
            replies.receive(Duration::from_millis(10), &cancelled),
            Err(Error::Contract("precompiled eGPU worker timed out"))
        ));
        drop(writer);
        assert!(matches!(
            replies.receive(Duration::from_secs(1), &cancelled),
            Err(Error::Contract("precompiled eGPU worker exited"))
        ));
    }

    #[test]
    fn line_limit_includes_the_newline() {
        let (mut writer, mut replies) = channel();
        let send = std::thread::spawn(move || {
            let bytes = vec![b'x'; MAX_LINE];
            writer.write_all(&bytes[1..]).unwrap();
            writer.write_all(b"\n").unwrap();
            writer.write_all(&bytes).unwrap();
            writer.write_all(b"\n").unwrap();
        });
        let cancelled = AtomicBool::new(false);
        assert_eq!(
            replies
                .receive(Duration::from_secs(1), &cancelled)
                .unwrap()
                .len(),
            MAX_LINE
        );
        assert!(matches!(
            replies.receive(Duration::from_secs(1), &cancelled),
            Err(Error::Contract("worker response size limit"))
        ));
        send.join().unwrap();
    }
}
