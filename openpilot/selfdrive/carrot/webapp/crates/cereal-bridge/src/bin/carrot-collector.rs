//! Isolated Linux receiver. Only this child touches msgq and its signal policy.
//! The trial supervisor closes stdin to release all subscriptions.
use cereal_bridge::{Capture, MAX_CAPTURE_BYTES, ReadError, Service, Subscription};
use std::{
    io::{self, Read},
    os::unix::net::UnixDatagram,
    sync::mpsc,
    thread,
    time::Duration,
};

#[derive(Default)]
struct Latest(Option<Capture>);

impl Latest {
    fn offer(&mut self, next: Capture) {
        let stamp = next.sample.log_mono_time;
        if stamp != 0
            && stamp <= next.received_ns
            && self
                .0
                .as_ref()
                .is_none_or(|old| old.sample.log_mono_time < stamp)
        {
            self.0 = Some(next);
        }
    }

    fn flush(&mut self, output: &UnixDatagram) -> io::Result<()> {
        let Some(next) = &self.0 else { return Ok(()) };
        let bytes = serde_json::to_vec(next)?;
        if bytes.len() > MAX_CAPTURE_BYTES {
            return Err(io::Error::other("oversized projection"));
        }
        // Retain only the most recent unsent sample with its original timestamps.
        match output.send(&bytes) {
            Ok(_) => self.0 = None,
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => (),
            Err(e) => return Err(e),
        }
        Ok(())
    }
}

fn collect(reader: &mut Subscription, latest: &mut Latest) -> io::Result<()> {
    // Bound work per service even if another publisher continually fills its queue.
    for _ in 0..32 {
        let poll = match reader.poll(Duration::ZERO) {
            Ok(poll) => poll,
            Err(ReadError::Decode(_)) => continue,
            Err(error) => return Err(io::Error::other(format!("queue: {error:?}"))),
        };
        let Some(sample) = poll.update else { break };
        latest.offer(Capture {
            received_ns: poll.received_ns,
            sample,
        });
    }
    Ok(())
}

fn main() -> io::Result<()> {
    cereal_bridge::prepare_collector()?;
    let output = UnixDatagram::unbound()?;
    output.connect("capture.sock")?;
    output.set_nonblocking(true)?;
    let mut readers = [
        Service::CarState,
        Service::ControlsState,
        Service::DeviceState,
        Service::RoadCameraState,
        Service::LiveCalibration,
    ]
    .into_iter()
    .map(|service| Subscription::attach(service).map(|reader| (reader, Latest::default())))
    .collect::<Result<Vec<_>, _>>()
    .map_err(|e| io::Error::other(format!("attach: {e:?}")))?;

    let (stop, shutdown) = mpsc::channel();
    thread::spawn(move || {
        let _ = io::stdin().read(&mut [0]);
        let _ = stop.send(());
    });
    println!("ready");
    while shutdown.recv_timeout(Duration::from_millis(5)) == Err(mpsc::RecvTimeoutError::Timeout) {
        for (reader, latest) in &mut readers {
            collect(reader, latest)?;
            latest.flush(&output)?;
        }
    }
    Ok(())
}

#[test]
fn a_full_socket_keeps_the_final_invalidation() {
    use cereal_bridge::{Sample, Value};
    let (tx, rx) = UnixDatagram::pair().unwrap();
    tx.set_nonblocking(true).unwrap();
    let mut latest = Latest::default();
    let sample = |time, valid| Capture {
        received_ns: time + 1,
        sample: Sample {
            log_mono_time: time,
            valid,
            value: Value::SpeedMps(0.0),
        },
    };
    latest.offer(sample(1, true));
    while tx.send(&[0]).is_ok() {}
    latest.flush(&tx).unwrap();
    assert!(latest.0.is_some());
    latest.offer(sample(3, false));
    latest.offer(sample(2, true));
    latest.flush(&tx).unwrap();
    rx.set_nonblocking(true).unwrap();
    while rx.recv(&mut [0]).is_ok() {}
    latest.flush(&tx).unwrap();
    let mut bytes = [0; MAX_CAPTURE_BYTES];
    let len = rx.recv(&mut bytes).unwrap();
    let last: Capture = serde_json::from_slice(&bytes[..len]).unwrap();
    assert!(!last.sample.valid && last.received_ns == 4 && latest.0.is_none());
}
