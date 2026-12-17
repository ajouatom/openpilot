//! FunctionFS v2 transport, preserving the pinned Jetlink descriptor/chunk contract.
//! Derived from third_party/jetlink/transport/ffs.py, MIT (Zeph Leggett, 2026).
use crate::{
    client::{Message, Transport},
    fault::{FrameTrace, UsbTrace},
    platform,
    wire::{self, Header},
    Deadline, Error,
};
use std::{
    collections::VecDeque,
    fs::{self, File, OpenOptions},
    io::{IoSlice, Read, Write},
    os::unix::fs::FileExt,
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, AtomicU32, Ordering},
        mpsc::{self, Receiver, TrySendError},
        Arc, Mutex,
    },
    thread,
    time::{Duration, Instant},
};
const CHUNK: usize = 16 * 1024;
const MAX_MESSAGE: usize = 16 << 20;
pub struct Session {
    ep0: Mutex<Option<File>>,
    usb_role: Mutex<()>,
    gadget: PathBuf,
    mount: PathBuf,
    state: File,
    speed: PathBuf,
    stopped: AtomicBool,
    host_ready_until: Mutex<Option<Instant>>,
    pending_read_retries: AtomicU32,
}
impl Session {
    /// Caller must have exclusively provisioned this gadget.
    pub fn open(mount: &Path, gadget: &Path, udc_root: &Path) -> Result<Arc<Self>, Error> {
        let mut ep0 = OpenOptions::new()
            .read(true)
            .write(true)
            .open(mount.join("ep0"))?;
        let descriptor = &mut ep0;
        descriptor.write_all(&wire::descriptors())?;
        descriptor.write_all(&wire::strings())?;
        let mut controllers = fs::read_dir(udc_root)?
            .map(|entry| entry.map(|e| e.file_name()))
            .collect::<Result<Vec<_>, _>>()?;
        controllers.sort();
        let controller = controllers
            .first()
            .ok_or(Error::Contract("no USB controller"))?;
        let state = File::open(udc_root.join(controller).join("state"))?;
        fs::write(
            gadget.join("UDC"),
            format!("{}\n", controller.to_string_lossy()),
        )?;
        Ok(Arc::new(Self {
            ep0: Mutex::new(Some(ep0)),
            usb_role: Mutex::new(()),
            gadget: gadget.to_owned(),
            mount: mount.to_owned(),
            state,
            speed: udc_root.join(controller).join("current_speed"),
            stopped: AtomicBool::new(false),
            host_ready_until: Mutex::new(None),
            pending_read_retries: AtomicU32::new(0),
        }))
    }
    pub fn speed(&self) -> Result<String, Error> {
        Ok(fs::read_to_string(&self.speed)?.trim().to_owned())
    }
    pub fn bound(&self) -> Result<bool, Error> {
        Ok(!self.stopped.load(Ordering::Acquire)
            && !fs::read_to_string(self.gadget.join("UDC"))?
                .trim()
                .is_empty())
    }
    pub fn configured(&self) -> Result<bool, Error> {
        let mut buffer = [0; 64];
        let n = self.state.read_at(&mut buffer, 0)?;
        Ok(buffer[..n].trim_ascii() == b"configured")
    }
    fn wait_configured(&self, deadline: Deadline) -> Result<(), Error> {
        while !self.configured()? {
            if self.stopped.load(Ordering::Acquire) {
                return Err(Error::Closed);
            }
            deadline.remaining()?;
            thread::park_timeout(Duration::from_millis(20));
        }
        Ok(())
    }
    fn retry_host_claim(&self) -> Result<bool, Error> {
        if self.stopped.load(Ordering::Acquire) || !self.configured()? {
            return Ok(false);
        }
        let mut until = self
            .host_ready_until
            .lock()
            .map_err(|_| Error::Contract("host readiness poisoned"))?;
        let deadline = *until.get_or_insert_with(|| Instant::now() + Duration::from_secs(10));
        if Instant::now() >= deadline {
            return Ok(false);
        }
        drop(until);
        thread::park_timeout(Duration::from_millis(5));
        Ok(true)
    }
    pub fn teardown(&self) -> Result<(), Error> {
        let _role = self
            .usb_role
            .lock()
            .map_err(|_| Error::Contract("USB role mutex poisoned"))?;
        self.stopped.store(true, Ordering::Release);
        unbind(&self.gadget)?;
        self.ep0
            .lock()
            .map_err(|_| Error::Contract("ep0 mutex poisoned"))?
            .take();
        Ok(())
    }
    fn abort_write(&self) -> Result<(), Error> {
        let _role = self
            .usb_role
            .lock()
            .map_err(|_| Error::Contract("USB role mutex poisoned"))?;
        if self.stopped.load(Ordering::Acquire) {
            return Ok(());
        }
        unbind(&self.gadget)
    }
}

/// Detaches the gadget from its controller. A gadget that is already detached
/// answers ENODEV; that is the state asked for, not a failure. Treating it as
/// one ended the daemon after every lost session, so the manager restarted it
/// and the phone saw the cable drop and return in a loop.
fn unbind(gadget: &Path) -> Result<(), Error> {
    match fs::write(gadget.join("UDC"), b"\n") {
        Err(error) if error.raw_os_error() == Some(libc::ENODEV) => Ok(()),
        result => Ok(result?),
    }
}

struct Watch {
    deadline: Mutex<Option<Deadline>>,
    aborted: AtomicBool,
    stopped: AtomicBool,
}

// Keep the per-thread file open. A missing/disabled kernel counter must not
// turn into a measured zero or change a transfer's result.
fn open_schedstat() -> Option<File> {
    let mut enabled = [0];
    File::open("/proc/sys/kernel/sched_schedstats")
        .ok()?
        .read_exact(&mut enabled)
        .ok()?;
    if enabled != [b'1'] {
        return None;
    }
    File::open("/proc/thread-self/schedstat").ok()
}

fn runqueue_wait_ns(file: &File) -> Option<u64> {
    let mut buf = [0; 96];
    let n = file.read_at(&mut buf, 0).ok()?;
    let mut values = std::str::from_utf8(buf.get(..n)?)
        .ok()?
        .split_ascii_whitespace()
        .map(str::parse::<u64>);
    values.next()?.ok()?;
    let wait = values.next()?.ok()?;
    values.next()?.ok()?;
    values.next().is_none().then_some(wait)
}

#[derive(Clone, Copy, Default)]
struct ThreadTime {
    cpu_ns: u64,
    wait_ns: Option<u64>,
}

impl ThreadTime {
    fn now() -> Self {
        thread_local! {
            static SCHEDSTAT: Option<File> = open_schedstat();
        }
        let wait_ns = SCHEDSTAT.with(|file| file.as_ref().and_then(runqueue_wait_ns));
        let cpu = rustix::time::clock_gettime(rustix::time::ClockId::ThreadCPUTime);
        Self {
            cpu_ns: (cpu.tv_sec as u64)
                .saturating_mul(1_000_000_000)
                .saturating_add(cpu.tv_nsec as u64),
            wait_ns,
        }
    }

    fn since(self, start: Self) -> Self {
        Self {
            cpu_ns: self.cpu_ns.saturating_sub(start.cpu_ns),
            wait_ns: self
                .wait_ns
                .zip(start.wait_ns)
                .and_then(|(end, first)| end.checked_sub(first)),
        }
    }
}

#[derive(Clone, Copy, Default)]
struct ReadTime {
    submit_ns: u64,
    done_ns: u64,
    before: ThreadTime,
    after: ThreadTime,
    retries: u32,
}

struct Chunk {
    bytes: Vec<u8>,
    time: ReadTime,
}

// fill() fetches only through the chunk containing the message's final
// byte. Any lookahead, even several more messages, belongs to that one
// chunk. Retain its timestamp without an unbounded queue of byte offsets.
#[derive(Default)]
struct ReadSpan {
    first: ReadTime,
    last: ReadTime,
    chunks: u32,
    retries: u32,
}

impl ReadSpan {
    fn push(&mut self, time: ReadTime) {
        if self.chunks == 0 {
            self.first = time;
        }
        self.last = time;
        self.chunks = self.chunks.saturating_add(1);
        self.retries = self.retries.saturating_add(time.retries);
    }

    fn record(&self, header: &Header, trace: &mut FrameTrace, complete: bool) {
        if header.kind != 9 || trace.wire_seq != Some(header.sequence) || self.chunks == 0 {
            return;
        }
        if let Some(usb) = &mut trace.usb {
            let reader = self.last.after.since(self.first.before);
            usb.read_first_submit_ns = Some(self.first.submit_ns);
            usb.read_first_ns = Some(self.first.done_ns);
            usb.read_done_ns = complete.then_some(self.last.done_ns);
            usb.read_chunks = self.chunks;
            usb.read_retries = self.retries;
            usb.read_cpu_ns = Some(reader.cpu_ns);
            usb.read_runqueue_wait_ns = reader.wait_ns;
        }
    }

    fn consumed(&mut self, lookahead: bool) {
        self.chunks = 0;
        self.retries = 0;
        if lookahead {
            self.push(self.last);
        }
    }
}

pub struct FfsTransport {
    version: wire::Version,
    session: Arc<Session>,
    writer: Option<File>,
    chunks: Option<Receiver<Result<Chunk, Error>>>,
    read_span: ReadSpan,
    free: Arc<Mutex<Vec<Vec<u8>>>>,
    stop: Arc<AtomicBool>,
    watch: Arc<Watch>,
    receive: VecDeque<u8>,
}
impl FfsTransport {
    pub fn new(session: Arc<Session>) -> Self {
        Self {
            session,
            version: wire::Version::V2,
            writer: None,
            chunks: None,
            read_span: ReadSpan::default(),
            free: Arc::new(Mutex::new(Vec::new())),
            stop: Arc::new(AtomicBool::new(false)),
            watch: Arc::new(Watch {
                deadline: Mutex::new(None),
                aborted: AtomicBool::new(false),
                stopped: AtomicBool::new(false),
            }),
            receive: VecDeque::with_capacity(256 << 10),
        }
    }
    pub fn with_version(session: Arc<Session>, version: wire::Version) -> Self {
        let mut transport = Self::new(session);
        transport.version = version;
        transport
    }
    fn endpoints(&mut self, deadline: Deadline) -> Result<(), Error> {
        if self.writer.is_some() {
            return Ok(());
        }
        let bound = Deadline::after(Duration::from_secs(10))?;
        self.session
            .wait_configured(Deadline(bound.0.min(deadline.0)))?;
        let reader = OpenOptions::new()
            .read(true)
            .write(true)
            .open(self.session.mount.join("ep1"))?;
        let writer = OpenOptions::new()
            .read(true)
            .write(true)
            .open(self.session.mount.join("ep2"))?;
        let (tx, rx) = mpsc::sync_channel(512);
        let stop = Arc::clone(&self.stop);
        let session = Arc::clone(&self.session);
        let free = Arc::clone(&self.free);
        thread::Builder::new()
            .name("jetlink-ffs-read".into())
            .spawn(move || {
                let result = read_loop(reader, &session, &stop, &free, &tx);
                if let Err(error) = result {
                    if tx.send(Err(error)).is_err() {
                        eprintln!("jetlink reader receiver closed");
                    }
                }
            })?;
        let watch = Arc::clone(&self.watch);
        let session = Arc::clone(&self.session);
        thread::Builder::new()
            .name("jetlink-ffs-watch".into())
            .spawn(move || {
                platform::background();
                while !watch.stopped.load(Ordering::Acquire) {
                    let expired = match watch.deadline.lock() {
                        Ok(value) => value.is_some_and(|deadline| deadline.remaining().is_err()),
                        Err(_) => true,
                    };
                    if expired {
                        watch.aborted.store(true, Ordering::Release);
                        if let Err(error) = session.abort_write() {
                            eprintln!("jetlink write watchdog: {error}");
                        }
                        break;
                    }
                    thread::park_timeout(Duration::from_millis(2));
                }
            })?;
        self.writer = Some(writer);
        self.chunks = Some(rx);
        Ok(())
    }
    fn fill_traced(
        &mut self,
        count: usize,
        deadline: Deadline,
        trace: Option<&mut FrameTrace>,
    ) -> Result<(), Error> {
        self.fill(count, deadline).inspect_err(|_| {
            if let Some(usb) = trace.and_then(|frame| frame.usb.as_mut()) {
                usb.read_pending_retries =
                    Some(self.session.pending_read_retries.load(Ordering::Relaxed));
            }
        })
    }
    fn fill(&mut self, count: usize, deadline: Deadline) -> Result<(), Error> {
        while self.receive.len() < count {
            let chunk = self
                .chunks
                .as_ref()
                .ok_or(Error::Closed)?
                .recv_timeout(deadline.remaining()?)
                .map_err(|error| match error {
                    mpsc::RecvTimeoutError::Timeout => Error::Deadline,
                    mpsc::RecvTimeoutError::Disconnected => Error::Closed,
                })??;
            self.read_span.push(chunk.time);
            let mut bytes = chunk.bytes;
            self.receive.extend(bytes.iter().copied());
            bytes.clear();
            let mut free = self
                .free
                .lock()
                .map_err(|_| Error::Contract("reader buffers poisoned"))?;
            if free.len() < 16 {
                free.push(bytes);
            }
        }
        Ok(())
    }
}
fn read_loop(
    mut reader: File,
    session: &Session,
    stop: &AtomicBool,
    free: &Mutex<Vec<Vec<u8>>>,
    tx: &mpsc::SyncSender<Result<Chunk, Error>>,
) -> Result<(), Error> {
    let _mask = platform::SignalMask::block_all()?;
    platform::background();
    if let Err(error) = platform::scheduler(Some(51)) {
        eprintln!("jetlink reader priority: {error}");
    }
    {
        let mut pool = free
            .lock()
            .map_err(|_| Error::Contract("reader buffers poisoned"))?;
        for _ in 0..16 {
            pool.push(Vec::with_capacity(CHUNK));
        }
    }
    let mut time = ReadTime::default();
    while !stop.load(Ordering::Acquire) && !session.stopped.load(Ordering::Acquire) {
        if !session.configured()? {
            return Err(Error::Contract("host disconnected"));
        }
        let mut buffer = free
            .lock()
            .map_err(|_| Error::Contract("reader buffers poisoned"))?
            .pop()
            .unwrap_or_else(|| Vec::with_capacity(CHUNK));
        buffer.resize(CHUNK, 0);
        if time.retries == 0 {
            time.before = ThreadTime::now();
            time.submit_ns = crate::now_ns();
        }
        let result = reader.read(&mut buffer);
        time.done_ns = crate::now_ns();
        let size = match result {
            Ok(size) => size,
            Err(error)
                if matches!(
                    error.raw_os_error(),
                    Some(libc::EIO | libc::ESHUTDOWN | libc::ENODEV)
                ) && session.retry_host_claim()? =>
            {
                time.retries = time.retries.saturating_add(1);
                session
                    .pending_read_retries
                    .store(time.retries, Ordering::Relaxed);
                continue;
            }
            Err(error) => return Err(error.into()),
        };
        if size == 0 {
            return Err(Error::Closed);
        }
        time.after = ThreadTime::now();
        buffer.truncate(size);
        let mut item = Ok(Chunk {
            bytes: buffer,
            time,
        });
        if time.retries != 0 {
            session.pending_read_retries.store(0, Ordering::Relaxed);
            time.retries = 0;
        }
        loop {
            match tx.try_send(item) {
                Ok(()) => break,
                Err(TrySendError::Full(returned)) => {
                    item = returned;
                    if stop.load(Ordering::Acquire) {
                        return Ok(());
                    }
                    thread::park_timeout(Duration::from_millis(2));
                }
                Err(TrySendError::Disconnected(_)) => return Ok(()),
            }
        }
    }
    Ok(())
}
// A split primary request can turn a dwc3 replay into a mid-frame duplicate.
// Keep the original 512 KiB quantum for each new message, including writev.
const WRITE_QUANTUM: usize = 512 * 1024;

fn write_message(
    writer: &mut impl Write,
    mut parts: [&[u8]; 3],
    deadline: Deadline,
    mut trace: Option<&mut FrameTrace>,
) -> Result<(), Error> {
    let mut quantum = WRITE_QUANTUM;
    let before = trace.as_ref().map(|_| ThreadTime::now());
    loop {
        deadline.remaining()?;
        let mut window = [IoSlice::new(&[]); 3];
        let mut count = 0;
        let mut available = quantum;
        for part in parts {
            let len = part.len().min(available);
            if len != 0 {
                window[count] = IoSlice::new(&part[..len]);
                count += 1;
                available -= len;
            }
        }
        if count == 0 {
            return Ok(());
        }
        let submit = trace.as_ref().map(|_| crate::now_ns());
        let result = if count == 1 {
            writer.write(&window[0])
        } else {
            writer.write_vectored(&window[..count])
        };
        let retry = result
            .as_ref()
            .is_err_and(|err| err.raw_os_error() == Some(libc::ENOMEM))
            && quantum > CHUNK;
        if let (Some(trace), Some(submit), Some(before)) = (trace.as_deref_mut(), submit, before) {
            let done = crate::now_ns();
            let usb = trace.usb.get_or_insert_with(|| UsbTrace {
                write_first_submit_ns: submit,
                write_first_done_ns: done,
                ..UsbTrace::default()
            });
            usb.write_last_submit_ns = submit;
            usb.write_last_done_ns = done;
            usb.write_attempts = usb.write_attempts.saturating_add(1);
            if retry {
                usb.write_retries = usb.write_retries.saturating_add(1);
            }
            if result
                .as_ref()
                .is_ok_and(|&n| n > 0 && n < quantum - available)
            {
                usb.write_short = usb.write_short.saturating_add(1);
            }
            let owner = ThreadTime::now().since(before);
            usb.write_cpu_ns = owner.cpu_ns;
            usb.write_runqueue_wait_ns = owner.wait_ns;
        }
        let mut written = match result {
            Ok(0) => return Err(Error::Closed),
            Ok(n) => n,
            Err(_) if retry => {
                quantum = (quantum / 2).max(CHUNK);
                continue;
            }
            Err(error) => return Err(error.into()),
        };
        for part in &mut parts {
            let n = written.min(part.len());
            *part = &part[n..];
            written -= n;
        }
    }
}

impl FfsTransport {
    fn send_inner(
        &mut self,
        parts: [&[u8]; 3],
        deadline: Deadline,
        trace: Option<&mut FrameTrace>,
    ) -> Result<(), Error> {
        self.endpoints(deadline)?;
        if self.watch.aborted.load(Ordering::Acquire) {
            return Err(Error::Closed);
        }
        let _mask = platform::SignalMask::block_all()?;
        *self
            .watch
            .deadline
            .lock()
            .map_err(|_| Error::Contract("watchdog poisoned"))? = Some(deadline);
        let result = self
            .writer
            .as_mut()
            .ok_or(Error::Closed)
            .and_then(|writer| write_message(writer, parts, deadline, trace));
        *self
            .watch
            .deadline
            .lock()
            .map_err(|_| Error::Contract("watchdog poisoned"))? = None;
        if self.watch.aborted.load(Ordering::Acquire) {
            return Err(Error::Deadline);
        }
        result
    }
}

impl Transport for FfsTransport {
    fn version(&self) -> wire::Version {
        self.version
    }
    fn send(&mut self, bytes: &[u8], deadline: Deadline) -> Result<(), Error> {
        self.send_parts([bytes, &[], &[]], deadline)
    }
    fn send_parts(&mut self, parts: [&[u8]; 3], deadline: Deadline) -> Result<(), Error> {
        self.send_inner(parts, deadline, None)
    }
    fn send_primary(
        &mut self,
        parts: [&[u8]; 3],
        deadline: Deadline,
        trace: &mut FrameTrace,
    ) -> Result<(), Error> {
        self.send_inner(parts, deadline, Some(trace))
    }
    fn receive(&mut self, deadline: Deadline) -> Result<Message, Error> {
        self.receive_traced(deadline, None)
    }
    fn receive_traced(
        &mut self,
        deadline: Deadline,
        mut trace: Option<&mut FrameTrace>,
    ) -> Result<Message, Error> {
        self.endpoints(deadline)?;
        self.fill_traced(32, deadline, trace.as_deref_mut())?;
        let mut bytes = [0; 32];
        for (target, source) in bytes.iter_mut().zip(self.receive.iter()) {
            *target = *source;
        }
        let header = Header::decode_version(&bytes, self.version)?;
        let length = usize::try_from(header.length).map_err(|_| Error::Contract("wire length"))?;
        if length > MAX_MESSAGE {
            return Err(Error::Contract("wire message cap"));
        }
        let pad = usize::from(header.flags & wire::PADDED != 0);
        let filled = self.fill_traced(
            wire::HEADER_SIZE + length + pad,
            deadline,
            trace.as_deref_mut(),
        );
        if let Some(trace) = trace {
            self.read_span.record(&header, trace, filled.is_ok());
        }
        filled?;
        let payload = take_payload(&mut self.receive, length, pad);
        self.read_span.consumed(!self.receive.is_empty());
        deadline.remaining()?;
        Ok(Message { header, payload })
    }
    fn partial_receive(&self) -> Option<(Option<u16>, usize, Option<u32>)> {
        if self.receive.is_empty() {
            return None;
        }
        let header = if self.receive.len() >= 32 {
            let mut bytes = [0; 32];
            for (target, source) in bytes.iter_mut().zip(self.receive.iter()) {
                *target = *source;
            }
            Header::decode_version(&bytes, self.version).ok()
        } else {
            None
        };
        Some((
            header.as_ref().map(|h| h.kind),
            self.receive.len(),
            header.map(|h| h.length),
        ))
    }
    fn close(&mut self) {
        self.stop.store(true, Ordering::Release);
        self.watch.stopped.store(true, Ordering::Release);
        if !self.session.stopped.load(Ordering::Acquire) {
            if let Err(error) = self.session.teardown() {
                eprintln!("jetlink transport close: {error}");
            }
        }
    }
}

fn take_payload(receive: &mut VecDeque<u8>, length: usize, pad: usize) -> Vec<u8> {
    let end = wire::HEADER_SIZE + length;
    let (first, second) = receive.as_slices();
    let first_len = first.len();
    let mut payload = Vec::with_capacity(length);
    payload.extend_from_slice(&first[wire::HEADER_SIZE.min(first_len)..end.min(first_len)]);
    payload.extend_from_slice(
        &second[wire::HEADER_SIZE.saturating_sub(first_len)..end.saturating_sub(first_len)],
    );
    drop(receive.drain(..end + pad));
    payload
}

impl Drop for FfsTransport {
    fn drop(&mut self) {
        self.close();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io;

    fn chunk(bytes: Vec<u8>, n: u64, retries: u32) -> Chunk {
        Chunk {
            bytes,
            time: ReadTime {
                submit_ns: n * 100,
                done_ns: n * 100 + 80,
                before: ThreadTime {
                    cpu_ns: n * 10,
                    wait_ns: Some(n * 2),
                },
                after: ThreadTime {
                    cpu_ns: n * 10 + 1,
                    wait_ns: Some(n * 2 + 1),
                },
                retries,
            },
        }
    }

    #[test]
    fn boxed_ffs_tracks_only_the_matching_reply_across_shared_and_partial_chunks() {
        // Stopped dummy session: use the real transport paths without opening
        // a gadget. A final disconnected channel stands in for a lost cable.
        let session = Session {
            ep0: Mutex::new(None),
            usb_role: Mutex::new(()),
            gadget: PathBuf::new(),
            mount: PathBuf::new(),
            state: tempfile::tempfile().unwrap(),
            speed: PathBuf::new(),
            stopped: AtomicBool::new(true),
            host_ready_until: Mutex::new(None),
            pending_read_retries: AtomicU32::new(2),
        };
        let mut ffs = FfsTransport::new(Arc::new(session));
        ffs.writer = Some(tempfile::tempfile().unwrap());
        let (tx, rx) = mpsc::sync_channel(4);
        ffs.chunks = Some(rx);
        let mut transport: Box<dyn Transport> = Box::new(ffs);
        let aux = wire::frame(crate::aux::MSG_RESP, 23, b"aux", false).unwrap();
        let stale = wire::frame(9, 22, b"stale", false).unwrap();
        let wanted = wire::frame(9, 23, &[7; 992], false).unwrap();
        let next = wire::frame(9, 24, b"missing tail", false).unwrap();
        // 992 bytes + header requires a pad byte, received in the fourth chunk.
        let end = wanted.len() - 1;
        for value in [
            chunk([aux.as_slice(), &stale[..4]].concat(), 1, 9),
            chunk([&stale[4..], &wanted[..18]].concat(), 2, 1),
            chunk(wanted[18..end].to_vec(), 3, 2),
            chunk([&wanted[end..], &next[..35]].concat(), 4, 0),
        ] {
            tx.send(Ok(value)).unwrap();
        }
        drop(tx);
        let deadline = Deadline::after(Duration::from_secs(2)).unwrap();
        let mut trace = FrameTrace::new(456);
        trace.wire_seq = Some(23);
        transport
            .send_primary([b"test", &[], &[]], deadline, &mut trace)
            .unwrap();
        for _ in 0..2 {
            transport
                .receive_traced(deadline, Some(&mut trace))
                .unwrap();
            assert!(trace.usb.unwrap().read_first_ns.is_none());
        }
        let response = transport
            .receive_traced(deadline, Some(&mut trace))
            .unwrap();
        assert_eq!(response.payload, [7; 992]);
        let usb = trace.usb.unwrap();
        assert_eq!(usb.write_attempts, 1);
        assert_eq!(usb.read_first_submit_ns, Some(200));
        assert_eq!(usb.read_first_ns, Some(280));
        assert_eq!(usb.read_done_ns, Some(480));
        assert_eq!(usb.read_chunks, 3);
        assert_eq!(usb.read_retries, 3);
        assert_eq!(usb.read_pending_retries, None);
        assert_eq!(usb.read_cpu_ns, Some(21));
        assert_eq!(usb.read_runqueue_wait_ns, Some(5));

        let mut trace = FrameTrace::new(457);
        trace.wire_seq = Some(24);
        transport
            .send_primary([b"test", &[], &[]], deadline, &mut trace)
            .unwrap();
        assert!(matches!(
            transport.receive_traced(deadline, Some(&mut trace)),
            Err(Error::Closed)
        ));
        let partial = trace.usb.unwrap();
        assert_eq!(partial.read_first_ns, Some(480));
        assert_eq!(partial.read_done_ns, None);
        assert_eq!(partial.read_chunks, 1);
        assert_eq!(partial.read_retries, 0);
        assert_eq!(partial.read_pending_retries, Some(2));
        assert_eq!(transport.partial_receive(), Some((Some(9), 35, Some(12))));
    }

    #[test]
    fn missing_or_reset_schedstat_is_unknown() {
        let mut file = tempfile::tempfile().unwrap();
        assert_eq!(runqueue_wait_ns(&file), None);
        file.write_all(b"10 42 3\n").unwrap();
        assert_eq!(runqueue_wait_ns(&file), Some(42));
        file.write_all(b"malformed").unwrap();
        assert_eq!(runqueue_wait_ns(&file), None);
        let first = ThreadTime {
            cpu_ns: 10,
            wait_ns: Some(42),
        };
        let end = ThreadTime {
            cpu_ns: 17,
            wait_ns: Some(33),
        };
        assert_eq!(end.since(first).wait_ns, None);
        assert_eq!(end.since(first).cpu_ns, 7);
        assert_eq!(end.since(ThreadTime::default()).wait_ns, None);
    }

    #[derive(Default)]
    struct Sink {
        calls: Vec<usize>,
        data: Vec<u8>,
        pressure: bool,
    }

    impl Write for Sink {
        fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
            self.write_vectored(&[IoSlice::new(bytes)])
        }

        fn write_vectored(&mut self, parts: &[IoSlice<'_>]) -> io::Result<usize> {
            let size: usize = parts.iter().map(|part| part.len()).sum();
            self.calls.push(size);
            if self.pressure && self.calls.len() == 1 {
                return Err(io::Error::from_raw_os_error(libc::ENOMEM));
            }
            let limit = if self.pressure { 8191 } else { size };
            let start = self.data.len();
            for part in parts {
                let count = part.len().min(limit - (self.data.len() - start));
                self.data.extend_from_slice(&part[..count]);
            }
            Ok(self.data.len() - start)
        }

        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn camera_writev_is_one_request_and_short_writes_never_repeat_a_prefix() {
        let camera = vec![7; crate::contract::WARPED_BYTES];
        let tail = vec![3; 5 * wire::TX_ALIGN - 40];
        let parts = [&[1; 40][..], &camera, &tail];
        let expected = parts.concat();
        let deadline = Deadline::after(Duration::from_secs(2)).unwrap();
        let mut sink = Sink::default();
        let mut trace = FrameTrace::new(1);
        write_message(&mut sink, parts, deadline, Some(&mut trace)).unwrap();
        assert_eq!(sink.calls, [expected.len()]);
        let usb = trace.usb.unwrap();
        assert_eq!(usb.write_attempts, 1);
        assert_eq!(usb.write_retries, 0);
        assert_eq!(usb.write_short, 0);
        assert_eq!(usb.write_first_submit_ns, usb.write_last_submit_ns);
        assert_eq!(usb.write_first_done_ns, usb.write_last_done_ns);
        assert!(usb.write_last_done_ns >= usb.write_first_submit_ns);
        assert_eq!(sink.data, expected);
        let mut sink = Sink {
            pressure: true,
            ..Sink::default()
        };
        let mut trace = FrameTrace::new(2);
        write_message(&mut sink, parts, deadline, Some(&mut trace)).unwrap();
        assert_eq!(sink.calls[1], WRITE_QUANTUM / 2);
        let usb = trace.usb.unwrap();
        assert_eq!(usb.write_attempts as usize, sink.calls.len());
        assert_eq!(usb.write_retries, 1);
        assert_eq!(usb.write_short as usize, sink.calls.len() - 2);
        assert!(usb.write_first_submit_ns <= usb.write_first_done_ns);
        assert!(usb.write_first_done_ns <= usb.write_last_submit_ns);
        assert!(usb.write_last_submit_ns <= usb.write_last_done_ns);
        assert_eq!(sink.data, expected);
        sink.calls.clear();
        sink.pressure = false;
        assert!(matches!(
            write_message(&mut sink, parts, Deadline(0), None),
            Err(Error::Deadline)
        ));
        assert!(sink.calls.is_empty());
        write_message(&mut sink, parts, deadline, None).unwrap();
        assert_eq!(sink.calls, [expected.len()]);
    }
}
