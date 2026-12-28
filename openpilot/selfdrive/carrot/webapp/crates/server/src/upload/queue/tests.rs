use super::*;
use carrot_platform::dashcam::Catalog;
use std::{
    fs,
    io::{Read, Write},
    net::{TcpListener, TcpStream},
    path::PathBuf,
    thread,
};

const ROUTE: &str = "0000000f--fffffffffe";

struct Call {
    path: String,
    token: String,
}

type Calls = Arc<Mutex<Vec<Call>>>;

fn read_call(stream: &mut TcpStream) -> Option<(Call, usize)> {
    let mut head = Vec::new();
    while !head.ends_with(b"\r\n\r\n") {
        let mut byte = [0];
        stream.read_exact(&mut byte).ok()?;
        head.push(byte[0]);
    }
    let head = String::from_utf8(head).ok()?;
    let field = |name: &str| {
        head.lines()
            .filter_map(|line| line.split_once(": "))
            .find(|(key, _)| key.eq_ignore_ascii_case(name))
            .map(|(_, value)| value.to_owned())
    };
    let size = field("content-length").map_or(0, |v| v.parse().unwrap());
    stream.read_exact(&mut vec![0; size]).ok()?;
    let path = head.lines().next()?.rsplit_once(' ')?.0.to_owned();
    let token = field("authorization").unwrap_or_default();
    Some((Call { path, token }, size))
}

/// A receiver whose link can fail. `None` drops the connection without an answer.
fn receiver(answer: impl Fn(&[Call]) -> Option<u16> + Send + 'static) -> (String, Calls) {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let origin = format!("http://{}", listener.local_addr().unwrap());
    let calls = Calls::default();
    let seen = calls.clone();
    thread::spawn(move || {
        for stream in listener.incoming() {
            let mut stream = stream.unwrap();
            let Some((call, size)) = read_call(&mut stream) else {
                continue;
            };
            let mut calls = seen.lock().unwrap();
            calls.push(call);
            let Some(status) = answer(&calls) else {
                continue;
            };
            let sessions = count(&calls, "/session");
            let body = json!({"ok": true, "size": size, "token": format!("t{sessions}")});
            let body = body.to_string();
            let _ = write!(
                stream,
                "HTTP/1.1 {status} Reply\r\nContent-Type: application/json\r\n\
                 Content-Length: {}\r\nConnection: close\r\n\r\n{body}",
                body.len()
            );
        }
    });
    (origin, calls)
}

fn count(calls: &[Call], part: &str) -> usize {
    calls.iter().filter(|call| call.path.contains(part)).count()
}

struct Fixture {
    root: PathBuf,
    jobs: JobStore,
    id: String,
    attempt: Attempt,
}

/// Three finished segments of four bytes each.
fn fixture(address: String) -> Fixture {
    let root = std::env::temp_dir().join(format!("cw-queue-{:016x}", getrandom::u64().unwrap()));
    for index in 0..3 {
        let dir = root.join(format!("{ROUTE}--{index}"));
        fs::create_dir_all(&dir).unwrap();
        fs::write(dir.join("rlog"), b"data").unwrap();
    }
    let mut catalog = Catalog::new(root.clone());
    let revision = catalog.segments(ROUTE, 0, 1, false).unwrap().revision;
    let plan = catalog.upload(ROUTE, &revision, true, &[], false).unwrap();
    let jobs = JobStore::memory();
    let submission = Submission {
        request_id: 1,
        key: 1,
        kind: JobKind::LogUpload,
        total: 3,
        cancelable: true,
    };
    let id = jobs.submit_bound(submission, [0; 32]).unwrap().job.job_id;
    jobs.start_bound(&id).unwrap();
    let batch = Batch {
        config: Arc::new(UploadConfig::loopback(None)),
        origin: address.clone(),
        address,
        meta: json!({"deviceId": "TESTDEVICE01"}),
        segments: plan.segments.into_iter().map(Arc::new).collect(),
        include_all: false,
    };
    Fixture {
        root,
        jobs,
        id,
        attempt: Attempt {
            batch,
            total_bytes: 12,
            progress: Mutex::default(),
        },
    }
}

impl Fixture {
    fn run(&self) -> Job {
        self.attempt.run(&self.jobs, &self.id).unwrap()
    }

    fn sent(&self) -> u64 {
        self.attempt.progress.lock().unwrap().transfer.bytes()
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.root);
    }
}

#[test]
fn a_failed_file_is_sent_once_more_and_never_a_third_time() {
    let (address, calls) = receiver(|calls| {
        let path = &calls.last().unwrap().path;
        if path.contains("--0/rlog") && count(calls, "--0/rlog") == 1 {
            return None;
        }
        Some(if path.contains("--1/rlog") { 500 } else { 200 })
    });
    let batch = fixture(address);
    let job = batch.run();
    assert_eq!((job.succeeded, job.failed), (2, 1));
    let calls = calls.lock().unwrap();
    for (index, sent) in [(0, 2), (1, 2), (2, 1)] {
        assert_eq!(count(&calls, &format!("--{index}/rlog")), sent);
    }
    // Only confirmed files count as sent.
    assert_eq!(batch.sent(), 8);
    let progress = batch.attempt.progress.lock().unwrap();
    let report = progress.share_text.as_deref().unwrap();
    assert!(report.ends_with(&format!("--2)\n- {ROUTE}--1 FAILED")));
}

#[test]
fn a_changed_address_gets_a_new_session() {
    // The receiver binds a session to the address that asked for it.
    let (address, calls) = receiver(|calls| {
        let Call { path, token } = calls.last().unwrap();
        let moved = count(calls, "/upload/") > 1;
        let refused = path.starts_with("PUT") && moved && token == "Bearer t1";
        Some(if refused { 403 } else { 200 })
    });
    let batch = fixture(address);
    assert_eq!(batch.run().succeeded, 3);
    let calls = calls.lock().unwrap();
    assert_eq!(count(&calls, "/session"), 2);
    assert_eq!(count(&calls, "/upload/"), 4);
}

#[test]
fn a_receiver_that_keeps_refusing_is_not_asked_for_endless_sessions() {
    let (address, calls) = receiver(|calls| {
        let refused = calls.last().unwrap().path.starts_with("PUT");
        Some(if refused { 401 } else { 200 })
    });
    assert_eq!(fixture(address).run().failed, 3);
    assert_eq!(count(&calls.lock().unwrap(), "/session"), 2);
}

#[test]
fn a_batch_waits_for_the_network_and_continues() {
    let lost = Mutex::new(None);
    let (address, calls) = receiver(move |calls| {
        if count(calls, "/upload/") < 2 {
            return Some(200);
        }
        let mut lost = lost.lock().unwrap();
        let since: &mut Instant = lost.get_or_insert_with(Instant::now);
        (since.elapsed() > Duration::from_millis(300)).then_some(200)
    });
    assert_eq!(fixture(address).run().succeeded, 3);
    assert_eq!(count(&calls.lock().unwrap(), "/upload/"), 4);
}

#[test]
fn a_lost_network_ends_the_batch_after_a_limit() {
    let (address, calls) = receiver(|calls| (count(calls, "/upload/") < 2).then_some(200));
    let batch = fixture(address);
    let started = Instant::now();
    let job = batch.run();
    assert_eq!((job.succeeded, job.failed), (1, 2));
    assert!(started.elapsed() >= Duration::from_millis(900));
    assert_eq!(count(&calls.lock().unwrap(), "/upload/"), 2);
    assert_eq!(batch.sent(), 4);
}

#[test]
fn cancel_works_while_waiting_for_the_network() {
    let (address, _) = receiver(|calls| (count(calls, "/upload/") < 2).then_some(200));
    let batch = fixture(address);
    let (jobs, id) = (batch.jobs.clone(), batch.id.clone());
    let cancel = thread::spawn(move || {
        thread::sleep(Duration::from_millis(300));
        jobs.request_cancel(&id).unwrap();
        Instant::now()
    });
    let job = batch.run();
    let asked = cancel.join().unwrap();
    assert_eq!((job.status, job.succeeded), (JobStatus::Canceled, 1));
    assert!(asked.elapsed() < Duration::from_millis(400));
}
