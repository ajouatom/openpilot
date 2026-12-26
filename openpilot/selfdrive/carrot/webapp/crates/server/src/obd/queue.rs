//! File IPC with obdd. Only the daemon owns the dongle and the queue directory.
//! All names are constants or generated here, relative to one pinned directory.
use super::Failure;
use carrot_platform::lock_exclusive;
use carrot_protocol::obd::ObdReply;
use rustix::{
    fs::{AtFlags, Dir, Mode, OFlags, linkat, open, openat, renameat, statat, unlinkat},
    io::Errno,
};
use serde_json::{Value, json};
use std::{
    collections::HashMap,
    fs::File,
    io::{Read, Write},
    os::unix::fs::MetadataExt,
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
    time::{Duration, SystemTime, UNIX_EPOCH},
};
use tokio::{
    task::spawn_blocking,
    time::{Instant, sleep, timeout},
};

/// Three times longer than any request waits for its answer.
const LATE: Duration = Duration::from_secs(60);
const LIVE_LIMIT: u64 = 256 * 1024;
const WATCH: &str = "watch.json";
const READ: OFlags = OFlags::RDONLY
    .union(OFlags::CLOEXEC)
    .union(OFlags::NOFOLLOW)
    .union(OFlags::NONBLOCK)
    .union(OFlags::NOCTTY);

pub(super) struct Queue {
    root: PathBuf,
    wait: Duration,
    /// When each answer file was first noticed. File times follow a clock that can jump.
    seen: Arc<Mutex<HashMap<String, Instant>>>,
}

fn unavailable<T>(_: T) -> Failure {
    Failure::Unavailable
}

fn directory(root: &Path) -> Result<File, Failure> {
    open(root, READ | OFlags::DIRECTORY, Mode::empty())
        .map(File::from)
        .map_err(|error| match error {
            Errno::NOENT => Failure::Missing,
            _ => Failure::Unavailable,
        })
}

struct Document {
    bytes: Vec<u8>,
    modified: SystemTime,
}

impl Document {
    fn json(&self) -> Result<Value, Failure> {
        serde_json::from_slice(&self.bytes).map_err(unavailable)
    }
}

// obdd publishes with os.replace. Read one bounded version through its handle
// even when the next live sample arrives while decoding this one.
fn read(dir: &File, name: &str, limit: u64) -> Result<Option<Document>, Failure> {
    let file = match openat(dir, name, READ, Mode::empty()) {
        Err(Errno::NOENT) => return Ok(None),
        result => File::from(result.map_err(unavailable)?),
    };
    let meta = file.metadata().map_err(unavailable)?;
    if !meta.is_file() || meta.nlink() > 1 || meta.len() > limit {
        return Err(Failure::Unavailable);
    }
    let mut bytes = Vec::with_capacity(meta.len() as usize);
    file.take(limit + 1)
        .read_to_end(&mut bytes)
        .map_err(unavailable)?;
    if bytes.len() as u64 != meta.len() {
        return Err(Failure::Unavailable);
    }
    Ok(Some(Document {
        bytes,
        modified: meta.modified().map_err(unavailable)?,
    }))
}

fn publish(dir: &File, name: &str, value: &Value) -> Result<(), Failure> {
    let temp = format!(".obd-{:016x}.tmp", getrandom::u64().map_err(unavailable)?);
    let flags = OFlags::WRONLY | OFlags::CREATE | OFlags::EXCL | OFlags::CLOEXEC | OFlags::NOFOLLOW;
    let mut file =
        File::from(openat(dir, &temp, flags, Mode::RUSR | Mode::WUSR).map_err(unavailable)?);
    let result = (|| {
        file.write_all(&serde_json::to_vec(value).map_err(unavailable)?)
            .map_err(unavailable)?;
        if name == WATCH {
            renameat(dir, &temp, dir, name).map_err(unavailable)
        } else {
            // A request must never replace another producer's command.
            linkat(dir, &temp, dir, name, AtFlags::empty()).map_err(unavailable)
        }
    })();
    if name != WATCH || result.is_err() {
        let _ = unlinkat(dir, &temp, AtFlags::empty());
    }
    result
}

fn heartbeat(root: &Path, owner: &str, ecu: Option<u16>) -> Result<(), Failure> {
    let dir = match directory(root) {
        Err(Failure::Missing) if ecu.is_none() => return Ok(()),
        result => result?,
    };
    lock_exclusive(&dir, Duration::from_millis(500)).map_err(unavailable)?;
    if let Some(current) = read(&dir, WATCH, 4096)? {
        let ours = current
            .json()
            .is_ok_and(|v| v["owner"].as_str() == Some(owner));
        if ecu.is_none() {
            if ours {
                unlinkat(&dir, WATCH, AtFlags::empty()).map_err(unavailable)?;
            }
            return Ok(());
        }
        // Respect legacy ownerless heartbeats until obdd's mtime TTL too. One from the
        // future was written before the clock was set back, not by a live owner.
        let fresh = |age| age < Duration::from_secs(30);
        if !ours && current.modified.elapsed().is_ok_and(fresh) {
            return Err(Failure::Conflict);
        }
    }
    if let Some(ecu) = ecu {
        publish(&dir, WATCH, &json!({"owner": owner, "ecu": ecu}))?;
    }
    Ok(())
}

/// An answer that came after its request gave up stays until someone removes it.
fn remove_late(dir: &File, seen: &mut HashMap<String, Instant>) {
    let Ok(entries) = Dir::read_from(dir) else {
        return;
    };
    let mut kept = HashMap::new();
    for entry in entries.flatten() {
        let Some((name, id)) = entry
            .file_name()
            .to_str()
            .ok()
            .and_then(|name| Some((name, name.strip_prefix("res_")?.strip_suffix(".json")?)))
        else {
            continue;
        };
        if id.len() != 20 || !id.bytes().all(|b| b.is_ascii_hexdigit()) {
            continue;
        }
        let since = seen.get(name).copied().unwrap_or_else(Instant::now);
        if since.elapsed() >= LATE {
            let _ = unlinkat(dir, name, AtFlags::empty());
        } else {
            kept.insert(name.to_owned(), since);
        }
    }
    *seen = kept;
}

struct Pending {
    dir: Arc<File>,
    id: String,
    request: String,
}

impl Drop for Pending {
    fn drop(&mut self) {
        // Also runs when the HTTP task or a spawn_blocking result is dropped.
        // Once obdd has claimed the file, the read can no longer be withdrawn.
        let _ = unlinkat(&self.dir, &self.request, AtFlags::empty());
    }
}

impl Pending {
    fn enqueue(root: &Path, ecu: u16, req: &str) -> Result<Self, Failure> {
        let dir = Arc::new(directory(root)?);
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_err(unavailable)?
            .as_nanos();
        let suffix = getrandom::u32().map_err(unavailable)? as u16;
        let id = format!("{nanos:016x}{suffix:04x}");
        let request = format!("req_{id}.json");
        if !matches!(
            statat(&dir, format!("res_{id}.json"), AtFlags::SYMLINK_NOFOLLOW),
            Err(Errno::NOENT)
        ) {
            return Err(Failure::Unavailable);
        }
        publish(&dir, &request, &json!({"ecu": ecu, "req": req}))?;
        Ok(Self { dir, id, request })
    }

    async fn wait(&self) -> Result<ObdReply, Failure> {
        loop {
            let dir = self.dir.clone();
            let name = format!("res_{}.json", self.id);
            let result = spawn_blocking(move || {
                let doc = read(&dir, &name, 64 * 1024)?;
                if doc.is_some() {
                    unlinkat(&dir, &name, AtFlags::empty()).map_err(unavailable)?;
                }
                Ok::<_, Failure>(doc)
            })
            .await
            .map_err(unavailable)??;
            if let Some(doc) = result {
                return reply(&self.id, &doc.json()?);
            }
            sleep(Duration::from_millis(100)).await;
        }
    }
}

fn reply(id: &str, value: &Value) -> Result<ObdReply, Failure> {
    if value["id"].as_str() != Some(id) {
        return Err(Failure::Unavailable);
    }
    let ok = value["ok"].as_bool().ok_or(Failure::Unavailable)?;
    let mut reply = ObdReply {
        ok,
        hex: String::new(),
        error: String::new(),
    };
    if ok {
        let hex = value["hex"].as_str().ok_or(Failure::Unavailable)?;
        if hex.len() > 8192
            || !hex.len().is_multiple_of(2)
            || !hex.bytes().all(|b| b.is_ascii_hexdigit())
        {
            return Err(Failure::Unavailable);
        }
        reply.hex = hex.to_ascii_uppercase();
    } else {
        // Errors can contain arbitrary ELM text, filenames or exception details.
        // Forward only known diagnostic categories and the two-digit NRC.
        let error = value["error"].as_str().ok_or(Failure::Unavailable)?;
        reply.error = if error == "응답 없음" {
            "no_data".into()
        } else if error.starts_with("동글 연결 안 됨") {
            "disconnected".into()
        } else if let Some((code, _)) = error.strip_prefix("거부 ").and_then(|s| s.split_once(':'))
            && code.len() == 2
            && code.bytes().all(|b| b.is_ascii_hexdigit())
        {
            format!("negative_{}", code.to_ascii_uppercase())
        } else {
            "unknown".into()
        };
    }
    Ok(reply)
}

impl Queue {
    pub(super) fn new(root: PathBuf) -> Self {
        Self {
            root,
            wait: Duration::from_secs(20),
            seen: Default::default(),
        }
    }

    pub(super) async fn live(&self) -> Result<Option<Value>, Failure> {
        let root = self.root.clone();
        spawn_blocking(move || {
            let dir = match directory(&root) {
                Err(Failure::Missing) => return Ok(None),
                result => result?,
            };
            let Some(doc) = read(&dir, "live.json", LIVE_LIMIT)? else {
                return Ok(None);
            };
            let live = doc.json()?;
            let now = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map_err(unavailable)?
                .as_secs_f64();
            Ok(live["time"]
                .as_f64()
                .is_some_and(|stamp| (0.0..5.0).contains(&(now - stamp)))
                .then_some(live))
        })
        .await
        .map_err(unavailable)?
    }

    pub(super) async fn watch(&self, owner: &str, ecu: Option<u16>) -> Result<(), Failure> {
        if owner.len() != 32 || !owner.bytes().all(|b| b.is_ascii_hexdigit()) {
            return Err(Failure::Invalid);
        }
        let root = self.root.clone();
        let owner = owner.to_owned();
        spawn_blocking(move || heartbeat(&root, &owner, ecu))
            .await
            .map_err(unavailable)?
    }

    /// Called only after the host's catalog and freshness checks.
    pub(super) async fn ask(&self, ecu: u16, req: &str) -> Result<ObdReply, Failure> {
        let root = self.root.clone();
        let req = req.to_owned();
        let seen = self.seen.clone();
        let pending = spawn_blocking(move || {
            let pending = Pending::enqueue(&root, ecu, &req)?;
            remove_late(&pending.dir, &mut seen.lock().unwrap());
            Ok(pending)
        })
        .await
        .map_err(unavailable)??;
        timeout(self.wait, pending.wait())
            .await
            .map_err(|_| Failure::Timeout)?
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{fs, os::unix::fs::symlink};

    const A: &str = "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa";
    const B: &str = "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb";

    struct Fixture(PathBuf);

    impl Fixture {
        fn new() -> Self {
            let path =
                std::env::temp_dir().join(format!("carrot-obd-{:016x}", getrandom::u64().unwrap()));
            fs::create_dir(&path).unwrap();
            Self(path)
        }

        fn queue(&self) -> Queue {
            Queue::new(self.0.clone())
        }

        async fn request(&self) -> PathBuf {
            timeout(Duration::from_secs(2), async {
                loop {
                    for item in fs::read_dir(&self.0).unwrap() {
                        let item = item.unwrap();
                        if item.file_name().as_encoded_bytes().starts_with(b"req_") {
                            return item.path();
                        }
                    }
                    sleep(Duration::from_millis(5)).await;
                }
            })
            .await
            .unwrap()
        }
    }

    impl Drop for Fixture {
        fn drop(&mut self) {
            fs::remove_dir_all(&self.0).unwrap();
        }
    }

    #[tokio::test]
    async fn live_is_read_only_bounded_and_uses_daemon_wall_time() {
        let root = Fixture::new();
        let missing = root.0.join("missing");
        assert!(Queue::new(missing.clone()).live().await.unwrap().is_none());
        assert!(!missing.exists());
        let queue = root.queue();
        let path = root.0.join("live.json");
        let now = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_secs_f64();
        for (stamp, fresh) in [(now, true), (now - 5.0, false), (now + 60.0, false)] {
            fs::write(&path, json!({"time": stamp}).to_string()).unwrap();
            assert_eq!(queue.live().await.unwrap().is_some(), fresh);
        }
        File::create(&path)
            .unwrap()
            .set_len(LIVE_LIMIT + 1)
            .unwrap();
        assert!(matches!(queue.live().await, Err(Failure::Unavailable)));
        fs::remove_file(&path).unwrap();
        fs::write(root.0.join("other"), json!({"time": now}).to_string()).unwrap();
        symlink("other", &path).unwrap();
        assert!(matches!(queue.live().await, Err(Failure::Unavailable)));
        symlink("other", root.0.join(WATCH)).unwrap();
        assert!(matches!(
            queue.watch(A, Some(0x7E4)).await,
            Err(Failure::Unavailable)
        ));
    }

    #[tokio::test]
    async fn heartbeat_renews_expires_and_does_not_clear_another_tab() {
        let root = Fixture::new();
        let path = root.0.join(WATCH);
        let first = root.queue();
        let other = root.queue();
        first.watch(A, Some(0x7E4)).await.unwrap();
        first.watch(A, Some(0x7A0)).await.unwrap();
        assert!(matches!(
            other.watch(B, Some(0x7E4)).await,
            Err(Failure::Conflict)
        ));
        other.watch(B, None).await.unwrap();
        let doc = || serde_json::from_slice::<Value>(&fs::read(&path).unwrap()).unwrap();
        assert_eq!(doc(), json!({"ecu": 0x7A0, "owner": A}));
        File::open(&path).unwrap().set_modified(UNIX_EPOCH).unwrap();
        other.watch(B, Some(0x7E4)).await.unwrap();
        first.watch(A, None).await.unwrap();
        assert_eq!(doc(), json!({"ecu": 0x7E4, "owner": B}));
        other.watch(B, None).await.unwrap();
        assert!(!path.exists());
    }

    #[tokio::test]
    async fn a_heartbeat_from_before_the_clock_went_back_is_expired() {
        let root = Fixture::new();
        let queue = root.queue();
        queue.watch(A, Some(0x7E4)).await.unwrap();
        File::open(root.0.join(WATCH))
            .unwrap()
            .set_modified(SystemTime::now() + Duration::from_secs(3600))
            .unwrap();
        queue.watch(B, Some(0x7E4)).await.unwrap();
    }

    #[tokio::test]
    async fn mock_daemon_receives_one_read_and_only_a_matching_payload_is_returned() {
        let root = Fixture::new();
        let queue = root.queue();
        let (answer, ()) = tokio::join!(queue.ask(0x7E4, "220101"), async {
            let path = root.request().await;
            let id = path
                .file_stem()
                .unwrap()
                .to_str()
                .unwrap()
                .strip_prefix("req_")
                .unwrap();
            assert_eq!(id.len(), 20);
            assert!(id.bytes().all(|b| b.is_ascii_hexdigit()));
            let data: Value = serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
            assert_eq!(data, json!({"ecu": 0x7E4, "req": "220101"}));
            fs::remove_file(&path).unwrap();
            let temp = root.0.join(".result.tmp");
            fs::write(
                &temp,
                json!({"id": id, "ok": true, "hex": "1a02", "raw": "hidden"}).to_string(),
            )
            .unwrap();
            fs::rename(temp, root.0.join(format!("res_{id}.json"))).unwrap();
        });
        let answer = answer.unwrap();
        assert!(answer.ok && answer.error.is_empty());
        assert_eq!(answer.hex, "1A02");
        assert_eq!(fs::read_dir(&root.0).unwrap().count(), 0);
        assert!(reply(A, &json!({"id": B,"ok": true,"hex": "AA"})).is_err());
        assert!(reply(A, &json!({"id": A,"ok": true,"hex": "FX"})).is_err());
        let error = reply(A, &json!({"id": A,"ok": false,"error": "거부 31: secret"})).unwrap();
        assert_eq!(error.error, "negative_31");
        let error = reply(A, &json!({"id": A,"ok": false,"error": "/secret/file"})).unwrap();
        assert_eq!(error.error, "unknown");
    }

    // Paused time also proves that file times, which follow the wall clock, are not used.
    #[tokio::test(start_paused = true)]
    async fn late_answers_nobody_waits_for_are_removed_after_a_minute() {
        let root = Fixture::new();
        let mut queue = root.queue();
        queue.wait = Duration::from_millis(25);
        let put = |id: &str, modified| {
            let path = root.0.join(format!("res_{id}.json"));
            fs::write(&path, "{}").unwrap();
            File::open(&path).unwrap().set_modified(modified).unwrap();
            path
        };
        let hour = Duration::from_secs(3600);
        let old = put("17a0000000000000beef", UNIX_EPOCH);
        let future = put("17a0000000000001beef", SystemTime::now() + hour);
        let foreign = put("other", UNIX_EPOCH);
        assert!(queue.ask(0x7E4, "220101").await.is_err());
        // Another live request may still collect these.
        assert!(old.exists() && future.exists());
        tokio::time::advance(Duration::from_secs(61)).await;
        let fresh = put("17a0000000000002beef", UNIX_EPOCH);
        assert!(queue.ask(0x7E4, "220101").await.is_err());
        assert!(!old.exists() && !future.exists());
        assert!(fresh.exists() && foreign.exists());
    }

    #[tokio::test]
    async fn timeout_and_cancel_retract_unclaimed_requests() {
        let root = Fixture::new();
        let mut queue = root.queue();
        queue.wait = Duration::from_millis(25);
        assert!(matches!(
            queue.ask(0x7E4, "220101").await,
            Err(Failure::Timeout)
        ));
        assert_eq!(fs::read_dir(&root.0).unwrap().count(), 0);
        let queue = root.queue();
        let task = tokio::spawn(async move { queue.ask(0x7E4, "220101").await });
        let path = root.request().await;
        task.abort();
        assert!(task.await.is_err());
        assert!(!path.exists());
    }
}
