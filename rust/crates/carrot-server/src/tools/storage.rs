//! Allocated bytes on the data partition. Only aggregate counts leave the server.
use super::{service::Service, Reply};
use crate::{screenrecord::catalog::DIRECTORIES, Value};
use std::{
    collections::{HashMap, HashSet},
    fs, io,
    os::unix::{ffi::OsStrExt, fs::MetadataExt},
    path::{Path, PathBuf},
    sync::Arc,
    time::{Duration, Instant},
};
use tokio::sync::Mutex;

const TTL: Duration = Duration::from_secs(60);
pub(super) type Cache = Arc<Mutex<Option<(Instant, Value)>>>;

type Folders = [(&'static str, Vec<PathBuf>); 4];

pub(super) async fn snapshot(service: &Service) -> Reply {
    let paths = &service.config.paths;
    read(
        &service.storage,
        "/data".into(),
        [
            ("logs", vec![paths.logs.clone()]),
            ("screen", DIRECTORIES.map(PathBuf::from).into()),
            ("software", vec![paths.repository.clone()]),
            ("carrot", vec![paths.carrot.clone()]),
        ],
    )
    .await
}

async fn read(cache: &Cache, root: PathBuf, folders: Folders) -> Reply {
    // Queue requests before they enter the blocking pool. The worker keeps the
    // lock if a browser disconnects in the middle of a scan.
    let mut cache = Arc::clone(cache).lock_owned().await;
    let result = tokio::task::spawn_blocking(move || -> io::Result<Value> {
        let sizes = match &*cache {
            Some((time, sizes)) if time.elapsed() < TTL => sizes.clone(),
            _ => {
                let sizes = scan(&root, folders)?;
                *cache = Some((Instant::now(), sizes.clone()));
                sizes
            }
        };
        let stat = rustix::fs::statvfs(&root)?;
        Ok(Value::object([
            ("ok", Value::Bool(true)),
            (
                "free",
                Value::integer(stat.f_bavail.saturating_mul(stat.f_frsize)),
            ),
            (
                "total",
                Value::integer(stat.f_blocks.saturating_mul(stat.f_frsize)),
            ),
            ("sizes", sizes),
        ]))
    })
    .await;
    match result {
        Ok(Ok(value)) => Reply::ok(value),
        _ => Reply {
            status: 503,
            value: Value::object([("ok", Value::Bool(false))]),
        },
    }
}

fn scan(root: &Path, folders: Folders) -> io::Result<Value> {
    let device = fs::metadata(root)?.dev();
    let mut seen = HashSet::new();
    let mut totals = HashMap::new();
    for (name, mut paths) in folders {
        while let Some(path) = paths.pop() {
            let meta = match fs::symlink_metadata(&path) {
                Err(e) if e.kind() == io::ErrorKind::NotFound => continue,
                result => result?,
            };
            if meta.dev() != device || meta.is_symlink() || seen.contains(&meta.ino()) {
                continue;
            }
            if meta.is_dir() || meta.nlink() > 1 {
                seen.insert(meta.ino());
            }
            if meta.is_dir() {
                let entries = match fs::read_dir(&path) {
                    Err(e) if e.kind() == io::ErrorKind::NotFound => continue,
                    result => result?,
                };
                for entry in entries {
                    match entry {
                        Err(e) if e.kind() == io::ErrorKind::NotFound => continue,
                        result => paths.push(result?.path()),
                    }
                }
            }
            let video = name == "logs"
                && [".hevc", ".ts", ".mp4", ".mkv"]
                    .iter()
                    .any(|suffix| path.as_os_str().as_bytes().ends_with(suffix.as_bytes()));
            let kind = if video { "video" } else { name };
            *totals.entry(kind).or_insert(0u64) += meta.blocks() * 512;
        }
    }
    Ok(Value::object(
        ["logs", "screen", "software", "carrot", "video"]
            .map(|key| (key, Value::integer(totals.get(key).copied().unwrap_or(0)))),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::unix::fs::symlink;

    fn folders(root: &Path) -> Folders {
        ["logs", "screen", "software", "carrot"].map(|name| (name, vec![root.join(name)]))
    }

    #[test]
    fn counts_allocated_blocks_once_and_only_splits_video_in_drive_logs() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path();
        let logs = root.join("logs");
        let screen = root.join("screen");
        let software = root.join("software");
        for path in [&logs, &screen, &software] {
            fs::create_dir(path).unwrap();
        }
        let allocated = |p: &Path| fs::metadata(p).unwrap().blocks() * 512;
        let mut video = 0;
        for ext in ["hevc", "ts", "mp4", "mkv"] {
            let file = logs.join(format!("camera.{ext}"));
            fs::write(&file, [1; 4096]).unwrap();
            video += allocated(&file);
        }
        let sparse = logs.join("rlog");
        fs::File::create(&sparse).unwrap().set_len(1 << 24).unwrap();
        fs::hard_link(logs.join("camera.hevc"), software.join("duplicate")).unwrap();
        symlink(root, logs.join("cycle")).unwrap();
        fs::write(screen.join("preview.mp4"), [1; 4096]).unwrap();
        let mut paths = folders(root);
        paths[1].1.push(screen.clone());
        let sizes = scan(root, paths).unwrap();
        assert_eq!(
            sizes,
            Value::object([
                (
                    "logs",
                    Value::integer(allocated(&logs) + allocated(&sparse))
                ),
                (
                    "screen",
                    Value::integer(allocated(&screen) + allocated(&screen.join("preview.mp4")))
                ),
                ("software", Value::integer(allocated(&software))),
                ("carrot", Value::integer(0)),
                ("video", Value::integer(video)),
            ])
        );
    }

    #[tokio::test]
    async fn caches_sizes_for_one_minute_but_checks_capacity_on_every_request() {
        assert!(super::super::http::matches("/api/tools/storage"));
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path().to_owned();
        let cache = Cache::default();
        let get = || read(&cache, root.clone(), folders(&root));
        let first = get().await;
        assert_eq!(first.status, 200);
        assert_eq!(first.value.get("ok"), &Value::Bool(true));
        let stat = rustix::fs::statvfs(&root).unwrap();
        assert_eq!(
            first.value.get("total"),
            &Value::integer(stat.f_blocks * stat.f_frsize)
        );
        assert!(first.value.get("free").int().is_ok());
        let logs = root.join("logs");
        fs::create_dir(&logs).unwrap();
        fs::write(logs.join("fcamera.hevc"), [1; 4096]).unwrap();
        assert_eq!(get().await.value.get("sizes"), first.value.get("sizes"));
        cache.lock().await.as_mut().unwrap().0 -= TTL;
        let current = get().await;
        assert_ne!(current.value.get("sizes"), first.value.get("sizes"));
        dir.close().unwrap();
        let missing = get().await;
        assert_eq!(missing.status, 503);
        assert_eq!(missing.value, Value::object([("ok", Value::Bool(false))]));
    }
}
