use axum::body::Bytes;
use std::{
    collections::VecDeque, fs::File, os::unix::fs::MetadataExt, path::PathBuf, process::Stdio,
    sync::Mutex, time::Duration,
};
use tokio::{io::AsyncReadExt, process::Command, sync::Semaphore, time::timeout};

const CACHE_BYTES: usize = 8 * 1024 * 1024;
const CACHE_ITEMS: usize = 64;
const JPEG_LIMIT: usize = 512 * 1024;
const GIF_LIMIT: usize = 2 * 1024 * 1024;

#[derive(Debug, PartialEq, Eq)]
pub(crate) enum Error {
    Busy,
    Missing,
    Unavailable,
}

/// Force a known demuxer so a mislabeled playlist cannot open other files.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Format {
    Mov,
    Ts,
    Matroska,
    Avi,
    Hevc,
}

impl Format {
    fn demuxer(self) -> &'static str {
        match self {
            Self::Mov => "mov",
            Self::Ts => "mpegts",
            Self::Matroska => "matroska",
            Self::Avi => "avi",
            Self::Hevc => "hevc",
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
struct Key {
    device: u64,
    inode: u64,
    size: u64,
    modified: (i64, i64),
    changed: (i64, i64),
    format: Format,
    preview: bool,
}

impl Key {
    fn read(file: &File, format: Format, preview: bool) -> Result<Self, Error> {
        let meta = file.metadata().map_err(|_| Error::Unavailable)?;
        if !meta.is_file() || meta.len() == 0 || meta.nlink() == 0 {
            return Err(Error::Missing);
        }
        Ok(Self {
            device: meta.dev(),
            inode: meta.ino(),
            size: meta.len(),
            modified: (meta.mtime(), meta.mtime_nsec()),
            changed: (meta.ctime(), meta.ctime_nsec()),
            format,
            preview,
        })
    }
}

pub(crate) struct Media {
    executable: PathBuf,
    waiting: Semaphore,
    workers: Semaphore,
    cache: Mutex<VecDeque<(Key, Bytes)>>,
}

impl Media {
    pub(crate) fn new(executable: PathBuf) -> Self {
        Self {
            executable,
            waiting: Semaphore::new(16),
            workers: Semaphore::new(2),
            cache: Mutex::default(),
        }
    }

    fn cached(&self, key: Key) -> Option<Bytes> {
        let cache = self.cache.lock().ok()?;
        cache
            .iter()
            .find(|(k, _)| *k == key)
            .map(|(_, b)| b.clone())
    }

    fn remember(&self, key: Key, bytes: Bytes) {
        if let Ok(mut cache) = self.cache.lock() {
            cache.retain(|(k, _)| *k != key);
            cache.push_back((key, bytes));
            let mut total: usize = cache.iter().map(|(_, b)| b.len()).sum();
            while cache.len() > CACHE_ITEMS || total > CACHE_BYTES {
                if let Some((_, evicted)) = cache.pop_front() {
                    total -= evicted.len();
                }
            }
        }
    }

    pub(crate) async fn render(
        &self,
        file: File,
        format: Format,
        preview: bool,
    ) -> Result<Bytes, Error> {
        let key = Key::read(&file, format, preview)?;
        if let Some(bytes) = self.cached(key) {
            return Ok(bytes);
        }

        // Let a pageful of lazy images queue, but bound open files and wait time.
        let waiting = self.waiting.try_acquire().map_err(|_| Error::Busy)?;
        let _worker = timeout(Duration::from_secs(5), self.workers.acquire())
            .await
            .map_err(|_| Error::Busy)?
            .map_err(|_| Error::Unavailable)?;
        drop(waiting);
        if key != Key::read(&file, format, preview)? {
            return Err(Error::Missing);
        }
        if let Some(bytes) = self.cached(key) {
            return Ok(bytes);
        }

        let bytes = timeout(Duration::from_secs(8), async {
            let start = if preview { "1" } else { "2" };
            let result = self.convert(&file, key, start).await?;
            if !preview && result.is_empty() {
                // A short final segment may end before the usual thumbnail time.
                return self.convert(&file, key, "0").await;
            }
            Ok(result)
        })
        .await
        .map_err(|_| Error::Unavailable)??;
        if bytes.is_empty() {
            return Err(Error::Unavailable);
        }
        if key != Key::read(&file, format, preview)? {
            return Err(Error::Missing);
        }
        self.remember(key, bytes.clone());
        Ok(bytes)
    }

    async fn convert(&self, file: &File, key: Key, start: &str) -> Result<Bytes, Error> {
        // Reopen the inherited descriptor for seekable input (including trailing
        // MP4 metadata). Never pass a recording path or allow playlist probing.
        let mut command = Command::new(&self.executable);
        command
            .env_clear()
            .stdin(file.try_clone().map_err(|_| Error::Unavailable)?)
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .kill_on_drop(true)
            .args(["-nostdin", "-hide_banner", "-loglevel", "error"])
            .args(["-max_alloc", "67108864", "-max_pixels", "8388608"])
            .args(["-filter_threads", "1", "-threads", "1"])
            .args(["-protocol_whitelist", "file"]);
        command.args(["-f", key.format.demuxer()]);
        if key.format == Format::Mov {
            command.args(["-enable_drefs", "0", "-use_absolute_path", "0"]);
        }
        command
            .args(["-i", "/proc/self/fd/0", "-map", "0:v:0", "-ss", start])
            .args(["-an", "-sn", "-dn", "-threads", "1"]);
        let limit = if key.preview {
            command
                .args(["-t", "2.4", "-frames:v", "10", "-loop", "0"])
                .args([
                    "-vf",
                    "fps=4,scale=360:360:flags=lanczos:force_original_aspect_ratio=decrease",
                ])
                .args(["-f", "gif"]);
            GIF_LIMIT
        } else {
            command
                .args([
                    "-frames:v",
                    "1",
                    "-vf",
                    "scale=640:640:force_original_aspect_ratio=decrease",
                ])
                .args(["-f", "mjpeg"]);
            JPEG_LIMIT
        };

        // The request owns the child. Disconnect, timeout or excess output
        // drops it immediately, including while reading a blocked pipe.
        let mut child = command
            .arg("pipe:1")
            .spawn()
            .map_err(|_| Error::Unavailable)?;
        let mut output = Vec::new();
        child
            .stdout
            .take()
            .ok_or(Error::Unavailable)?
            .take(limit as u64 + 1)
            .read_to_end(&mut output)
            .await
            .map_err(|_| Error::Unavailable)?;
        if output.len() > limit || !child.wait().await.is_ok_and(|status| status.success()) {
            return Err(Error::Unavailable);
        }
        let complete = if key.preview {
            output.starts_with(b"GIF89a") && output.ends_with(&[0x3b])
        } else {
            output.is_empty()
                || (output.starts_with(&[0xff, 0xd8, 0xff]) && output.ends_with(&[0xff, 0xd9]))
        };
        if !complete {
            return Err(Error::Unavailable);
        }
        Ok(Bytes::from(output.into_boxed_slice()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test(start_paused = true)]
    async fn cache_hits_bypass_load_but_other_formats_and_revisions_wait() {
        let media = Media::new(PathBuf::new());
        let file = File::open(std::env::current_exe().unwrap()).unwrap();
        let key = Key::read(&file, Format::Mov, false).unwrap();
        let bytes = Bytes::from_static(b"cached");
        media.remember(key, bytes.clone());
        let mut changed = key;
        changed.modified.1 ^= 1;
        assert!(media.cached(changed).is_none());

        let _occupied = media.workers.acquire_many(2).await.unwrap();
        assert_eq!(
            media
                .render(file.try_clone().unwrap(), Format::Mov, false)
                .await,
            Ok(bytes)
        );
        assert_eq!(
            media
                .render(file.try_clone().unwrap(), Format::Mov, true)
                .await,
            Err(Error::Busy)
        );
        assert_eq!(
            media.render(file, Format::Ts, false).await,
            Err(Error::Busy)
        );
    }

    #[test]
    fn full_previews_evict_older_results_by_byte_budget() {
        let media = Media::new(PathBuf::new());
        let file = File::open(std::env::current_exe().unwrap()).unwrap();
        let first = Key::read(&file, Format::Ts, true).unwrap();
        let bytes = Bytes::from(vec![0; GIF_LIMIT]);
        let mut key = first;
        for offset in 0..=CACHE_BYTES / GIF_LIMIT {
            key.inode = first.inode.wrapping_add(offset as u64);
            media.remember(key, bytes.clone());
        }
        assert!(media.cached(first).is_none());
        assert!(media.cached(key).is_some());
    }
}
