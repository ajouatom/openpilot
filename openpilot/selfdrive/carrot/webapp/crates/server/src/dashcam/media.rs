use axum::body::Bytes;
use std::{
    collections::VecDeque,
    fs::File,
    io::{Read, Write},
    os::{fd::AsRawFd, unix::fs::MetadataExt},
    path::{Path, PathBuf},
    process::Stdio,
    sync::Mutex,
    time::Duration,
};
use tokio::{io::AsyncReadExt, process::Command, sync::Semaphore, time::timeout};

const CACHE_BYTES: usize = 8 * 1024 * 1024;
const CACHE_ITEMS: usize = 256;
const JPEG_LIMIT: usize = 512 * 1024;
const CLIP_LIMIT: usize = 2 * 1024 * 1024;
// A one-minute qcamera is a few MiB. The copy lives in memory, never on the recording disk.
const VIDEO_LIMIT: u64 = 128 * 1024 * 1024;
const VIDEO_ITEMS: usize = 4;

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

    /// The recording is the child's standard input, under a name it can seek.
    fn input(self, command: &mut Command) {
        command.args(["-f", self.demuxer()]);
        if self == Self::Mov {
            command.args(["-enable_drefs", "0", "-use_absolute_path", "0"]);
        }
        command.args(["-i", "/proc/self/fd/0"]);
    }
}

/// The system's own program, or the package inside the comma's Python. Its real
/// binary starts at once. The command that pip makes runs Python first.
pub fn ffmpeg(system: &Path) -> Option<PathBuf> {
    let venv = system.join("usr/local/venv");
    let packaged = std::fs::read_dir(venv.join("lib"))
        .into_iter()
        .flatten()
        .flatten()
        .map(|python| {
            python
                .path()
                .join("site-packages/ffmpeg/install/bin/ffmpeg")
        });
    ["usr/bin/ffmpeg", "usr/local/bin/ffmpeg"]
        .map(|path| system.join(path))
        .into_iter()
        .chain(packaged)
        .chain([venv.join("bin/ffmpeg")])
        .find(|path| {
            path.metadata()
                .is_ok_and(|meta| meta.is_file() && meta.mode() & 0o111 != 0)
        })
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
    remuxing: Semaphore,
    videos: Mutex<VecDeque<(Key, File, u64)>>,
}

/// Never on the recording disk, and gone with its last reader.
fn memory() -> Result<File, Error> {
    use rustix::fs::{MemfdFlags, memfd_create};
    memfd_create("dashcam-video", MemfdFlags::CLOEXEC)
        .map(File::from)
        .map_err(|_| Error::Unavailable)
}

/// Every reader needs its own offset, so a shared descriptor is reopened, never duplicated.
fn reopen(file: &File) -> Result<File, Error> {
    File::open(format!("/proc/self/fd/{}", file.as_raw_fd())).map_err(|_| Error::Unavailable)
}

impl Media {
    pub(crate) fn new(executable: PathBuf) -> Self {
        Self {
            executable,
            waiting: Semaphore::new(16),
            workers: Semaphore::new(2),
            cache: Mutex::default(),
            remuxing: Semaphore::new(1),
            videos: Mutex::default(),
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

    fn remuxed(&self, key: Key) -> Option<File> {
        let videos = self.videos.lock().ok()?;
        let (_, file, _) = videos.iter().find(|(k, _, _)| *k == key)?;
        reopen(file).ok()
    }

    /// Change only the container of a TS recording, keeping its audio track.
    pub(crate) async fn remux(&self, file: File) -> Result<File, Error> {
        let key = Key::read(&file, Format::Ts, false)?;
        if let Some(video) = self.remuxed(key) {
            return Ok(video);
        }
        if key.size > VIDEO_LIMIT {
            return Err(Error::Unavailable);
        }
        let _worker = timeout(Duration::from_secs(20), self.remuxing.acquire())
            .await
            .map_err(|_| Error::Busy)?
            .map_err(|_| Error::Unavailable)?;
        // A seek repeats the request while the first conversion may still be running.
        if let Some(video) = self.remuxed(key) {
            return Ok(video);
        }
        let (output, size) = timeout(Duration::from_secs(30), async {
            match self.copy(&file, true).await {
                // Rare audio streams cannot be stored in MP4.
                Err(Error::Unavailable) => self.copy(&file, false).await,
                result => result,
            }
        })
        .await
        .map_err(|_| Error::Unavailable)??;
        if key != Key::read(&file, Format::Ts, false)? {
            return Err(Error::Missing);
        }
        let video = reopen(&output)?;
        if let Ok(mut videos) = self.videos.lock() {
            videos.push_back((key, output, size));
            let mut total: u64 = videos.iter().map(|(_, _, size)| size).sum();
            while videos.len() > VIDEO_ITEMS || total > VIDEO_LIMIT {
                match videos.pop_front() {
                    Some((_, _, size)) => total -= size,
                    None => break,
                }
            }
        }
        Ok(video)
    }

    async fn copy(&self, file: &File, audio: bool) -> Result<(File, u64), Error> {
        let streams: &[&str] = if audio { &["-map", "0:a:0?"] } else { &[] };
        self.mp4(file, Format::Ts, &[], streams, VIDEO_LIMIT).await
    }

    /// Two seconds to play under the pointer. The stream is copied, because the
    /// comma's own ffmpeg has neither a GIF encoder nor the fps filter.
    async fn clip(&self, file: &File, format: Format) -> Result<Bytes, Error> {
        let part = ["-ss", "1", "-t", "2.4"];
        // Without this a loop would pause until the first copied frame.
        let start = ["-avoid_negative_ts", "make_zero"];
        let limit = CLIP_LIMIT as u64;
        let (output, _) = self.mp4(file, format, &part, &start, limit).await?;
        // In memory already, so this does not wait for a disk.
        let mut bytes = Vec::new();
        reopen(&output)?
            .read_to_end(&mut bytes)
            .map_err(|_| Error::Unavailable)?;
        Ok(Bytes::from(bytes))
    }

    async fn mp4(
        &self,
        file: &File,
        format: Format,
        part: &[&str],
        options: &[&str],
        limit: u64,
    ) -> Result<(File, u64), Error> {
        let output = memory()?;
        let mut command = Command::new(&self.executable);
        command
            .env_clear()
            .stdin(file.try_clone().map_err(|_| Error::Unavailable)?)
            .stdout(output.try_clone().map_err(|_| Error::Unavailable)?)
            .stderr(Stdio::null())
            .kill_on_drop(true)
            .args(["-nostdin", "-hide_banner", "-loglevel", "error", "-y"])
            .args(["-max_alloc", "67108864", "-protocol_whitelist", "file"])
            // Before the input, so that the clip starts at a frame it can decode.
            .args(part);
        format.input(&mut command);
        let bytes = (limit + 1).to_string();
        let status = command
            .args(["-map", "0:v:0"])
            .args(options)
            .args(["-sn", "-dn", "-c", "copy", "-movflags", "+faststart"])
            .args(["-fs", &bytes, "-f", "mp4", "/proc/self/fd/1"])
            .status()
            .await
            .map_err(|_| Error::Unavailable)?;
        let size = output.metadata().map_err(|_| Error::Unavailable)?.len();
        if !status.success() || size == 0 || size > limit {
            return Err(Error::Unavailable);
        }
        Ok((output, size))
    }

    /// The rendered preview as a file, so a player can ask for parts of it.
    pub(crate) async fn preview(&self, file: File, format: Format) -> Result<File, Error> {
        let bytes = self.render(file, format, true).await?;
        let mut clip = memory()?;
        clip.write_all(&bytes).map_err(|_| Error::Unavailable)?;
        Ok(clip)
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
            if preview {
                return self.clip(&file, format).await;
            }
            let result = self.frame(&file, format, "2").await?;
            if result.is_empty() {
                // A short final segment may end before the usual thumbnail time.
                return self.frame(&file, format, "0").await;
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

    async fn frame(&self, file: &File, format: Format, start: &str) -> Result<Bytes, Error> {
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
        format.input(&mut command);
        command
            .args(["-map", "0:v:0", "-ss", start])
            .args(["-an", "-sn", "-dn", "-threads", "1", "-frames:v", "1"])
            .args(["-vf", "scale=640:640:force_original_aspect_ratio=decrease"])
            // The comma's own ffmpeg has the encoder but not the mjpeg muxer.
            .args(["-c:v", "mjpeg", "-f", "rawvideo"]);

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
            .take(JPEG_LIMIT as u64 + 1)
            .read_to_end(&mut output)
            .await
            .map_err(|_| Error::Unavailable)?;
        if output.len() > JPEG_LIMIT || !child.wait().await.is_ok_and(|status| status.success()) {
            return Err(Error::Unavailable);
        }
        let complete = output.is_empty()
            || (output.starts_with(&[0xff, 0xd8, 0xff]) && output.ends_with(&[0xff, 0xd9]));
        if !complete {
            return Err(Error::Unavailable);
        }
        Ok(Bytes::from(output.into_boxed_slice()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_packaged_program_is_used_only_without_a_system_one() {
        use std::os::unix::fs::PermissionsExt;
        let id = getrandom::u64().unwrap();
        let system = std::env::temp_dir().join(format!("carrot-ffmpeg-{id:016x}"));
        let put = |name: &str, mode| {
            let path = system.join(name);
            std::fs::create_dir_all(path.parent().unwrap()).unwrap();
            std::fs::write(&path, "").unwrap();
            std::fs::set_permissions(&path, PermissionsExt::from_mode(mode)).unwrap();
            path
        };
        assert_eq!(ffmpeg(&system), None);
        let wrapper = put("usr/local/venv/bin/ffmpeg", 0o755);
        assert_eq!(ffmpeg(&system), Some(wrapper));
        let packages = "usr/local/venv/lib/python3.12/site-packages/";
        let packaged = put(&format!("{packages}ffmpeg/install/bin/ffmpeg"), 0o755);
        assert_eq!(ffmpeg(&system), Some(packaged.clone()));
        put("usr/bin/ffmpeg", 0o644);
        assert_eq!(ffmpeg(&system), Some(packaged));
        let own = put("usr/bin/ffmpeg", 0o755);
        assert_eq!(ffmpeg(&system), Some(own));
        std::fs::remove_dir_all(system).unwrap();
    }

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
        let bytes = Bytes::from(vec![0; CLIP_LIMIT]);
        let mut key = first;
        for offset in 0..=CACHE_BYTES / CLIP_LIMIT {
            key.inode = first.inode.wrapping_add(offset as u64);
            media.remember(key, bytes.clone());
        }
        assert!(media.cached(first).is_none());
        assert!(media.cached(key).is_some());
    }
}
