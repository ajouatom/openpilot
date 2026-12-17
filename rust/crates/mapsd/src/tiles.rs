//! Hybrid tile storage. Tiles are kept on the device, per remote archive
//! version, so the map keeps working offline; with the network up, a tile is
//! fetched when the remote archive is newer than the stored copy (or, for a
//! version-less source such as Mapbox, when the copy is older than
//! `MAX_AGE`). carrot's mapsd used remote tiles only.
use crate::{policy::MapRetry, renderer::TileSource, Error};
use flate2::{write::GzEncoder, Compression};
use std::{
    fs,
    io::Write,
    path::{Path, PathBuf},
    sync::atomic::{AtomicU64, Ordering},
    time::{Duration, SystemTime},
};

static NEXT_WRITER: AtomicU64 = AtomicU64::new(0);

/// Refresh a version-less tile after this long.
pub const MAX_AGE: Duration = Duration::from_secs(30 * 24 * 3600);
/// Bytes kept on disk across versions; oldest files go first.
pub const STORE_LIMIT: u64 = 1 << 30;
/// The optional web preview gets a quarter of the model cache's disk budget.
const WEB_STORE_LIMIT: u64 = 256 << 20;
const WEB_TRIM_WRITES: u32 = 64;
const WEB_TRIM_HEADROOM: u64 = 16 << 20;
const WEB_TEMP_MAX_AGE: Duration = Duration::from_secs(5 * 60);
/// Maximum delay between remote attempts when the network stays down.
pub const OFFLINE_BACKOFF: f64 = 30.;

/// A remote archive.
pub trait Remote {
    /// Drop stale connections while preserving this source's retry schedule.
    fn reconnect(&mut self) {}
    /// The archive's current version (ETag/build); None for a source without one.
    fn version(&mut self) -> Result<Option<String>, Error>;
    /// The decompressed MVT, or None when the archive has no such tile.
    fn fetch(&mut self, z: u8, x: u64, y: u64) -> Result<Option<Vec<u8>>, Error>;
}

fn sanitize(version: &str) -> String {
    let clean: String = version
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .take(64)
        .collect();
    if clean.is_empty() {
        "unversioned".into()
    } else {
        clean
    }
}

pub struct HybridTiles<R: Remote> {
    root: PathBuf,
    read_only_fallback: Option<PathBuf>,
    remote: Option<R>,
    /// The remote version, refreshed hourly.
    version: Option<(String, f64)>,
    remote_retry: MapRetry,
    clock: Box<dyn FnMut() -> f64 + Send>,
    written: u64,
    writer: u64,
    web_cache: Option<WebCache>,
}

struct WebCache {
    remaining: u64,
    writes: u32,
    fetch_budget: Option<u8>,
}

impl<R: Remote> HybridTiles<R> {
    pub fn new(
        root: &Path,
        remote: Option<R>,
        clock: Box<dyn FnMut() -> f64 + Send>,
    ) -> Result<Self, Error> {
        fs::create_dir_all(root)?;
        let writer = NEXT_WRITER.fetch_add(1, Ordering::Relaxed);
        Ok(Self {
            root: root.to_owned(),
            read_only_fallback: None,
            remote,
            version: None,
            remote_retry: MapRetry::default(),
            clock,
            written: 0,
            writer,
            web_cache: None,
        })
    }

    pub fn new_web(
        model_root: &Path,
        remote: Option<R>,
        clock: Box<dyn FnMut() -> f64 + Send>,
    ) -> Result<Self, Error> {
        let root = model_root.with_file_name("stock-web-tiles");
        let mut tiles = Self::new(&root, remote, clock)?;
        tiles.read_only_fallback = Some(model_root.to_owned());
        tiles.web_cache = Some(WebCache {
            remaining: trim_web_cache(&root, WEB_STORE_LIMIT)?,
            writes: 0,
            fetch_budget: None,
        });
        Ok(tiles)
    }

    pub fn begin_display_frame(&mut self) {
        if let Some(cache) = &mut self.web_cache {
            cache.fetch_budget = Some(1);
        }
    }

    fn path(&self, version: &str, z: u8, x: u64, y: u64) -> PathBuf {
        self.root
            .join(sanitize(version))
            .join(format!("{z}_{x}_{y}.gz"))
    }

    /// The newest stored copy: (version dir, bytes or None for "no tile", age).
    fn stored(
        root: &Path,
        z: u8,
        x: u64,
        y: u64,
        refresh_legacy_gaps: bool,
    ) -> Option<(String, Option<Vec<u8>>, Duration)> {
        let filename = format!("{z}_{x}_{y}.gz");
        let mut candidates = Vec::new();
        for entry in fs::read_dir(root).ok()?.flatten() {
            let path = entry.path().join(&filename);
            if let Ok(modified) = path.metadata().and_then(|m| m.modified()) {
                candidates.push((modified, path));
            }
        }
        // A damaged newer download must not hide the last readable offline copy.
        candidates.sort_unstable_by_key(|(time, _)| std::cmp::Reverse(*time));
        candidates.into_iter().find_map(|(modified, path)| {
            let dir = path.parent()?.file_name()?.to_str()?;
            let raw = fs::read(&path).ok()?;
            let tile = if raw.is_empty() {
                // Older Mapbox 404s were stored as zero-byte gap markers.
                // Skip these even during a cooldown so renderers can retry them.
                if refresh_legacy_gaps && dir == "unversioned" {
                    return None;
                }
                None
            } else {
                Some(crate::pmtiles::gunzip(&raw, 16 << 20).ok()?)
            };
            let age = SystemTime::now()
                .duration_since(modified)
                .unwrap_or(Duration::MAX);
            Some((dir.to_owned(), tile, age))
        })
    }

    fn store(
        &mut self,
        version: &str,
        z: u8,
        x: u64,
        y: u64,
        tile: Option<&[u8]>,
    ) -> Result<(), Error> {
        let path = self.path(version, z, x, y);
        let bytes = match tile {
            None => Vec::new(), // a gap in a versioned archive
            Some(data) => {
                let mut encoder = GzEncoder::new(Vec::new(), Compression::fast());
                encoder.write_all(data)?;
                encoder.finish()?
            }
        };
        if let Some(cache) = &mut self.web_cache {
            let charge = web_charge(bytes.len() as u64);
            if charge > WEB_STORE_LIMIT {
                return Ok(());
            }
            if cache.writes >= WEB_TRIM_WRITES || charge > cache.remaining {
                let target = if charge > cache.remaining {
                    WEB_STORE_LIMIT.saturating_sub(charge.max(WEB_TRIM_HEADROOM))
                } else {
                    WEB_STORE_LIMIT
                };
                cache.remaining = trim_web_cache(&self.root, target)?;
                cache.writes = 0;
            }
            if charge > cache.remaining {
                return Ok(());
            }
            cache.remaining -= charge;
            cache.writes += 1;
            return self.replace_tile(&path, &bytes);
        }
        self.replace_tile(&path, &bytes)?;
        self.written += bytes.len() as u64;
        if self.written > 16 << 20 {
            self.written = 0;
            self.trim()?;
        }
        Ok(())
    }

    fn replace_tile(&self, path: &Path, bytes: &[u8]) -> Result<(), Error> {
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent)?;
        }
        let temporary = path.with_extension(format!("{}.{}.tmp", std::process::id(), self.writer));
        fs::write(&temporary, bytes)?;
        fs::rename(&temporary, path)?;
        Ok(())
    }

    /// Oldest files first until the store fits STORE_LIMIT.
    pub fn trim(&self) -> Result<(), Error> {
        let mut files = Vec::new();
        for dir in fs::read_dir(&self.root)?.flatten() {
            for file in fs::read_dir(dir.path()).into_iter().flatten().flatten() {
                if file.path().extension().is_some_and(|ext| ext == "tmp") {
                    continue;
                }
                if let Ok(meta) = file.metadata() {
                    let modified = meta.modified().unwrap_or(SystemTime::UNIX_EPOCH);
                    files.push((modified, meta.len(), file.path()));
                }
            }
        }
        let mut total: u64 = files.iter().map(|f| f.1).sum();
        files.sort();
        for (_, size, path) in files {
            if total <= STORE_LIMIT {
                break;
            }
            if fs::remove_file(&path).is_ok() {
                total -= size;
            }
        }
        for dir in fs::read_dir(&self.root)?.flatten() {
            let _ = fs::remove_dir(dir.path()); // only when empty
        }
        Ok(())
    }

    /// Rebuild the remote source and version state while keeping the disk cache.
    pub fn reset_remote(&mut self, remote: Option<R>) {
        self.remote = remote;
        self.version = None;
        self.remote_retry = MapRetry::default();
    }

    fn remote_failure(&mut self, error: &Error) {
        self.version = None;
        let (_, rebuild) = self.remote_retry.fail(error, (self.clock)());
        if rebuild {
            if let Some(remote) = &mut self.remote {
                remote.reconnect();
            }
        }
    }

    fn remote_version(&mut self, now: f64) -> Option<String> {
        if let Some((version, checked)) = &self.version {
            if now - checked < 3600. {
                return Some(version.clone());
            }
        }
        let remote = self.remote.as_mut()?;
        match remote.version() {
            Ok(version) => {
                let version = version.unwrap_or_else(|| "unversioned".into());
                self.version = Some((version.clone(), now));
                Some(version)
            }
            Err(error) => {
                self.remote_failure(&error);
                None
            }
        }
    }
}

fn web_charge(bytes: u64) -> u64 {
    const BLOCK: u64 = 4096;
    // Negative entries are zero-byte .gz files. Count them too so their
    // directory entries and inodes cannot grow without eviction.
    bytes.max(1).div_ceil(BLOCK) * BLOCK
}

/// Remove expired partial writes and evict the oldest tiles across versions.
/// Return the budget still available under WEB_STORE_LIMIT.
fn trim_web_cache(root: &Path, target: u64) -> std::io::Result<u64> {
    let now = SystemTime::now();
    let mut files = Vec::new();
    let mut dirs = Vec::new();
    let mut total = 0u64;
    for dir in fs::read_dir(root)? {
        let dir = dir?;
        if !dir.file_type()?.is_dir() {
            continue;
        }
        for file in fs::read_dir(dir.path())? {
            let file = file?;
            if !file.file_type()?.is_file() {
                continue;
            }
            let path = file.path();
            let meta = file.metadata()?;
            let modified = meta.modified().unwrap_or(SystemTime::UNIX_EPOCH);
            match path.extension().and_then(|ext| ext.to_str()) {
                Some("tmp") => {
                    if now.duration_since(modified).unwrap_or_default() >= WEB_TEMP_MAX_AGE
                        && fs::remove_file(&path).is_ok()
                    {
                        continue;
                    }
                    total += web_charge(meta.len());
                }
                Some("gz") => {
                    let charge = web_charge(meta.len());
                    total += charge;
                    files.push((modified, path, charge));
                }
                _ => {}
            }
        }
        dirs.push(dir.path());
    }
    files.sort_unstable();
    for (_, path, charge) in files {
        if total <= target {
            break;
        }
        if fs::remove_file(path).is_ok() {
            total -= charge;
        }
    }
    for dir in dirs {
        let _ = fs::remove_dir(dir);
    }
    Ok(WEB_STORE_LIMIT.saturating_sub(total))
}

impl<R: Remote> TileSource for HybridTiles<R> {
    fn tile(&mut self, z: u8, x: u64, y: u64) -> Result<Option<Vec<u8>>, Error> {
        let now = (self.clock)();
        let refresh_legacy_gaps = self.remote.is_some();
        let local = Self::stored(&self.root, z, x, y, refresh_legacy_gaps).or_else(|| {
            Self::stored(
                self.read_only_fallback.as_deref()?,
                z,
                x,
                y,
                refresh_legacy_gaps,
            )
        });
        let online = self.remote.is_some() && self.remote_retry.ready(now);
        let remote_version = if online {
            self.remote_version(now)
        } else {
            None
        };
        let fresh = match (&local, &remote_version) {
            (None, _) => false,
            (Some(_), None) => true, // offline or no remote: the stored copy is what we have
            (Some((dir, _, age)), Some(version)) => {
                *dir == sanitize(version) && (version != "unversioned" || *age < MAX_AGE)
            }
        };
        if fresh {
            return Ok(local.and_then(|l| l.1));
        }
        if let (Some(version), Some(remote)) = (remote_version, self.remote.as_mut()) {
            if let Some(budget) = self
                .web_cache
                .as_mut()
                .and_then(|cache| cache.fetch_budget.as_mut())
            {
                if *budget == 0 {
                    return local
                        .map(|(_, tile, _)| tile)
                        .ok_or_else(|| Error::Remote("display tile fetch deferred".into()));
                }
                *budget -= 1;
            }
            match remote.fetch(z, x, y) {
                Ok(tile) => {
                    self.remote_retry = MapRetry::default();
                    self.store(&version, z, x, y, tile.as_deref())?;
                    return Ok(tile);
                }
                Err(error) => {
                    // Archive::fetch may discard its handle after an ETag change.
                    // Refresh the version before storing bytes from the next open.
                    self.remote_failure(&error);
                }
            }
        }
        match local {
            Some((_, tile, _)) => Ok(tile),
            None => Err(Error::Remote("tile unavailable offline".into())),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{
        fs::{File, FileTimes},
        sync::{Arc, Mutex},
    };

    struct Fake {
        version: Arc<Mutex<Option<String>>>,
        online: Arc<Mutex<bool>>,
        fetches: Arc<Mutex<u32>>,
    }
    impl Remote for Fake {
        fn version(&mut self) -> Result<Option<String>, Error> {
            if !*self.online.lock().unwrap() {
                return Err(Error::Remote("offline".into()));
            }
            Ok(self.version.lock().unwrap().clone())
        }
        fn fetch(&mut self, _: u8, x: u64, _: u64) -> Result<Option<Vec<u8>>, Error> {
            if !*self.online.lock().unwrap() {
                return Err(Error::Remote("offline".into()));
            }
            *self.fetches.lock().unwrap() += 1;
            let tag = self.version.lock().unwrap().clone().unwrap_or_default();
            Ok((x != 9).then(|| tag.into_bytes()))
        }
    }

    #[test]
    fn a_corrupt_newer_tile_cannot_hide_a_readable_offline_version() -> Result<(), Error> {
        let root = std::env::temp_dir().join(format!("mapsd-fallback-{}", std::process::id()));
        fs::create_dir(&root)?;
        let mut tiles = HybridTiles::<Fake>::new(&root, None, Box::new(|| 0.))?;
        tiles.store("v1", 15, 1, 2, Some(b"roads"))?;
        tiles.store("v2", 15, 1, 2, Some(b"next"))?;
        let broken = tiles.path("v2", 15, 1, 2);
        fs::write(&broken, b"truncated")?;
        let future = SystemTime::now() + Duration::from_secs(5);
        fs::File::open(&broken)?.set_modified(future)?;
        assert_eq!(tiles.tile(15, 1, 2)?.unwrap(), b"roads");
        // A zero-byte marker is an intentional gap, not a corrupt gzip stream.
        fs::write(&broken, b"")?;
        fs::File::open(&broken)?.set_modified(future)?;
        assert_eq!(tiles.tile(15, 1, 2)?, None);
        fs::remove_dir_all(root)?;
        Ok(())
    }

    #[test]
    fn local_first_newer_remote_wins_and_offline_keeps_the_stored_copy() {
        let root = std::env::temp_dir().join(format!("mapsd-tiles-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        let version = Arc::new(Mutex::new(Some("v1".to_string())));
        let online = Arc::new(Mutex::new(true));
        let fetches = Arc::new(Mutex::new(0));
        let now = Arc::new(Mutex::new(0.0f64));
        let clock_now = now.clone();
        let fake = Fake {
            version: version.clone(),
            online: online.clone(),
            fetches: fetches.clone(),
        };
        let clock = Box::new(move || *clock_now.lock().unwrap());
        let mut tiles = HybridTiles::new(&root, Some(fake), clock).unwrap();
        assert_eq!(tiles.tile(15, 1, 2).unwrap().unwrap(), b"v1");
        assert_eq!(tiles.tile(15, 1, 2).unwrap().unwrap(), b"v1");
        assert_eq!(*fetches.lock().unwrap(), 1, "stored copy reused");
        assert_eq!(tiles.tile(15, 9, 2).unwrap(), None, "a gap is stored too");
        assert_eq!(tiles.tile(15, 9, 2).unwrap(), None);
        assert_eq!(*fetches.lock().unwrap(), 2);
        // A newer archive (after the hourly version check) replaces the tile.
        *version.lock().unwrap() = Some("v2".into());
        *now.lock().unwrap() = 4000.;
        assert_eq!(tiles.tile(15, 1, 2).unwrap().unwrap(), b"v2");
        // Offline: the stored copy is used; an unknown tile is unavailable.
        *online.lock().unwrap() = false;
        *now.lock().unwrap() = 9000.;
        assert_eq!(tiles.tile(15, 1, 2).unwrap().unwrap(), b"v2");
        assert!(tiles.tile(15, 5, 5).is_err());
        *online.lock().unwrap() = true;
        *now.lock().unwrap() += OFFLINE_BACKOFF;
        assert_eq!(tiles.tile(15, 5, 5).unwrap().unwrap(), b"v2");
        // Losing the handle between version checks can reopen a different build.
        *online.lock().unwrap() = false;
        assert!(tiles.tile(15, 6, 6).is_err());
        *version.lock().unwrap() = Some("v3".into());
        *online.lock().unwrap() = true;
        *now.lock().unwrap() += OFFLINE_BACKOFF;
        assert_eq!(tiles.tile(15, 6, 6).unwrap().unwrap(), b"v3");
        assert!(tiles.path("v3", 15, 6, 6).is_file());
        assert!(!tiles.path("v2", 15, 6, 6).exists());
        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn a_legacy_mapbox_gap_is_retried_and_cached_as_an_empty_tile() -> Result<(), Error> {
        let root = std::env::temp_dir().join(format!("mapsd-gap-{}", std::process::id()));
        let online = Arc::new(Mutex::new(false));
        let fetches = Arc::new(Mutex::new(0));
        let fake = Fake {
            version: Arc::new(Mutex::new(None)),
            online: online.clone(),
            fetches: fetches.clone(),
        };
        let now = Arc::new(Mutex::new(0.));
        let time = now.clone();
        let mut tiles =
            HybridTiles::new(&root, Some(fake), Box::new(move || *time.lock().unwrap()))?;
        tiles.store("unversioned", 15, 1, 2, None)?;
        tiles.store("unversioned", 15, 2, 2, Some(b"roads"))?;
        assert!(tiles.tile(15, 1, 2).is_err());
        assert_eq!(tiles.tile(15, 2, 2)?.as_deref(), Some(&b"roads"[..]));

        *online.lock().unwrap() = true;
        assert!(tiles.tile(15, 1, 2).is_err(), "still cooling down");
        *now.lock().unwrap() = 2.;
        assert_eq!(tiles.tile(15, 1, 2)?, Some(Vec::new()));
        assert_eq!(tiles.tile(15, 1, 2)?, Some(Vec::new()));
        assert_eq!(*fetches.lock().unwrap(), 1);

        tiles.reset_remote(None);
        assert_eq!(tiles.tile(15, 1, 2)?, Some(Vec::new()));
        assert_eq!(tiles.tile(15, 2, 2)?.as_deref(), Some(&b"roads"[..]));
        fs::remove_dir_all(root)?;
        Ok(())
    }

    #[test]
    fn web_rebuilds_a_stale_connection_without_discarding_the_cooldown() -> Result<(), Error> {
        struct Link(bool);
        impl Remote for Link {
            fn reconnect(&mut self) {
                self.0 = true;
            }
            fn version(&mut self) -> Result<Option<String>, Error> {
                Ok(None)
            }
            fn fetch(&mut self, _: u8, _: u64, _: u64) -> Result<Option<Vec<u8>>, Error> {
                if self.0 {
                    Ok(Some(vec![42]))
                } else {
                    Err(Error::Remote("stale".into()))
                }
            }
        }
        let root = std::env::temp_dir().join(format!("mapsd-web-reconnect-{}", std::process::id()));
        let now = Arc::new(Mutex::new(0.));
        let time = now.clone();
        let mut web = HybridTiles::new_web(
            &root.join("model"),
            Some(Link(false)),
            Box::new(move || *time.lock().unwrap()),
        )?;
        for at in [0., 2., 6., 14., 30., 59.99] {
            *now.lock().unwrap() = at;
            web.begin_display_frame();
            assert!(web.tile(15, 1, 2).is_err(), "t={at}");
            assert_eq!(web.remote.as_ref().unwrap().0, at >= 30.);
        }
        *now.lock().unwrap() = 60.;
        web.begin_display_frame();
        assert_eq!(web.tile(15, 1, 2)?, Some(vec![42]));
        fs::remove_dir_all(root)?;
        Ok(())
    }

    #[test]
    fn web_retries_at_two_then_four_seconds_and_resets_after_success() -> Result<(), Error> {
        let root = std::env::temp_dir().join(format!("mapsd-web-retry-{}", std::process::id()));
        let now = Arc::new(Mutex::new(0.));
        let time = now.clone();
        let online = Arc::new(Mutex::new(false));
        let fake = Fake {
            version: Arc::new(Mutex::new(None)),
            online: online.clone(),
            fetches: Arc::new(Mutex::new(0)),
        };
        let mut web = HybridTiles::new_web(
            &root.join("model"),
            Some(fake),
            Box::new(move || *time.lock().unwrap()),
        )?;
        for (at, connected, tile, success) in [
            (0., false, 1, false),
            (1.99, true, 1, false),
            (2., false, 1, false),
            (5.99, true, 1, false),
            (6., true, 1, true),
            (7., false, 2, false),
            (8., false, 1, true),
            (9., true, 2, true),
        ] {
            *now.lock().unwrap() = at;
            *online.lock().unwrap() = connected;
            web.begin_display_frame();
            assert_eq!(web.tile(15, tile, 2).is_ok(), success, "t={at}");
        }
        fs::remove_dir_all(root)?;
        Ok(())
    }

    #[test]
    fn web_refreshes_a_legacy_model_gap_within_its_own_cache_budget() -> Result<(), Error> {
        let root = std::env::temp_dir().join(format!("mapsd-web-gap-{}", std::process::id()));
        let model_root = root.join("model");
        let mut model = HybridTiles::<Fake>::new(&model_root, None, Box::new(|| 0.))?;
        model.store("unversioned", 15, 1, 2, None)?;
        let fetches = Arc::new(Mutex::new(0));
        let fake = Fake {
            version: Arc::new(Mutex::new(None)),
            online: Arc::new(Mutex::new(true)),
            fetches: fetches.clone(),
        };
        let mut web = HybridTiles::new_web(&model_root, Some(fake), Box::new(|| 0.))?;

        web.begin_display_frame();
        assert_eq!(web.tile(15, 2, 2)?, Some(Vec::new()));
        assert!(web.tile(15, 1, 2).is_err(), "frame fetch deferred");
        assert_eq!(*fetches.lock().unwrap(), 1);
        web.begin_display_frame();
        assert_eq!(web.tile(15, 1, 2)?, Some(Vec::new()));
        assert_eq!(web.tile(15, 1, 2)?, Some(Vec::new()));
        assert_eq!(*fetches.lock().unwrap(), 2);
        assert_eq!(model.tile(15, 1, 2)?, None);
        fs::remove_dir_all(root)?;
        Ok(())
    }

    #[test]
    fn web_tiles_can_read_the_model_store_but_only_write_and_trim_their_own() {
        let root = std::env::temp_dir().join(format!("mapsd-web-tiles-{}", std::process::id()));
        let model_root = root.join("model");
        let web_root = root.join("stock-web-tiles");
        let mut model = HybridTiles::<Fake>::new(&model_root, None, Box::new(|| 0.)).unwrap();
        model.store("v1", 15, 1, 2, Some(b"model")).unwrap();
        fs::create_dir_all(model_root.join("empty")).unwrap();
        fs::create_dir_all(web_root.join("empty")).unwrap();
        let mut web = HybridTiles::<Fake>::new_web(&model_root, None, Box::new(|| 0.)).unwrap();
        assert_eq!(web.tile(15, 1, 2).unwrap().unwrap(), b"model");
        web.store("v1", 15, 1, 2, Some(b"web")).unwrap();
        assert_eq!(web.tile(15, 1, 2).unwrap().unwrap(), b"web");
        assert_eq!(model.tile(15, 1, 2).unwrap().unwrap(), b"model");
        assert!(model_root.join("empty").is_dir());
        assert!(!web_root.join("empty").exists());
        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn web_cache_trims_on_start_and_budget_and_maintains_empty_tiles() {
        let root = std::env::temp_dir().join(format!("mapsd-web-budget-{}", std::process::id()));
        let model_root = root.join("model");
        let version = root.join("stock-web-tiles/v1");
        fs::create_dir_all(&version).unwrap();
        let age = SystemTime::now() - WEB_TEMP_MAX_AGE - Duration::from_secs(60);
        let old = |path: &Path, time| {
            let file = File::create(path).unwrap();
            file.set_times(FileTimes::new().set_modified(time)).unwrap();
            file
        };
        let stale = version.join("15_0_0.1.0.tmp");
        old(&stale, age);
        let gap = version.join("15_1_0.gz");
        old(&gap, age);
        let recent = version.join("15_2_0.gz");
        // A sparse tile takes up the entire accounting budget.
        File::create(&recent)
            .unwrap()
            .set_len(WEB_STORE_LIMIT)
            .unwrap();
        let mut web = HybridTiles::<Fake>::new_web(&model_root, None, Box::new(|| 0.)).unwrap();
        assert!(!stale.exists());
        assert!(!gap.exists(), "empty tiles count toward the budget");
        assert!(recent.exists(), "startup evicts the oldest tile first");

        web.store("v1", 15, 3, 0, None).unwrap();
        assert!(!recent.exists(), "budget enforced before the next write");
        assert_eq!(web.tile(15, 3, 0).unwrap(), None);

        old(&stale, age);
        let fresh = version.join("15_0_0.2.0.tmp");
        File::create(&fresh).unwrap();
        for x in 4..4 + u64::from(WEB_TRIM_WRITES) {
            web.store("v1", 15, x, 0, None).unwrap();
        }
        assert!(!stale.exists(), "maintenance also runs for empty writes");
        assert!(fresh.exists(), "fresh partial writes get a grace period");
        assert!(!model_root.exists());
        let _ = fs::remove_dir_all(&root);
    }
}
