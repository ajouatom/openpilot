use std::{
    collections::HashMap,
    fs::{self, File, OpenOptions},
    io::{self, Write},
    os::unix::fs::{symlink, MetadataExt, OpenOptionsExt},
    path::{Path, PathBuf},
    sync::{Arc, Mutex, OnceLock, Weak},
    time::{Duration, Instant},
};

/// How often the namespace directory is re-checked for renamed-in values.
const DIRECTORY_CHECK: Duration = Duration::from_millis(10);
/// Values written in place do not touch the directory; re-read them this often.
const VALUE_LIFETIME: Duration = Duration::from_secs(1);

/// Handles on the same namespace share one cache, so a process opening several
/// Params handles checks the directory once per DIRECTORY_CHECK, not once per handle.
fn shared_cache(directory: &Path) -> Arc<Mutex<Cache>> {
    static CACHES: OnceLock<Mutex<HashMap<PathBuf, Weak<Mutex<Cache>>>>> = OnceLock::new();
    let mut caches = CACHES
        .get_or_init(Mutex::default)
        .lock()
        .unwrap_or_else(|poison| poison.into_inner());
    if let Some(cache) = caches.get(directory).and_then(Weak::upgrade) {
        return cache;
    }
    // A closed namespace must not retain its values or serve them on a later open.
    caches.retain(|_, cache| cache.strong_count() != 0);
    let cache = Arc::new(Mutex::new(Cache::default()));
    caches.insert(directory.to_owned(), Arc::downgrade(&cache));
    cache
}

#[derive(Default)]
struct Cache {
    directory: Option<(u64, u64, i64, i64)>,
    checked: Option<Instant>,
    values: HashMap<&'static str, (Instant, Option<Vec<u8>>)>,
}

mod read;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct KeyInfo {
    pub name: &'static str,
    pub flags: u32,
    pub kind: u8,
    pub default: Option<&'static str>,
}

include!(concat!(env!("OUT_DIR"), "/keys.rs"));

pub fn metadata(key: &str) -> Option<&'static KeyInfo> {
    KEYS.binary_search_by_key(&key, |info| info.name)
        .ok()
        .map(|index| &KEYS[index])
}

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("invalid Params prefix")]
    InvalidPrefix,
    #[error("unknown Params key: {0}")]
    UnknownKey(String),
    #[error(transparent)]
    Io(#[from] io::Error),
}

/// Display-only CCNC option that needs the Jetlink lane observer.
pub const CCNC_LANE_DISPLAY_KEYS: [&str; 1] = ["CcncLaneMarkingDisplay"];

/// Blocks automatic & blinker-assisted lane changes across confirmed yellow markings / BSD.
pub const CCNC_AUTO_LANE_CHANGE_BLOCK_KEY: &str = "CcncAutoLaneChangeBlock";

/// Enables HDA1 5-slot surrounding vehicle map (`ccnc_mapd`) and Jetlink vision offload (`ccnc_visiond`).
pub const CCNC_HDA1_MAP_DISPLAY_KEY: &str = "CcncHda1MapDisplay";

/// All CCNC options that require the Jetlink lane observer daemon (`ccnc_lane_type`).
pub const CCNC_LANE_OBSERVER_KEYS: [&str; 2] =
    ["CcncLaneMarkingDisplay", CCNC_AUTO_LANE_CHANGE_BLOCK_KEY];

#[derive(Clone)]
pub struct Params {
    root: PathBuf,
    directory: PathBuf,
    cache: Arc<Mutex<Cache>>,
}

impl Params {
    pub fn open(root: &Path, prefix: &str) -> Result<Self, Error> {
        Self::open_namespace(root, prefix, false)
    }

    pub fn for_runtime() -> Result<Self, Error> {
        let prefix = match std::env::var("OPENPILOT_PREFIX") {
            Ok(value) => Some(value),
            Err(std::env::VarError::NotPresent) => None,
            Err(std::env::VarError::NotUnicode(_)) => return Err(Error::InvalidPrefix),
        };
        let root = match std::env::var_os("PARAMS_ROOT") {
            Some(path) => PathBuf::from(path),
            None if Path::new("/TICI").is_file() => PathBuf::from("/data/params"),
            None => {
                let mut path = std::env::var_os("HOME").unwrap_or_default();
                path.push("/.comma");
                path.push(prefix.as_deref().unwrap_or(""));
                path.push("/params");
                PathBuf::from(path)
            }
        };
        Self::open_namespace(&root, prefix.as_deref().unwrap_or("d"), true)
    }

    pub fn for_runtime_at(root: &Path) -> Result<Self, Error> {
        let prefix = match std::env::var("OPENPILOT_PREFIX") {
            Ok(value) => Some(value),
            Err(std::env::VarError::NotPresent) => None,
            Err(std::env::VarError::NotUnicode(_)) => return Err(Error::InvalidPrefix),
        };
        Self::open_namespace(root, prefix.as_deref().unwrap_or("d"), true)
    }

    pub fn directory(&self) -> &Path {
        &self.directory
    }

    fn open_namespace(root: &Path, prefix: &str, allow_empty: bool) -> Result<Self, Error> {
        if (!allow_empty && prefix.is_empty())
            || prefix.len() > 100
            || !prefix
                .bytes()
                .all(|c| c.is_ascii_alphanumeric() || matches!(c, b'_' | b'-'))
        {
            return Err(Error::InvalidPrefix);
        }
        fs::create_dir_all(root)?;
        let root = fs::canonicalize(root)?;
        let directory = root.join(prefix);
        let params = Self {
            root,
            cache: shared_cache(&directory),
            directory,
        };
        let _lock = params.lock()?;
        if !params.directory.exists() {
            let temporary = tempfile::Builder::new()
                .prefix(".tmp_")
                .tempdir_in(&params.root)?;
            let mut link_path = temporary.path().as_os_str().to_os_string();
            link_path.push(".link");
            symlink(temporary.path(), &link_path)?;
            let link = tempfile::TempPath::try_from_path(link_path)?;
            match link.persist(&params.directory) {
                Ok(()) => {
                    File::open(temporary.keep())?.sync_all()?;
                }
                Err(failure)
                    if failure.error.kind() == io::ErrorKind::AlreadyExists
                        && params.directory.is_dir() => {}
                Err(failure) => return Err(failure.error.into()),
            }
            File::open(&params.root)?.sync_all()?;
        }
        if !params.directory.is_dir() {
            return Err(io::Error::new(
                io::ErrorKind::NotADirectory,
                "Params namespace is not a directory",
            )
            .into());
        }
        Ok(params)
    }

    fn lock(&self) -> io::Result<File> {
        let lock = OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .mode(0o775)
            .open(self.root.join(".lock"))?;
        // std's File::lock is flock(2) on Linux but "lock() not supported" on
        // Android, where the Jetlink app's phone HUD keeps its own Params.
        #[cfg(not(target_os = "android"))]
        lock.lock()?;
        #[cfg(target_os = "android")]
        rustix::fs::flock(&lock, rustix::fs::FlockOperation::LockExclusive)?;
        Ok(lock)
    }

    fn path(&self, key: &str) -> Result<PathBuf, Error> {
        metadata(key).ok_or_else(|| Error::UnknownKey(key.to_owned()))?;
        Ok(self.directory.join(key))
    }

    pub fn get(&self, key: &str) -> Result<Option<Vec<u8>>, Error> {
        self.read_cached(key, |value| value.map(<[u8]>::to_vec))
    }

    /// Read a control or planner setting, using T::default() for a missing
    /// or unreadable file. Unknown keys remain errors. Run the caller's
    /// parser after releasing the lock, including on the stack-backed path.
    pub fn get_scalar_or_default<T: Default>(
        &self,
        key: &str,
        parse: impl FnOnce(&[u8]) -> T,
    ) -> Result<T, Error> {
        enum Snapshot {
            Inline(usize),
            Owned(Vec<u8>),
        }

        let mut scratch = [0; 64];
        let snapshot = self.read_cached(key, |value| {
            let value = value?;
            if let Some(out) = scratch.get_mut(..value.len()) {
                out.copy_from_slice(value);
                Some(Snapshot::Inline(value.len()))
            } else {
                Some(Snapshot::Owned(value.to_vec()))
            }
        });
        match snapshot {
            Ok(Some(Snapshot::Inline(len))) => Ok(parse(&scratch[..len])),
            Ok(Some(Snapshot::Owned(bytes))) => Ok(parse(&bytes)),
            Ok(None) | Err(Error::Io(_)) => Ok(T::default()),
            Err(error) => Err(error),
        }
    }

    // Keep this private. Only bounded internal conversions may run while
    // the namespace cache is locked.
    fn read_cached<T>(
        &self,
        key: &str,
        convert: impl FnOnce(Option<&[u8]>) -> T,
    ) -> Result<T, Error> {
        let mut cache = self
            .cache
            .lock()
            .unwrap_or_else(|poison| poison.into_inner());
        let now = Instant::now();
        if cache
            .checked
            .is_none_or(|checked| now.duration_since(checked) >= DIRECTORY_CHECK)
        {
            // Replacing the namespace symlink can preserve the directory mtime.
            let stamp = fs::metadata(&self.directory)
                .map(|m| (m.dev(), m.ino(), m.mtime(), m.mtime_nsec()))
                .ok();
            if stamp.is_none() || stamp != cache.directory {
                cache.values.clear();
            }
            cache.directory = stamp;
            cache.checked = Some(now);
        }
        if let Some((read, value)) = cache.values.get(key) {
            if now.duration_since(*read) < VALUE_LIFETIME {
                return Ok(convert(value.as_deref()));
            }
        }
        // Only validated, static registry keys enter the cache.
        let key = metadata(key)
            .ok_or_else(|| Error::UnknownKey(key.to_owned()))?
            .name;
        let path = self.directory.join(key);
        let value = match File::open(path).and_then(|mut file| read::value(&mut file)) {
            Ok(bytes) => Some(bytes),
            Err(error) if error.kind() == io::ErrorKind::NotFound => None,
            Err(error) => return Err(error.into()),
        };
        let result = convert(value.as_deref());
        cache.values.insert(key, (now, value));
        Ok(result)
    }

    fn forget(&self, key: Option<&str>) {
        let mut cache = self
            .cache
            .lock()
            .unwrap_or_else(|poison| poison.into_inner());
        match key {
            Some(key) => {
                cache.values.remove(key);
            }
            None => cache.values.clear(),
        }
    }

    pub fn get_bool(&self, key: &str) -> Result<bool, Error> {
        self.read_cached(key, |value| value == Some(b"1"))
    }

    pub fn put_bool(&self, key: &str, value: bool) -> Result<(), Error> {
        self.put(key, if value { b"1" } else { b"0" })
    }

    pub fn put(&self, key: &str, value: &[u8]) -> Result<(), Error> {
        let path = self.path(key)?;
        let mut temporary = tempfile::Builder::new()
            .prefix(".tmp_value_")
            .tempfile_in(&self.root)?;
        temporary.write_all(value)?;
        temporary.as_file().sync_all()?;
        let _lock = self.lock()?;
        temporary.persist(path).map_err(|error| error.error)?;
        self.forget(Some(key));
        File::open(&self.directory)?.sync_all()?;
        Ok(())
    }

    /// Persist only if the optional raw value still matches the caller's snapshot.
    /// The comparison and rename share the same lock as ordinary Params writes.
    pub fn put_if_unchanged(
        &self,
        key: &str,
        expected: Option<&[u8]>,
        value: &[u8],
    ) -> Result<bool, Error> {
        let path = self.path(key)?;
        let mut temporary = tempfile::Builder::new()
            .prefix(".tmp_value_")
            .tempfile_in(&self.root)?;
        temporary.write_all(value)?;
        temporary.as_file().sync_all()?;
        let _lock = self.lock()?;
        self.forget(Some(key));
        if self.get(key)?.as_deref() != expected {
            return Ok(false);
        }
        temporary.persist(path).map_err(|error| error.error)?;
        self.forget(Some(key));
        File::open(&self.directory)?.sync_all()?;
        Ok(true)
    }

    pub fn remove(&self, key: &str) -> Result<(), Error> {
        let path = self.path(key)?;
        let _lock = self.lock()?;
        fs::remove_file(path)?;
        self.forget(Some(key));
        File::open(&self.directory)?.sync_all()?;
        Ok(())
    }

    pub fn clear(&self, flags: u32) -> Result<(), Error> {
        let _lock = self.lock()?;
        for entry in fs::read_dir(&self.directory)? {
            let entry = entry?;
            if entry.file_type()?.is_dir() {
                continue;
            }
            let name = entry.file_name();
            let info = name.to_str().and_then(metadata);
            if info.is_none_or(|key| key.flags & flags != 0) {
                fs::remove_file(entry.path())?;
            }
        }
        self.forget(None);
        File::open(&self.directory)?.sync_all()?;
        Ok(())
    }
}

#[cfg(test)]
mod cache_tests {
    use super::*;

    #[test]
    fn jetlink_hot_standby_requires_explicit_opt_in() {
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(root.path(), "d").unwrap();
        let key = "JetlinkHotStandby";
        let info = metadata(key).unwrap();
        assert_eq!(info.default, Some("0"));
        assert_eq!(info.kind, metadata("IsOnroad").unwrap().kind);
        assert!(!params.get_bool(key).unwrap());
        for value in [b"".as_slice(), b"0", b"01", b"true", b"1\n", b"1\0"] {
            params.put(key, value).unwrap();
            assert!(!params.get_bool(key).unwrap());
        }
        params.put_bool(key, true).unwrap();
        assert!(params.get_bool(key).unwrap());
        params.remove(key).unwrap();
        assert!(!params.get_bool(key).unwrap());
    }

    #[test]
    fn sees_writes_from_other_handles() {
        let root = tempfile::tempdir().unwrap();
        let first = Params::open(root.path(), "d").unwrap();
        let second = Params::open(root.path(), "d").unwrap();
        assert_eq!(first.get("IsOnroad").unwrap(), None);
        second.put("IsOnroad", b"1").unwrap();
        std::thread::sleep(DIRECTORY_CHECK * 2);
        assert_eq!(first.get("IsOnroad").unwrap().as_deref(), Some(&b"1"[..]));
        second.remove("IsOnroad").unwrap();
        std::thread::sleep(DIRECTORY_CHECK * 2);
        assert_eq!(first.get("IsOnroad").unwrap(), None);
    }

    #[test]
    fn own_writes_are_immediate() {
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(root.path(), "d").unwrap();
        params.put("IsOnroad", b"1").unwrap();
        assert_eq!(params.get("IsOnroad").unwrap().as_deref(), Some(&b"1"[..]));
        params.put("IsOnroad", b"0").unwrap();
        assert_eq!(params.get("IsOnroad").unwrap().as_deref(), Some(&b"0"[..]));
    }

    #[test]
    fn namespace_replacement_with_same_mtime_invalidates_cached_values() {
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(root.path(), "d").unwrap();
        params.put_bool("IsOnroad", true).unwrap();
        assert!(params.get_bool("IsOnroad").unwrap());

        let directory = params.directory();
        let old = fs::metadata(directory).unwrap().modified().unwrap();
        let next = root.path().join("next");
        fs::create_dir(&next).unwrap();
        fs::write(next.join("IsOnroad"), b"0").unwrap();
        File::open(&next).unwrap().set_modified(old).unwrap();
        let link = root.path().join("next.link");
        symlink(next, &link).unwrap();
        fs::rename(link, directory).unwrap();

        // Force the next directory check without expiring the cached value.
        params.cache.lock().unwrap().checked = None;
        assert!(!params.get_bool("IsOnroad").unwrap());
    }

    #[test]
    fn cache_is_shared_only_while_the_namespace_is_open() {
        let root = tempfile::tempdir().unwrap();
        let first = Params::open(root.path(), "d").unwrap();
        let second = Params::open(root.path(), "d").unwrap();
        let cache = Arc::downgrade(&first.cache);
        assert!(Arc::ptr_eq(&first.cache, &second.cache));
        drop(first);
        drop(second);
        assert!(cache.upgrade().is_none());
    }

    #[test]
    fn scalar_parser_runs_unlocked_and_never_sees_a_truncated_value() {
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(root.path(), "d").unwrap();
        let key = "LongTuningKpV";
        let missing = params.get_scalar_or_default(key, |_| 1).unwrap();
        assert_eq!(missing, 0);
        for size in [0, 1, 63, 64, 65, 2048] {
            let data = vec![b'3'; size];
            params.put(key, &data).unwrap();
            for _ in 0..2 {
                let seen = params
                    .get_scalar_or_default(key, |bytes| {
                        assert!(params.cache.try_lock().is_ok());
                        assert_eq!(bytes, data.as_slice());
                        bytes.len() + 1
                    })
                    .unwrap();
                assert_eq!(seen, size + 1);
            }
        }
        let invalid = params.get_scalar_or_default("../LongTuningKpV", |_| 1);
        assert!(matches!(invalid, Err(Error::UnknownKey(_))));
    }

    #[test]
    fn cached_boolean_requires_exact_bytes_and_valid_keys() {
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(root.path(), "d").unwrap();
        assert!(!params.get_bool("IsOnroad").unwrap());
        for raw in ["1", "0", "1\n", "", "true", "01"] {
            params.put("IsOnroad", raw.as_bytes()).unwrap();
            assert_eq!(params.get_bool("IsOnroad").unwrap(), raw == "1");
            let bytes = params.get("IsOnroad").unwrap();
            assert_eq!(bytes.as_deref(), Some(raw.as_bytes()));
            assert_eq!(params.get_bool("IsOnroad").unwrap(), raw == "1");
        }
        let invalid = params.get_bool("../IsOnroad");
        assert!(matches!(invalid, Err(Error::UnknownKey(_))));
    }

    #[test]
    fn in_place_writes_expire() {
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(root.path(), "d").unwrap();
        params.put("IsOnroad", b"1").unwrap();
        assert_eq!(params.get("IsOnroad").unwrap().as_deref(), Some(&b"1"[..]));
        fs::write(params.directory().join("IsOnroad"), b"0").unwrap();
        std::thread::sleep(VALUE_LIFETIME + DIRECTORY_CHECK);
        assert_eq!(params.get("IsOnroad").unwrap().as_deref(), Some(&b"0"[..]));
    }
}
