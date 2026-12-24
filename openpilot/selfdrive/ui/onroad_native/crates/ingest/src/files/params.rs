use std::cell::RefCell;
use std::collections::HashMap;
use std::fs::{self, File, OpenOptions};
use std::io::{self, Write};
use std::os::unix::fs::OpenOptionsExt;
use std::path::{Path, PathBuf};
use std::{env, process};

use super::watched::Watched;

/// 설정 저장소. 값 하나가 파일 하나라 그대로 읽는다.
#[derive(Debug)]
pub struct Params {
    dir: PathBuf,
    values: RefCell<HashMap<String, Watched<Option<Vec<u8>>>>>,
}

impl Clone for Params {
    /// 같은 자리를 읽는 새 저장소. 읽어 둔 값은 나누지 않는다.
    fn clone(&self) -> Self {
        Self::at(&self.dir)
    }
}

impl Params {
    /// openpilot 과 같은 자리를 찾는다. `common/params.cc` · `system/hardware/hw.h`
    pub fn open() -> Self {
        let prefix = prefix();
        let root = match env::var_os("PARAMS_ROOT") {
            Some(root) => PathBuf::from(root),
            None if on_device() => PathBuf::from("/data/params"),
            None => {
                let home = env::var("HOME").unwrap_or_default();
                PathBuf::from(format!("{home}/.comma{prefix}/params"))
            }
        };
        Self::within(&root)
    }

    /// 저장소가 놓인 폴더 안에서 openpilot 이 쓰는 자리.
    pub fn within(root: &Path) -> Self {
        let prefix = prefix();
        Self::at(root.join(if prefix.is_empty() { "d" } else { &prefix }))
    }

    pub fn at(dir: impl Into<PathBuf>) -> Self {
        Self { dir: dir.into(), values: RefCell::default() }
    }

    pub fn read(&self, key: &str) -> Option<Vec<u8>> {
        self.look(key, <[u8]>::to_vec)
    }

    /// 값이 있으면 `see`로 본다.
    pub(super) fn look<T>(&self, key: &str, see: impl FnOnce(&[u8]) -> T) -> Option<T> {
        let mut values = self.values.borrow_mut();
        if !values.contains_key(key) {
            values.insert(key.to_owned(), Watched::new(self.path(key), u64::MAX));
        }
        values.get_mut(key)?.look(Some).as_deref().map(see)
    }

    pub(super) fn path(&self, key: &str) -> PathBuf {
        self.dir.join(key)
    }

    /// 읽는 쪽이 쓰다 만 값을 보지 않게 바꾼다. `common/params.cc` `Params::put`
    pub(super) fn put(&self, key: &str, value: &[u8]) -> io::Result<()> {
        let root = self.dir.parent().ok_or(io::ErrorKind::NotFound)?;
        // 쓰는 스레드가 프로세스마다 하나라 이름이 겹치지 않는다.
        let temporary = root.join(format!(".tmp_value_onroad_{}", process::id()));
        let result = self.replace(root, &temporary, &self.path(key), value);
        if result.is_err() {
            // 실패한 까닭을 알리는 것이 먼저다.
            let _ = fs::remove_file(&temporary);
        }
        result
    }

    fn replace(&self, root: &Path, temporary: &Path, target: &Path, value: &[u8]) -> io::Result<()> {
        let mut file =
            OpenOptions::new().write(true).create(true).truncate(true).mode(0o600).open(temporary)?;
        file.write_all(value)?;
        file.sync_all()?;
        let lock = root.join(".lock");
        // 다른 사용자가 만든 잠금 파일은 읽기로만 열린다.
        let lock = File::open(&lock)
            .or_else(|_| OpenOptions::new().append(true).create(true).mode(0o775).open(&lock))?;
        lock.lock()?;
        fs::rename(temporary, target)?;
        File::open(&self.dir)?.sync_all()
    }

    pub fn int(&self, key: &str) -> Option<i32> {
        self.look(key, |value| str::from_utf8(value).ok()?.trim().parse().ok())?
    }

    pub fn flag(&self, key: &str) -> bool {
        self.look(key, |value| value == b"1").unwrap_or(false)
    }
}

fn prefix() -> String {
    env::var("OPENPILOT_PREFIX").unwrap_or_default()
}

pub(super) fn on_device() -> bool {
    Path::new("/TICI").is_file()
}
