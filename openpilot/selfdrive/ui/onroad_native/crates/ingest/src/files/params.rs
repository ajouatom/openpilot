use std::fs::{self, File, OpenOptions};
use std::io::{self, Write};
use std::os::unix::fs::OpenOptionsExt;
use std::path::{Path, PathBuf};
use std::{env, process};

/// 설정 저장소. 값 하나가 파일 하나라 그대로 읽는다.
#[derive(Clone, Debug)]
pub struct Params {
    dir: PathBuf,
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
        Self { dir: dir.into() }
    }

    pub fn read(&self, key: &str) -> Option<Vec<u8>> {
        fs::read(self.path(key)).ok()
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
        String::from_utf8(self.read(key)?).ok()?.trim().parse().ok()
    }

    pub fn flag(&self, key: &str) -> bool {
        self.read(key).is_some_and(|value| value == b"1")
    }
}

fn prefix() -> String {
    env::var("OPENPILOT_PREFIX").unwrap_or_default()
}

pub(super) fn on_device() -> bool {
    Path::new("/TICI").is_file()
}
