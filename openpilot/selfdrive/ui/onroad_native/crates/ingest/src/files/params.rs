use std::env;
use std::fs;
use std::path::{Path, PathBuf};

/// 설정 저장소. 값 하나가 파일 하나라 그대로 읽는다. 쓰지는 않는다.
#[derive(Clone, Debug)]
pub struct Params {
    dir: PathBuf,
}

impl Params {
    /// openpilot 과 같은 자리를 찾는다. `common/params.cc` · `system/hardware/hw.h`
    pub fn open() -> Self {
        let prefix = env::var("OPENPILOT_PREFIX").unwrap_or_default();
        let root = match env::var_os("PARAMS_ROOT") {
            Some(root) => PathBuf::from(root),
            None if on_device() => PathBuf::from("/data/params"),
            None => {
                let home = env::var("HOME").unwrap_or_default();
                PathBuf::from(format!("{home}/.comma{prefix}/params"))
            }
        };
        Self::at(root.join(if prefix.is_empty() { "d" } else { &prefix }))
    }

    pub fn at(dir: impl Into<PathBuf>) -> Self {
        Self { dir: dir.into() }
    }

    pub fn read(&self, key: &str) -> Option<Vec<u8>> {
        fs::read(self.dir.join(key)).ok()
    }

    pub fn int(&self, key: &str) -> Option<i32> {
        String::from_utf8(self.read(key)?).ok()?.trim().parse().ok()
    }

    pub fn flag(&self, key: &str) -> bool {
        self.read(key).is_some_and(|value| value == b"1")
    }
}

pub(super) fn on_device() -> bool {
    Path::new("/TICI").is_file()
}
