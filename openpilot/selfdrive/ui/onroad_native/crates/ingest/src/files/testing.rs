use std::path::PathBuf;
use std::{env, fs, process};

use super::{FilePaths, Params};

/// 시험마다 따로 쓰고 지우는 폴더.
pub(super) struct Folder(pub PathBuf);

impl Folder {
    pub fn new(name: &str) -> Self {
        let dir = env::temp_dir().join(format!("onroad-files-{name}-{}", process::id()));
        fs::create_dir_all(&dir).unwrap();
        Self(dir)
    }

    pub fn write(&self, name: &str, value: impl AsRef<[u8]>) {
        fs::write(self.0.join(name), value).unwrap();
    }

    pub fn paths(&self) -> FilePaths {
        let dir = self.0.clone();
        let params = Params::at(&dir);
        FilePaths {
            memory_params: params.clone(),
            params,
            memory: dir.clone(),
            models: dir.clone(),
            enrolled_bridge: dir.join("b1-monitor.json"),
        }
    }
}

impl Drop for Folder {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}
