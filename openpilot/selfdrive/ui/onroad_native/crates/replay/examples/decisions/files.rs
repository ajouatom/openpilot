//! 메시지가 아니라 파일로 오는 값. 기기와 같은 [`FileReader`]가 임시 폴더에서 읽는다.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::thread;
use std::time::Duration;

use ingest::Inputs;
use ingest::files::{FilePaths, FileReader, Now, Params};
use model::Clock;
use replay::Result;
use serde_json::Value;

/// 기록 속 시각. 읽는 스레드도 이 시각으로 나이를 잰다.
static NOW_NS: AtomicU64 = AtomicU64::new(0);
/// 읽는 스레드가 50 ms 마다 도므로 이만큼 기다리면 새 시각으로 한 번은 읽는다.
const ONE_SWEEP: Duration = Duration::from_millis(120);

fn now() -> Now {
    Now { monotonic_s: NOW_NS.load(Ordering::Acquire) as f64 / 1e9, local: Clock::default() }
}

pub struct Files {
    reader: Option<FileReader>,
    paths: FilePaths,
    /// 장면이 정해 둔 `[시각 ns, 파일 이름, 내용]`. 내용이 없으면 지운다
    changes: Vec<Value>,
    done: usize,
}

impl Files {
    pub fn open(scene: &Path, settings: &Path, folder: &Path) -> Result<Self> {
        let scene: Value = match fs::read(scene) {
            Ok(bytes) => serde_json::from_slice(&bytes)?,
            Err(_) => Value::Null,
        };
        let params = folder.join("params/d");
        fs::create_dir_all(&params)?;
        let common: Value = serde_json::from_slice(&fs::read(settings)?)?;
        for (key, value) in [&common, &scene["settings"]].into_iter().filter_map(Value::as_object).flatten() {
            let text = value.as_bool().map_or_else(|| value.to_string(), |on| u8::from(on).to_string());
            fs::write(params.join(key), text)?;
        }
        let paths = FilePaths {
            params: Params::at(params),
            memory: folder.to_path_buf(),
            memory_params: Params::at(folder.join("memory/d")),
            models: PathBuf::from(folder).join("models"),
            enrolled_bridge: folder.join("no-bridge.json"),
        };
        let changes = scene["files"].as_array().cloned().unwrap_or_default();
        Ok(Self { reader: None, paths, changes, done: 0 })
    }

    pub fn follow(&mut self, now_ns: u64, inputs: &mut Inputs) -> Result<()> {
        NOW_NS.store(now_ns, Ordering::Release);
        while let Some(change) =
            self.changes.get(self.done).filter(|change| change[0].as_u64() < Some(now_ns))
        {
            let file = self.paths.memory.join(change[1].as_str().ok_or("파일 이름이 없습니다")?);
            match &change[2] {
                Value::Null => drop(fs::remove_file(file)),
                content => {
                    // 쓰다 만 파일을 읽는 스레드가 보지 않게 한 번에 바꾼다.
                    let draft = file.with_extension("draft");
                    fs::write(&draft, content.to_string())?;
                    fs::rename(draft, file)?;
                }
            }
            self.done += 1;
        }
        let first = self.reader.is_none();
        if first {
            self.reader = Some(FileReader::spawn(self.paths.clone(), now)?);
        }
        if first || !self.changes.is_empty() {
            thread::sleep(ONE_SWEEP);
        }
        if let Some(reader) = &mut self.reader {
            reader.poll(inputs);
        }
        Ok(())
    }
}
