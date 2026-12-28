//! 바뀐 파일만 다시 연다. 거의 안 바뀌는 설정 수십 개를 1초에 두 번씩 여닫지 않게 한다.

use std::fs::{self, File, Metadata};
use std::io::{self, Read};
use std::os::unix::fs::MetadataExt;
use std::path::PathBuf;
use std::time::{Duration, SystemTime};

/// 파일 시각은 커널 틱(길면 10밀리초)마다 넘어간다. 바뀐 지 이만큼 안 된 파일은 같은 시각에 또 바뀔 수 있다.
const SETTLED: Duration = Duration::from_millis(100);

/// 바이트에서 뽑은 값 하나와, 그것을 읽은 파일의 모습.
#[derive(Debug)]
pub(super) struct Watched<T> {
    path: PathBuf,
    /// 이보다 긴 파일은 없는 것으로 친다
    max_bytes: u64,
    seen: Seen,
    value: T,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Seen {
    /// 다음에 꼭 다시 읽는다
    Unsure,
    Missing,
    File(Stamp),
}

/// 내용이나 파일이 바뀌면 달라진다. 새 파일을 만들어 바꿔 넣어도, 그 자리에서 고쳐 써도 `changed`가 넘어간다.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Stamp {
    device: u64,
    inode: u64,
    bytes: u64,
    /// 벽시계의 초와 나노초
    changed: (i64, i64),
}

impl<T: Default> Watched<T> {
    pub fn new(path: PathBuf, max_bytes: u64) -> Self {
        Self { path, max_bytes, seen: Seen::Unsure, value: T::default() }
    }

    /// 바뀌었으면 다시 읽어 `parse`한 값을, 아니면 전의 값을 준다. 읽지 못하면 기본값이다.
    pub fn look(&mut self, parse: impl FnOnce(Vec<u8>) -> T) -> &T {
        // 시계, 파일의 모습, 내용 차례다. 그래야 읽는 사이에 바뀐 것을 다음번에 알아챈다.
        let now = SystemTime::now();
        let seen = fs::metadata(&self.path).map_or(Seen::Missing, |found| Seen::File(Stamp::of(&found)));
        if seen == self.seen {
            return &self.value;
        }
        let bytes = if seen == Seen::Missing { None } else { self.read().ok() };
        let certain = match seen {
            Seen::Unsure => false,
            Seen::Missing => true,
            // 있는데 못 읽은 것은 잠깐의 일일 수 있다.
            Seen::File(stamp) => bytes.is_some() && stamp.settled(now),
        };
        self.seen = if certain { seen } else { Seen::Unsure };
        let bytes = bytes.filter(|bytes| bytes.len() as u64 <= self.max_bytes);
        self.value = bytes.map_or_else(T::default, parse);
        &self.value
    }

    pub fn last(&self) -> &T {
        &self.value
    }

    fn read(&self) -> io::Result<Vec<u8>> {
        let mut bytes = Vec::new();
        File::open(&self.path)?.take(self.max_bytes.saturating_add(1)).read_to_end(&mut bytes)?;
        Ok(bytes)
    }
}

impl Stamp {
    fn of(found: &Metadata) -> Self {
        Self {
            device: found.dev(),
            inode: found.ino(),
            bytes: found.len(),
            changed: (found.ctime(), found.ctime_nsec()),
        }
    }

    /// 바뀐 지 넉넉히 지났다. 벽시계가 뒤로 갔으면 아니라고 보고 계속 다시 읽는다.
    fn settled(&self, now: SystemTime) -> bool {
        let (seconds, nanos) = self.changed;
        let changed = Duration::new(seconds.try_into().unwrap_or(0), nanos.try_into().unwrap_or(0));
        now.duration_since(SystemTime::UNIX_EPOCH + changed).is_ok_and(|age| age >= SETTLED)
    }
}

#[cfg(test)]
mod tests {
    use std::cell::Cell;
    use std::thread;

    use super::super::testing::Folder;
    use super::*;

    /// 다시 읽은 횟수를 세며 글을 읽는다.
    struct Reader {
        file: Watched<String>,
        reads: Cell<u32>,
    }

    impl Reader {
        fn new(folder: &Folder, max_bytes: u64) -> Self {
            Self { file: Watched::new(folder.0.join("value"), max_bytes), reads: Cell::new(0) }
        }

        fn text(&mut self) -> &str {
            self.file.look(|bytes| {
                self.reads.set(self.reads.get() + 1);
                String::from_utf8(bytes).unwrap()
            })
        }
    }

    #[test]
    fn a_file_at_rest_is_read_once() {
        let folder = Folder::new("at-rest");
        folder.write("value", "a");
        thread::sleep(SETTLED * 2);
        let mut reader = Reader::new(&folder, u64::MAX);
        for _ in 0..5 {
            assert_eq!(reader.text(), "a");
        }
        assert_eq!(reader.reads.get(), 1);
    }

    /// 커널 틱 하나 안에 길이가 같은 값으로 거듭 바뀌어도 늘 마지막 값이다.
    #[test]
    fn quick_rewrites_are_never_missed() {
        let folder = Folder::new("quick");
        let mut reader = Reader::new(&folder, u64::MAX);
        for i in 0..2000 {
            let value = format!("{i:04}");
            if i % 2 == 0 {
                folder.write("value", &value);
            } else {
                folder.write("next", &value);
                fs::rename(folder.0.join("next"), folder.0.join("value")).unwrap();
            }
            assert_eq!(reader.text(), value);
        }
    }

    /// 새 커널은 방금 본 파일의 시각을 정밀하게 적어 위의 시험만으로는 기기의 옛 커널을 흉내 내지 못한다.
    #[test]
    fn only_an_old_change_is_settled() {
        let stamp = Stamp { device: 1, inode: 1, bytes: 1, changed: (1000, 500_000_000) };
        let at = |millis| SystemTime::UNIX_EPOCH + Duration::from_millis(millis);
        assert!(stamp.settled(at(1_000_600)));
        for soon_or_before in [1_000_599, 1_000_500, 999_000] {
            assert!(!stamp.settled(at(soon_or_before)));
        }
    }

    #[test]
    fn missing_and_oversized_files_are_empty() {
        let folder = Folder::new("missing");
        let mut reader = Reader::new(&folder, 3);
        assert_eq!(reader.text(), "");
        folder.write("value", "abc");
        assert_eq!(reader.text(), "abc");
        folder.write("value", "abcd");
        assert_eq!(reader.text(), "");
        folder.write("value", "ab");
        assert_eq!(reader.text(), "ab");
        fs::remove_file(folder.0.join("value")).unwrap();
        assert_eq!(reader.text(), "");
    }
}
