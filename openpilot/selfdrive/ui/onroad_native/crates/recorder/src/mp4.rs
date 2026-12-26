//! H.264 를 1분짜리 mp4 로 적는다. 다시 압축하지 않고, 장마다 화면에 나간 시각을 그대로 적어 배속이 틀어지지 않는다.
//!
//! 적는 동안에는 1초마다 혼자 읽히는 조각을 붙인다. 갑자기 전원이 끊겨도 그때까지는 볼 수 있다. 마칠 때 전체 목차를
//! 뒤에 붙이고 앞의 [`atom`] 하나를 고쳐 보통 mp4 로 바꾼다.

mod atom;
mod units;

use std::fs::{self, File, OpenOptions};
use std::io::{self, Write};
use std::mem::zeroed;
use std::os::fd::AsRawFd;
use std::os::unix::ffi::OsStrExt;
use std::os::unix::fs::FileExt;
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use atom::{Movie, Sample, TIMESCALE};
use units::{NalKind, units};

/// 한 파일의 길이. 기존 녹화와 같다.
const FILE_US: u64 = 60_000_000;

/// 남은 자리가 이보다 적으면 녹화하지 않는다. 주행 기록은 5 GB 가 남을 때부터 옛것을 지운다.
const KEEP_FREE: u64 = 2 * 1024 * 1024 * 1024;

/// 마지막 장은 다음 장이 없어 얼마나 머물렀는지 모른다. 20 Hz 의 한 장으로 적는다.
const LAST_TICKS: u32 = TIMESCALE / 20;

/// 녹화 하나. 파일 여러 개로 이어진다.
pub struct Recording {
    folder: PathBuf,
    size: [u32; 2],
    sps: Vec<u8>,
    pps: Vec<u8>,
    writer: Option<Writer>,
}

impl Recording {
    pub fn new(folder: PathBuf, size: [u32; 2]) -> io::Result<Self> {
        fs::create_dir_all(&folder)?;
        check_room(&folder)?;
        Ok(Self { folder, size, sps: Vec::new(), pps: Vec::new(), writer: None })
    }

    /// 푸는 법(SPS, PPS)을 기억한다.
    pub fn configure(&mut self, stream: &[u8]) {
        for (kind, unit) in units(stream) {
            match kind {
                NalKind::Sps => self.sps = unit.to_vec(),
                NalKind::Pps => self.pps = unit.to_vec(),
                _ => {}
            }
        }
    }

    /// 압축한 한 장. 1분이 지났으면 혼자 풀리는 장부터 새 파일에 적는다.
    pub fn add(&mut self, stream: &[u8], at_us: u64) -> io::Result<()> {
        // 칩이 장 앞에 푸는 법을 다시 붙여도 된다.
        self.configure(stream);
        let key = units(stream).any(|(kind, _)| kind == NalKind::Key);
        if key && self.writer.as_ref().is_some_and(|writer| at_us.saturating_sub(writer.start_us) >= FILE_US)
        {
            if let Some(writer) = self.writer.take() {
                writer.finish(Some(at_us))?;
            }
            check_room(&self.folder)?;
        }
        let writer = match &mut self.writer {
            Some(writer) => writer,
            // 혼자 풀리지 않는 장으로는 파일을 시작할 수 없다.
            None if !key || self.sps.len() < 4 || self.pps.is_empty() => return Ok(()),
            None => {
                let movie = Movie { size: self.size, sps: self.sps.clone(), pps: self.pps.clone() };
                self.writer.insert(Writer::open(&self.folder, movie, at_us)?)
            }
        };
        writer.add(stream, at_us, key)
    }

    pub fn finish(mut self) -> io::Result<()> {
        self.writer.take().map_or(Ok(()), |writer| writer.finish(None))
    }
}

/// 적고 있는 파일 하나.
struct Writer {
    file: File,
    movie: Movie,
    start_us: u64,
    /// 파일에 다 적은 바이트 수
    written: u64,
    /// 전체 목차에 적을 모든 장
    samples: Vec<Sample>,
    /// 아직 적지 않은 조각과 그 첫 장
    group: Vec<u8>,
    group_first: usize,
    group_ticks: u64,
    /// 마지막 장의 시각
    last_ticks: u64,
    pieces: u32,
}

impl Writer {
    fn open(folder: &Path, movie: Movie, start_us: u64) -> io::Result<Self> {
        let mut file = create(folder)?;
        let head = movie.head();
        file.write_all(&head)?;
        Ok(Self {
            file,
            movie,
            start_us,
            written: head.len() as u64,
            samples: Vec::new(),
            group: Vec::new(),
            group_first: 0,
            group_ticks: 0,
            last_ticks: 0,
            pieces: 0,
        })
    }

    fn ticks(&self, at_us: u64) -> u64 {
        at_us.saturating_sub(self.start_us) * u64::from(TIMESCALE) / 1_000_000
    }

    /// 앞 장이 여기까지 머물렀다.
    fn end_last(&mut self, ticks: u64) -> u64 {
        // 같은 시각이나 뒤집힌 시각이 와도 길이 0 인 장은 만들지 않는다.
        let ticks = ticks.max(self.last_ticks + 1);
        if let Some(last) = self.samples.last_mut() {
            last.ticks = (ticks - self.last_ticks).min(u64::from(u32::MAX)) as u32;
        }
        ticks
    }

    fn add(&mut self, stream: &[u8], at_us: u64, key: bool) -> io::Result<()> {
        let mut ticks = self.ticks(at_us);
        if !self.samples.is_empty() {
            ticks = self.end_last(ticks);
        }
        if key {
            self.flush()?;
            self.group_ticks = ticks;
        }
        let before = self.group.len();
        for (kind, unit) in units(stream) {
            if !matches!(kind, NalKind::Sps | NalKind::Pps | NalKind::Boundary) {
                self.group.extend((unit.len() as u32).to_be_bytes());
                self.group.extend(unit);
            }
        }
        let size = (self.group.len() - before) as u32;
        self.samples.push(Sample { offset: 0, size, ticks: LAST_TICKS, key });
        self.last_ticks = ticks;
        Ok(())
    }

    /// 모아 둔 조각을 적는다.
    fn flush(&mut self) -> io::Result<()> {
        let samples = &mut self.samples[self.group_first..];
        if samples.is_empty() {
            return Ok(());
        }
        self.pieces += 1;
        let head = atom::piece(self.pieces, self.group_ticks, samples, self.group.len());
        let mut offset = self.written + head.len() as u64;
        for sample in samples {
            sample.offset = offset;
            offset += u64::from(sample.size);
        }
        self.file.write_all(&head)?;
        self.file.write_all(&self.group)?;
        start_writeback(&self.file, self.written, offset - self.written);
        self.written = offset;
        self.group.clear();
        self.group_first = self.samples.len();
        Ok(())
    }

    /// 보통 mp4 로 바꾼다. `end_us`는 이어지는 파일의 첫 장이 나간 때다.
    fn finish(mut self, end_us: Option<u64>) -> io::Result<()> {
        if let Some(end_us) = end_us {
            self.end_last(self.ticks(end_us));
        }
        self.flush()?;
        self.file.write_all(&self.movie.index(&self.samples))?;
        // 목차가 디스크에 닿기 전에 앞을 고치면, 그사이 꺼졌을 때 아무것도 읽을 수 없는 파일이 된다.
        self.file.sync_data()?;
        let (at, cover) = self.movie.cover(self.written);
        self.file.write_all_at(&cover, at)
    }
}

/// 디스크에 쓰기를 미리 시작해 둔다. 한꺼번에 밀려 주행 기록을 늦추지 않고, 꺼졌을 때 잃는 것도 준다.
fn start_writeback(file: &File, offset: u64, len: u64) {
    // SAFETY: 열린 파일이고 우리 메모리는 건드리지 않는다. 실패해도 커널이 나중에 쓴다.
    unsafe {
        libc::sync_file_range(file.as_raw_fd(), offset as i64, len as i64, libc::SYNC_FILE_RANGE_WRITE)
    };
}

fn check_room(folder: &Path) -> io::Result<()> {
    let path = std::ffi::CString::new(folder.as_os_str().as_bytes())?;
    // SAFETY: 숫자뿐이라 0 이 올바른 값이다.
    let mut found: libc::statvfs = unsafe { zeroed() };
    // SAFETY: 이름은 0 으로 끝나고 받을 자리를 준다.
    if unsafe { libc::statvfs(path.as_ptr(), &mut found) } != 0 {
        return Err(io::Error::last_os_error());
    }
    let room = found.f_bavail.saturating_mul(found.f_frsize);
    if room < KEEP_FREE && !cfg!(test) {
        return Err(io::Error::new(io::ErrorKind::StorageFull, "남은 저장 공간이 모자랍니다"));
    }
    Ok(())
}

/// 지금 시각으로 이름을 지은 새 파일. 있던 파일은 덮지 않는다.
fn create(folder: &Path) -> io::Result<File> {
    let name = now();
    let mut tries = 1;
    loop {
        let path = match tries {
            1 => folder.join(format!("{name}.mp4")),
            _ => folder.join(format!("{name}-{tries}.mp4")),
        };
        match OpenOptions::new().write(true).create_new(true).open(path) {
            Err(error) if error.kind() == io::ErrorKind::AlreadyExists && tries < 100 => tries += 1,
            result => return result,
        }
    }
}

unsafe extern "C" {
    fn tzset();
}

/// 지역 시각. 기존 녹화의 이름과 같은 `YYYYMMDD-HHMMSS`이다.
fn now() -> String {
    let seconds = SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |now| now.as_secs() as i64);
    // SAFETY: 모두 숫자와 포인터라 0 이 올바른 값이다.
    let mut t: libc::tm = unsafe { zeroed() };
    // SAFETY: 두 주소 모두 부르는 동안 살아 있다.
    unsafe {
        tzset();
        libc::localtime_r(&seconds, &mut t);
    }
    let (year, month) = (t.tm_year + 1900, t.tm_mon + 1);
    format!("{year:04}{month:02}{:02}-{:02}{:02}{:02}", t.tm_mday, t.tm_hour, t.tm_min, t.tm_sec)
}

#[cfg(test)]
mod tests;
