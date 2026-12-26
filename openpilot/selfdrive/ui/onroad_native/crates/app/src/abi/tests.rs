//! C API 로 그리는 스레드 전체를 켜고 끈다. 화면 대신 메모리에 그리고, 메시지는 아무도 보내지 않는다.

use std::ffi::CString;
use std::fs;
use std::os::fd::AsRawFd;
use std::path::PathBuf;
use std::thread;
use std::time::Instant;

use super::*;

/// 다른 openpilot 과 섞이지 않게 메시지 큐를 놓을 임시 폴더.
struct Prefix(PathBuf);

impl Prefix {
    fn new() -> Self {
        let name = format!("app-test-{}", std::process::id());
        let folder = PathBuf::from(format!("/dev/shm/msgq_{name}"));
        fs::create_dir(&folder).unwrap();
        // SAFETY: 이 crate 의 다른 시험은 환경 변수를 읽지도 쓰지도 않고, 그리는 스레드는 아직 없다.
        unsafe { std::env::set_var("OPENPILOT_PREFIX", &name) };
        Self(folder)
    }
}

impl Drop for Prefix {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

struct Handle(*mut c_void);

impl Handle {
    fn create(follow: u32) -> Self {
        let assets = concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets");
        assert!(Path::new(assets).is_dir());
        let (assets, locale) = (CString::new(assets).unwrap(), CString::new("main_ko").unwrap());
        let config = Config {
            size: size_of::<Config>() as u32,
            device: 1,
            present: 0,
            raster: 2,
            follow,
            assets_dir: assets.as_ptr(),
            locale: locale.as_ptr(),
        };
        let mut handle = ptr::null_mut();
        // SAFETY: 넘긴 값은 부르는 동안 살아 있다.
        assert_eq!(unsafe { carrot_onroad_create(&config, &mut handle) }, 0);
        Self(handle)
    }

    fn frames(&self) -> u64 {
        let size = size_of::<StatsOut>() as u32;
        let mut stats = StatsOut {
            size,
            frames: 0,
            dropped: 0,
            draw_ms_avg: 0.0,
            draw_ms_max: 0.0,
            last_error: 0,
            uneven: 0,
            delay_ms_avg: 0.0,
        };
        // SAFETY: 아직 멈추지 않은 handle 이다.
        assert_eq!(unsafe { carrot_onroad_stats(self.0, &mut stats) }, 0);
        assert_eq!(stats.last_error, 0);
        stats.frames
    }

    fn draw(&self) {
        let before = self.frames();
        // SAFETY: 아직 멈추지 않은 handle 이다. fd 가 음수면 메모리에 그린다.
        assert_eq!(unsafe { carrot_onroad_start(self.0, -1) }, 0);
        let limit = Instant::now() + Duration::from_secs(30);
        while self.frames() < before + 3 {
            assert!(Instant::now() < limit, "그리지 않는다");
            thread::sleep(Duration::from_millis(5));
        }
    }

    fn rest(&self) {
        // SAFETY: 아직 멈추지 않은 handle 이다.
        assert_eq!(unsafe { carrot_onroad_yield_display(self.0, 10_000) }, 0);
        let frames = self.frames();
        thread::sleep(Duration::from_millis(200));
        assert_eq!(self.frames(), frames, "돌려준 뒤에도 그린다");
    }

    /// 실패도 일로 온다.
    fn is_quiet(&self) -> bool {
        let mut event = EventOut { kind: 0, value: 0 };
        // SAFETY: 아직 멈추지 않은 handle 이다.
        unsafe { carrot_onroad_wait_event(self.0, 0, &mut event) == 0 }
    }
}

impl Drop for Handle {
    fn drop(&mut self) {
        // SAFETY: 한 번만 멈춘다.
        unsafe { carrot_onroad_stop(self.0) };
    }
}

/// 이어진 소켓 한 쌍
fn sockets() -> (OwnedFd, OwnedFd) {
    let (near, far) = std::os::unix::net::UnixStream::pair().unwrap();
    (near.into(), far.into())
}

#[test]
fn a_recorder_without_a_chip_or_with_wrong_values_is_an_error() {
    let (near, _far) = sockets();
    let folder = CString::new("/nonexistent").unwrap();
    let run = |fd, device, folder| {
        // SAFETY: 소켓과 글자는 부르는 동안 살아 있다.
        unsafe { carrot_onroad_recorder(fd, device, folder) }
    };
    let fd = near.as_raw_fd();
    assert_eq!(run(-1, 1, folder.as_ptr()), Failure::Argument.code());
    assert_eq!(run(fd, 3, folder.as_ptr()), Failure::Argument.code());
    assert_eq!(run(fd, 1, ptr::null()), Failure::Argument.code());
    assert_eq!(run(fd, 1, folder.as_ptr()), Failure::Recording.code());
}

#[test]
fn the_whole_thread_draws_and_rests_in_turn() {
    let _prefix = Prefix::new();
    for follow in [0, 1] {
        let handle = Handle::create(follow);
        assert_eq!(handle.frames(), 0, "부르기 전에 그렸다");
        for _ in 0..3 {
            handle.draw();
            handle.rest();
        }
        let (near, far) = sockets();
        // SAFETY: 아직 멈추지 않은 handle 이고 소켓은 부르는 동안 열려 있다.
        let record = |fd| unsafe { carrot_onroad_record(handle.0, fd) };
        assert_eq!(record(near.as_raw_fd()), 0);
        drop(near);
        // 메모리에 그릴 때는 녹화하지 않고 소켓을 닫는다. 저쪽은 그것을 보고 끝난다.
        handle.draw();
        let mut far = std::os::unix::net::UnixStream::from(far);
        assert_eq!(std::io::Read::read(&mut far, &mut [0]).unwrap(), 0);
        assert_eq!(record(-1), 0);
        handle.draw();
        assert!(handle.is_quiet());
    }
}
