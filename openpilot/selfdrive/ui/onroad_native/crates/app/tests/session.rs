//! C API 로 그리는 스레드 전체를 켜고 끈다. 화면 대신 메모리에 그리고, 메시지는 아무도 보내지 않는다.

use std::ffi::{CString, c_char, c_void};
use std::fs;
use std::path::{Path, PathBuf};
use std::ptr;
use std::thread;
use std::time::{Duration, Instant};

// 이름을 부르지 않으면 C 함수가 함께 링크되지 않는다.
use carrot_onroad as _;

const CPU: u32 = 2;

#[repr(C)]
struct Config {
    size: u32,
    device: u32,
    present: u32,
    raster: u32,
    assets: *const c_char,
    locale: *const c_char,
}

#[repr(C)]
#[derive(Default)]
struct Event {
    kind: u32,
    value: i32,
}

#[repr(C)]
#[derive(Default)]
struct Stats {
    size: u32,
    frames: u64,
    dropped: u64,
    draw_ms_avg: f32,
    draw_ms_max: f32,
    last_error: i32,
}

unsafe extern "C" {
    fn carrot_onroad_create(config: *const Config, handle: *mut *mut c_void) -> i32;
    fn carrot_onroad_start(handle: *mut c_void, drm_fd: i32) -> i32;
    fn carrot_onroad_wait_event(handle: *mut c_void, timeout_ms: u32, event: *mut Event) -> i32;
    fn carrot_onroad_yield_display(handle: *mut c_void, timeout_ms: u32) -> i32;
    fn carrot_onroad_stats(handle: *mut c_void, stats: *mut Stats) -> i32;
    fn carrot_onroad_stop(handle: *mut c_void);
}

/// 다른 openpilot 과 섞이지 않게 메시지 큐를 놓을 임시 폴더.
struct Prefix(PathBuf);

impl Prefix {
    fn new() -> Self {
        let name = format!("app-test-{}", std::process::id());
        let folder = PathBuf::from(format!("/dev/shm/msgq_{name}"));
        fs::create_dir(&folder).unwrap();
        // SAFETY: 시험이 하나뿐이고 아직 스레드를 만들지 않았다.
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
    fn create() -> Self {
        let assets = concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets");
        assert!(Path::new(assets).is_dir());
        let (assets, locale) = (CString::new(assets).unwrap(), CString::new("main_ko").unwrap());
        let config = Config {
            size: size_of::<Config>() as u32,
            device: 1,
            present: 0,
            raster: CPU,
            assets: assets.as_ptr(),
            locale: locale.as_ptr(),
        };
        let mut handle = ptr::null_mut();
        // SAFETY: 넘긴 값은 부르는 동안 살아 있다.
        assert_eq!(unsafe { carrot_onroad_create(&config, &mut handle) }, 0);
        Self(handle)
    }

    fn frames(&self) -> u64 {
        let mut stats = Stats { size: size_of::<Stats>() as u32, ..Stats::default() };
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
        // SAFETY: 아직 멈추지 않은 handle 이다.
        unsafe { carrot_onroad_wait_event(self.0, 0, &mut Event::default()) == 0 }
    }
}

impl Drop for Handle {
    fn drop(&mut self) {
        // SAFETY: 한 번만 멈춘다.
        unsafe { carrot_onroad_stop(self.0) };
    }
}

// 환경 변수를 함께 쓰므로 시험을 하나로 둔다.
#[test]
fn the_whole_thread_draws_and_rests_in_turn() {
    let _prefix = Prefix::new();
    let handle = Handle::create();
    assert_eq!(handle.frames(), 0, "부르기 전에 그렸다");
    for _ in 0..3 {
        handle.draw();
        handle.rest();
    }
    handle.draw();
    assert!(handle.is_quiet());
}
