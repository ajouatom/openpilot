//! `include/carrot_onroad.h`의 구현. 패닉은 여기서 멈추고 오류 값이 된다.

use std::ffi::{CStr, OsStr, c_char, c_void};
use std::os::fd::{BorrowedFd, OwnedFd};
use std::os::unix::ffi::OsStrExt;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::path::Path;
use std::ptr;
use std::time::Duration;

use model::Device;

use crate::Failure;
use crate::app::{App, Follow, Options, Present, Raster};
use crate::record;
use crate::session::Event;

const ABI: u32 = 3;

#[repr(C)]
pub struct Config {
    size: u32,
    device: u32,
    present: u32,
    raster: u32,
    follow: u32,
    assets_dir: *const c_char,
    locale: *const c_char,
}

#[repr(C)]
pub struct EventOut {
    kind: u32,
    value: i32,
}

#[repr(C)]
pub struct StatsOut {
    size: u32,
    frames: u64,
    dropped: u64,
    draw_ms_avg: f32,
    draw_ms_max: f32,
    last_error: i32,
    uneven: u64,
    delay_ms_avg: f32,
}

/// 패닉이 C 로 넘어가지 않게 한다.
fn guarded(body: impl FnOnce() -> Result<i32, Failure>) -> i32 {
    match catch_unwind(AssertUnwindSafe(body)) {
        Ok(Ok(value)) => value,
        Ok(Err(failure)) => failure.code(),
        Err(_) => Failure::Panic.code(),
    }
}

/// # Safety
/// `handle`은 `create`가 준 것이고 아직 `stop`하지 않았거나 NULL 이어야 한다.
unsafe fn app<'a>(handle: *mut c_void) -> Result<&'a mut App, Failure> {
    // SAFETY: 위의 약속대로다. 헤더대로 한 스레드에서만 부르므로 빌린 것이 겹치지 않는다.
    unsafe { handle.cast::<App>().as_mut() }.ok_or(Failure::Argument)
}

/// # Safety
/// `text`는 NULL 이거나 0 으로 끝나는 글자여야 한다.
unsafe fn text<'a>(text: *const c_char) -> Option<&'a CStr> {
    // SAFETY: NULL 이 아니면 0 으로 끝난다는 것이 이 함수의 약속이다.
    (!text.is_null()).then(|| unsafe { CStr::from_ptr(text) })
}

/// # Safety
/// [`Config`]의 글자 포인터가 `text`의 약속을 지켜야 한다.
unsafe fn options(config: &Config) -> Result<Options, Failure> {
    // SAFETY: 부르는 쪽의 약속이다.
    let (folder, locale) = unsafe { (text(config.assets_dir), text(config.locale)) };
    let folder = folder.ok_or(Failure::Argument)?;
    Ok(Options {
        device: match config.device {
            1 => Device::C3,
            2 => Device::C4,
            0 => platform::device().unwrap_or(Device::C3),
            _ => return Err(Failure::Argument),
        },
        present: match config.present {
            0 => Present::Auto,
            1 => Present::Planes,
            2 => Present::Composite,
            _ => return Err(Failure::Argument),
        },
        raster: match config.raster {
            0 => Raster::Auto,
            1 => Raster::Gles,
            2 => Raster::Cpu,
            _ => return Err(Failure::Argument),
        },
        follow: match config.follow {
            0 | 2 => Follow::Model,
            1 => Follow::Camera,
            _ => return Err(Failure::Argument),
        },
        assets: Path::new(OsStr::from_bytes(folder.to_bytes())).to_owned(),
        locale: locale.and_then(|locale| locale.to_str().ok()).unwrap_or("en").to_owned(),
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn carrot_onroad_abi_version() -> u32 {
    ABI
}

/// # Safety
/// `config`는 `size`만큼 읽을 수 있고 `handle`은 쓸 수 있어야 한다.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn carrot_onroad_create(config: *const Config, handle: *mut *mut c_void) -> i32 {
    guarded(|| {
        if config.is_null() || handle.is_null() {
            return Err(Failure::Argument);
        }
        // SAFETY: NULL 이 아니고, 부르는 쪽이 크기를 맨 앞에 적어 두었다. 크기가 같을 때만 나머지를 읽는다.
        if unsafe { ptr::addr_of!((*config).size).read() } as usize != size_of::<Config>() {
            return Err(Failure::Argument);
        }
        // SAFETY: 크기를 확인했고, 글자들은 헤더의 약속대로 0 으로 끝난다.
        let app = App::new(unsafe { options(&*config) }?)?;
        // SAFETY: 쓸 수 있는 자리다.
        unsafe { handle.write(Box::into_raw(Box::new(app)).cast()) };
        Ok(0)
    })
}

/// # Safety
/// `handle`은 `create`가 준 것이어야 한다. `drm_fd`는 `yield_display`나 `stop`까지 열려 있어야 한다.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn carrot_onroad_start(handle: *mut c_void, drm_fd: i32) -> i32 {
    // SAFETY: 부르는 쪽의 약속이다.
    guarded(|| unsafe { app(handle) }?.start(drm_fd).map(|()| 0))
}

/// # Safety
/// `handle`은 `create`가 준 것이고 `out`은 쓸 수 있어야 한다.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn carrot_onroad_wait_event(
    handle: *mut c_void,
    timeout_ms: u32,
    out: *mut EventOut,
) -> i32 {
    guarded(|| {
        if out.is_null() {
            return Err(Failure::Argument);
        }
        // SAFETY: 부르는 쪽의 약속이다.
        let app = unsafe { app(handle) }?;
        let Some(event) = app.wait_event(Duration::from_millis(timeout_ms.into())) else { return Ok(0) };
        let (kind, value) = match event {
            Event::Settings { toggles } => (1, toggles.into()),
            Event::CarrotWeb => (2, 0),
            Event::Failed(failure) => (3, failure.code()),
            Event::Touched => (4, 0),
            Event::Experimental => (5, 0),
        };
        // SAFETY: NULL 이 아니고 쓸 수 있는 자리다.
        unsafe { out.write(EventOut { kind, value }) };
        Ok(1)
    })
}

/// # Safety
/// `handle`은 `create`가 준 것이어야 한다.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn carrot_onroad_yield_display(handle: *mut c_void, timeout_ms: u32) -> i32 {
    let timeout = Duration::from_millis(timeout_ms.into());
    // SAFETY: 부르는 쪽의 약속이다.
    guarded(|| unsafe { app(handle) }?.yield_display(timeout).map(|()| 0))
}

/// # Safety
/// `handle`은 `create`가 준 것이고 `out`은 `size`만큼 쓸 수 있어야 한다.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn carrot_onroad_stats(handle: *mut c_void, out: *mut StatsOut) -> i32 {
    guarded(|| {
        // SAFETY: NULL 이 아니면 맨 앞의 크기는 읽을 수 있다.
        if out.is_null() || unsafe { ptr::addr_of!((*out).size).read() } as usize != size_of::<StatsOut>() {
            return Err(Failure::Argument);
        }
        // SAFETY: 부르는 쪽의 약속이다.
        let (stats, failure) = unsafe { app(handle) }?.stats();
        let written = StatsOut {
            size: size_of::<StatsOut>() as u32,
            frames: stats.frames,
            dropped: stats.dropped,
            draw_ms_avg: stats.average_ms(),
            draw_ms_max: stats.longest_ms(),
            last_error: failure.map_or(0, Failure::code),
            uneven: stats.uneven,
            delay_ms_avg: stats.delay_ms(),
        };
        // SAFETY: 크기를 확인한 쓸 수 있는 자리다.
        unsafe { out.write(written) };
        Ok(0)
    })
}

/// 빌린 소켓의 복제. 음수면 `None`
///
/// # Safety
/// `socket`이 음수가 아니면 부르는 동안 열려 있어야 한다.
unsafe fn socket(socket: i32) -> Result<Option<OwnedFd>, Failure> {
    if socket < 0 {
        return Ok(None);
    }
    // SAFETY: 부르는 쪽의 약속이다.
    let borrowed = unsafe { BorrowedFd::borrow_raw(socket) };
    borrowed.try_clone_to_owned().map(Some).map_err(|error| Failure::Argument.because(error))
}

/// # Safety
/// `handle`은 `create`가 준 것이어야 한다. `fd`가 음수가 아니면 부르는 동안 열려 있어야 한다.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn carrot_onroad_record(handle: *mut c_void, fd: i32) -> i32 {
    guarded(|| {
        // SAFETY: 부르는 쪽의 약속이다.
        let (app, socket) = unsafe { (app(handle)?, socket(fd)?) };
        app.record(socket);
        Ok(0)
    })
}

/// # Safety
/// `fd`는 부르는 동안 열려 있고 `folder`는 0 으로 끝나는 글자여야 한다.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn carrot_onroad_recorder(fd: i32, device: u32, folder: *const c_char) -> i32 {
    guarded(|| {
        // SAFETY: 부르는 쪽의 약속이다.
        let (socket, folder) = unsafe { (socket(fd)?, text(folder)) };
        let device = match device {
            1 => Device::C3,
            2 => Device::C4,
            _ => return Err(Failure::Argument),
        };
        let (Some(socket), Some(folder)) = (socket, folder) else { return Err(Failure::Argument) };
        let plan = record::plan(device, Path::new(OsStr::from_bytes(folder.to_bytes())));
        recorder::run(socket, &plan).map(|()| 0).map_err(|error| Failure::Recording.because(error))
    })
}

/// # Safety
/// `handle`은 `create`가 준 것이거나 NULL 이고, 부른 뒤에는 쓰지 않는다. 다른 호출과 겹치면 안 된다.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn carrot_onroad_stop(handle: *mut c_void) {
    if handle.is_null() {
        return;
    }
    let _ = catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: `create`가 `Box::into_raw`로 만든 것을 한 번만 되돌린다.
        drop(unsafe { Box::from_raw(handle.cast::<App>()) });
    }));
}

#[cfg(test)]
mod tests;
