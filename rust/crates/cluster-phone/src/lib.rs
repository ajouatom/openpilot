//! C ABI of the phone cluster HUD (`libcarrot_hud.so`).
//!
//! All calls for one handle must come from the same thread: the renderer's
//! EGL context is current on the thread that called [`carrot_hud_new`].
//! Errors are reported by return value; [`carrot_hud_error`] gives the last
//! message on the calling thread.
use openpilot_cluster::remote::RemoteHud;
use std::{
    cell::RefCell,
    ffi::{c_char, c_int, CStr, CString},
    panic::{catch_unwind, AssertUnwindSafe},
    path::Path,
    ptr,
};

pub struct Handle {
    hud: RemoteHud,
    /// Snapshots accepted and frames drawn, for the first-of-each log lines.
    fed: u64,
    rendered: u64,
    /// Failed snapshots and frames: logged at the 1st, 2nd, 4th, 8th, ...
    failures: u64,
    /// Navigation media pieces (0x4001) taken.
    navi: u64,
}

impl Handle {
    fn failed(&mut self, what: &str, error: &str) {
        self.failures += 1;
        if self.failures.is_power_of_two() {
            eprintln!("carrot_hud: {what} failed ({} so far): {error}", self.failures);
        }
    }
}

thread_local! {
    static LAST_ERROR: RefCell<CString> = RefCell::new(CString::default());
}

fn fail(message: &str) {
    let text = CString::new(message.replace('\0', " ")).unwrap_or_default();
    LAST_ERROR.with(|slot| *slot.borrow_mut() = text);
}

fn guarded<T>(fallback: T, body: impl FnOnce() -> Result<T, String>) -> T {
    match catch_unwind(AssertUnwindSafe(body)) {
        Ok(Ok(value)) => value,
        Ok(Err(message)) => {
            fail(&message);
            fallback
        }
        Err(panic) => {
            let message = panic
                .downcast_ref::<&str>()
                .map(ToString::to_string)
                .or_else(|| panic.downcast_ref::<String>().cloned())
                .unwrap_or_else(|| "panic".into());
            fail(&format!("panic: {message}"));
            fallback
        }
    }
}

/// # Safety
/// `text` must be null or a NUL-terminated string.
unsafe fn path<'a>(text: *const c_char) -> Result<&'a Path, String> {
    if text.is_null() {
        return Err("null path".into());
    }
    // SAFETY: caller passes a NUL-terminated string.
    let text = unsafe { CStr::from_ptr(text) };
    Ok(Path::new(text.to_str().map_err(|_| "path is not UTF-8")?))
}

/// Creates the renderer and opens its offscreen surface. Returns null on
/// failure.
///
/// # Safety
/// `root` and `params_dir` must be NUL-terminated strings.
#[no_mangle]
pub unsafe extern "C" fn carrot_hud_new(
    root: *const c_char,
    params_dir: *const c_char,
    width: c_int,
    height: c_int,
) -> *mut Handle {
    guarded(ptr::null_mut(), || {
        // SAFETY: forwarded caller contract.
        let (root, params_dir) = unsafe { (path(root)?, path(params_dir)?) };
        if !(16..=4096).contains(&width) || !(16..=4096).contains(&height) {
            return Err(format!("invalid size {width}x{height}"));
        }
        // Each stage on stderr (logcat on a phone): a stage that never ends
        // shows as the last line.
        let started = std::time::Instant::now();
        eprintln!("carrot_hud: new {width}x{height} root {}", root.display());
        let mut hud = RemoteHud::new(root, params_dir, width, height).map_err(|error| {
            eprintln!("carrot_hud: new failed: {error}");
            error.to_string()
        })?;
        eprintln!("carrot_hud: state ready in {} ms; opening the renderer", started.elapsed().as_millis());
        hud.open().map_err(|error| {
            eprintln!("carrot_hud: open failed: {error}");
            error.to_string()
        })?;
        eprintln!("carrot_hud: renderer open in {} ms", started.elapsed().as_millis());
        #[cfg(target_os = "android")]
        hud.attach_navi(h264::factory());
        Ok(Box::into_raw(Box::new(Handle { hud, fed: 0, rendered: 0, failures: 0, navi: 0 })))
    })
}

/// Accepts one 0x4000 snapshot payload. Returns 0, or -1 on error.
///
/// # Safety
/// `handle` comes from [`carrot_hud_new`]; `data` points to `len` bytes.
#[no_mangle]
pub unsafe extern "C" fn carrot_hud_feed(handle: *mut Handle, data: *const u8, len: usize) -> c_int {
    guarded(-1, || {
        // SAFETY: caller passes a live handle from carrot_hud_new.
        let handle = unsafe { handle.as_mut() }.ok_or("null handle")?;
        if data.is_null() {
            return Err("null snapshot".into());
        }
        // SAFETY: caller passes `len` readable bytes.
        let payload = unsafe { std::slice::from_raw_parts(data, len) };
        if let Err(error) = handle.hud.feed(payload) {
            let error = error.to_string();
            handle.failed(&format!("snapshot of {len} bytes"), &error);
            return Err(error);
        }
        handle.fed += 1;
        if handle.fed == 1 {
            eprintln!("carrot_hud: first snapshot accepted, {len} bytes");
        }
        Ok(0)
    })
}

/// Takes navigation media pieces (0x4001 payloads), each as a 4-byte
/// little-endian length and then the piece. Returns the number of pieces,
/// or -1 on error.
///
/// # Safety
/// `handle` comes from [`carrot_hud_new`]; `data` points to `len` bytes.
#[no_mangle]
pub unsafe extern "C" fn carrot_hud_navi(handle: *mut Handle, data: *const u8, len: usize) -> c_int {
    guarded(-1, || {
        // SAFETY: caller passes a live handle from carrot_hud_new.
        let handle = unsafe { handle.as_mut() }.ok_or("null handle")?;
        if data.is_null() {
            return Err("null navigation media".into());
        }
        // SAFETY: caller passes `len` readable bytes.
        let mut rest = unsafe { std::slice::from_raw_parts(data, len) };
        let mut pieces = 0;
        while rest.len() >= 4 {
            let size = u32::from_le_bytes(rest[..4].try_into().expect("4 bytes")) as usize;
            let Some(piece) = rest.get(4..4 + size) else {
                return Err(format!("navigation media piece of {size} bytes cut short"));
            };
            handle.hud.feed_navi(piece).map_err(|error| error.to_string())?;
            rest = &rest[4 + size..];
            pieces += 1;
        }
        if handle.navi == 0 && pieces > 0 {
            eprintln!("carrot_hud: first navigation media from the comma, {pieces} pieces");
        }
        handle.navi += u64::try_from(pieces).unwrap_or(0);
        Ok(pieces)
    })
}
/// Draws one frame as RGBA (row-major, width*height*4 bytes) into `out`.
/// Returns 0, or -1 on error.
///
/// # Safety
/// `handle` comes from [`carrot_hud_new`]; `out` points to `capacity` bytes.
#[no_mangle]
pub unsafe extern "C" fn carrot_hud_render(
    handle: *mut Handle,
    utc_offset_seconds: c_int,
    out: *mut u8,
    capacity: usize,
) -> c_int {
    guarded(-1, || {
        // SAFETY: caller passes a live handle from carrot_hud_new.
        let handle = unsafe { handle.as_mut() }.ok_or("null handle")?;
        if out.is_null() {
            return Err("null frame buffer".into());
        }
        let started = std::time::Instant::now();
        let frame = match handle.hud.render(utc_offset_seconds) {
            Ok(frame) => frame,
            Err(error) => {
                let error = error.to_string();
                handle.failed("frame", &error);
                return Err(error);
            }
        };
        handle.rendered += 1;
        if handle.rendered == 1 {
            eprintln!(
                "carrot_hud: first frame {}x{} in {} ms",
                frame.width,
                frame.height,
                started.elapsed().as_millis()
            );
        }
        if frame.rgba.len() > capacity {
            return Err(format!(
                "frame {}x{} needs {} bytes, buffer has {capacity}",
                frame.width,
                frame.height,
                frame.rgba.len()
            ));
        }
        // SAFETY: `out` has `capacity` writable bytes, checked above.
        unsafe { ptr::copy_nonoverlapping(frame.rgba.as_ptr(), out, frame.rgba.len()) };
        Ok(0)
    })
}

/// Overrides the cluster HUD screen mode (`-1..=8`), or passes `< -1` to
/// follow the comma's `ClusterHudScreenMode` param. Returns 0, or -1 on error.
///
/// # Safety
/// `handle` comes from [`carrot_hud_new`].
#[no_mangle]
pub unsafe extern "C" fn carrot_hud_set_screen_mode(handle: *mut Handle, mode: c_int) -> c_int {
    guarded(-1, || {
        // SAFETY: caller passes a live handle from carrot_hud_new.
        let handle = unsafe { handle.as_mut() }.ok_or("null handle")?;
        let override_mode = (mode >= -1).then_some(i64::from(mode));
        handle.hud.set_screen_mode_override(override_mode);
        Ok(0)
    })
}

/// Last error on this thread (valid until the next failing call).
#[no_mangle]
pub extern "C" fn carrot_hud_error() -> *const c_char {
    LAST_ERROR.with(|slot| slot.borrow().as_ptr())
}

/// # Safety
/// `handle` comes from [`carrot_hud_new`] and is not used afterwards.
#[no_mangle]
pub unsafe extern "C" fn carrot_hud_free(handle: *mut Handle) {
    if handle.is_null() {
        return;
    }
    guarded((), || {
        // SAFETY: caller hands back ownership of a live handle.
        let mut handle = unsafe { Box::from_raw(handle) };
        handle.hud.close().map_err(|error| error.to_string())
    });
}

#[cfg(target_os = "android")]
mod h264;
#[cfg(target_os = "android")]
pub mod jni;
