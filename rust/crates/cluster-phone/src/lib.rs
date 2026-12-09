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
        let mut hud =
            RemoteHud::new(root, params_dir, width, height).map_err(|error| error.to_string())?;
        hud.open().map_err(|error| error.to_string())?;
        Ok(Box::into_raw(Box::new(Handle { hud })))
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
        handle.hud.feed(payload).map_err(|error| error.to_string())?;
        Ok(0)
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
        let frame = handle
            .hud
            .render(utc_offset_seconds)
            .map_err(|error| error.to_string())?;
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
pub mod jni;
