//! `libcarrot_onroad.so` (see its `include/carrot_onroad.h`) and the two
//! libdrm calls that empty a display left behind.
use super::{failure, Result};
use libloading::Library;
use std::{
    ffi::{c_char, c_int, c_void, CString},
    os::fd::{AsRawFd, BorrowedFd, RawFd},
    path::Path,
    ptr::{null, null_mut},
    sync::Arc,
    time::Duration,
};

#[repr(C)]
struct Config {
    size: u32,
    device: u32,
    present: u32,
    raster: u32,
    follow: u32,
    assets: *const c_char,
    locale: *const c_char,
}

#[repr(C)]
#[derive(Default)]
struct RawEvent {
    kind: u32,
    value: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub(super) struct Stats {
    size: u32,
    pub frames: u64,
    pub dropped: u64,
    pub draw_ms_avg: f32,
    pub draw_ms_max: f32,
    pub last_error: i32,
    pub uneven: u64,
    pub delay_ms_avg: f32,
}

type Handle = *mut c_void;
struct Api {
    create: unsafe extern "C" fn(*const Config, *mut Handle) -> i32,
    start: unsafe extern "C" fn(Handle, i32) -> i32,
    wait_event: unsafe extern "C" fn(Handle, u32, *mut RawEvent) -> i32,
    yield_display: unsafe extern "C" fn(Handle, u32) -> i32,
    stats: unsafe extern "C" fn(Handle, *mut Stats) -> i32,
    record: unsafe extern "C" fn(Handle, i32) -> i32,
    stop: unsafe extern "C" fn(Handle),
    _library: Library,
}

fn open(path: &Path) -> Result<Library> {
    // SAFETY: the caller checked the file against its manifest. The library has
    // no constructors that touch process state.
    unsafe { Library::new(path) }.map_err(|error| failure(format!("cannot load: {error}")))
}

macro_rules! symbol {
    ($library:expr, $name:literal) => {
        // SAFETY: the target field has the type declared in carrot_onroad.h, and
        // Api keeps the library loaded for as long as the pointer.
        *unsafe { $library.get(concat!("carrot_onroad_", $name, "\0").as_bytes()) }
            .map_err(|error| failure(format!("missing function: {error}")))?
    };
}

impl Api {
    fn load(path: &Path) -> Result<Self> {
        let library = open(path)?;
        let version: unsafe extern "C" fn() -> u32 = symbol!(library, "abi_version");
        // SAFETY: takes nothing and returns a number.
        let version = unsafe { version() };
        if version != super::ABI {
            return Err(failure(format!("ABI {version}, expected {}", super::ABI)));
        }
        Ok(Self {
            create: symbol!(library, "create"),
            start: symbol!(library, "start"),
            wait_event: symbol!(library, "wait_event"),
            yield_display: symbol!(library, "yield_display"),
            stats: symbol!(library, "stats"),
            record: symbol!(library, "record"),
            stop: symbol!(library, "stop"),
            _library: library,
        })
    }
}

pub(super) struct Options<'a> {
    pub device: u32,
    pub present: u32,
    pub raster: u32,
    pub follow: u32,
    pub assets: &'a Path,
    pub locale: &'a str,
}

/// The renderer. Used from the UI thread only; `stop` consumes it and may
/// finish on another thread.
pub(super) struct Renderer {
    api: Arc<Api>,
    handle: Handle,
}

/// Lets `stop`, which the C API allows on any thread, leave the UI thread.
struct Stopping(Arc<Api>, Handle);
// SAFETY: the handle is moved, never shared: `Renderer::stop` consumed the only owner.
unsafe impl Send for Stopping {}
impl Stopping {
    fn run(self) {
        // SAFETY: a live handle from `create`, used here for the last time.
        unsafe { (self.0.stop)(self.1) }
    }
}

fn check(name: &str, result: i32) -> Result<()> {
    if result == 0 {
        Ok(())
    } else {
        Err(failure(format!("{name} failed ({result})")))
    }
}

impl Renderer {
    pub fn create(path: &Path, options: &Options<'_>) -> Result<Self> {
        let api = Api::load(path)?;
        let text = |value: &str| CString::new(value).map_err(|_| failure("NUL in an option"));
        let assets = text(
            options
                .assets
                .to_str()
                .ok_or_else(|| failure("asset path"))?,
        )?;
        let locale = text(options.locale)?;
        let config = Config {
            size: u32::try_from(size_of::<Config>()).unwrap_or(0),
            device: options.device,
            present: options.present,
            raster: options.raster,
            follow: options.follow,
            assets: assets.as_ptr(),
            locale: locale.as_ptr(),
        };
        let mut handle = null_mut();
        // SAFETY: the config and both strings outlive the call, which copies them.
        check("create", unsafe { (api.create)(&config, &mut handle) })?;
        if handle.is_null() {
            return Err(failure("create returned nothing"));
        }
        Ok(Self {
            api: Arc::new(api),
            handle,
        })
    }
    pub fn start(&self, drm: BorrowedFd<'_>) -> Result<()> {
        // SAFETY: live handle. The library borrows the descriptor, which the host
        // keeps open for the life of the process.
        check("start", unsafe {
            (self.api.start)(self.handle, drm.as_raw_fd())
        })
    }
    /// The next event as (kind, value), or None after `timeout`.
    pub fn wait_event(&self, timeout: Duration) -> Result<Option<(u32, i32)>> {
        let mut event = RawEvent::default();
        let timeout = u32::try_from(timeout.as_millis()).unwrap_or(u32::MAX);
        // SAFETY: live handle and a valid place for one event.
        match unsafe { (self.api.wait_event)(self.handle, timeout, &mut event) } {
            0 => Ok(None),
            result if result > 0 => Ok(Some((event.kind, event.value))),
            result => Err(failure(format!("wait_event failed ({result})"))),
        }
    }
    pub fn yield_display(&self, timeout: Duration) -> Result<()> {
        let timeout = u32::try_from(timeout.as_millis()).unwrap_or(u32::MAX);
        // SAFETY: live handle.
        check("yield_display", unsafe {
            (self.api.yield_display)(self.handle, timeout)
        })
    }
    pub fn stats(&self) -> Option<Stats> {
        let mut stats = Stats {
            size: u32::try_from(size_of::<Stats>()).unwrap_or(0),
            ..Default::default()
        };
        // SAFETY: live handle and a struct whose size field tells its length.
        (unsafe { (self.api.stats)(self.handle, &mut stats) } == 0).then_some(stats)
    }
    /// Send the shown pictures to a recorder. None ends it. The descriptor is duplicated.
    pub fn record(&self, socket: Option<BorrowedFd<'_>>) -> Result<()> {
        let socket = socket.map_or(-1, |fd| fd.as_raw_fd());
        // SAFETY: live handle; the library duplicates the descriptor before returning.
        check("record", unsafe { (self.api.record)(self.handle, socket) })
    }
    /// Give the display back, stop and free it. False when it did not answer in time.
    pub fn stop(self, timeout: Duration) -> bool {
        let stopping = Stopping(self.api, self.handle);
        let (done, wait) = std::sync::mpsc::channel();
        let thread = std::thread::Builder::new()
            .name("onroad-stop".into())
            .spawn(move || {
                stopping.run();
                // The receiver is gone once the wait timed out.
                let _ = done.send(());
            });
        thread.is_ok() && wait.recv_timeout(timeout).is_ok()
    }
}

/// The recorder process: writes videos into `folder` until the socket closes.
pub(super) fn record_until_closed(
    path: &Path,
    socket: RawFd,
    device: u32,
    folder: &str,
) -> Result<i32> {
    let library = open(path)?;
    let run: unsafe extern "C" fn(i32, u32, *const c_char) -> i32 = symbol!(library, "recorder");
    let folder = CString::new(folder).map_err(|_| failure("NUL in the folder"))?;
    // SAFETY: the inherited socket belongs to this process alone and the string
    // outlives the call.
    Ok(unsafe { run(socket, device, folder.as_ptr()) })
}

#[repr(C)]
struct PlaneResources {
    count: u32,
    planes: *const u32,
}

#[repr(C)]
struct Resources {
    framebuffer_count: c_int,
    framebuffers: *const u32,
    crtc_count: c_int,
    crtcs: *const u32,
}

type SetPlane = unsafe extern "C" fn(
    c_int,
    u32,
    u32,
    u32,
    u32,
    i32,
    i32,
    u32,
    u32,
    u32,
    u32,
    u32,
    u32,
) -> c_int;
type SetCrtc =
    unsafe extern "C" fn(c_int, u32, u32, u32, u32, *const u32, c_int, *const c_void) -> c_int;

/// Turn every plane and the first CRTC off, so raylib sets a mode again.
pub(super) fn turn_off_display(drm: BorrowedFd<'_>) -> Result<i32> {
    let error = |error: libloading::Error| failure(error.to_string());
    let fd = drm.as_raw_fd();
    // SAFETY: the types below match xf86drmMode.h. The two result structs are read
    // before anything frees them (this process never does; it happens once), and
    // every count bounds the array next to it.
    unsafe {
        let library = Library::new("libdrm.so.2").map_err(error)?;
        let resources: unsafe extern "C" fn(c_int) -> *const Resources =
            *library.get(b"drmModeGetResources\0").map_err(error)?;
        let planes: unsafe extern "C" fn(c_int) -> *const PlaneResources =
            *library.get(b"drmModeGetPlaneResources\0").map_err(error)?;
        let set_plane: SetPlane = *library.get(b"drmModeSetPlane\0").map_err(error)?;
        let set_crtc: SetCrtc = *library.get(b"drmModeSetCrtc\0").map_err(error)?;
        let resources = resources(fd)
            .as_ref()
            .ok_or_else(|| failure("no DRM resources"))?;
        if resources.crtc_count < 1 || resources.crtcs.is_null() {
            return Err(failure("no CRTC"));
        }
        if let Some(planes) = planes(fd).as_ref().filter(|found| !found.planes.is_null()) {
            for index in 0..planes.count as usize {
                set_plane(
                    fd,
                    *planes.planes.add(index),
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                );
            }
        }
        Ok(set_crtc(fd, *resources.crtcs, 0, 0, 0, null(), 0, null()))
    }
}
