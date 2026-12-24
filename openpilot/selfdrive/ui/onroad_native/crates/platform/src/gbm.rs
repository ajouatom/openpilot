//! 화면에 걸 수 있는 버퍼를 GPU 와 나눠 쓰게 해 주는 libgbm. 기기에서는 Adreno 의 것, PC 에서는 Mesa 의 것이라
//! 링크하지 않고 실행할 때 연다. 없으면 오류를 돌려주고 기존 화면으로 간다.

use core::ffi::c_void;
use core::ptr::NonNull;
use std::os::fd::{AsRawFd, BorrowedFd};
use std::rc::Rc;

use libloading::Library;

use crate::Error;

const NAMES: [&str; 2] = ["libgbm.so.1", "libgbm.so"];

const USE_SCANOUT: u32 = 1 << 0;
const USE_RENDERING: u32 = 1 << 2;

struct Functions {
    create_device: unsafe extern "C" fn(i32) -> *mut c_void,
    destroy_device: unsafe extern "C" fn(*mut c_void),
    create_surface: unsafe extern "C" fn(*mut c_void, u32, u32, u32, u32) -> *mut c_void,
    destroy_surface: unsafe extern "C" fn(*mut c_void),
    lock_front: unsafe extern "C" fn(*mut c_void) -> *mut c_void,
    release: unsafe extern "C" fn(*mut c_void, *mut c_void),
    stride: unsafe extern "C" fn(*mut c_void) -> u32,
    /// 원래는 8 바이트 union 이다. 정수 하나와 돌려주는 방법이 같다
    handle: unsafe extern "C" fn(*mut c_void) -> u64,
    /// 함수들이 사는 곳. 가장 늦게 닫힌다
    _library: Library,
}

impl Functions {
    fn load() -> Result<Self, Error> {
        // SAFETY: 시스템의 그래픽 라이브러리이고, 여는 것만으로 다른 상태를 바꾸지 않는다.
        let open = |name| unsafe { Library::new(name) };
        let library =
            open(NAMES[0]).or_else(|_| open(NAMES[1])).map_err(|e| Error::new(format!("libgbm: {e}")))?;
        // SAFETY: 모양은 gbm.h 의 선언과 같다.
        unsafe {
            Ok(Self {
                create_device: symbol(&library, "gbm_create_device")?,
                destroy_device: symbol(&library, "gbm_device_destroy")?,
                create_surface: symbol(&library, "gbm_surface_create")?,
                destroy_surface: symbol(&library, "gbm_surface_destroy")?,
                lock_front: symbol(&library, "gbm_surface_lock_front_buffer")?,
                release: symbol(&library, "gbm_surface_release_buffer")?,
                stride: symbol(&library, "gbm_bo_get_stride")?,
                handle: symbol(&library, "gbm_bo_get_handle")?,
                _library: library,
            })
        }
    }
}

/// # Safety
/// `T`는 그 이름의 함수 모양과 같아야 한다.
unsafe fn symbol<T: Copy>(library: &Library, name: &str) -> Result<T, Error> {
    // SAFETY: 부르는 쪽의 약속이다.
    let found = unsafe { library.get::<T>(name.as_bytes()) };
    found.map(|symbol| *symbol).map_err(|e| Error::new(format!("libgbm: {e}")))
}

pub struct Device {
    functions: Functions,
    raw: NonNull<c_void>,
}

impl Device {
    /// `fd`는 이 값보다 오래 열려 있어야 한다.
    pub fn new(fd: BorrowedFd<'_>) -> Result<Rc<Self>, Error> {
        let functions = Functions::load()?;
        // SAFETY: 열린 fd 를 준다.
        let raw = unsafe { (functions.create_device)(fd.as_raw_fd()) };
        let raw = NonNull::new(raw).ok_or_else(|| Error::last_os("GBM 장치"))?;
        Ok(Rc::new(Self { functions, raw }))
    }

    pub fn as_ptr(&self) -> *mut c_void {
        self.raw.as_ptr()
    }
}

impl Drop for Device {
    fn drop(&mut self) {
        // SAFETY: 우리가 만들었고, 표면은 Rc 로 이것을 붙들고 있어 남아 있지 않다.
        unsafe { (self.functions.destroy_device)(self.raw.as_ptr()) };
    }
}

/// GPU 가 그리고 화면이 읽는 버퍼 몇 장.
pub struct Surface {
    device: Rc<Device>,
    raw: NonNull<c_void>,
}

/// 다 그린 버퍼 한 장. 돌려줄 때까지 GPU 가 다시 쓰지 않는다.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Buffer {
    raw: NonNull<c_void>,
    pub handle: u32,
    pub stride: u32,
}

impl Surface {
    pub fn new(device: &Rc<Device>, [width, height]: [u32; 2], format: u32) -> Result<Self, Error> {
        let create = device.functions.create_surface;
        // SAFETY: 살아 있는 장치이다.
        let raw = unsafe { create(device.as_ptr(), width, height, format, USE_SCANOUT | USE_RENDERING) };
        let raw = NonNull::new(raw).ok_or_else(|| Error::last_os("GBM 표면"))?;
        Ok(Self { device: device.clone(), raw })
    }

    pub fn as_ptr(&self) -> *mut c_void {
        self.raw.as_ptr()
    }

    /// 방금 `eglSwapBuffers`한 버퍼. 바꾸기 한 번에 한 번만 부른다.
    pub fn lock_front(&self) -> Result<Buffer, Error> {
        let f = &self.device.functions;
        // SAFETY: 살아 있는 표면이고 방금 버퍼를 바꿨다.
        let raw = unsafe { (f.lock_front)(self.raw.as_ptr()) };
        let raw = NonNull::new(raw).ok_or_else(|| Error::new("그린 버퍼를 얻지 못했습니다"))?;
        // SAFETY: 방금 받은 버퍼이다. 번호는 union 의 앞쪽 32 비트다.
        let (handle, stride) = unsafe { ((f.handle)(raw.as_ptr()) as u32, (f.stride)(raw.as_ptr())) };
        Ok(Buffer { raw, handle, stride })
    }

    /// 이 표면에서 얻은 버퍼를 한 번만 돌려준다.
    pub fn release(&self, buffer: Buffer) {
        // SAFETY: `lock_front`가 준 버퍼이고 표면이 살아 있다.
        unsafe { (self.device.functions.release)(self.raw.as_ptr(), buffer.raw.as_ptr()) };
    }
}

impl Drop for Surface {
    fn drop(&mut self) {
        // SAFETY: 우리가 만들었고 EGL 표면은 먼저 버렸다.
        unsafe { (self.device.functions.destroy_surface)(self.raw.as_ptr()) };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs::File;
    use std::os::fd::AsFd;

    /// 화면 장치가 없는 PC 에서는 이름이 모두 맞는지까지만 본다. Mesa 는 DRM 이 아닌 fd 도 받아 준다.
    #[test]
    fn every_function_exists() {
        if let Err(error) = Functions::load() {
            assert!(error.to_string().contains("libgbm"));
            eprintln!("건너뜀: {error}");
            return;
        }
        let other = File::open("/dev/null").unwrap();
        drop(Device::new(other.as_fd()));
    }
}
