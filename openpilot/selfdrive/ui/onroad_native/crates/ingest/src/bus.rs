//! msgq 구독. 만든 스레드로만 깨우는 신호가 오므로 렌더 스레드에서 만들고 쓴다.
//!
//! 100 Hz 서비스까지 저마다 깨우면 한 장에 서른 번 넘게 깬다. 기다리는 서비스 하나만 깨우고,
//! 나머지는 큐에 쌓인 것을 그때 함께 읽는다.

use std::ffi::{CString, c_char, c_int};
use std::io;
use std::marker::PhantomData;
use std::ptr::NonNull;
use std::time::Duration;

use crate::Service;

#[repr(C)]
struct RawBus {
    _private: [u8; 0],
}

unsafe extern "C" {
    fn ingest_bus_open(names: *const *const c_char, sizes: *const usize, count: usize) -> *mut RawBus;
    fn ingest_bus_close(bus: *mut RawBus);
    fn ingest_bus_leave(bus: *mut RawBus);
    fn ingest_bus_wait(bus: *mut RawBus, index: usize, timeout_ms: c_int) -> bool;
    fn ingest_bus_receive(bus: *mut RawBus, index: usize, size: *mut usize) -> *const u8;
}

/// `Service::ALL` 전부를 구독한다. 놓친 것은 건너뛰고 늘 가장 새 메시지만 준다.
pub struct Bus {
    raw: NonNull<RawBus>,
    /// 다른 스레드로 넘기지 못하게 한다.
    _thread: PhantomData<*const ()>,
}

impl Bus {
    pub fn open() -> io::Result<Self> {
        let names: Vec<CString> = Service::ALL
            .iter()
            .map(|service| CString::new(service.name()).expect("서비스 이름에는 0 이 없다"))
            .collect();
        let names: Vec<*const c_char> = names.iter().map(|name| name.as_ptr()).collect();
        let sizes: Vec<usize> = Service::ALL.iter().map(|service| service.queue_bytes()).collect();
        // SAFETY: 두 배열은 `count`개이고, 이름은 0 으로 끝나며 호출하는 동안 살아 있다.
        let raw = unsafe { ingest_bus_open(names.as_ptr(), sizes.as_ptr(), Service::ALL.len()) };
        let raw = NonNull::new(raw).ok_or_else(io::Error::last_os_error)?;
        Ok(Self { raw, _thread: PhantomData })
    }

    /// 그 서비스의 새 메시지를 기다린다. 다른 서비스의 소식으로는 돌아오지 않는다.
    pub fn wait(&mut self, service: Service, timeout: Duration) -> bool {
        let timeout_ms = c_int::try_from(timeout.as_millis()).unwrap_or(c_int::MAX);
        // SAFETY: `raw`는 살아 있고, 서비스 번호는 구독한 차례와 같다.
        unsafe { ingest_bus_wait(self.raw.as_ptr(), service as usize, timeout_ms) }
    }

    /// 새로 온 것을 서비스마다 하나씩 넘긴다. 기다리지 않는다.
    pub fn drain(&mut self, mut each: impl FnMut(Service, &[u8])) {
        for &service in Service::ALL {
            let mut size = 0;
            // SAFETY: `raw`는 살아 있고, 서비스 번호는 구독한 차례와 같다.
            let data = unsafe { ingest_bus_receive(self.raw.as_ptr(), service as usize, &mut size) };
            if data.is_null() {
                continue;
            }
            // SAFETY: 심이 따로 복사해 둔 `size`바이트이고, 다음 `receive`까지 그대로다.
            each(service, unsafe { std::slice::from_raw_parts(data, size) });
        }
    }

    /// 구독 자리를 돌려주고 닫는다. 그냥 버리면 자리는 보내는 쪽이 다시 켜질 때까지 남는다. 마흔이 차면 msgq 가
    /// 모두를 내보내므로, 주행 중에 여러 번 켜고 끄는 프로그램은 이것으로 닫는다.
    pub fn leave(self) {
        // SAFETY: `raw`는 살아 있다. 이어서 `drop`이 닫는다.
        unsafe { ingest_bus_leave(self.raw.as_ptr()) }
    }
}

impl Drop for Bus {
    fn drop(&mut self) {
        // SAFETY: `open`이 만든 것을 한 번만 닫는다.
        unsafe { ingest_bus_close(self.raw.as_ptr()) }
    }
}
