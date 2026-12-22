use std::ffi::{CStr, c_char, c_void};
use std::ptr::NonNull;
use std::time::Duration;

use crate::{DecodeError, MAX_FRAME_BYTES, Sample, Service, decode, log_capnp};
use capnp::traits::HasTypeId;

unsafe extern "C" {
    fn cw_open(name: *const c_char, event_type: u64) -> *mut c_void;
    fn cw_attach(name: *const c_char, event_type: u64) -> *mut c_void;
    fn cw_read(
        handle: *mut c_void,
        timeout_ms: u32,
        bytes: *mut u8,
        capacity: usize,
        received_ns: *mut u64,
        alive: *mut bool,
    ) -> i32;
    fn cw_close(handle: *mut c_void);
}

#[derive(Debug, PartialEq)]
pub enum ReadError {
    Unavailable,
    TimeoutOutOfRange,
    Transport,
    Decode(DecodeError),
}

#[derive(Debug)]
pub struct Poll {
    pub received_ns: u64,
    pub alive: bool,
    /// None means no update. A sample with valid=false is still an update.
    pub update: Option<Sample>,
}

// NonNull keeps the handle !Send + !Sync. msgq targets the opening thread.
pub struct Subscription {
    raw: NonNull<c_void>,
    service: Service,
    buffer: Vec<u8>,
}

impl Service {
    fn name(self) -> &'static CStr {
        match self {
            Self::CarState => c"carState",
            Self::ControlsState => c"controlsState",
            Self::DeviceState => c"deviceState",
            Self::RoadCameraState => c"roadCameraState",
            Self::LiveCalibration => c"liveCalibration",
        }
    }
}

const EVENT_ID: u64 = <log_capnp::event::Reader<'_> as HasTypeId>::TYPE_ID;

impl Subscription {
    pub fn open(service: Service) -> Result<Self, ReadError> {
        // SAFETY: only static, NUL-terminated service names reach the native library.
        let raw = unsafe { cw_open(service.name().as_ptr(), EVENT_ID) };
        Self::from_raw(service, raw)
    }

    /// Join an existing publisher in a private cw-test- namespace on Linux x86_64.
    /// The isolated collector must handle or ignore SIGUSR2 for its whole lifetime.
    /// Only frames published after attachment are delivered, in queue order.
    pub fn attach(service: Service) -> Result<Self, ReadError> {
        // SAFETY: the service supplies a static C string and the shim checks the schema.
        let raw = unsafe { cw_attach(service.name().as_ptr(), EVENT_ID) };
        Self::from_raw(service, raw)
    }

    fn from_raw(service: Service, raw: *mut c_void) -> Result<Self, ReadError> {
        Ok(Self {
            raw: NonNull::new(raw).ok_or(ReadError::Unavailable)?,
            service,
            buffer: vec![0; MAX_FRAME_BYTES],
        })
    }

    pub fn poll(&mut self, timeout: Duration) -> Result<Poll, ReadError> {
        if timeout > Duration::from_secs(1) {
            return Err(ReadError::TimeoutOutOfRange);
        }
        let mut received_ns = 0;
        let mut alive = false;
        // SAFETY: the handle is live and exclusive. The shim copies at most
        // buffer.len() bytes, and does not retain any of these output pointers.
        let count = unsafe {
            cw_read(
                self.raw.as_ptr(),
                timeout.as_millis() as u32,
                self.buffer.as_mut_ptr(),
                self.buffer.len(),
                &mut received_ns,
                &mut alive,
            )
        };
        let update = match count {
            0 => None,
            -2 => return Err(ReadError::Decode(DecodeError::TooLarge)),
            n if n > 0 => {
                let frame = self.buffer.get(..n as usize).ok_or(ReadError::Transport)?;
                Some(decode(self.service, frame).map_err(ReadError::Decode)?)
            }
            _ => return Err(ReadError::Transport),
        };
        Ok(Poll {
            received_ns,
            alive,
            update,
        })
    }
}

impl Drop for Subscription {
    fn drop(&mut self) {
        // SAFETY: open and attach transfer ownership to this non-cloneable guard.
        unsafe { cw_close(self.raw.as_ptr()) };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_unrecognized_services_and_event_types() {
        // SAFETY: both names are static C strings. Neither call may create a queue.
        unsafe {
            assert!(cw_open(c"unknown".as_ptr(), EVENT_ID).is_null());
            assert!(cw_open(c"carState".as_ptr(), !EVENT_ID).is_null());
            assert!(cw_attach(c"unknown".as_ptr(), EVENT_ID).is_null());
            assert!(cw_attach(c"carState".as_ptr(), !EVENT_ID).is_null());
        }
    }
}
