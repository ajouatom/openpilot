use std::ffi::{CStr, c_char, c_void};
use std::ptr::NonNull;
use std::time::Duration;

use crate::{DecodeError, MAX_FRAME_BYTES, Sample, Service, decode::decode_capture, log_capnp};
use capnp::traits::HasTypeId;

unsafe extern "C" {
    fn cw_prepare_collector() -> i32;
    fn cw_end_with_parent() -> i32;
    fn cw_select_device_queue() -> i32;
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

/// Set the signal policy only in the dedicated, single-threaded receiver at startup.
pub fn prepare_collector() -> std::io::Result<()> {
    // SAFETY: no borrowed data or callback crosses the ABI boundary.
    if unsafe { cw_prepare_collector() } != 0 {
        return Err(std::io::Error::last_os_error());
    }
    Ok(())
}

/// The program that this process becomes must not outlive the web that started it.
pub fn end_with_parent() -> std::io::Result<()> {
    // SAFETY: no data crosses the ABI boundary.
    if unsafe { cw_end_with_parent() } != 0 {
        return Err(std::io::Error::last_os_error());
    }
    Ok(())
}

/// Read the vehicle's own queues instead of a private test namespace. Every
/// reader takes one of msgq's 40 slots, so only the supervisor's explicit
/// selection may lead here. Fails, and stays closed, anywhere but on a device.
pub fn select_device_queue() -> std::io::Result<()> {
    // SAFETY: no data crosses the ABI boundary. Called before any subscription.
    if unsafe { cw_select_device_queue() } != 0 {
        return Err(std::io::Error::other("not a device with its usual queues"));
    }
    Ok(())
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

pub struct Subscription {
    service: Service,
    queue: Queue,
}

// NonNull keeps the handle !Send + !Sync. msgq targets the opening thread.
pub(super) struct Queue {
    raw: NonNull<c_void>,
    buffer: Vec<u8>,
}

pub(super) struct Frame<'a> {
    pub received_ns: u64,
    pub alive: bool,
    pub bytes: Option<&'a [u8]>,
}

impl Service {
    fn name(self) -> &'static CStr {
        match self {
            Self::CarState => c"carState",
            Self::ControlsState => c"controlsState",
            Self::DeviceState => c"deviceState",
            Self::RoadCameraState => c"roadCameraState",
            Self::LiveCalibration => c"liveCalibration",
            Self::UiDebug => c"uiDebug",
            Self::SelfdriveState => c"selfdriveState",
            Self::CarrotMan => c"carrotMan",
            Self::ModelV2 => c"modelV2",
            Self::RadarState => c"radarState",
            Self::CarControl => c"carControl",
            Self::LongitudinalPlan => c"longitudinalPlan",
            Self::Accelerometer => c"accelerometer",
        }
    }
}

const EVENT_ID: u64 = <log_capnp::event::Reader<'_> as HasTypeId>::TYPE_ID;

impl Subscription {
    pub fn open(service: Service) -> Result<Self, ReadError> {
        // SAFETY: only static, NUL-terminated service names reach the native library.
        let raw = unsafe { cw_open(service.name().as_ptr(), EVENT_ID) };
        Ok(Self {
            service,
            queue: Queue::from_raw(raw, MAX_FRAME_BYTES)?,
        })
    }

    /// Join an existing publisher, in a private cw-test- namespace on Linux
    /// unless the device queue was selected.
    /// The isolated collector must handle or ignore SIGUSR2 for its whole lifetime.
    /// Only frames published after attachment are delivered, in queue order.
    pub fn attach(service: Service) -> Result<Self, ReadError> {
        Ok(Self {
            service,
            queue: Queue::attach(service.name(), MAX_FRAME_BYTES)?,
        })
    }

    pub fn poll(&mut self, timeout: Duration) -> Result<Poll, ReadError> {
        self.poll_capture(timeout, false)
    }

    /// In update mode a missing deviceState.started must invalidate offroad.
    pub fn poll_for_updates(&mut self, timeout: Duration) -> Result<Poll, ReadError> {
        self.poll_capture(timeout, true)
    }

    fn poll_capture(
        &mut self,
        timeout: Duration,
        require_started: bool,
    ) -> Result<Poll, ReadError> {
        let frame = self.queue.read(timeout)?;
        let update = frame
            .bytes
            .map(|bytes| decode_capture(self.service, bytes, require_started))
            .transpose()
            .map_err(ReadError::Decode)?;
        Ok(Poll {
            received_ns: frame.received_ns,
            alive: frame.alive,
            update,
        })
    }
}

impl Queue {
    pub(super) fn attach(name: &'static CStr, capacity: usize) -> Result<Self, ReadError> {
        // SAFETY: the service supplies a static C string and the shim checks the schema.
        let raw = unsafe { cw_attach(name.as_ptr(), EVENT_ID) };
        Self::from_raw(raw, capacity)
    }

    fn from_raw(raw: *mut c_void, capacity: usize) -> Result<Self, ReadError> {
        Ok(Self {
            raw: NonNull::new(raw).ok_or(ReadError::Unavailable)?,
            buffer: vec![0; capacity],
        })
    }

    pub(super) fn read(&mut self, timeout: Duration) -> Result<Frame<'_>, ReadError> {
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
        let bytes = match count {
            0 => None,
            -2 => return Err(ReadError::Decode(DecodeError::TooLarge)),
            n if n > 0 => Some(self.buffer.get(..n as usize).ok_or(ReadError::Transport)?),
            _ => return Err(ReadError::Transport),
        };
        Ok(Frame {
            received_ns,
            alive,
            bytes,
        })
    }
}

impl Drop for Queue {
    fn drop(&mut self) {
        // SAFETY: open and attach transfer ownership to this non-cloneable guard.
        unsafe { cw_close(self.raw.as_ptr()) };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_device_queue_cannot_be_selected_on_a_pc() {
        assert!(select_device_queue().is_err());
    }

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
