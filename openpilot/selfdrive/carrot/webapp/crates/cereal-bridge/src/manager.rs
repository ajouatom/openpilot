use crate::decode::read_frame;
use crate::log_capnp::event;
use crate::native::Queue;
use crate::{DecodeError, MAX_FRAME_BYTES, ManagerCapture, ReadError};
use std::time::Duration;

/// Only attached by the opt-in isolated collector, under the same private
/// namespace and existing-publisher checks as the telemetry subscriptions.
pub struct ManagerSubscription(Queue);

impl ManagerSubscription {
    pub fn attach() -> Result<Self, ReadError> {
        Queue::attach(c"managerState", MAX_FRAME_BYTES).map(Self)
    }

    pub fn poll(&mut self) -> Result<Option<ManagerCapture>, ReadError> {
        let frame = self.0.read(Duration::ZERO)?;
        frame
            .bytes
            .map(|bytes| project(bytes, frame.received_ns))
            .transpose()
            .map_err(ReadError::Decode)
    }
}

fn project(bytes: &[u8], received_ns: u64) -> Result<ManagerCapture, DecodeError> {
    let message = read_frame(bytes)?;
    let root = message.get_root::<event::Reader>()?;
    root.total_size()?;
    if !root.has_manager_state() {
        return Err(DecodeError::WrongService);
    }
    let event::ManagerState(state) = root.which().map_err(|_| DecodeError::SchemaMismatch)? else {
        return Err(DecodeError::WrongService);
    };
    state?;
    let log_mono_time = root.get_log_mono_time();
    if log_mono_time == 0 || log_mono_time > received_ns {
        return Err(DecodeError::Malformed);
    }
    Ok(ManagerCapture::ManagerState {
        log_mono_time,
        received_ns,
        valid: root.get_valid(),
    })
}

#[test]
fn only_a_present_manager_event_yields_a_heartbeat() {
    use capnp::{message::Builder, serialize::write_message_to_words};
    for valid in [true, false] {
        let mut message = Builder::new_default();
        let mut root = message.init_root::<event::Builder>();
        root.set_log_mono_time(12);
        root.set_valid(valid);
        root.init_manager_state().set_reboot_required(true);
        let bytes = write_message_to_words(&message);
        assert_eq!(
            project(&bytes, 13),
            Ok(ManagerCapture::ManagerState {
                log_mono_time: 12,
                received_ns: 13,
                valid,
            })
        );
        assert_eq!(project(&bytes, 11), Err(DecodeError::Malformed));
        message.init_root::<event::Builder>().init_device_state();
        assert_eq!(
            project(&write_message_to_words(&message), 13),
            Err(DecodeError::WrongService)
        );
    }
}
