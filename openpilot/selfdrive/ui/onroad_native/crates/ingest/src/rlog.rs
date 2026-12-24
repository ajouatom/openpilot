//! 이어 붙은 이벤트를 차례로 꺼낸다. 압축은 풀려 있어야 한다.

use capnp::message::ReaderOptions;
use capnp::serialize::read_message_from_flat_slice_no_alloc;

use crate::decode::{DecodeError, service_of};
use crate::log_capnp::event;
use crate::service::Service;

/// 기록에 담긴 이벤트 하나.
#[derive(Clone, Copy, Debug)]
pub struct LoggedEvent<'a> {
    pub bytes: &'a [u8],
    pub logged_ns: u64,
    /// 화면이 쓰는 서비스가 아니면 없다
    pub service: Option<Service>,
}

/// 끝이 잘린 기록이면 마지막에 오류를 한 번 내고 멈춘다.
pub struct Events<'a> {
    rest: &'a [u8],
}

impl<'a> Events<'a> {
    pub const fn new(log: &'a [u8]) -> Self {
        Self { rest: log }
    }

    fn take(&mut self) -> Result<LoggedEvent<'a>, DecodeError> {
        let whole = self.rest;
        let message = read_message_from_flat_slice_no_alloc(&mut self.rest, ReaderOptions::new())?;
        let event = message.get_root::<event::Reader>()?;
        let bytes = &whole[..whole.len() - self.rest.len()];
        Ok(LoggedEvent { bytes, logged_ns: event.get_log_mono_time(), service: service_of(event) })
    }
}

impl<'a> Iterator for Events<'a> {
    type Item = Result<LoggedEvent<'a>, DecodeError>;

    fn next(&mut self) -> Option<Self::Item> {
        if self.rest.is_empty() {
            return None;
        }
        let item = self.take();
        if item.is_err() {
            self.rest = &[];
        }
        Some(item)
    }
}
