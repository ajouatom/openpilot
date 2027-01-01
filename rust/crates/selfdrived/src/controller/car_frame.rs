use super::Error;
use capnp::{
    message::{Builder, Reader, ReaderOptions},
    serialize::{self, OwnedSegments},
};
use openpilot_cereal::{car_capnp::car_state, log_capnp::event};
use std::io::Cursor;

pub struct CarFrame {
    pub bytes: Vec<u8>,
    pub timestamp: Option<u64>,
    pub(super) event_valid: bool,
    message: Reader<OwnedSegments>,
}
impl CarFrame {
    pub fn initial() -> Result<Self, Error> {
        let mut message = Builder::new_default();
        message.init_root::<car_state::Builder<'_>>();
        Self::read(serialize::write_message_to_words(&message))
    }
    pub fn read(bytes: Vec<u8>) -> Result<Self, Error> {
        let message = serialize::read_message(
            Cursor::new(&bytes),
            ReaderOptions {
                traversal_limit_in_words: None,
                nesting_limit: 64,
            },
        )?;
        message.get_root::<car_state::Reader<'_>>()?;
        Ok(Self {
            bytes,
            message,
            timestamp: None,
            event_valid: false,
        })
    }
    pub fn from_event(bytes: &[u8]) -> Result<Self, Error> {
        let event = serialize::read_message(Cursor::new(bytes), ReaderOptions::new())?;
        let root = event.get_root::<event::Reader<'_>>()?;
        let event::Which::CarState(cs) = root.which()? else {
            return Err(Error::Contract("carState event union"));
        };
        let cs = cs?;
        let mut message = Builder::new_default();
        message.set_root(cs)?;
        let mut frame = Self::read(serialize::write_message_to_words(&message))?;
        frame.timestamp = Some(root.get_log_mono_time());
        frame.event_valid = root.get_valid();
        Ok(frame)
    }
    pub fn state(&self) -> Result<car_state::Reader<'_>, Error> {
        Ok(self.message.get_root()?)
    }
    /// The frame that stands in when no carState came. Pedals and cancel stay as they
    /// were; a SET/RES release is one press, so it must not ask to engage a second time.
    pub(crate) fn repeated(&self) -> Result<Self, Error> {
        let mut message = Builder::new_default();
        message.set_root(self.state()?)?;
        message
            .get_root::<car_state::Builder<'_>>()?
            .set_button_enable(false);
        Self::read(serialize::write_message_to_words(&message))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_missed_car_state_repeats_the_car_but_not_the_press() {
        let mut message = Builder::new_default();
        let mut cs = message.init_root::<car_state::Builder<'_>>();
        cs.set_can_valid(true);
        cs.set_button_enable(true);
        cs.set_brake_pressed(true);
        cs.set_standstill(true);
        cs.set_activate_cruise(-1);
        let mut button = cs.init_button_events(1).get(0);
        button.set_type(car_state::button_event::Type::Cancel);
        let car = CarFrame::read(serialize::write_message_to_words(&message)).unwrap();
        let repeated = car.repeated().unwrap();
        assert!(repeated.timestamp.is_none() && !repeated.event_valid);
        let cs = repeated.state().unwrap();
        assert!(!cs.get_button_enable());
        assert!(cs.get_can_valid() && cs.get_brake_pressed() && cs.get_standstill());
        assert_eq!(cs.get_activate_cruise(), -1);
        let kept = cs.get_button_events().unwrap().get(0).get_type().unwrap();
        assert_eq!(kept, car_state::button_event::Type::Cancel);
    }
}
