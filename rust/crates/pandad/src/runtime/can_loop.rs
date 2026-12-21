use super::{platform, Error, Shared};
use crate::can::{Frame, FrameSink};
use crate::can_io::{send_is_current, CanIo, Outgoing};
use openpilot_cereal::log_capnp::event;
use openpilot_logging::record::Level;
use openpilot_messaging::{runtime::PubMaster, services};
use openpilot_msgq::Subscriber;
use std::time::Duration;

pub fn send(shared: &Shared) -> Result<(), Error> {
    platform::thread_name(c"pandad_can_send")?;
    if shared.hardware.board && platform::realtime(55).is_err() {
        shared.logs.write(
            Level::Error,
            "failed to raise Panda CAN send thread priority: -1",
        );
    }
    let capacity = services::lookup("sendcan")
        .ok_or(Error::Contract("missing sendcan service"))?
        .queue_size;
    let mut subscriber = Subscriber::for_runtime("sendcan", false, capacity)?;
    let senders = shared
        .pandas
        .iter()
        .map(|panda| CanIo::new(panda.bus_offset(), false))
        .collect::<Vec<_>>();
    while shared.connected() {
        let Some(bytes) = subscriber.receive(Duration::from_millis(100))? else {
            continue;
        };
        let message = capnp::serialize::read_message_from_flat_slice(
            &mut bytes.as_slice(),
            capnp::message::ReaderOptions::new(),
        )?;
        let event = message.get_root::<event::Reader<'_>>()?;
        let received_ns = platform::now_ns();
        if send_is_current(received_ns, event.get_log_mono_time(), shared.fake_send) {
            let event::Which::Sendcan(frames) = event.which().map_err(capnp::Error::from)? else {
                return Err(Error::Contract("sendcan queue carried another service"));
            };
            let frames = frames?;
            let mut outgoing = Vec::with_capacity(frames.len() as usize);
            for frame in frames.iter() {
                outgoing.push(Outgoing {
                    address: frame.get_address(),
                    src: frame.get_src(),
                    data: frame.get_dat()?,
                });
            }
            for (panda, sender) in shared.pandas.iter().zip(&senders) {
                shared.logs.trace(|| {
                    format!(
                        "sending sendcan to panda: {}",
                        String::from_utf8_lossy(panda.transport().serial())
                    )
                });
                sender.send(panda.transport(), &outgoing)?;
                shared.logs.trace(|| {
                    format!(
                        "sendcan sent to panda: {}",
                        String::from_utf8_lossy(panda.transport().serial())
                    )
                });
            }
        } else {
            shared.logs.write(
                Level::Error,
                format!(
                    "sendcan too old to send: {}, {}",
                    platform::now_ns(),
                    event.get_log_mono_time()
                ),
            );
        }
    }
    Ok(())
}

// Keep the high-water mark across ticks. Only slots written in this tick are published.
#[derive(Default)]
struct Batch {
    slots: Vec<Frame>,
    used: usize,
}

impl FrameSink for Batch {
    fn append_frame(&mut self, address: u32, src: u64, data: &[u8]) {
        if let Some(frame) = self.slots.get_mut(self.used) {
            frame.address = address;
            frame.src = src;
            frame.data.clear();
            frame.data.extend_from_slice(data);
        } else {
            self.slots.append_frame(address, src, data);
        }
        self.used += 1;
    }
}

fn encode_can(
    frames: &[Frame],
    healthy: bool,
    now_ns: u64,
    scratch: &mut capnp::message::ScratchSpaceHeapAllocator<'_>,
    wire: &mut Vec<u8>,
) -> Result<(), Error> {
    let mut message = capnp::message::Builder::new(scratch);
    let mut event = message.init_root::<event::Builder<'_>>();
    event.set_log_mono_time(now_ns);
    event.set_valid(healthy);
    let count =
        u32::try_from(frames.len()).map_err(|_| Error::Contract("too many received CAN frames"))?;
    let mut output = event.init_can(count);
    for (index, frame) in (0..count).zip(frames) {
        let mut row = output.reborrow().get(index);
        row.set_address(frame.address);
        row.set_src(frame.src as u8);
        row.set_dat(&frame.data);
    }
    wire.clear();
    capnp::serialize::write_message(wire, &message)?;
    Ok(())
}

pub fn receive(shared: &Shared) -> Result<(), Error> {
    platform::thread_name(c"pandad_can_recv")?;
    if shared.hardware.board && platform::realtime(56).is_err() {
        shared.logs.write(
            Level::Error,
            "failed to raise Panda CAN receive thread priority: -1",
        );
    }
    let mut rate = platform::RateKeeper::new();
    let mut publisher = PubMaster::for_runtime(&["can"])?;
    let mut receivers = shared
        .pandas
        .iter()
        .map(|panda| CanIo::new(panda.bus_offset(), shared.maxout))
        .collect::<Vec<_>>();
    let mut frames = Batch::default();
    let mut arena =
        capnp::Word::allocate_zeroed_vec(capnp::message::SUGGESTED_FIRST_SEGMENT_WORDS as usize);
    let mut scratch =
        capnp::message::ScratchSpaceHeapAllocator::new(capnp::Word::words_to_bytes_mut(&mut arena));
    let mut wire = Vec::new();
    while shared.connected() {
        frames.used = 0;
        let mut healthy = true;
        for (panda, receiver) in shared.pandas.iter().zip(&mut receivers) {
            healthy &= receiver.receive(panda.transport(), &mut frames, || {
                shared.logs.write(Level::Error, "Panda CAN checksum failed")
            })?;
        }
        encode_can(
            &frames.slots[..frames.used],
            healthy,
            platform::now_ns(),
            &mut scratch,
            &mut wire,
        )?;
        publisher.send("can", &wire)?;
        rate.keep_time()?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::can::{Decoder, Encoder, DLC_LENGTHS};

    #[test]
    fn reusing_can_buffers_never_publishes_a_stale_frame_or_payload() -> Result<(), Error> {
        let mut arena = capnp::Word::allocate_zeroed_vec(1024);
        let mut scratch = capnp::message::ScratchSpaceHeapAllocator::new(
            capnp::Word::words_to_bytes_mut(&mut arena),
        );
        let mut wire = Vec::new();
        let mut batch = Batch::default();
        let mut decoder = Decoder::new(0);
        for count in [256, 1, 0, 16, 2, 0] {
            batch.used = 0;
            let mut data = Vec::new();
            let mut writer = |part: &[u8]| {
                data.extend_from_slice(part);
                Ok::<_, ()>(())
            };
            let mut encoder = Encoder::new(0);
            for i in 0..count {
                let size = DLC_LENGTHS[(i + count) % 16];
                encoder
                    .push(i as u32, (i % 3) as u8, &[i as u8; 64][..size], &mut writer)
                    .unwrap();
            }
            encoder.finish(&mut writer).unwrap();
            for part in data.chunks(19) {
                assert!(decoder.push(part, &mut batch).unwrap());
            }
            assert_eq!(batch.used, count);
            encode_can(
                &batch.slots[..batch.used],
                count != 0,
                7,
                &mut scratch,
                &mut wire,
            )?;
            let msg = capnp::serialize::read_message_from_flat_slice(
                &mut wire.as_slice(),
                Default::default(),
            )?;
            let event = msg.get_root::<event::Reader>()?;
            assert_eq!(event.get_valid(), count != 0);
            assert_eq!(event.get_log_mono_time(), 7);
            let event::Which::Can(list) = event.which().unwrap() else {
                panic!("not CAN")
            };
            let list = list?;
            assert_eq!(list.len() as usize, count);
            for (i, row) in list.iter().enumerate() {
                assert_eq!(row.get_address(), i as u32);
                assert_eq!(row.get_src(), (i % 3) as u8);
                assert_eq!(
                    row.get_dat()?,
                    &[i as u8; 64][..DLC_LENGTHS[(i + count) % 16]]
                );
            }
        }
        Ok(())
    }

    #[test]
    fn invalid_checksum_preserves_only_already_verified_frames() {
        let mut batch = Batch::default();
        let mut decoder = Decoder::new(4);
        assert!(!decoder
            .push(&[0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1], &mut batch)
            .unwrap());
        assert_eq!(batch.used, 1);
        assert_eq!(batch.slots[0].src, 4);
        assert!(decoder.remaining().is_empty());
    }
}
