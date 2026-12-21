use capnp::message::{Builder, ReaderOptions};
use openpilot_can::{Frame, Packet};
use openpilot_cereal::log_capnp::event;

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error(transparent)]
    Schema(#[from] capnp::Error),
    #[error(transparent)]
    Enum(#[from] capnp::NotInSchema),
    #[error(transparent)]
    Count(#[from] std::num::TryFromIntError),
    #[error("CAN subscription received a different cereal event")]
    Event,
}

fn empty_packet() -> Packet {
    Packet {
        mono_time: 0,
        frames: Vec::new(),
    }
}

pub fn decode(bytes: &[u8]) -> Result<Packet, Error> {
    let mut packet = empty_packet();
    decode_into(bytes, &mut packet)?;
    Ok(packet)
}

pub(crate) fn decode_batch<'a>(
    raw: &[Vec<u8>],
    packets: &'a mut Vec<Packet>,
) -> Result<&'a [Packet], Error> {
    packets.resize_with(raw.len(), empty_packet);
    for (bytes, packet) in raw.iter().zip(packets.iter_mut()) {
        decode_into(bytes, packet)?;
    }
    Ok(packets)
}

fn decode_into(mut bytes: &[u8], packet: &mut Packet) -> Result<(), Error> {
    let options = ReaderOptions::new();
    // Cap'n Proto prefixes the segment count minus one. Only a single segment
    // has constant-time lookups in the borrowed, allocation-free reader.
    if bytes.starts_with(&[0; 4]) && bytes.as_ptr().align_offset(8) == 0 {
        let message = capnp::serialize::read_message_from_flat_slice_no_alloc(&mut bytes, options)
            .map_err(|error| match error.kind {
                // Match the stream reader on short input without allocating the advertised length.
                capnp::ErrorKind::MessageEndsPrematurely(..) => {
                    capnp::Error::from_kind(capnp::ErrorKind::FailedToFillTheWholeBuffer)
                }
                _ => error,
            })?;
        return read_frames(message.get_root()?, packet);
    }
    let message = capnp::serialize::read_message(std::io::Cursor::new(bytes), options)?;
    read_frames(message.get_root()?, packet)
}

fn read_frames(root: event::Reader<'_>, packet: &mut Packet) -> Result<(), Error> {
    let event::Which::Can(frames) = root.which()? else {
        return Err(Error::Event);
    };
    let frames = frames?;
    packet.mono_time = root.get_log_mono_time();
    packet.frames.truncate(frames.len() as usize);
    for (i, frame) in frames.iter().enumerate() {
        let address = frame.get_address();
        let data = frame.get_dat()?;
        let bus = frame.get_src();
        if let Some(slot) = packet.frames.get_mut(i) {
            slot.address = address;
            slot.bus = bus;
            // Do not retain an oversized non-CAN payload in a reused slot.
            if slot.data.len() > 64 {
                slot.data = data.to_vec();
            } else {
                data.clone_into(&mut slot.data);
            }
        } else {
            packet.frames.push(Frame {
                address,
                data: data.to_vec(),
                bus,
            });
        }
    }
    Ok(())
}

pub fn sendcan(frames: &[Frame], valid: bool, mono_time: u64) -> Result<Vec<u8>, Error> {
    let mut message = Builder::new_default();
    let mut root = message.init_root::<event::Builder>();
    root.set_valid(valid);
    root.set_log_mono_time(mono_time);
    let mut can = root.init_sendcan(u32::try_from(frames.len())?);
    for (index, source) in frames.iter().enumerate() {
        let mut frame = can.reborrow().get(u32::try_from(index)?);
        frame.set_address(source.address);
        frame.set_dat(&source.data);
        frame.set_src(source.bus);
    }
    Ok(capnp::serialize::write_message_to_words(&message))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn can(now: u64, payloads: &[&[u8]], words: u32) -> Vec<u8> {
        let mut message =
            Builder::new(capnp::message::HeapAllocator::new().first_segment_words(words));
        let mut root = message.init_root::<event::Builder>();
        root.set_log_mono_time(now);
        let mut can = root.init_can(payloads.len() as u32);
        for (i, data) in payloads.iter().enumerate() {
            let mut frame = can.reborrow().get(i as u32);
            frame.set_address(now as u32 + i as u32);
            frame.set_src(i as u8);
            frame.set_dat(data);
        }
        capnp::serialize::write_message_to_words(&message)
    }

    #[test]
    fn receive_preserves_unaligned_multisegment_and_truncated_input_behavior() {
        let bytes = can(42, &[b"can"], 64);
        let multi = can(42, &[b"can"], 1);
        assert!(bytes.starts_with(&[0; 4]));
        assert!(!multi.starts_with(&[0; 4]));
        let mut shifted = vec![0];
        shifted.extend_from_slice(&bytes);
        for data in [&bytes[..], &shifted[1..], &multi[..]] {
            let packet = decode(data).unwrap();
            assert_eq!(packet.mono_time, 42);
            assert_eq!(packet.frames[0].data, b"can");
            assert!(matches!(decode(&data[..data.len() - 1]),
                Err(Error::Schema(e)) if e.kind == capnp::ErrorKind::FailedToFillTheWholeBuffer));
        }
        assert!(matches!(
            decode(&sendcan(&[], true, 1).unwrap()),
            Err(Error::Event)
        ));
    }

    #[test]
    fn reused_batches_only_expose_current_frames_and_payload_lengths() {
        let mut pool = Vec::new();
        let first = [can(10, &[&[1; 64], b"two"], 128), can(11, &[], 64)];
        let packets = decode_batch(&first, &mut pool).unwrap();
        assert_eq!((packets[0].mono_time, packets[1].mono_time), (10, 11));
        assert_eq!(packets[0].frames[1].bus, 1);
        let ptr = packets[0].frames[0].data.as_ptr();
        let next = decode_batch(&[can(20, &[b"x"], 64)], &mut pool).unwrap();
        assert_eq!(next.len(), 1);
        assert_eq!(next[0].mono_time, 20);
        assert_eq!(next[0].frames.len(), 1);
        let frame = &next[0].frames[0];
        assert_eq!(frame.data.as_ptr(), ptr);
        assert_eq!(
            (frame.address, frame.bus, frame.data.as_slice()),
            (20, 0, &b"x"[..])
        );
        let oversized = can(29, &[&[0; 128]], 64);
        assert_eq!(
            decode_batch(&[oversized], &mut pool).unwrap()[0].frames[0]
                .data
                .len(),
            128
        );
        let small = decode_batch(&[can(30, &[b"ok"], 64)], &mut pool).unwrap();
        assert_eq!(small[0].frames[0].data, b"ok");
        assert!(small[0].frames[0].data.capacity() <= 64);
        assert!(decode_batch(&[can(31, &[], 64), vec![]], &mut pool).is_err());
        assert!(decode_batch(&[], &mut pool).unwrap().is_empty());
    }
}
