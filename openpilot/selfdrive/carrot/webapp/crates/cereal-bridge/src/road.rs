//! One encoded road picture between the collector and the HTTP process.
use crate::decode::read_bounded_frame;
use crate::log_capnp::{event, panda_state::PandaType};
use crate::{DecodeError, MAX_FRAME_BYTES};

// The video encoder's own flag for a picture that needs no earlier one.
const KEY: u32 = 0x8;

/// Written by the collector in front of the decoder configuration, which only
/// key pictures carry. The picture itself is the payload of the same frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RoadHeader {
    /// The small recording stream instead of Carrot Vision's own encoder.
    pub small: bool,
    pub key: bool,
    pub width: u16,
    pub height: u16,
    /// Shared by every stream and reading of the same camera exposure.
    pub frame: u32,
    /// Counts the pictures of one encoder, so a gap means a lost picture.
    pub count: u32,
}

impl RoadHeader {
    pub const LEN: usize = 14;

    pub fn to_bytes(self) -> [u8; Self::LEN] {
        let mut bytes = [0; Self::LEN];
        bytes[0] = self.small.into();
        bytes[1] = self.key.into();
        bytes[2..4].copy_from_slice(&self.width.to_be_bytes());
        bytes[4..6].copy_from_slice(&self.height.to_be_bytes());
        bytes[6..10].copy_from_slice(&self.frame.to_be_bytes());
        bytes[10..].copy_from_slice(&self.count.to_be_bytes());
        bytes
    }

    /// The header and the decoder configuration behind it.
    pub fn split(bytes: &[u8]) -> Option<(Self, &[u8])> {
        let (head, config) = bytes.split_first_chunk::<{ Self::LEN }>()?;
        let [small, key, w0, w1, h0, h1, f0, f1, f2, f3, c0, c1, c2, c3] = *head;
        let header = Self {
            small: small != 0,
            key: key != 0,
            width: u16::from_be_bytes([w0, w1]),
            height: u16::from_be_bytes([h0, h1]),
            frame: u32::from_be_bytes([f0, f1, f2, f3]),
            count: u32::from_be_bytes([c0, c1, c2, c3]),
        };
        (header.key != config.is_empty()).then_some((header, config))
    }
}

/// Hands out the header, the decoder configuration and the picture.
pub fn read_road<T>(
    bytes: &[u8],
    receive: impl FnOnce(RoadHeader, &[u8], &[u8]) -> T,
) -> Result<T, DecodeError> {
    let message = read_bounded_frame(bytes, MAX_FRAME_BYTES)?;
    let event = message.get_root::<event::Reader<'_>>()?;
    let (small, video) = match event.which().map_err(|_| DecodeError::WrongService)? {
        event::LivestreamRoadEncodeData(video) => (false, video?),
        event::LivestreamDriverEncodeData(video) => (false, video?),
        event::QRoadEncodeData(video) => (true, video?),
        _ => return Err(DecodeError::WrongService),
    };
    let index = video.get_idx()?;
    let key = index.get_flags() & KEY != 0;
    let config = if key { video.get_header()? } else { &[] };
    let data = video.get_data()?;
    let size = |value: u32| u16::try_from(value).map_err(|_| DecodeError::Malformed);
    if data.is_empty() || key == config.is_empty() {
        return Err(DecodeError::Malformed);
    }
    let header = RoadHeader {
        small,
        key,
        width: size(video.get_width())?,
        height: size(video.get_height())?,
        frame: index.get_frame_id(),
        count: index.get_encode_id(),
    };
    Ok(receive(header, config, data))
}

/// Whether the car is on. The driving software waits while the driver camera is
/// shown, so its own state cannot tell.
pub fn read_ignition(bytes: &[u8]) -> Result<bool, DecodeError> {
    let message = read_bounded_frame(bytes, MAX_FRAME_BYTES)?;
    let event = message.get_root::<event::Reader<'_>>()?;
    let Ok(event::PandaStates(pandas)) = event.which() else {
        return Err(DecodeError::WrongService);
    };
    Ok(pandas?.iter().any(|panda| {
        !matches!(panda.get_panda_type(), Ok(PandaType::Unknown))
            && (panda.get_ignition_line() || panda.get_ignition_can())
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ignition_comes_from_a_known_panda_on_either_line() {
        for (kind, line, can, expected) in [
            (PandaType::Tres, false, false, false),
            (PandaType::Tres, true, false, true),
            (PandaType::Dos, false, true, true),
            (PandaType::Unknown, true, true, false),
        ] {
            let mut message = capnp::message::Builder::new_default();
            let mut panda = message
                .init_root::<event::Builder<'_>>()
                .init_panda_states(1)
                .get(0);
            panda.set_panda_type(kind);
            panda.set_ignition_line(line);
            panda.set_ignition_can(can);
            let bytes = capnp::serialize::write_message_to_words(&message);
            assert_eq!(read_ignition(&bytes).unwrap(), expected);
        }
        assert!(read_ignition(&picture(false, KEY, b"sps", b"slice")).is_err());
    }

    fn picture(small: bool, flags: u32, config: &[u8], data: &[u8]) -> Vec<u8> {
        let mut message = capnp::message::Builder::new_default();
        let event = message.init_root::<event::Builder<'_>>();
        let mut video = if small {
            event.init_q_road_encode_data()
        } else {
            event.init_livestream_road_encode_data()
        };
        video.set_width(964);
        video.set_height(604);
        video.set_header(config);
        video.set_data(data);
        let mut index = video.init_idx();
        index.set_flags(flags);
        index.set_frame_id(70_000);
        index.set_encode_id(9);
        capnp::serialize::write_message_to_words(&message)
    }

    #[test]
    fn a_picture_keeps_its_exposure_and_only_a_key_carries_the_configuration() {
        for (small, flags, config) in [(false, KEY, &b"sps pps"[..]), (true, 0, &[])] {
            let bytes = picture(small, flags, config, b"slice");
            let sent = read_road(&bytes, |header, config, data| {
                assert_eq!(data, b"slice");
                [&header.to_bytes(), config].concat()
            })
            .unwrap();
            let (header, rest) = RoadHeader::split(&sent).unwrap();
            assert_eq!(rest, config);
            assert_eq!(
                header,
                RoadHeader {
                    small,
                    key: flags == KEY,
                    width: 964,
                    height: 604,
                    frame: 70_000,
                    count: 9
                }
            );
        }
    }

    #[test]
    fn unusable_pictures_are_refused() {
        let read = |bytes: &[u8]| read_road(bytes, |_, _, _| ());
        assert!(read(&picture(false, KEY, &[], b"slice")).is_err());
        assert!(read(&picture(false, 0, &[], &[])).is_err());
        let bytes = picture(false, 0, &[], b"slice");
        assert!(read(&bytes[..bytes.len() - 8]).is_err());
        let mut other = capnp::message::Builder::new_default();
        other.init_root::<event::Builder<'_>>().init_car_state();
        assert!(read(&capnp::serialize::write_message_to_words(&other)).is_err());
        let header = RoadHeader {
            small: false,
            key: true,
            width: 1,
            height: 1,
            frame: 0,
            count: 0,
        };
        assert!(RoadHeader::split(&header.to_bytes()).is_none());
        assert!(RoadHeader::split(&[0; 5]).is_none());
    }
}
