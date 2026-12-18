//! Jetlink v2/v3 framing and FunctionFS descriptors.
//! Ported from third_party/jetlink (MIT, Copyright (c) 2026 Zeph Leggett).
use crate::Error;
/// A stream selects one protocol before HELLO; version changes require reconnect.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Version {
    V2 = 2,
    V3 = 3,
}
impl Version {
    pub fn from_u16(value: u16) -> Result<Self, Error> {
        match value {
            2 => Ok(Self::V2),
            3 => Ok(Self::V3),
            _ => Err(Error::Contract("wire version")),
        }
    }
    pub const fn packet_multiple(self) -> usize {
        match self {
            Self::V2 => 1024,
            Self::V3 => 512,
        }
    }
}
pub const HEADER_SIZE: usize = 32;
pub const TX_ALIGN: usize = 16384;
pub const PADDED: u32 = 128;
#[derive(Debug, PartialEq, Eq)]
pub struct Header {
    pub kind: u16,
    pub sequence: u32,
    pub flags: u32,
    pub length: u32,
    pub reserved: u64,
}
impl Header {
    pub fn encode(&self) -> [u8; 32] {
        self.encode_version(Version::V2)
    }
    pub fn encode_version(&self, version: Version) -> [u8; 32] {
        let mut bytes = [0; 32];
        bytes[..4].copy_from_slice(b"JLNK");
        bytes[4..6].copy_from_slice(&(version as u16).to_le_bytes());
        bytes[6..8].copy_from_slice(&self.kind.to_le_bytes());
        bytes[8..12].copy_from_slice(&self.sequence.to_le_bytes());
        bytes[12..16].copy_from_slice(&self.flags.to_le_bytes());
        bytes[16..20].copy_from_slice(&self.length.to_le_bytes());
        bytes[20..28].copy_from_slice(&self.reserved.to_le_bytes());
        bytes
    }
    pub fn decode(bytes: &[u8; 32]) -> Result<Self, Error> {
        Self::decode_version(bytes, Version::V2)
    }
    pub fn decode_version(bytes: &[u8; 32], version: Version) -> Result<Self, Error> {
        if &bytes[..4] != b"JLNK" || bytes[4..6] != (version as u16).to_le_bytes() {
            return Err(Error::Contract("wire magic/version"));
        }
        Ok(Self {
            kind: u16::from_le_bytes([bytes[6], bytes[7]]),
            sequence: word(bytes, 8),
            flags: word(bytes, 12),
            length: word(bytes, 16),
            reserved: u64::from_le_bytes(
                bytes[20..28]
                    .try_into()
                    .map_err(|_| Error::Contract("wire header"))?,
            ),
        })
    }
}
pub fn word(bytes: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes([
        bytes[offset],
        bytes[offset + 1],
        bytes[offset + 2],
        bytes[offset + 3],
    ])
}
pub fn frame(kind: u16, sequence: u32, payload: &[u8], gadget: bool) -> Result<Vec<u8>, Error> {
    frame_version(kind, sequence, payload, gadget, Version::V2)
}
pub fn frame_version(
    kind: u16,
    sequence: u32,
    payload: &[u8],
    gadget: bool,
    version: Version,
) -> Result<Vec<u8>, Error> {
    frame_with(kind, sequence, payload.len(), gadget, version, |bytes| {
        bytes.extend_from_slice(payload);
    })
}

/// Encode header, payload and transport padding in one allocation. The payload
/// writer can append camera planes directly from the original input slice.
pub(crate) fn frame_with(
    kind: u16,
    sequence: u32,
    payload_len: usize,
    gadget: bool,
    version: Version,
    append: impl FnOnce(&mut Vec<u8>),
) -> Result<Vec<u8>, Error> {
    let mut bytes = Vec::new();
    frame_into(
        &mut bytes,
        kind,
        sequence,
        payload_len,
        gadget,
        version,
        append,
    )?;
    Ok(bytes)
}

pub(crate) fn frame_into(
    bytes: &mut Vec<u8>,
    kind: u16,
    sequence: u32,
    payload_len: usize,
    gadget: bool,
    version: Version,
    append: impl FnOnce(&mut Vec<u8>),
) -> Result<(), Error> {
    bytes.clear();
    let (header, pad) = frame_layout(kind, sequence, payload_len, gadget, version)?;
    let total = HEADER_SIZE + payload_len;
    bytes.reserve_exact(total + pad);
    bytes.extend_from_slice(&header);
    append(bytes);
    if bytes.len() != total {
        bytes.clear();
        return Err(Error::Contract("wire payload length"));
    }
    bytes.resize(total + pad, 0);
    Ok(())
}

pub(crate) fn frame_layout(
    kind: u16,
    sequence: u32,
    payload_len: usize,
    gadget: bool,
    version: Version,
) -> Result<([u8; HEADER_SIZE], usize), Error> {
    let length = u32::try_from(payload_len).map_err(|_| Error::Contract("wire length"))?;
    let total = HEADER_SIZE + payload_len;
    let pad = if gadget {
        (TX_ALIGN - total % TX_ALIGN) % TX_ALIGN
    } else {
        usize::from(total.is_multiple_of(version.packet_multiple()))
    };
    let flags = if !gadget && pad != 0 { PADDED } else { 0 };
    let header = Header {
        kind,
        sequence,
        flags,
        length,
        reserved: 0,
    };
    Ok((header.encode_version(version), pad))
}
pub fn descriptors() -> Vec<u8> {
    let mut body = Vec::new();
    for count in [3u32, 3, 5] {
        body.extend(count.to_le_bytes());
    }
    for packet in [64u16, 512, 1024] {
        body.extend([9, 4, 0, 0, 2, 255, 255, 255, 1]);
        for endpoint in [1, 130] {
            body.extend([7, 5, endpoint, 2]);
            body.extend(packet.to_le_bytes());
            body.push(0);
            if packet == 1024 {
                body.extend([6, 48, 15, 0, 0, 0]);
            }
        }
    }
    let mut bytes = Vec::new();
    for value in [3u32, 105, 7] {
        bytes.extend(value.to_le_bytes());
    }
    bytes.extend(body);
    bytes
}
pub fn strings() -> Vec<u8> {
    let mut bytes = Vec::new();
    for value in [2u32, 26, 1, 1] {
        bytes.extend(value.to_le_bytes());
    }
    bytes.extend(0x0409u16.to_le_bytes());
    bytes.extend(b"jetlink\0");
    bytes
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn streamed_frames_keep_the_declared_length_and_transport_padding() {
        for version in [Version::V2, Version::V3] {
            for gadget in [false, true] {
                let packet = version.packet_multiple();
                for size in [packet - 1, packet, packet + 1, TX_ALIGN] {
                    let len = size - HEADER_SIZE;
                    let bytes = frame_with(8, 42, len, gadget, version, |out| {
                        out.extend_from_slice(&[7; 4]);
                        out.resize(size, 9);
                    })
                    .unwrap();
                    let header = bytes[..HEADER_SIZE].try_into().unwrap();
                    let h = Header::decode_version(header, version).unwrap();
                    assert_eq!((h.kind, h.sequence, h.length), (8, 42, len as u32));
                    let padded = !gadget && size % packet == 0;
                    assert_eq!(h.flags, if padded { PADDED } else { 0 });
                    let total = if gadget {
                        TX_ALIGN
                    } else {
                        size + usize::from(padded)
                    };
                    assert_eq!(bytes.len(), total);
                    assert_eq!(&bytes[HEADER_SIZE..HEADER_SIZE + 4], &[7; 4]);
                    assert!(bytes[HEADER_SIZE + 4..size].iter().all(|&v| v == 9));
                    assert!(bytes[size..].iter().all(|&v| v == 0));
                }
            }
        }
    }

    #[test]
    fn an_incomplete_frame_cannot_be_padded_into_a_valid_request() {
        assert!(frame_with(8, 1, 4, true, Version::V3, |_| {}).is_err());
    }
}
