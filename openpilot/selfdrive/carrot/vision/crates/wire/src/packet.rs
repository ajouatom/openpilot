//! 비전 프로세스와 웹 서버 사이의 유닉스 소켓을 지나는 묶음.
//!
//! 기기에서 서버로: `[u32 길이][u8 종류][내용]`. 길이는 종류부터 센다.
//! 서버에서 기기로: `[u8 종류][u32 값]`.

use crate::bytes::{Broken, Reader};

/// 이보다 긴 묶음은 잘못된 것이다.
pub const LONGEST: usize = 4 * 1024 * 1024;

const FORMAT: u8 = 1;
const PICTURE: u8 = 2;
const VALUES: u8 = 3;
const STATE: u8 = 4;
const IGNITION: u8 = 5;

/// 장면에 붙는 사실.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Shot {
    /// 카메라 장면 번호. 20 Hz 로 하나씩 는다
    pub frame: u32,
    /// 앞 장면 없이 풀린다
    pub key: bool,
    /// 광각 카메라의 장면
    pub wide: bool,
}

/// 영상이 나오지 않는 까닭.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum State {
    #[default]
    Ready = 0,
    /// 카메라가 아직 없다
    NoCamera = 1,
    /// 압축 칩을 열지 못했다. 값은 계속 보낸다
    NoEncoder = 2,
}

/// 기기가 보내는 것.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Packet<'a> {
    /// 이다음 장면들의 크기와 SPS·PPS(Annex B). 바뀔 때마다, 첫 장면보다 먼저 온다
    Format {
        width: u16,
        height: u16,
        config: &'a [u8],
    },
    /// 압축한 장면 하나(Annex B)와 그 장면에 그릴 값. 운전자 카메라는 값이 비어 있다
    Picture {
        shot: Shot,
        values: &'a [u8],
        unit: &'a [u8],
    },
    /// 장면 없이 값만. 카메라나 압축기가 없을 때 20 Hz 로 온다
    Values {
        shot: Shot,
        values: &'a [u8],
    },
    State(State),
    /// 시동. 운전자 카메라에서만, 바뀔 때와 1초마다 온다. 이것이 끊기면 서버는 카메라를 놓는다.
    /// 켜 둔 채로는 차가 출발하지 못하기 때문이다
    Ignition(bool),
}

impl Shot {
    fn put(self, out: &mut Vec<u8>) {
        out.extend(self.frame.to_le_bytes());
        out.push(self.flags());
    }

    fn take(from: &mut Reader<'_>) -> Result<Self, Broken> {
        let frame = from.u32()?;
        let flags = from.u8()?;
        Ok(Self { frame, key: flags & 1 != 0, wide: flags & 2 != 0 })
    }

    pub fn flags(self) -> u8 {
        u8::from(self.key) | u8::from(self.wide) << 1
    }
}

impl<'a> Packet<'a> {
    /// `out`을 비우고 길이까지 담는다.
    pub fn write(&self, out: &mut Vec<u8>) {
        out.clear();
        out.extend([0; 4]);
        match *self {
            Self::Format { width, height, config } => {
                out.push(FORMAT);
                out.extend(width.to_le_bytes());
                out.extend(height.to_le_bytes());
                out.extend(config);
            }
            Self::Picture { shot, values, unit } => {
                out.push(PICTURE);
                shot.put(out);
                out.extend((values.len() as u32).to_le_bytes());
                out.extend(values);
                out.extend(unit);
            }
            Self::Values { shot, values } => {
                out.push(VALUES);
                shot.put(out);
                out.extend(values);
            }
            Self::State(state) => out.extend([STATE, state as u8]),
            Self::Ignition(on) => out.extend([IGNITION, on.into()]),
        }
        let len = out.len() as u32 - 4;
        out[..4].copy_from_slice(&len.to_le_bytes());
    }

    /// 길이 다음부터 읽는다.
    pub fn read(bytes: &'a [u8]) -> Result<Self, Broken> {
        let mut from = Reader(bytes);
        Ok(match from.u8()? {
            FORMAT => Self::Format { width: from.u16()?, height: from.u16()?, config: from.0 },
            PICTURE => {
                let shot = Shot::take(&mut from)?;
                let len = from.u32()? as usize;
                Self::Picture { shot, values: from.take(len)?, unit: from.0 }
            }
            VALUES => Self::Values { shot: Shot::take(&mut from)?, values: from.0 },
            STATE => Self::State(match from.u8()? {
                0 => State::Ready,
                1 => State::NoCamera,
                2 => State::NoEncoder,
                _ => return Err(Broken),
            }),
            IGNITION => Self::Ignition(from.u8()? != 0),
            _ => return Err(Broken),
        })
    }
}

/// 서버가 보내는 것.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Order {
    /// 다음 장면을 혼자 풀리게 한다
    KeyFrame,
    /// 1초에 이만큼의 비트
    Bitrate(u32),
}

impl Order {
    pub const LEN: usize = 5;

    pub fn write(self) -> [u8; Self::LEN] {
        let (kind, value) = match self {
            Self::KeyFrame => (1, 0),
            Self::Bitrate(value) => (2, value),
        };
        let [a, b, c, d] = u32::to_le_bytes(value);
        [kind, a, b, c, d]
    }

    pub fn read([kind, value @ ..]: [u8; Self::LEN]) -> Result<Self, Broken> {
        match kind {
            1 => Ok(Self::KeyFrame),
            2 => Ok(Self::Bitrate(u32::from_le_bytes(value))),
            _ => Err(Broken),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_packet_comes_back() {
        let shot = Shot { frame: 70_001, key: true, wide: true };
        let mut out = Vec::new();
        for packet in [
            Packet::Format { width: 964, height: 604, config: b"config" },
            Packet::Picture { shot, values: b"values", unit: b"unit" },
            Packet::Picture { shot: Shot { key: false, ..shot }, values: b"", unit: b"unit" },
            Packet::Values { shot, values: b"values" },
            Packet::State(State::NoEncoder),
            Packet::Ignition(true),
        ] {
            packet.write(&mut out);
            assert_eq!(out[..4], (out.len() as u32 - 4).to_le_bytes());
            assert_eq!(Packet::read(&out[4..]), Ok(packet));
        }
        assert_eq!(Packet::read(&[]), Err(Broken));
        assert_eq!(Packet::read(&[2, 0, 0, 0, 0, 0, 9, 0, 0, 0, 1]), Err(Broken));
        for order in [Order::KeyFrame, Order::Bitrate(1_500_000)] {
            assert_eq!(Order::read(order.write()), Ok(order));
        }
    }
}
