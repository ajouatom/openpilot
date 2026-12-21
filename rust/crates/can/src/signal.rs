use crate::{checksum::Kind, Error};
use num_bigint::BigInt;
use num_traits::{One, ToPrimitive, Zero};
use serde::Serialize;

#[derive(Clone, Debug, Serialize)]
pub struct Signal {
    pub name: String,
    pub start_bit: usize,
    pub msb: usize,
    pub lsb: usize,
    pub size: usize,
    pub signed: bool,
    pub factor: f64,
    pub offset: f64,
    pub little_endian: bool,
    pub kind: Kind,
}

impl Signal {
    pub fn raw(&self, data: &[u8]) -> Result<BigInt, Error> {
        let mut value = BigInt::zero();
        self.parts(data, |part, shift| value |= BigInt::from(part) << shift)?;
        Ok(value)
    }

    /// All integers through 53 bits convert exactly to f64. Preserve arbitrary
    /// precision for wider signals and the original signed checksum/counter path.
    pub(crate) fn decode(&self, data: &[u8]) -> Result<f64, Error> {
        if !(1..=53).contains(&self.size) {
            return self.physical(&self.raw(data)?);
        }
        let mut value = if self.msb / 8 == self.lsb / 8
            && self.msb.checked_sub(self.lsb) == Some(self.size - 1)
        {
            let byte = data.get(self.lsb / 8).copied().unwrap_or(0);
            i64::from(byte >> (self.lsb % 8)) & ((1i64 << self.size) - 1)
        } else {
            let mut raw = 0i64;
            self.parts(data, |part, shift| raw |= i64::from(part) << shift)?;
            raw
        };
        if self.signed && value & (1i64 << (self.size - 1)) != 0 {
            value -= 1i64 << self.size;
        }
        Ok(value as f64 * self.factor + self.offset)
    }

    fn parts(&self, data: &[u8], mut emit: impl FnMut(u16, usize)) -> Result<(), Error> {
        let mut index = isize::try_from(self.msb / 8).map_err(|_| Error::Numeric)?;
        let mut bits = self.size;
        while let Ok(i) = usize::try_from(index) {
            let Some(byte) = data.get(i) else { break };
            if bits == 0 {
                break;
            }
            let lsb = if self.lsb / 8 == i { self.lsb } else { i * 8 };
            let msb = if self.msb / 8 == i {
                self.msb
            } else {
                (i + 1) * 8 - 1
            };
            let size = msb.checked_sub(lsb).ok_or(Error::Numeric)? + 1;
            let remaining = bits.checked_sub(size).ok_or(Error::Numeric)?;
            let mask = u16::try_from((1usize << size) - 1).map_err(|_| Error::Numeric)?;
            let part = (u16::from(*byte) >> (lsb - i * 8)) & mask;
            emit(part, remaining);
            bits = remaining;
            index += if self.little_endian { -1 } else { 1 };
        }
        Ok(())
    }

    pub fn physical(&self, raw: &BigInt) -> Result<f64, Error> {
        let mut value = raw.clone();
        if self.signed {
            if self.size == 0 {
                return Err(Error::Numeric);
            }
            let sign = (&value >> (self.size - 1)) & BigInt::one();
            value -= sign << self.size;
        }
        Ok(value.to_f64().ok_or(Error::Numeric)? * self.factor + self.offset)
    }

    pub fn set(&self, data: &mut [u8], raw: &BigInt) -> Result<(), Error> {
        let mut value = raw.clone();
        if self.size < 64 {
            value &= (BigInt::one() << self.size) - 1;
        }
        let mut index = isize::try_from(self.lsb / 8).map_err(|_| Error::Numeric)?;
        let mut bits = self.size;
        while let Ok(i) = usize::try_from(index) {
            let Some(byte) = data.get_mut(i) else { break };
            if bits == 0 {
                break;
            }
            let shift = if self.lsb / 8 == i { self.lsb % 8 } else { 0 };
            let size = bits.min(8 - shift);
            let mask = u8::try_from(((1u16 << size) - 1) << shift).map_err(|_| Error::Numeric)?;
            let part = (&value & ((BigInt::one() << size) - BigInt::one()))
                .to_u8()
                .ok_or(Error::Numeric)?;
            *byte = (*byte & !mask) | (part << shift);
            bits -= size;
            value >>= size;
            index += if self.little_endian { 1 } else { -1 };
        }
        Ok(())
    }

    pub fn counter(&self) -> bool {
        self.kind == Kind::Counter || self.name == "COUNTER"
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ordinary_values_match_bigint_for_both_byte_orders_and_truncated_frames() {
        let bytes = [0x81, 0x7f, 0xff, 0xab, 0x42, 0xfe, 0x10, 0x80, 0x03, 0xfa];
        for little_endian in [false, true] {
            for start in 0..8 {
                for size in 1..=65 {
                    let end = start + size - 1;
                    let (msb, lsb) = if little_endian {
                        (end, start)
                    } else {
                        (start ^ 7, end ^ 7)
                    };
                    for signed in [false, true] {
                        let signal = Signal {
                            name: String::new(),
                            start_bit: if little_endian { lsb } else { msb },
                            msb,
                            lsb,
                            size,
                            signed,
                            factor: 0.125,
                            offset: -7.5,
                            little_endian,
                            kind: Kind::Default,
                        };
                        for n in [0, 1, 4, 8, bytes.len()] {
                            let data = &bytes[..n];
                            let raw = signal.raw(data).unwrap();
                            assert_eq!(
                                signal.decode(data).unwrap().to_bits(),
                                signal.physical(&raw).unwrap().to_bits(),
                                "{signal:?}, length={n}"
                            );
                        }
                    }
                }
            }
        }
    }
}
