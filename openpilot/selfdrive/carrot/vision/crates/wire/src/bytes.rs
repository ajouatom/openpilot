use core::fmt;

/// 잘렸거나 뜻이 맞지 않는 묶음.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Broken;

impl fmt::Display for Broken {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("읽을 수 없는 묶음")
    }
}

impl std::error::Error for Broken {}

/// 앞에서부터 차례로 읽는다.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Reader<'a>(pub &'a [u8]);

impl<'a> Reader<'a> {
    pub fn take(&mut self, len: usize) -> Result<&'a [u8], Broken> {
        let (head, rest) = self.0.split_at_checked(len).ok_or(Broken)?;
        self.0 = rest;
        Ok(head)
    }

    pub fn array<const N: usize>(&mut self) -> Result<[u8; N], Broken> {
        let (head, rest) = self.0.split_first_chunk().ok_or(Broken)?;
        self.0 = rest;
        Ok(*head)
    }

    pub fn u8(&mut self) -> Result<u8, Broken> {
        self.array().map(|[value]| value)
    }

    pub fn u16(&mut self) -> Result<u16, Broken> {
        self.array().map(u16::from_le_bytes)
    }

    pub fn u32(&mut self) -> Result<u32, Broken> {
        self.array().map(u32::from_le_bytes)
    }

    /// 7비트씩 담은 정수. 작을수록 짧다.
    pub fn varint(&mut self) -> Result<u32, Broken> {
        let mut value = 0u32;
        for shift in (0..35).step_by(7) {
            let byte = self.u8()?;
            value |= u32::from(byte & 0x7f) << shift;
            if byte < 0x80 {
                return Ok(value);
            }
        }
        Err(Broken)
    }

    pub fn signed(&mut self) -> Result<i32, Broken> {
        let value = self.varint()?;
        Ok((value >> 1) as i32 ^ -((value & 1) as i32))
    }
}

pub(crate) fn put_varint(out: &mut Vec<u8>, mut value: u32) {
    while value >= 0x80 {
        out.push(value as u8 | 0x80);
        value >>= 7;
    }
    out.push(value as u8);
}

/// 0 에 가까울수록 짧다.
pub(crate) fn put_signed(out: &mut Vec<u8>, value: i32) {
    put_varint(out, folded(value));
}

/// 부호를 맨 아래 비트로 옮긴다. 0 에 가까울수록 작다.
fn folded(value: i32) -> u32 {
    (value << 1 ^ value >> 31) as u32
}

/// `low`비트보다 작은 값이 가장 짧은 적는 법(지수 골롬). 가끔 큰 값도 길이가 두 배로만 는다.
fn width(value: u32, low: u32) -> u32 {
    2 * ((value >> low) + 1).ilog2() + 1 + low
}

/// 대개 작은 정수들을 비트로 이어 적는다. 첫 바이트가 이 묶음에 가장 짧은 `low`다.
pub(crate) fn put_small(out: &mut Vec<u8>, values: &[i32]) {
    let total = |low: &u32| values.iter().map(|value| width(folded(*value), *low)).sum::<u32>();
    let low = (0..LOWS).min_by_key(total).unwrap_or(0);
    out.push(low as u8);
    let (mut held, mut len) = (0u128, 0);
    for value in values.iter().map(|value| folded(*value)) {
        let high = u128::from((value >> low) + 1);
        // 높은 자리의 길이만큼 앞에 0 이 온다.
        held = held << width(value, low) | high << low | u128::from(value & ((1 << low) - 1));
        len += width(value, low);
        while len >= 8 {
            len -= 8;
            out.push((held >> len) as u8);
        }
    }
    if len > 0 {
        out.push((held << (8 - len)) as u8);
    }
}

const LOWS: u32 = 16;

impl Reader<'_> {
    /// [`put_small`]이 적은 것.
    pub fn small(&mut self, values: &mut [i32]) -> Result<(), Broken> {
        let low = u32::from(self.u8()?);
        if low >= LOWS {
            return Err(Broken);
        }
        let (mut held, mut len) = (0u8, 0);
        let mut bit = || {
            if len == 0 {
                (held, len) = (self.u8()?, 8);
            }
            len -= 1;
            Ok(u32::from(held >> len & 1))
        };
        for value in values {
            let mut zeros = 0;
            while bit()? == 0 {
                zeros += 1;
                if zeros + low >= 32 {
                    return Err(Broken);
                }
            }
            let mut read = 1;
            for _ in 0..zeros + low {
                read = read << 1 | bit()?;
            }
            let folded = read.wrapping_sub(1 << low);
            *value = (folded >> 1) as i32 ^ -((folded & 1) as i32);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn small_integers_are_short_and_large_ones_come_back() {
        for values in [
            vec![],
            vec![0; 33],
            vec![-2857, 3, -1, 0, 2, -4, 1],
            vec![800_000_000, -800_000_000, 1],
            vec![
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                1,
                800_000_000,
            ],
        ] {
            let mut out = Vec::new();
            put_small(&mut out, &values);
            assert!(out.len() < 2 + 8 * values.len());
            let mut back = vec![9; values.len()];
            let mut from = Reader(&out);
            assert_eq!((from.small(&mut back), from.0.len()), (Ok(()), 0));
            assert_eq!(back, values);
            if !values.is_empty() {
                assert_eq!(Reader(&out[..out.len() - 1]).small(&mut back), Err(Broken));
            }
        }
        assert_eq!(Reader(&[3, 0, 0, 0, 0, 0, 0]).small(&mut [0]), Err(Broken));
    }

    #[test]
    fn integers_come_back() {
        for value in [0, 1, -1, 63, -64, 64, 300, -70_000, i32::MAX, i32::MIN] {
            let mut out = Vec::new();
            put_signed(&mut out, value);
            assert_eq!(Reader(&out).signed(), Ok(value));
        }
        assert_eq!(Reader(&[0x80; 8]).varint(), Err(Broken));
    }
}
