//! Tells browsers how the camera's YUV values become colours. The encoder's
//! parameter set says nothing, and a browser then assumes the reduced range of a
//! broadcast, which shows too much contrast.

/// BT.709 primaries, sRGB transfer, BT.601 matrix. Only the matrix and the full
/// range differ from what the screen shows, so nothing else is converted.
pub(super) const CAMERA: [u8; 3] = [1, 13, 6];

struct Bits<'a> {
    bytes: &'a [u8],
    at: usize,
}

impl Bits<'_> {
    fn bit(&mut self) -> Option<bool> {
        let byte = *self.bytes.get(self.at / 8)?;
        self.at += 1;
        Some(byte >> (7 - (self.at - 1) % 8) & 1 != 0)
    }

    fn skip(&mut self, count: usize) -> Option<()> {
        self.at += count;
        (self.at <= self.bytes.len() * 8).then_some(())
    }

    fn bits(&mut self, count: usize) -> Option<u32> {
        (0..count).try_fold(0, |value, _| Some(value << 1 | u32::from(self.bit()?)))
    }

    /// Exp-Golomb.
    fn ue(&mut self) -> Option<u32> {
        let mut zeros = 0;
        while !self.bit()? {
            zeros += 1;
            if zeros > 31 {
                return None;
            }
        }
        Some((1 << zeros) - 1 + self.bits(zeros)?)
    }

    fn se(&mut self) -> Option<i32> {
        let value = self.ue()?;
        let half = value.div_ceil(2) as i32;
        Some(if value % 2 == 0 { -half } else { half })
    }
}

#[derive(Default)]
struct Writer {
    bytes: Vec<u8>,
    len: usize,
}

impl Writer {
    fn bit(&mut self, bit: bool) {
        if self.len.is_multiple_of(8) {
            self.bytes.push(0);
        }
        *self.bytes.last_mut().unwrap() |= u8::from(bit) << (7 - self.len % 8);
        self.len += 1;
    }

    fn bits(&mut self, value: u32, count: usize) {
        for shift in (0..count).rev() {
            self.bit(value >> shift & 1 != 0);
        }
    }

    fn ue(&mut self, value: u32) {
        let width = (value + 1).ilog2() as usize;
        self.bits(0, width);
        self.bits(value + 1, width + 1);
    }

    fn copy(&mut self, from: &Bits<'_>, range: std::ops::Range<usize>) {
        let mut from = Bits {
            bytes: from.bytes,
            at: range.start,
        };
        for _ in range {
            self.bit(from.bit().unwrap_or_default());
        }
    }
}

fn skip_scaling_list(from: &mut Bits<'_>, size: usize) -> Option<()> {
    let (mut last, mut next) = (8, 8);
    for _ in 0..size {
        if next != 0 {
            next = (last + from.se()? + 256) % 256;
        }
        last = if next == 0 { last } else { next };
    }
    Some(())
}

/// Reads up to the flag for the usability information and returns the number of
/// reference pictures.
fn skip_to_usability(from: &mut Bits<'_>) -> Option<u32> {
    let profile = from.bits(8)?;
    from.skip(16)?;
    from.ue()?;
    if matches!(
        profile,
        100 | 110 | 122 | 244 | 44 | 83 | 86 | 118 | 128 | 138 | 139 | 134 | 135
    ) {
        let chroma = from.ue()?;
        if chroma == 3 {
            from.skip(1)?;
        }
        from.ue()?;
        from.ue()?;
        from.skip(1)?;
        if from.bit()? {
            for list in 0..if chroma == 3 { 12 } else { 8 } {
                if from.bit()? {
                    skip_scaling_list(from, if list < 6 { 16 } else { 64 })?;
                }
            }
        }
    }
    from.ue()?;
    match from.ue()? {
        0 => {
            from.ue()?;
        }
        1 => {
            from.skip(1)?;
            from.se()?;
            from.se()?;
            for _ in 0..from.ue()?.min(255) {
                from.se()?;
            }
        }
        _ => (),
    }
    let references = from.ue()?;
    from.skip(1)?;
    from.ue()?;
    from.ue()?;
    if !from.bit()? {
        from.skip(1)?;
    }
    from.skip(1)?;
    if from.bit()? {
        for _ in 0..4 {
            from.ue()?;
        }
    }
    Some(references)
}

/// The same sequence parameter set with the camera's colours. None when it cannot
/// be read, and then it is better left alone.
pub(super) fn describe(unit: &[u8]) -> Option<Vec<u8>> {
    let (&header, escaped) = unit.split_first()?;
    let mut raw = Vec::with_capacity(escaped.len());
    let mut zeros = 0;
    for &byte in escaped {
        if zeros == 2 && byte == 3 {
            zeros = 0;
            continue;
        }
        zeros = if byte == 0 { zeros + 1 } else { 0 };
        raw.push(byte);
    }
    let last = raw.iter().rposition(|&byte| byte != 0)?;
    let stop = last * 8 + 7 - raw[last].trailing_zeros() as usize;
    let mut from = Bits { bytes: &raw, at: 0 };
    let references = skip_to_usability(&mut from)?;
    let mut out = Writer::default();
    out.copy(&from, 0..from.at);
    let present = from.bit()?;
    out.bit(true);
    if present {
        let start = from.at;
        if from.bit()? && from.bits(8)? == 255 {
            from.skip(32)?;
        }
        if from.bit()? {
            from.skip(1)?;
        }
        out.copy(&from, start..from.at);
        if from.bit()? {
            from.skip(4)?;
            if from.bit()? {
                from.skip(24)?;
            }
        }
    } else {
        // No aspect ratio, no overscan.
        out.bits(0, 2);
    }
    // Any kind of video, full range, with a description.
    out.bits(0b11_0111, 6);
    for value in CAMERA {
        out.bits(value.into(), 8);
    }
    if present {
        if from.at > stop {
            return None;
        }
        out.copy(&from, from.at..stop);
    } else {
        // No chroma position, timing, buffer model or picture structure.
        out.bits(0, 5);
        // Pictures come in the order of display, so a decoder never holds one back.
        out.bits(0b11, 2);
        for value in [0, 0, 16, 16, 0, references] {
            out.ue(value);
        }
    }
    out.bit(true);
    let mut unit = vec![header];
    let mut zeros = 0;
    for byte in out.bytes {
        if zeros == 2 && byte <= 3 {
            unit.push(3);
            zeros = 0;
        }
        zeros = if byte == 0 { zeros + 1 } else { 0 };
        unit.push(byte);
    }
    Some(unit)
}
