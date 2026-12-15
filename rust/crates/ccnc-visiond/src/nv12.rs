//! The 8-bit BT.601 limited-range conversion used by OpenCV's NV12 CPU path.

use crate::pre::Img;

#[derive(Clone, Copy)]
pub struct Layout {
    pub width: usize,
    pub height: usize,
    pub stride: usize,
    pub uv_offset: usize,
}

impl Layout {
    pub fn validate(self, len: usize) -> Result<(), String> {
        let Self {
            width,
            height,
            stride,
            uv_offset,
        } = self;
        if !(width > 0 && height > 0 && width % 2 == 0 && height % 2 == 0) {
            return Err("invalid NV12 dimensions".into());
        }
        if stride < width {
            return Err("NV12 stride is smaller than width".into());
        }
        if !stride
            .checked_mul(height)
            .is_some_and(|y_end| y_end <= uv_offset)
        {
            return Err("NV12 planes overlap".into());
        }
        let uv_end = stride
            .checked_mul(height / 2)
            .and_then(|size| uv_offset.checked_add(size))
            .ok_or_else(|| "invalid NV12 plane size".to_owned())?;
        if uv_end > len {
            return Err("NV12 UV plane exceeds the buffer".into());
        }
        if width
            .checked_mul(height)
            .and_then(|n| n.checked_mul(3))
            .is_none()
        {
            return Err("BGR size overflow".into());
        }
        Ok(())
    }

    pub fn to_bgr(self, src: &[u8]) -> Result<Img, String> {
        self.to_bgr_rows(src, self.height)
    }

    /// Convert only the top `rows` (must be even and `<= height`) from NV12 to BGR.
    pub fn to_bgr_rows(self, src: &[u8], rows: usize) -> Result<Img, String> {
        self.validate(src.len())?;
        if !(rows > 0 && rows % 2 == 0 && rows <= self.height) {
            return Err(format!(
                "invalid NV12 crop rows {rows} (height {})",
                self.height
            ));
        }
        let mut data = vec![0; self.width * rows * 3];
        self.fill(src, 0, &mut data);
        Ok(Img {
            w: self.width,
            h: rows,
            data,
        })
    }

    fn fill(self, src: &[u8], first_pair: usize, data: &mut [u8]) {
        let Self {
            width,
            stride,
            uv_offset,
            ..
        } = self;
        for (k, pair) in data.chunks_exact_mut(width * 6).enumerate() {
            let row = first_pair + k;
            let (out0, out1) = pair.split_at_mut(width * 3);
            let y0 = &src[2 * row * stride..][..width];
            let y1 = &src[(2 * row + 1) * stride..][..width];
            let uv = &src[uv_offset + row * stride..][..width];
            for (i, chroma) in uv.chunks_exact(2).enumerate() {
                let u = i32::from(chroma[0]) - 128;
                let v = i32::from(chroma[1]) - 128;
                let b = 2_116_026 * u + (1 << 19);
                let g = -409_993 * u - 852_492 * v + (1 << 19);
                let r = 1_673_527 * v + (1 << 19);
                for (ys, out) in [(y0, &mut *out0), (y1, &mut *out1)] {
                    for j in 2 * i..2 * i + 2 {
                        let y = (i32::from(ys[j]) - 16).max(0) * 1_220_542;
                        out[3 * j] = channel(y + b);
                        out[3 * j + 1] = channel(y + g);
                        out[3 * j + 2] = channel(y + r);
                    }
                }
            }
        }
    }
}

fn channel(value: i32) -> u8 {
    (value >> 20).clamp(0, 255) as u8
}
