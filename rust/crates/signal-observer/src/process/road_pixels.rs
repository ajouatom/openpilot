//! Reusable, full-coordinate C4 storage. Only rows [0, ready) may be read.
use crate::pixels::Rgb;
use openpilot_opencv_runtime as cv;

const WIDTH: usize = 1344;
const HEIGHT: usize = 760;
// The largest fixed search is housing_proposals' first 60% (with its own border).
pub(crate) const SEARCH_ROWS: usize = HEIGHT * 60 / 100;

pub struct RoadPixels {
    pub(super) rgb: Rgb,
    pub(super) gray: Vec<u8>,
    pub(super) ready: usize,
}

impl Default for RoadPixels {
    fn default() -> Self {
        Self {
            rgb: Rgb {
                width: WIDTH as u32,
                height: HEIGHT as u32,
                data: vec![0; WIDTH * HEIGHT * 3],
            },
            gray: vec![0; WIDTH * HEIGHT],
            ready: 0,
        }
    }
}

impl RoadPixels {
    /// The picture of the last process_road(), down to the rows its boxes reach.
    pub fn rgb(&self) -> &Rgb {
        &self.rgb
    }

    pub(super) fn prepare(
        &mut self,
        raw: &[u8],
        stride: usize,
        uv: usize,
        rows: usize,
    ) -> Result<(), cv::Error> {
        let end = rows.min(HEIGHT).next_multiple_of(2);
        let first = self.ready;
        if first >= end {
            return Ok(());
        }
        let n = stride
            .checked_mul(HEIGHT)
            .ok_or(cv::Error::Contract("NV12 stride overflow"))?;
        if stride < WIDTH || uv < n || raw.len().saturating_sub(uv) < n / 2 {
            return Err(cv::Error::Contract("truncated C4 image"));
        }
        let size = cv::Dimensions::new(WIDTH as u32, (end - first) as u32)?;
        let dest = &mut self.rgb.data[first * WIDTH * 3..end * WIDTH * 3];
        cv::nv12_planes_to_rgb_into(
            &raw[first * stride..],
            size,
            stride,
            uv - first / 2 * stride,
            dest,
        )?;
        let rgb = cv::ImageView::new(dest, cv::ImageLayout::new(size, cv::Format::Rgb)?)?;
        cv::rgb_to_gray_into(rgb, &mut self.gray[first * WIDTH..end * WIDTH])?;
        self.ready = end;
        Ok(())
    }

    #[cfg(feature = "daemon")]
    pub(crate) fn brake_crop(
        &self,
        raw: &[u8],
        stride: usize,
        uv: usize,
        bounds: [i32; 4],
    ) -> Result<Rgb, cv::Error> {
        if bounds[1] >= 0 && bounds[3] >= 0 && bounds[3] as usize <= self.ready {
            self.rgb
                .crop(bounds)
                .ok_or(cv::Error::Contract("invalid brake crop"))
        } else {
            crate::worker::brake_crop(raw, stride, uv, bounds)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn growing_the_search_matches_every_byte_of_a_full_conversion() {
        cv::initialize(1).unwrap();
        for (stride, uv) in [(1344, 1344 * 760), (1408, 1408 * 768)] {
            let raw: Vec<_> = (0..uv + stride * 380)
                .map(|i| ((i * 197 + i / 29 + i / 137) % 256) as u8)
                .collect();
            let full = crate::worker::copy_nv12_rgb(&raw, 1344, 760, stride, uv).unwrap();
            let gray = cv::rgb_to_gray(full.view().unwrap()).unwrap();
            let mut buf = RoadPixels::default();
            for rows in [SEARCH_ROWS, 489, 695, 760] {
                buf.prepare(&raw, stride, uv, rows).unwrap();
                let n = buf.ready * WIDTH;
                assert_eq!(buf.ready % 2, 0);
                assert!(buf.rgb.data[..n * 3] == full.data[..n * 3]);
                assert!(buf.gray[..n] == gray.view().data()[..n]);
                #[cfg(feature = "daemon")]
                for b in [[611, 336, 715, 390], [510, 650, 581, 733]] {
                    assert_eq!(
                        buf.brake_crop(&raw, stride, uv, b).unwrap().data,
                        full.crop(b).unwrap().data
                    );
                }
            }
        }
    }
}
