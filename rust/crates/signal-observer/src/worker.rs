//! Road-worker capture gates and bounded cadence, independent of inference.
use crate::pixels::Rgb;
use openpilot_opencv_runtime as cv;
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Capture {
    Duplicate,
    Stale,
    Process { gap: Option<i64>, reset: bool },
}
#[derive(Debug, Default)]
pub struct CapturePolicy {
    previous: Option<u32>,
}
impl CapturePolicy {
    /// Source retains the previous ID across reconnect/timeout tracker resets.
    pub fn receive(&mut self, frame_id: u32, eof_ns: u64, now_ns: u64) -> Capture {
        if self.previous == Some(frame_id) {
            return Capture::Duplicate;
        }
        let gap = self
            .previous
            .map(|last| i64::from(frame_id) - i64::from(last));
        self.previous = Some(frame_id);
        if now_ns < eof_ns || now_ns - eof_ns > 150_000_000 {
            return Capture::Stale;
        }
        Capture::Process {
            gap,
            reset: gap.is_some_and(|g| g <= 0),
        }
    }
}
pub fn next_delay(wall: f64, cpu: f64) -> f64 {
    0_f64.max(0.05 - wall).max(2. * cpu - wall)
}
pub fn result_fresh(eof_ns: u64, now_ns: u64) -> bool {
    now_ns >= eof_ns && now_ns - eof_ns <= 200_000_000
}
/// The AR0231/OX03C10 road camera (tici/tizi, focal 2648 px at 1928x1208)
/// becomes the 1344x760 view the tracker and geometry use: scaled by
/// 1344/1928 to 1344x842 and the middle 760 rows kept, so the principal point
/// stays at (672, 380) and the focal is FULL_FOCAL_1344.
pub const FULL: (u32, u32) = (1928, 1208);
pub const FULL_SCALED_HEIGHT: u32 = 842;
pub const FULL_TOP: usize = 41;

/// Borrow padded planes for conversion and return owned RGB. Caller rechecks
/// the shared frame ID afterwards, retaining the source reuse window.
pub fn copy_nv12_rgb(
    raw: &[u8],
    width: u32,
    height: u32,
    stride: usize,
    uv_offset: usize,
) -> Result<Rgb, cv::Error> {
    if (width, height) == FULL {
        return full_to_view(raw, stride, uv_offset);
    }
    if (width, height) != (1344, 760)
        || stride < width as usize
        || !stride.is_multiple_of(2)
        || uv_offset
            < stride
                .checked_mul(height as usize)
                .ok_or(cv::Error::Contract("camera extent overflow"))?
    {
        return Err(cv::Error::Contract("unsupported tracking camera geometry"));
    }
    let end = uv_offset
        .checked_add(
            stride
                .checked_mul(height as usize / 2)
                .ok_or(cv::Error::Contract("camera extent overflow"))?,
        )
        .ok_or(cv::Error::Contract("camera extent overflow"))?;
    if raw.len() < end {
        return Err(cv::Error::Contract("truncated tracking camera buffer"));
    }
    let image =
        cv::nv12_planes_to_rgb(raw, cv::Dimensions::new(width, height)?, stride, uv_offset)?;
    Ok(Rgb {
        width,
        height,
        data: image.into_data(),
    })
}
/// Only the projected lead needs pixels while the C4 signal tracker is idle.
/// NV12 shares chroma across two luma rows. Keep the full row width so the
/// OpenCV tail and chroma alignment match conversion of the complete image.
#[cfg(feature = "daemon")]
pub(crate) fn brake_crop(
    raw: &[u8],
    stride: usize,
    uv_offset: usize,
    bounds: [i32; 4],
) -> Result<Rgb, cv::Error> {
    let [x1, y1, x2, y2] = bounds;
    if x1 < 0 || y1 < 0 || x1 >= x2 || y1 >= y2 || x2 > 1344 || y2 > 760 {
        return Err(cv::Error::Contract("invalid brake patch"));
    }
    let first = y1 as usize & !1;
    let end = (y2 as usize).next_multiple_of(2);
    let extent = stride
        .checked_mul(760)
        .ok_or(cv::Error::Contract("NV12 stride overflow"))?;
    if uv_offset < extent || raw.len().saturating_sub(uv_offset) < stride * 380 || stride < 1344 {
        return Err(cv::Error::Contract("truncated brake camera buffer"));
    }
    let size = cv::Dimensions::new(1344, (end - first) as u32)?;
    let image = cv::nv12_planes_to_rgb(
        &raw[first * stride..],
        size,
        stride,
        uv_offset - first / 2 * stride,
    )?;
    let strip = Rgb {
        width: 1344,
        height: (end - first) as u32,
        data: image.into_data(),
    };
    strip
        .crop([x1, y1 - first as i32, x2, y2 - first as i32])
        .ok_or(cv::Error::Contract("invalid brake patch"))
}

fn full_to_view(raw: &[u8], stride: usize, uv_offset: usize) -> Result<Rgb, cv::Error> {
    let (width, height) = FULL;
    if stride < width as usize
        || !stride.is_multiple_of(2)
        || uv_offset
            < stride
                .checked_mul(height as usize)
                .ok_or(cv::Error::Contract("camera extent overflow"))?
        || raw.len()
            < uv_offset
                .checked_add(stride * (height as usize / 2))
                .ok_or(cv::Error::Contract("camera extent overflow"))?
    {
        return Err(cv::Error::Contract("unsupported tracking camera geometry"));
    }
    let full = cv::nv12_planes_to_rgb(raw, cv::Dimensions::new(width, height)?, stride, uv_offset)?;
    let scaled = cv::resize_linear(full.view(), cv::Dimensions::new(1344, FULL_SCALED_HEIGHT)?)?;
    let row = 1344 * 3;
    let data = scaled.view().data()[FULL_TOP * row..(FULL_TOP + 760) * row].to_vec();
    Ok(Rgb {
        width: 1344,
        height: 760,
        data,
    })
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn the_full_road_frame_becomes_the_centred_1344_view() {
        let (w, h) = (1928usize, 1208usize);
        let stride = 2048;
        let uv_offset = stride * h;
        // Gray frame (Y 16, UV 128) with a white 40x40 patch at the image centre.
        let mut raw = vec![16u8; uv_offset + stride * h / 2];
        raw[uv_offset..].fill(128);
        for y in 584..624 {
            raw[y * stride + 944..y * stride + 984].fill(235);
        }
        let rgb = copy_nv12_rgb(&raw, w as u32, h as u32, stride, uv_offset).unwrap();
        assert_eq!(
            (rgb.width, rgb.height, rgb.data.len()),
            (1344, 760, 1344 * 760 * 3)
        );
        let at = |x: usize, y: usize| rgb.data[(y * 1344 + x) * 3];
        assert!(
            at(672, 380) > 200,
            "the image centre stays at the view centre"
        );
        assert!(
            at(672, 340) < 60 && at(600, 380) < 60,
            "the patch stays 28 px wide"
        );
        assert!(copy_nv12_rgb(&raw, 1920, 1080, stride, uv_offset).is_err());
    }

    #[test]
    #[cfg(feature = "daemon")]
    fn padded_brake_rows_match_full_rgb_at_odd_edges() {
        cv::initialize(1).unwrap();
        let stride = 1408;
        let uv = stride * 768;
        let raw: Vec<_> = (0..uv + stride * 380)
            .map(|i| ((i * 47 + i / 63) % 256) as u8)
            .collect();
        let rgb = copy_nv12_rgb(&raw, 1344, 760, stride, uv).unwrap();
        for b in [[1, 1, 21, 30], [631, 321, 704, 389], [1210, 749, 1344, 760]] {
            assert_eq!(
                brake_crop(&raw, stride, uv, b).unwrap().data,
                rgb.crop(b).unwrap().data
            );
        }
    }

    #[test]
    fn capture_identity_and_staleness_are_separate() {
        let mut p = CapturePolicy::default();
        assert_eq!(
            p.receive(20, 1_000_000_000, 1_150_000_000),
            Capture::Process {
                gap: None,
                reset: false
            }
        );
        assert_eq!(p.receive(20, 0, 9_000_000_000), Capture::Duplicate);
        assert_eq!(p.receive(21, 1, 200_000_001), Capture::Stale);
        assert_eq!(
            p.receive(19, 1_000_000_000, 1_000_000_000),
            Capture::Process {
                gap: Some(-2),
                reset: true
            }
        );
        assert!(!result_fresh(10, 9));
        assert!(result_fresh(10, 200_000_010));
        assert_eq!(next_delay(0.01, 0.07), 0.13);
    }
    #[test]
    fn cadence_counts_time_already_spent_preempted_and_never_catches_up() {
        for (wall, cpu, expected) in [
            (0.080, 0.030, 0.0),
            (0.050, 0.040, 0.030),
            (0.010, 0.005, 0.040),
            (0.200, 0.200, 0.200),
        ] {
            assert!((next_delay(wall, cpu) - expected).abs() < 1e-12);
            assert!(wall + next_delay(wall, cpu) + 1e-12 >= 0.05);
            assert!(wall + next_delay(wall, cpu) + 1e-12 >= 2. * cpu);
        }
    }
}
