//! Camera previews carried by Jetlink HUD snapshots (`hud_camera.py`'s
//! `RemoteRoadCamera`): on a phone there is no camerad, so the comma puts a
//! small JPEG of the road and wide streams in each snapshot (`cameras`), and
//! the cluster draws it through the same NV12 upload as a local stream.
use serde_json::Value;
use std::sync::{Arc, Mutex};

/// The comma's preview bounds (`hud::camera::{WIDTH, HEIGHT, MAX_JPEG}`).
pub const WIDTH: usize = 384;
pub const HEIGHT: usize = 240;
const MAX_JPEG: usize = 20 * 1024;
/// A preview older than this when its snapshot left the comma is not drawn.
const MAX_AGE: f64 = 0.3;

/// One decoded preview, in this device's monotonic clock.
#[derive(Debug)]
pub struct Preview {
    pub wide: bool,
    pub frame_id: u32,
    /// When the comma captured it, moved to this device's clock.
    pub captured: f64,
    pub source_width: usize,
    pub source_height: usize,
    pub width: usize,
    pub height: usize,
    /// NV12: `width * height` luma, then interleaved `CbCr` at half size.
    pub nv12: Vec<u8>,
    pub revision: u64,
}

/// The newest road and wide previews, shared by the snapshot reader and the
/// renderer's camera.
#[derive(Debug, Default)]
pub struct Feed {
    slots: Mutex<Slots>,
}
#[derive(Debug, Default)]
struct Slots {
    road: Option<Arc<Preview>>,
    wide: Option<Arc<Preview>>,
    revision: u64,
    errors: u64,
}
impl Feed {
    /// Takes the `cameras` object of one snapshot sent at `sent` (comma
    /// clock); `shift` moves comma times to this device's clock.
    ///
    /// # Panics
    /// When another thread panicked holding the preview lock.
    pub fn publish(&self, cameras: &Value, sent: f64, shift: f64) {
        for (name, wide) in [("road", false), ("wide", true)] {
            let Some(camera) = cameras.get(name) else {
                continue;
            };
            let number = |key: &str| camera.get(key).and_then(Value::as_f64);
            let Some(time) = number("time") else {
                continue;
            };
            if !(0.0..MAX_AGE).contains(&(sent - time)) {
                continue;
            }
            let frame_id = camera
                .get("frame")
                .and_then(Value::as_u64)
                .and_then(|frame| u32::try_from(frame).ok())
                .unwrap_or_default();
            let captured = number("capture_time")
                .filter(|captured| {
                    captured.is_finite() && (0.0..=0.35).contains(&(sent - captured))
                })
                .unwrap_or(time);
            if self.current(wide).is_some_and(|preview| {
                preview.frame_id == frame_id && (preview.captured - (captured + shift)).abs() < 1e-6
            }) {
                continue;
            }
            let Some(jpeg) = camera.get("jpeg").and_then(Value::as_str) else {
                continue;
            };
            let decoded = decode_base64(jpeg).and_then(|bytes| nv12_from_jpeg(&bytes));
            let mut slots = self.slots.lock().expect("camera preview slots");
            let Some((width, height, nv12)) = decoded else {
                slots.errors += 1;
                if slots.errors.is_power_of_two() {
                    eprintln!(
                        "cluster camera preview: {name} JPEG not decoded ({} so far)",
                        slots.errors
                    );
                }
                continue;
            };
            let size = |key: &str| {
                camera
                    .get(key)
                    .and_then(Value::as_u64)
                    .and_then(|value| usize::try_from(value).ok())
            };
            slots.revision = slots.revision.wrapping_add(1);
            let preview = Arc::new(Preview {
                wide,
                frame_id,
                captured: captured + shift,
                source_width: size("source_width").unwrap_or(width),
                source_height: size("source_height").unwrap_or(height),
                width,
                height,
                nv12,
                revision: slots.revision,
            });
            if wide {
                slots.wide = Some(preview);
            } else {
                slots.road = Some(preview);
            }
        }
    }
    /// The newest preview of one stream.
    ///
    /// # Panics
    /// When another thread panicked holding the preview lock.
    #[must_use]
    pub fn current(&self, wide: bool) -> Option<Arc<Preview>> {
        let slots = self.slots.lock().expect("camera preview slots");
        if wide {
            slots.wide.clone()
        } else {
            slots.road.clone()
        }
    }
    /// Forgets both streams (the comma went away).
    ///
    /// # Panics
    /// When another thread panicked holding the preview lock.
    pub fn clear(&self) {
        let mut slots = self.slots.lock().expect("camera preview slots");
        slots.road = None;
        slots.wide = None;
    }
}

fn decode_base64(text: &str) -> Option<Vec<u8>> {
    use base64::{engine::general_purpose::STANDARD, Engine};
    // Base64 of MAX_JPEG bytes, with slack for padding.
    if text.len() > MAX_JPEG.div_ceil(3) * 4 + 4 {
        return None;
    }
    let bytes = STANDARD.decode(text).ok()?;
    (bytes.len() <= MAX_JPEG).then_some(bytes)
}

#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::many_single_char_names
)]
/// Decodes a preview JPEG straight to NV12 (`BT.601` full range, as JPEG and
/// the cluster's camera shader both use).
fn nv12_from_jpeg(jpeg: &[u8]) -> Option<(usize, usize, Vec<u8>)> {
    use zune_jpeg::zune_core::{
        bytestream::ZCursor, colorspace::ColorSpace, options::DecoderOptions,
    };
    let options = DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::RGB);
    let mut decoder = zune_jpeg::JpegDecoder::new_with_options(ZCursor::new(jpeg), options);
    let rgb = decoder.decode().ok()?;
    let (width, height) = decoder.dimensions()?;
    if width < 2
        || height < 2
        || width > 2 * WIDTH
        || height > 2 * HEIGHT
        || rgb.len() < width * height * 3
    {
        return None;
    }
    // Even sizes, so chroma covers every 2x2 block.
    let (width, height) = (width & !1, height & !1);
    let stride = decoder.dimensions()?.0 * 3;
    let mut out = vec![0_u8; width * height * 3 / 2];
    let (luma, chroma) = out.split_at_mut(width * height);
    let pixel = |x: usize, y: usize| {
        let at = y * stride + x * 3;
        (
            f32::from(rgb[at]),
            f32::from(rgb[at + 1]),
            f32::from(rgb[at + 2]),
        )
    };
    let clamp = |value: f32| value.round().clamp(0.0, 255.0) as u8;
    for y in 0..height {
        for x in 0..width {
            let (r, g, b) = pixel(x, y);
            luma[y * width + x] = clamp(0.299 * r + 0.587 * g + 0.114 * b);
        }
    }
    for y in 0..height / 2 {
        for x in 0..width / 2 {
            let (mut r, mut g, mut b) = (0.0, 0.0, 0.0);
            for (dx, dy) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                let (pr, pg, pb) = pixel(2 * x + dx, 2 * y + dy);
                r += pr / 4.0;
                g += pg / 4.0;
                b += pb / 4.0;
            }
            let at = y * width + 2 * x;
            chroma[at] = clamp(128.0 - 0.168_736 * r - 0.331_264 * g + 0.5 * b);
            chroma[at + 1] = clamp(128.0 + 0.5 * r - 0.418_688 * g - 0.081_312 * b);
        }
    }
    Some((width, height, out))
}

#[cfg(test)]
mod tests {
    use super::*;
    use base64::{engine::general_purpose::STANDARD, Engine};
    use serde_json::json;

    fn jpeg(width: u32, height: u32, rgb: [u8; 3]) -> Vec<u8> {
        let pixels: Vec<u8> = (0..width * height).flat_map(|_| rgb).collect();
        let layout =
            openpilot_jpeg::Layout::new(width, height, openpilot_jpeg::Color::Rgb).unwrap();
        let options = openpilot_jpeg::Options::new(openpilot_jpeg::Quality::new(80).unwrap());
        openpilot_jpeg::encode_with(&pixels, layout, options).unwrap()
    }

    #[test]
    fn preview_decodes_to_nv12_with_comma_times_moved() {
        let feed = Feed::default();
        let data = STANDARD.encode(jpeg(384, 240, [200, 40, 40]));
        let cameras = json!({"road": {"width": 384, "height": 240, "frame": 7, "time": 99.9,
            "source_width": 1928, "source_height": 1208, "capture_time": 99.85, "jpeg": data}});
        feed.publish(&cameras, 100.0, 5.0);
        let preview = feed.current(false).expect("road preview");
        assert!(feed.current(true).is_none());
        assert_eq!(
            (preview.width, preview.height, preview.frame_id),
            (384, 240, 7)
        );
        assert!((preview.captured - 104.85).abs() < 1e-9);
        assert_eq!(preview.source_width, 1928);
        assert_eq!(preview.nv12.len(), 384 * 240 * 3 / 2);
        // Red: Y ~ 89, Cb below and Cr above neutral.
        let y = preview.nv12[384 * 120 + 192];
        let (cb, cr) = (
            preview.nv12[384 * 240 + 384 * 60 + 192],
            preview.nv12[384 * 240 + 384 * 60 + 193],
        );
        assert!((80..100).contains(&y), "{y}");
        assert!(cb < 120 && cr > 180, "{cb} {cr}");
    }

    #[test]
    fn stale_or_oversized_previews_are_skipped() {
        let feed = Feed::default();
        let data = STANDARD.encode(jpeg(384, 240, [0, 0, 0]));
        feed.publish(
            &json!({"wide": {"time": 99.0, "frame": 1, "jpeg": data}}),
            100.0,
            0.0,
        );
        assert!(feed.current(true).is_none());
        let big = "A".repeat(40 * 1024);
        feed.publish(
            &json!({"wide": {"time": 99.9, "frame": 1, "jpeg": big}}),
            100.0,
            0.0,
        );
        assert!(feed.current(true).is_none());
    }
}
