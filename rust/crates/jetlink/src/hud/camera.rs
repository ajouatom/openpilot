//! `tools/jetlink/hud_camera.py` (comma half): small display previews only;
//! model camera buffers and transforms are untouched. Started only while a
//! panel can show them, stopped (and freed) otherwise.
use super::{scheduling::DisplayScheduler, Shared};
use base64::Engine;
use openpilot_msgq::{VisionClient, VisionMetadata, VisionStream};
use serde_json::{json, Map, Value};
use std::{
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

pub const WIDTH: usize = 384;
pub const HEIGHT: usize = 240;
const MAX_JPEG: usize = 20 * 1024;
/// Previews older than this are not offered (`CameraPublisher.latest`).
const MAX_AGE: f64 = 0.3;

/// Downscale an NV12 frame to the preview's NV12, keeping the whole field of
/// view, with carrot's nearest-neighbour index arithmetic.
pub fn preview_nv12(data: &[u8], meta: &VisionMetadata) -> Option<Vec<u8>> {
    let (width, height, stride, uv_offset) = (meta.width, meta.height, meta.stride, meta.uv_offset);
    if width < 2 || height < 2 || stride < width {
        return None;
    }
    let uv_rows = height / 2;
    if data.len() < uv_offset + uv_rows * stride || uv_offset < (height - 1) * stride + width {
        return None;
    }
    let mut out = vec![0u8; WIDTH * HEIGHT * 3 / 2];
    for row in 0..HEIGHT {
        let source = row * height / HEIGHT * stride;
        for column in 0..WIDTH {
            out[row * WIDTH + column] = data[source + column * width / WIDTH];
        }
    }
    let uv = &data[uv_offset..];
    for row in 0..HEIGHT / 2 {
        let source = row * uv_rows / (HEIGHT / 2) * stride;
        for column in 0..WIDTH / 2 {
            let x = column * (width / 2) / (WIDTH / 2) * 2;
            let target = WIDTH * HEIGHT + row * WIDTH + column * 2;
            out[target] = uv[source + x];
            out[target + 1] = uv[source + x + 1];
        }
    }
    Some(out)
}

/// The preview NV12 as JFIF YCbCr, converted to RGB for the encoder, which
/// converts it back: the same image carrot's PIL `YCbCr` JPEG carries.
fn rgb(nv12: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(WIDTH * HEIGHT * 3);
    for row in 0..HEIGHT {
        for column in 0..WIDTH {
            let y = f32::from(nv12[row * WIDTH + column]);
            let uv = WIDTH * HEIGHT + (row / 2) * WIDTH + (column / 2) * 2;
            let cb = f32::from(nv12[uv]) - 128.;
            let cr = f32::from(nv12[uv + 1]) - 128.;
            let clamp = |v: f32| v.round().clamp(0., 255.) as u8;
            out.push(clamp(y + 1.402 * cr));
            out.push(clamp(y - 0.344_136 * cb - 0.714_136 * cr));
            out.push(clamp(y + 1.772 * cb));
        }
    }
    out
}

pub fn jpeg_preview(nv12: &[u8]) -> Option<Vec<u8>> {
    let pixels = rgb(nv12);
    let layout =
        openpilot_jpeg::Layout::new(WIDTH as u32, HEIGHT as u32, openpilot_jpeg::Color::Rgb)
            .ok()?;
    for quality in [50, 35, 20] {
        let options = openpilot_jpeg::Options::new(openpilot_jpeg::Quality::new(quality).ok()?);
        let data = openpilot_jpeg::encode_with(&pixels, layout, options).ok()?;
        if data.len() <= MAX_JPEG {
            return Some(data);
        }
    }
    None // The preview would exceed its USB budget.
}

pub(super) struct Camera {
    stop: Arc<AtomicBool>,
    latest: Arc<Mutex<(f64, Value)>>,
    thread: Option<JoinHandle<()>>,
}
impl Camera {
    pub(super) fn spawn(shared: &Arc<Shared>) -> std::io::Result<Self> {
        let stop = Arc::new(AtomicBool::new(false));
        let latest = Arc::new(Mutex::new((f64::NEG_INFINITY, json!({}))));
        let (worker_stop, worker_latest, shared) =
            (Arc::clone(&stop), Arc::clone(&latest), Arc::clone(shared));
        let thread = thread::Builder::new()
            .name("jetlink-camera".into())
            .spawn(move || run(&shared, &worker_stop, &worker_latest))?;
        Ok(Self {
            stop,
            latest,
            thread: Some(thread),
        })
    }
    pub(super) fn latest(&self) -> Value {
        self.latest
            .lock()
            .ok()
            .filter(|value| (0. ..MAX_AGE).contains(&(super::monotonic() - value.0)))
            .map_or_else(|| json!({}), |value| value.1.clone())
    }
}
impl Drop for Camera {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
        if let Some(thread) = self.thread.take() {
            if let Err(error) = thread.join() {
                eprintln!("jetlink camera preview worker panicked: {error:?}");
            }
        }
    }
}

fn preview(client: &mut VisionClient) -> Option<Value> {
    if !client.is_connected() && !client.connect().ok()? {
        return None;
    }
    let frame = client.receive(Duration::ZERO).ok()??;
    let meta = *frame.metadata();
    // SAFETY: the client keeps this frame's buffer mapped for `meta.len` bytes
    // while `frame` borrows it; the bytes are only read. A producer may
    // rewrite them meanwhile, as the original API allows: a torn preview is
    // display-only and replaced by the next one.
    let data = unsafe { std::slice::from_raw_parts(frame.data_address() as *const u8, meta.len) };
    let small = preview_nv12(data, &meta)?;
    let jpeg = jpeg_preview(&small)?;
    Some(json!({
        "width": WIDTH, "height": HEIGHT, "frame": meta.frame_id,
        "time": super::monotonic(),
        "source_width": meta.width, "source_height": meta.height,
        "capture_time": meta.timestamp_eof as f64 / 1e9,
        "jpeg": base64::engine::general_purpose::STANDARD.encode(jpeg),
    }))
}

fn run(shared: &Shared, stop: &AtomicBool, latest: &Mutex<(f64, Value)>) {
    let mut scheduler = DisplayScheduler::new();
    let mut clients: Vec<(&str, Option<VisionClient>, VisionStream)> = vec![
        ("road", None, VisionStream::Road),
        ("wide", None, VisionStream::WideRoad),
    ];
    while !stop.load(Ordering::Acquire) && !shared.stopped() {
        let started = Instant::now();
        scheduler.update();
        let mut result = Map::new();
        for (name, client, stream) in &mut clients {
            if client.is_none() {
                *client = VisionClient::new("camerad", *stream, true).ok();
            }
            // Missing previews never affect inference or vehicle state.
            if let Some(value) = client.as_mut().and_then(preview) {
                result.insert((*name).into(), value);
            }
        }
        if let Ok(mut value) = latest.lock() {
            *value = (super::monotonic(), Value::Object(result));
        }
        let elapsed = started.elapsed();
        if elapsed < Duration::from_millis(100) {
            thread::sleep(Duration::from_millis(100) - elapsed);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn downscale_uses_whole_frame_and_interleaved_chroma() {
        let (width, height, stride) = (768usize, 480usize, 800usize);
        let uv_offset = stride * height;
        let mut data = vec![0u8; uv_offset + stride * height / 2];
        for row in 0..height {
            data[row * stride..row * stride + width].fill((row % 251) as u8);
        }
        for row in 0..height / 2 {
            for x in (0..width).step_by(2) {
                data[uv_offset + row * stride + x] = 10;
                data[uv_offset + row * stride + x + 1] = 20;
            }
        }
        let meta = VisionMetadata {
            width,
            height,
            stride,
            uv_offset,
            len: data.len(),
            frame_id: 1,
            timestamp_sof: 0,
            timestamp_eof: 0,
            valid: true,
            received: true,
            index: 0,
            fd: -1,
        };
        let small = preview_nv12(&data, &meta).unwrap();
        assert_eq!(small.len(), WIDTH * HEIGHT * 3 / 2);
        assert_eq!(small[WIDTH * 10], 20); // row 10 samples source row 20
        assert_eq!(&small[WIDTH * HEIGHT..WIDTH * HEIGHT + 2], &[10, 20]);
    }
}
