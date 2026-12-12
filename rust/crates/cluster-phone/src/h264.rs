//! The navigation map video's H.264 decoder on a phone: MediaCodec through
//! `native/h264.c`, as the cluster's [`Decoder`].
use openpilot_cluster::media::decoder::{DecodedFrame, Decoder, Factory};
use std::{
    ffi::{c_char, c_int, c_void, CStr},
    sync::Arc,
};

extern "C" {
    fn carrot_h264_new(width: c_int, height: c_int, error: *mut c_char, capacity: usize) -> *mut c_void;
    fn carrot_h264_decode(
        decoder: *mut c_void,
        data: *const u8,
        length: usize,
        sequence: u64,
        timeout_ms: c_int,
        y: *mut u8,
        u: *mut u8,
        v: *mut u8,
        out_sequence: *mut u64,
        error: *mut c_char,
        capacity: usize,
    ) -> c_int;
    fn carrot_h264_free(decoder: *mut c_void);
}

/// Per-access-unit wait for the codec, as the comma's `vidc` default.
const TIMEOUT_MS: c_int = 250;

pub fn factory() -> Factory {
    Arc::new(|| Ok(Box::new(MediaCodec::default()) as Box<dyn Decoder>))
}

#[derive(Default)]
struct MediaCodec {
    native: Option<(*mut c_void, i64, i64)>,
    planes: [Vec<u8>; 3],
}
// SAFETY: the codec handle is used only by the decode worker that owns it.
unsafe impl Send for MediaCodec {}

fn message(error: &[u8]) -> String {
    CStr::from_bytes_until_nul(error)
        .map(|text| text.to_string_lossy().into_owned())
        .unwrap_or_default()
}

impl MediaCodec {
    fn close(&mut self) {
        if let Some((native, _, _)) = self.native.take() {
            // SAFETY: a live handle from carrot_h264_new, dropped once.
            unsafe { carrot_h264_free(native) };
        }
    }
    fn open(&mut self, width: i64, height: i64) -> Result<*mut c_void, String> {
        if let Some((native, w, h)) = self.native {
            if (w, h) == (width, height) {
                return Ok(native);
            }
            self.close();
        }
        let (w, h) = (
            c_int::try_from(width).map_err(|_| "H.264 width out of range")?,
            c_int::try_from(height).map_err(|_| "H.264 height out of range")?,
        );
        let mut error = [0_u8; 256];
        // SAFETY: `error` has the capacity passed.
        let native = unsafe { carrot_h264_new(w, h, error.as_mut_ptr().cast(), error.len()) };
        if native.is_null() {
            return Err(format!("MediaCodec H.264 decoder: {}", message(&error)));
        }
        let (w, h) = (usize::try_from(w).unwrap_or(0), usize::try_from(h).unwrap_or(0));
        self.planes = [vec![0; w * h], vec![128; (w / 2) * (h / 2)], vec![128; (w / 2) * (h / 2)]];
        self.native = Some((native, width, height));
        Ok(native)
    }
}

impl Decoder for MediaCodec {
    fn decode(
        &mut self,
        packet: &[u8],
        sequence: u64,
        width: i64,
        height: i64,
    ) -> Result<Option<DecodedFrame>, String> {
        let native = self.open(width, height)?;
        let mut error = [0_u8; 256];
        let mut out_sequence = 0_u64;
        let [y, u, v] = &mut self.planes;
        // SAFETY: planes were sized for this width/height in `open`.
        let result = unsafe {
            carrot_h264_decode(
                native,
                packet.as_ptr(),
                packet.len(),
                sequence,
                TIMEOUT_MS,
                y.as_mut_ptr(),
                u.as_mut_ptr(),
                v.as_mut_ptr(),
                &raw mut out_sequence,
                error.as_mut_ptr().cast(),
                error.len(),
            )
        };
        match result {
            1 => Ok(Some(DecodedFrame {
                width,
                height,
                planes: Some([Arc::from(&y[..]), Arc::from(&u[..]), Arc::from(&v[..])]),
                strides: Some([width, width / 2, width / 2]),
                hardware: None,
                sequence: Some(out_sequence),
            })),
            0 => Ok(None),
            _ => Err(message(&error)),
        }
    }
    fn reset(&mut self) -> Result<(), String> {
        self.close();
        Ok(())
    }
}

impl Drop for MediaCodec {
    fn drop(&mut self) {
        self.close();
    }
}
