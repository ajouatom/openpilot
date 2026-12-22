use crate::Error;
use openpilot_modeld::camera::{CameraSource, Captured, FrameMeta};
use openpilot_msgq::{VisionClient, VisionMetadata};
use std::{
    cell::{OnceCell, RefCell},
    rc::Rc,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    time::Duration,
};

/// A received camera frame, read in place from its VisionIPC mapping as
/// carrot's modeld does (`VisionBuf.data`); a CPU copy is made only for a
/// consumer that needs bytes.
pub struct Image {
    pub layout: VisionMetadata,
    address: usize,
    bytes: OnceCell<Vec<u8>>,
    full: OnceCell<Vec<u8>>,
    spare: Rc<RefCell<Spare>>,
}

impl Image {
    /// Pixels in place; mapped until the camera generation ends, which ends
    /// this process.
    pub fn address(&self) -> usize {
        self.address
    }

    pub fn len(&self) -> usize {
        self.layout.len
    }

    /// The luma plane in place. Same terms as `address`.
    pub fn luma(&self) -> crate::parallax::Luma<'_> {
        let VisionMetadata {
            width,
            height,
            stride,
            len,
            ..
        } = self.layout;
        // A layout that does not fit its mapping has no pixels to read.
        let rows = if width <= stride && stride.saturating_mul(height) <= len {
            height
        } else {
            0
        };
        // SAFETY: the mapping holds `len` bytes at `address` until this
        // process ends, and `rows` keeps every read inside it.
        unsafe {
            crate::parallax::Luma::from_mapping(self.address as *const u8, stride, width, rows)
        }
    }

    pub fn is_empty(&self) -> bool {
        self.layout.len == 0
    }

    /// A CPU copy, made on first use.
    pub fn bytes(&self) -> &[u8] {
        self.bytes_up_to(self.len())
    }

    /// Generic eGPU workers use NV12 planes only. Local workers may request
    /// the entire padded allocation. The caller still rejects short frames.
    pub(crate) fn bytes_up_to(&self, requested: usize) -> &[u8] {
        let len = requested.min(self.len());
        let image = self.bytes.get_or_init(|| self.snapshot(len));
        if let Some(bytes) = image.get(..len) {
            return bytes;
        }
        // A later full-frame consumer must never see a truncated cache.
        &self.full.get_or_init(|| self.snapshot(self.len()))[..len]
    }

    fn snapshot(&self, len: usize) -> Vec<u8> {
        let len = len.min(self.len());
        let mut bytes = {
            let mut spare = self.spare.borrow_mut();
            if spare.len != len {
                spare.len = len;
                spare.bytes = None;
            }
            spare.bytes.take().unwrap_or_else(|| vec![0; len])
        };
        // SAFETY: the VisionIPC mapping holds `layout.len` pixel bytes at
        // `address` for the client's lifetime, which outlives this frame.
        // Like the source API, the producer may recycle the buffer.
        unsafe {
            std::ptr::copy_nonoverlapping(self.address as *const u8, bytes.as_mut_ptr(), len);
        }
        bytes
    }
}

#[derive(Default)]
struct Spare {
    len: usize,
    bytes: Option<Vec<u8>>,
}

impl Drop for Image {
    fn drop(&mut self) {
        // A source may already have gone away or changed layouts while this snapshot was retained.
        // Keep at most one spare and never panic while releasing an image.
        if let Ok(mut spare) = self.spare.try_borrow_mut() {
            if let Some(bytes) = self.full.take().or_else(|| self.bytes.take()) {
                if bytes.len() == spare.len && spare.bytes.is_none() {
                    spare.bytes = Some(bytes);
                }
            }
        }
    }
}

pub struct Source {
    pub client: VisionClient,
    pub stop: Arc<AtomicBool>,
    spare: Rc<RefCell<Spare>>,
}

impl Source {
    pub fn new(client: VisionClient, stop: Arc<AtomicBool>) -> Self {
        Self {
            client,
            stop,
            spare: Rc::default(),
        }
    }
}

impl CameraSource for Source {
    type Buffer = Image;
    type Error = Error;

    fn receive(&mut self) -> Result<Option<Captured<Image>>, Error> {
        if self.stop.load(Ordering::Relaxed) {
            return Ok(None);
        }
        if !self.client.is_connected() {
            return Err(Error::Contract("camera generation lost; restart modeld"));
        }
        let Some(frame) = self.client.receive(Duration::from_millis(100))? else {
            if !self.stop.load(Ordering::Relaxed) && !self.client.is_connected() {
                return Err(Error::Contract("camera generation lost; restart modeld"));
            }
            return Ok(None);
        };
        let layout = *frame.metadata();
        let address = frame.data_address();
        Ok(Some(Captured {
            metadata: FrameMeta {
                frame_id: layout.frame_id,
                timestamp_sof: layout.timestamp_sof,
                timestamp_eof: layout.timestamp_eof,
            },
            buffer: Image {
                layout,
                address,
                bytes: OnceCell::new(),
                full: OnceCell::new(),
                spare: Rc::clone(&self.spare),
            },
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn worker_planes_reuse_storage_without_truncating_full_frame_requests() {
        let spare = Rc::default();
        let frame = |data: &'static [u8; 8]| Image {
            layout: VisionMetadata {
                width: 2,
                height: 2,
                stride: 2,
                uv_offset: 4,
                len: data.len(),
                frame_id: 1,
                timestamp_sof: 1,
                timestamp_eof: 2,
                valid: true,
                received: true,
                index: 0,
                fd: -1,
            },
            address: data.as_ptr() as usize,
            bytes: OnceCell::new(),
            full: OnceCell::new(),
            spare: Rc::clone(&spare),
        };
        let first = frame(b"ABCDUV--");
        let planes = first.bytes_up_to(6);
        assert_eq!(planes, b"ABCDUV");
        let address = planes.as_ptr();
        assert_eq!(first.bytes_up_to(6).as_ptr(), address);
        drop(first);
        let next = frame(b"EFGHXY++");
        assert_eq!(next.bytes_up_to(6).as_ptr(), address);
        assert_eq!(next.bytes_up_to(6), b"EFGHXY");
        assert_eq!(next.bytes(), b"EFGHXY++");
        assert_eq!(next.bytes_up_to(9).get(..9), None);
        let full = frame(b"IJKLUV--");
        assert_eq!(full.bytes(), b"IJKLUV--");
        assert_eq!(full.bytes_up_to(6), b"IJKLUV");
        assert!(full.full.get().is_none());
    }
}
