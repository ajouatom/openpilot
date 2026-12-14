//! `tools/jetlink/hud_nav_map.py`: the bounded NAV model preview for the
//! Jetson panel, never an inference input.
use base64::Engine;
use serde_json::{json, Value};
use sha2::{Digest, Sha256};
use std::{fs::File, io::Read, path::PathBuf, time::SystemTime};

pub const PREVIEW: &str = "/dev/shm/carrot_nav_map.png";
const MAX_BYTES: usize = 32 * 1024;
const MAX_AGE: f64 = 2.;

pub fn png_shape(data: &[u8]) -> bool {
    (24..=MAX_BYTES).contains(&data.len())
        && data[..16] == *b"\x89PNG\r\n\x1a\n\x00\x00\x00\rIHDR"
        && data[16..20] == 256u32.to_be_bytes()
        && data[20..24] == 256u32.to_be_bytes()
}

pub struct NavPreviewPublisher {
    path: PathBuf,
    next_read: f64,
    /// (captured monotonic s, sha256 hex, base64 png)
    cached: Option<(f64, String, String)>,
}
impl Default for NavPreviewPublisher {
    fn default() -> Self {
        Self::new(PREVIEW.into())
    }
}
impl NavPreviewPublisher {
    pub fn new(path: PathBuf) -> Self {
        Self {
            path,
            next_read: 0.,
            cached: None,
        }
    }
    fn read(&self, now: f64) -> Option<(f64, String, String)> {
        let mut file = File::open(&self.path).ok()?;
        let modified = file.metadata().ok()?.modified().ok()?;
        let age = SystemTime::now()
            .duration_since(modified)
            .map_or(-1., |age| age.as_secs_f64());
        let mut data = Vec::with_capacity(MAX_BYTES + 1);
        file.by_ref()
            .take(MAX_BYTES as u64 + 1)
            .read_to_end(&mut data)
            .ok()?;
        ((0. ..MAX_AGE).contains(&age) && png_shape(&data)).then(|| {
            (
                now - age,
                format!("{:x}", Sha256::digest(&data)),
                base64::engine::general_purpose::STANDARD.encode(&data),
            )
        })
    }
    pub fn packet(&mut self, enabled: bool, now: f64) -> Option<Value> {
        if !enabled {
            self.cached = None;
            self.next_read = 0.;
            return None;
        }
        if now >= self.next_read {
            self.next_read = now + 0.5;
            self.cached = self.read(now);
        }
        let (captured, digest, encoded) = self.cached.as_ref()?;
        let age = now - captured;
        (0. ..MAX_AGE)
            .contains(&age)
            .then(|| json!({"sha256": digest, "png": encoded, "age": age}))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn png() -> Vec<u8> {
        let mut data = b"\x89PNG\r\n\x1a\n\x00\x00\x00\rIHDR".to_vec();
        data.extend(256u32.to_be_bytes());
        data.extend(256u32.to_be_bytes());
        data.extend([0; 16]);
        data
    }

    #[test]
    fn publishes_a_fresh_256_square_png_only_when_enabled() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("map.png");
        std::fs::write(&path, png()).unwrap();
        let mut publisher = NavPreviewPublisher::new(path.clone());
        assert!(publisher.packet(false, 10.).is_none());
        let value = publisher.packet(true, 10.).unwrap();
        assert_eq!(value["sha256"].as_str().unwrap().len(), 64);
        let mut wrong = png();
        wrong[18] = 0;
        assert!(!png_shape(&wrong));
    }
}
