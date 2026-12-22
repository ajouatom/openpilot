use super::{Client, Frame};
use crate::Error;
use std::{
    fs::File,
    io::{self, Write},
    os::unix::fs::FileExt,
    time::Duration,
};

const MAP_PIXELS: usize = 256 * 256;
/// The first run initializes queues and kernels.
const FIRST_INFERENCE_TIMEOUT: Duration = Duration::from_secs(20);
/// Three 20 Hz frames (carrot fec410988 INFERENCE_TIMEOUT).
pub(super) const INFERENCE_TIMEOUT: Duration = Duration::from_millis(150);

// Only the parent writes inputs. Keep both sides of the map up to date even
// when the artifact orders navigation before other control inputs.
fn write_input(
    file: &File,
    prefix: &[u8],
    cached_map: Option<usize>,
    frame: &Frame<'_>,
) -> io::Result<()> {
    if let Some(start) = cached_map {
        let end = start + MAP_PIXELS * 4;
        file.write_all_at(&prefix[..start], 0)?;
        file.write_all_at(&prefix[end..], end as u64)?;
    } else {
        file.write_all_at(prefix, 0)?;
    }
    file.write_all_at(frame.main, prefix.len() as u64)?;
    file.write_all_at(frame.extra, (prefix.len() + frame.main.len()) as u64)
}

fn decode_output(bytes: &[u8], values: &mut [f32]) -> Result<(), Error> {
    if bytes.len() != values.len() * 4 {
        return Err(Error::Contract("worker output length mismatch"));
    }
    let mut finite = true;
    for (value, chunk) in values.iter_mut().zip(bytes.chunks_exact(4)) {
        *value = f32::from_le_bytes(chunk.try_into().unwrap());
        finite &= value.is_finite();
    }
    if !finite {
        return Err(Error::Contract("non-finite model output"));
    }
    Ok(())
}

impl Client {
    /// Update the N16 inputs before submitting the camera frame. An unchanged
    /// map stays in the shared input buffer until mapsd replaces or clears it.
    pub fn set_navigation(
        &mut self,
        navigation: &[f32; 47],
        map: Option<&[u8]>,
    ) -> Result<(), Error> {
        let address = |name| {
            self.info
                .layout
                .get(name)
                .map(|v| v.offset)
                .ok_or(Error::Contract("worker navigation input missing"))
        };
        let start = address("navigation")?;
        for (dst, value) in self.input_prefix[start..start + 47 * 4]
            .chunks_exact_mut(4)
            .zip(navigation)
        {
            dst.copy_from_slice(&value.to_le_bytes());
        }
        if let Some(map) = map {
            if map.len() != MAP_PIXELS {
                return Err(Error::Contract("worker navigation map size"));
            }
            let start = address("nav_map")?;
            self.map_dirty = true;
            for (dst, pixel) in self.input_prefix[start..start + map.len() * 4]
                .chunks_exact_mut(4)
                .zip(map)
            {
                dst.copy_from_slice(&f32::from(*pixel).to_le_bytes());
            }
        }
        Ok(())
    }

    pub(super) fn run_inner(
        &mut self,
        frame: Frame<'_>,
        prepare_only: bool,
    ) -> Result<bool, Error> {
        if frame.inputs.len() < 12
            || frame.main.len() != self.info.frame_size
            || frame.extra.len() != self.info.frame_size
        {
            return Err(Error::Contract("model worker input layout mismatch"));
        }
        for (target, value) in self.input_prefix[..72]
            .chunks_exact_mut(4)
            .zip(frame.transforms.into_iter().flatten())
        {
            target.copy_from_slice(&value.to_le_bytes());
        }
        for (name, values) in [
            ("desire", &frame.inputs[..8]),
            ("traffic_convention", &frame.inputs[8..10]),
            ("action_t", &frame.inputs[10..12]),
        ] {
            let view = &self.info.layout[name];
            for (target, value) in self.input_prefix[view.offset..view.offset + values.len() * 4]
                .chunks_exact_mut(4)
                .zip(values)
            {
                target.copy_from_slice(&value.to_le_bytes());
            }
        }
        let cached = self
            .info
            .layout
            .get("nav_map")
            .filter(|_| !self.map_dirty)
            .map(|view| view.offset);
        write_input(self.shared.as_file(), &self.input_prefix, cached, &frame)?;
        self.map_dirty = false;
        self.child
            .as_mut()
            .and_then(|child| child.stdin.as_mut())
            .ok_or(Error::Contract("missing worker input"))?
            // carrot's worker knows only 'r': its fused graph advances history
            // and returns a full policy on catch-up frames too.
            .write_all(if prepare_only && !self.python {
                b"p"
            } else {
                b"r"
            })?;
        let response = self.responses.receive(
            if self.first {
                FIRST_INFERENCE_TIMEOUT
            } else {
                INFERENCE_TIMEOUT
            },
            &self.cancelled,
        )?;
        // '0': no new output this cycle (Rust worker: prepare only; carrot's
        // worker: it restored recurrent history and holds the last output).
        if response == b"0\n" && (prepare_only || (self.python && !self.first)) {
            return Ok(false);
        }
        if response != b"1\n" {
            return Err(Error::Contract("invalid model worker response"));
        }
        self.first = false;
        self.shared.as_file().read_exact_at(
            &mut self.output,
            u64::try_from(self.info.input_bytes)
                .map_err(|_| Error::Contract("worker input offset overflow"))?,
        )?;
        decode_output(&self.output, &mut self.values)?;
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn both_worker_layouts_end_with_two_complete_camera_planes() -> Result<(), Error> {
        use crate::worker::{Info, Input, Metadata};

        let input = |name: &str, shape| Input {
            name: name.into(),
            shape,
        };
        for camera in [[1344, 760], [1928, 1208]] {
            for local in [false, true] {
                let mut inputs = vec![
                    input("desire", vec![8]),
                    input("traffic_convention", vec![1, 2]),
                    input("action_t", vec![1, 2]),
                ];
                if local {
                    inputs.push(input("nav_map", vec![1, 1, 256, 256]));
                    inputs.push(input("navigation", vec![1, 47]));
                }
                let metadata = Metadata {
                    model_sha256: String::new(),
                    checkpoint: "test".into(),
                    inputs,
                    output_count: 1,
                    output_slices: [("outputs".into(), [Some(0), Some(1), None])].into(),
                };
                let info = if local {
                    Info::local(metadata, camera)?
                } else {
                    Info::new(metadata, camera)?
                };
                let prefix = info.layout["img"].offset;
                assert_eq!(info.layout["big_img"].offset, prefix + info.frame_size);
                assert_eq!(info.input_bytes, prefix + 2 * info.frame_size);
            }
        }
        Ok(())
    }

    #[test]
    fn direct_writes_keep_camera_order_and_leave_the_worker_output_in_place() -> io::Result<()> {
        let file = tempfile::tempfile()?;
        let mut bytes = [0; 12];
        file.write_all_at(&[0xff; 12], 0)?;
        let mut frame = Frame {
            main: &[3, 4, 5],
            extra: &[6, 7, 8],
            transforms: [[0.; 9]; 2],
            inputs: &[0.; 12],
        };
        write_input(&file, &[1, 2], None, &frame)?;
        file.read_exact_at(&mut bytes, 0)?;
        assert_eq!(&bytes[..8], &[1, 2, 3, 4, 5, 6, 7, 8]);
        assert_eq!(&bytes[8..], &[0xff; 4]);
        std::mem::swap(&mut frame.main, &mut frame.extra);
        write_input(&file, &[9, 0], None, &frame)?;
        file.read_exact_at(&mut bytes, 0)?;
        assert_eq!(&bytes[..8], &[9, 0, 6, 7, 8, 3, 4, 5]);
        assert_eq!(&bytes[8..], &[0xff; 4]);
        Ok(())
    }

    #[test]
    fn cached_map_preserves_pixels_but_refreshes_adjacent_controls_and_cameras() -> io::Result<()> {
        let file = tempfile::tempfile()?;
        let mut prefix = vec![7; MAP_PIXELS * 4 + 2];
        let frame = Frame {
            main: &[4],
            extra: &[5],
            transforms: [[0.; 9]; 2],
            inputs: &[0.; 12],
        };
        write_input(&file, &prefix, None, &frame)?;
        prefix.fill(0);
        write_input(&file, &prefix, Some(1), &frame)?;
        let mut bytes = vec![0; prefix.len() + 2];
        file.read_exact_at(&mut bytes, 0)?;
        assert_eq!(bytes[0], 0);
        assert!(bytes[1..prefix.len() - 1].iter().all(|&b| b == 7));
        assert_eq!(&bytes[prefix.len() - 1..], &[0, 4, 5]);
        write_input(&file, &prefix, None, &frame)?;
        file.read_exact_at(&mut bytes, 0)?;
        assert!(bytes[..prefix.len()].iter().all(|&b| b == 0));
        Ok(())
    }

    #[test]
    fn decoded_output_rejects_partial_and_nonfinite_values() {
        let mut values = [0.; 4];
        let mut bytes = [0; 16];
        assert!(decode_output(&bytes[..15], &mut values).is_err());
        for value in [f32::MAX, -0., f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            bytes[12..].copy_from_slice(&value.to_le_bytes());
            assert_eq!(
                decode_output(&bytes, &mut values).is_ok(),
                value.is_finite()
            );
            assert_eq!(values[3].to_bits(), value.to_bits());
        }
    }
}
