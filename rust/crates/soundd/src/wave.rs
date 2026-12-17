use crate::Error;
use num_traits::ToPrimitive;
use std::path::Path;
fn u16_at(bytes: &[u8], at: usize) -> Result<u16, Error> {
    Ok(u16::from_le_bytes(
        bytes
            .get(at..at + 2)
            .ok_or(Error::Contract("truncated WAV"))?
            .try_into()
            .map_err(|_| Error::Contract("WAV integer"))?,
    ))
}
fn u32_at(bytes: &[u8], at: usize) -> Result<u32, Error> {
    Ok(u32::from_le_bytes(
        bytes
            .get(at..at + 4)
            .ok_or(Error::Contract("truncated WAV"))?
            .try_into()
            .map_err(|_| Error::Contract("WAV integer"))?,
    ))
}
pub fn load(path: &Path, volume: f64) -> Result<Vec<f32>, Error> {
    let bytes = std::fs::read(path)?;
    let (channels, rate, data) = pcm16(&bytes)?;
    decode(data, channels, rate, volume)
}

pub fn mono_48k(bytes: &[u8]) -> Result<Vec<f32>, Error> {
    let (channels, rate, data) = pcm16(bytes)?;
    if channels != 1 || rate != 48_000 || data.is_empty() {
        return Err(Error::Contract(
            "Jetlink delay sound requires nonempty mono 48 kHz PCM16",
        ));
    }
    decode(data, channels, rate, 1.)
}

fn pcm16(bytes: &[u8]) -> Result<(u16, u32, &[u8]), Error> {
    if bytes.get(..4) != Some(b"RIFF") || bytes.get(8..12) != Some(b"WAVE") {
        return Err(Error::Contract("not a RIFF WAVE asset"));
    }
    let mut offset = 12_usize;
    let mut format = None;
    let mut data = None;
    while offset.checked_add(8).is_some_and(|end| end <= bytes.len()) {
        let size =
            usize::try_from(u32_at(bytes, offset + 4)?).map_err(|_| Error::Contract("WAV size"))?;
        let start = offset + 8;
        let end = start
            .checked_add(size)
            .ok_or(Error::Contract("WAV size overflow"))?;
        let chunk = bytes
            .get(start..end)
            .ok_or(Error::Contract("truncated WAV chunk"))?;
        match &bytes[offset..offset + 4] {
            b"fmt " => {
                format = Some((
                    u16_at(chunk, 0)?,
                    u16_at(chunk, 2)?,
                    u32_at(chunk, 4)?,
                    u16_at(chunk, 14)?,
                ));
            }
            b"data" => {
                data = Some(chunk);
                break;
            }
            _ => (),
        }
        offset = end
            .checked_add(size % 2)
            .ok_or(Error::Contract("WAV offset overflow"))?;
    }
    let (encoding, channels, rate, bits) = format.ok_or(Error::Contract("missing WAV fmt"))?;
    if encoding != 1 || !matches!(channels, 1 | 2) || bits != 16 || rate == 0 {
        return Err(Error::Contract("sound requires mono/stereo PCM16 WAV"));
    }
    Ok((
        channels,
        rate,
        data.ok_or(Error::Contract("missing WAV data"))?,
    ))
}

fn decode(data: &[u8], channels: u16, rate: u32, volume: f64) -> Result<Vec<f32>, Error> {
    let width = usize::from(channels) * 2;
    if data.len() % width != 0 {
        return Err(Error::Contract("partial WAV frame"));
    }
    let samples = data.chunks_exact(width).map(|frame| {
        let left = f64::from(i16::from_le_bytes([frame[0], frame[1]]));
        if channels == 2 {
            left / 2. + f64::from(i16::from_le_bytes([frame[2], frame[3]])) / 2.
        } else {
            left
        }
    });
    if rate == 48000 {
        let mut output = Vec::with_capacity(samples.len());
        for sample in samples {
            let scaled = (sample * volume)
                .to_f32()
                .ok_or(Error::Contract("sample conversion"))?;
            output.push(scaled / 32768.);
        }
        return Ok(output);
    }
    let samples: Vec<_> = samples.collect();
    let factor = 48000. / f64::from(rate);
    let count = (samples
        .len()
        .to_f64()
        .ok_or(Error::Contract("sample count"))?
        * factor)
        .to_usize()
        .ok_or(Error::Contract("resampled count"))?;
    let mut output = Vec::with_capacity(count);
    let gain = volume.to_f32().ok_or(Error::Contract("gain conversion"))?;
    for index in 0..count {
        let original = index.to_f64().ok_or(Error::Contract("sample index"))? / factor;
        let lower = original.to_usize().ok_or(Error::Contract("sample index"))?;
        let upper = (lower + 1).min(samples.len() - 1);
        let sample = if lower == upper {
            // The last frame has no right neighbour. Hold it through its interval.
            samples[lower]
        } else {
            samples[lower] * (upper.to_f64().ok_or(Error::Contract("sample index"))? - original)
                + samples[upper]
                    * (original - lower.to_f64().ok_or(Error::Contract("sample index"))?)
        };
        output.push(
            sample
                .to_f32()
                .ok_or(Error::Contract("sample conversion"))?
                * gain
                / 32768.,
        );
    }
    Ok(output)
}

#[cfg(test)]
mod tests {
    use super::decode;

    #[test]
    fn resampling_preserves_the_last_frame_including_single_frame_clips() {
        let data = [0, 0, 0, 64];
        let mono = decode(&data, 1, 24_000, 1.).unwrap();
        assert_eq!(mono, [0., 0.25, 0.5, 0.5]);
        let single = decode(&data[2..], 1, 16_000, 0.5).unwrap();
        assert_eq!(single, [0.25; 3]);
        assert!(decode(&[], 1, 24_000, 1.).unwrap().is_empty());
    }

    #[test]
    fn native_rate_scales_mono_and_mixes_stereo_before_rounding() {
        let data = [0, 128, 255, 127, 0, 0, 1, 0];
        let mono = decode(&data, 1, 48_000, 0.5).unwrap();
        assert_eq!(mono, [-0.5, 32767. / 65536., 0., 1. / 65536.]);
        let stereo = decode(&data, 2, 48_000, 0.5).unwrap();
        assert_eq!(stereo, [-0.25 / 32768., 0.25 / 32768.]);
        assert!(decode(&data[..3], 2, 48_000, 1.).is_err());
    }
}
