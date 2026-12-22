//! SBC encoder for one voice (A2DP 1.3, appendix B): 48 kHz, 16 blocks, 8 subbands, loudness allocation.
//!
//! Mono, or joint stereo with the same sound left and right for a car that takes no mono: the sum then carries the voice
//! and the difference is empty, so the bits still go to one channel.
use std::f32::consts::PI;

const BLOCKS: usize = 16;
const BANDS: usize = 8;
/// Samples in a frame.
pub const SAMPLES: usize = BLOCKS * BANDS;
/// "Loudness" offsets of the subbands at 48 kHz.
const OFFSETS: [i32; BANDS] = [-4, 0, 0, 0, 0, 0, 1, 2];

/// The prototype filter for 8 subbands. It is mirrored around entry 40 with the signs of the 16-entry blocks.
const FILTER: [f32; 80] = [
    0.0,
    1.565_754e-4,
    3.432_564_3e-4,
    5.546_202e-4,
    8.239_195e-4,
    1.139_925_1e-3,
    1.476_401_7e-3,
    1.783_717_3e-3,
    2.011_825_4e-3,
    2.103_719_9e-3,
    1.994_545_5e-3,
    1.616_562_8e-3,
    9.021_545e-4,
    -1.788_053_6e-4,
    -1.649_731e-3,
    -3.497_174_5e-3,
    5.659_494_7e-3,
    8.029_412e-3,
    1.045_844_4e-2,
    1.274_723_4e-2,
    1.465_252_6e-2,
    1.590_456e-2,
    1.622_084_7e-2,
    1.531_841e-2,
    1.293_718e-2,
    8.857_575e-3,
    2.924_084_4e-3,
    -4.915_78e-3,
    -1.464_040_8e-2,
    -2.610_987_5e-2,
    -3.907_513_8e-2,
    -5.318_730_3e-2,
    6.799_894_3e-2,
    8.298_476e-2,
    9.757_539e-2,
    1.111_966_9e-1,
    1.232_645_5e-1,
    1.332_644_2e-1,
    1.407_535_1e-1,
    1.453_898_5e-1,
    1.469_550_7e-1,
    1.453_898_5e-1,
    1.407_535_1e-1,
    1.332_644_2e-1,
    1.232_645_5e-1,
    1.111_966_9e-1,
    9.757_539e-2,
    8.298_476e-2,
    -6.799_894_3e-2,
    -5.318_730_3e-2,
    -3.907_513_8e-2,
    -2.610_987_5e-2,
    -1.464_040_8e-2,
    -4.915_78e-3,
    2.924_084_4e-3,
    8.857_575e-3,
    1.293_718e-2,
    1.531_841e-2,
    1.622_084_7e-2,
    1.590_456e-2,
    1.465_252_6e-2,
    1.274_723_4e-2,
    1.045_844_4e-2,
    8.029_412e-3,
    -5.659_494_7e-3,
    -3.497_174_5e-3,
    -1.649_731e-3,
    -1.788_053_6e-4,
    9.021_545e-4,
    1.616_562_8e-3,
    1.994_545_5e-3,
    2.103_719_9e-3,
    2.011_825_4e-3,
    1.783_717_3e-3,
    1.476_401_7e-3,
    1.139_925_1e-3,
    8.239_195e-4,
    5.546_202e-4,
    3.432_564_3e-4,
    1.565_754e-4,
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Mono,
    /// Both sides play the voice.
    Joint,
}

impl Mode {
    fn channels(self) -> usize {
        match self {
            Self::Mono => 1,
            Self::Joint => 2,
        }
    }
}

pub struct Encoder {
    mode: Mode,
    bitpool: u8,
    /// The last 80 samples, newest first.
    history: [f32; 80],
    cosines: [[f32; 16]; BANDS],
}

impl Encoder {
    /// `bitpool`: bits for one sample of every subband together, at most 16 for each.
    pub fn new(mode: Mode, bitpool: u8) -> Self {
        let cosine =
            |band: usize, k: usize| ((band as f32 + 0.5) * (k as f32 - 4.) * PI / 8.).cos();
        Self {
            mode,
            bitpool: bitpool.min(128),
            history: [0.; 80],
            cosines: std::array::from_fn(|band| std::array::from_fn(|k| cosine(band, k))),
        }
    }

    /// Bytes of a frame: header, joint flags, scale factors and samples.
    pub fn frame_len(&self) -> usize {
        let joint = usize::from(self.mode == Mode::Joint);
        4 + joint + BANDS * self.mode.channels() / 2 + BLOCKS * usize::from(self.bitpool) / 8
    }

    /// One sample of every subband from the next 8 samples.
    fn analyze(&mut self, pcm: &[f32]) -> [f32; BANDS] {
        self.history.copy_within(..72, BANDS);
        for (slot, sample) in self.history[..BANDS].iter_mut().rev().zip(pcm) {
            *slot = sample.clamp(-1., 1.) * 32767.;
        }
        let mut folded = [0.; 16];
        for (i, (x, c)) in self.history.iter().zip(&FILTER).enumerate() {
            folded[i % 16] += x * c;
        }
        self.cosines
            .map(|row| row.iter().zip(&folded).map(|(c, y)| c * y).sum())
    }

    /// Appends the frame of `SAMPLES` samples (-1 to 1).
    pub fn encode(&mut self, pcm: &[f32], out: &mut Vec<u8>) {
        let channels = self.mode.channels();
        let entries = BANDS * channels;
        // A column per subband and channel, in the order the allocation goes through them.
        let mut samples = [[0_f32; 2 * BANDS]; BLOCKS];
        for (row, pcm) in samples.iter_mut().zip(pcm.chunks_exact(BANDS)) {
            for (band, sample) in self.analyze(pcm).into_iter().enumerate() {
                row[band * channels] = sample;
                if channels == 2 && band == BANDS - 1 {
                    row[band * channels + 1] = sample; // the last subband cannot be joint: left and right
                }
            }
        }
        let mut scales = [0_u8; 2 * BANDS];
        for (entry, scale) in scales[..entries].iter_mut().enumerate() {
            let peak = samples
                .iter()
                .fold(0_f32, |peak, row| peak.max(row[entry].abs()));
            while *scale < 15 && range(*scale) < peak {
                *scale += 1;
            }
        }
        let bits = allocate(&scales[..entries], channels, i32::from(self.bitpool));

        let start = out.len();
        out.extend([0x9C, 0xF1, self.bitpool, 0]);
        if self.mode == Mode::Joint {
            out[start + 1] = 0xFD;
            out.push(0xFE); // every subband but the last is sum and difference
        }
        let mut writer = Writer {
            out,
            hold: 0,
            held: 0,
        };
        for channel in 0..channels {
            for band in 0..BANDS {
                writer.put(u32::from(scales[band * channels + channel]), 4);
            }
        }
        let head = writer.out.len();
        for row in &samples {
            for channel in 0..channels {
                for band in 0..BANDS {
                    let entry = band * channels + channel;
                    if bits[entry] > 0 {
                        let levels = (1_u32 << bits[entry]) - 1;
                        let level = (row[entry] / range(scales[entry]) + 1.) * levels as f32 / 2.;
                        writer.put((level as u32).min(levels), bits[entry]);
                    }
                }
            }
        }
        writer.put(0, (8 - writer.held) % 8);
        let mut covered = vec![out[start + 1], out[start + 2]];
        covered.extend_from_slice(&out[start + 4..head]);
        out[start + 3] = crc(&covered);
    }
}

/// The largest sample a scale factor stands for.
fn range(scale: u8) -> f32 {
    (2_u32 << scale) as f32
}

/// CRC-8 of the header, the joint flags and the scale factors.
fn crc(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0x0F, |crc, byte| {
        (0..8).fold(crc ^ byte, |crc: u8, _| {
            (crc << 1) ^ if crc & 0x80 == 0 { 0 } else { 0x1D }
        })
    })
}

/// Bits per sample of every subband. `scales` goes subband by subband, each with its channels: the order in which the
/// bits that are left over are spent.
fn allocate(scales: &[u8], channels: usize, bitpool: i32) -> [u32; 2 * BANDS] {
    let mut needs = [0_i32; 2 * BANDS];
    for (entry, (need, scale)) in needs.iter_mut().zip(scales).enumerate() {
        let loudness = i32::from(*scale) - OFFSETS[entry / channels];
        *need = match *scale {
            0 => -5,
            _ if loudness > 0 => loudness / 2,
            _ => loudness,
        };
    }
    let needs = &needs[..scales.len()];
    let mut slice = needs.iter().copied().max().unwrap_or(0).max(0) + 1;
    let (mut spent, mut next) = (0, 0);
    while {
        slice -= 1;
        spent += next;
        next = needs
            .iter()
            .map(|need| match need - slice {
                1 => 2,
                2..=15 => 1,
                _ => 0,
            })
            .sum();
        spent + next < bitpool
    } {}
    if spent + next == bitpool {
        spent += next;
        slice -= 1;
    }
    let mut bits = [0_u32; 2 * BANDS];
    for (bits, need) in bits.iter_mut().zip(needs) {
        *bits = match need - slice {
            depth @ 2.. => depth.min(16).unsigned_abs(),
            _ => 0,
        };
    }
    for (bits, need) in bits.iter_mut().zip(needs) {
        if spent >= bitpool {
            break;
        }
        if (2..16).contains(bits) {
            *bits += 1;
            spent += 1;
        } else if need - slice == 1 && bitpool > spent + 1 {
            *bits = 2;
            spent += 2;
        }
    }
    for bits in &mut bits[..needs.len()] {
        if spent >= bitpool {
            break;
        }
        if *bits < 16 {
            *bits += 1;
            spent += 1;
        }
    }
    bits
}

/// Most significant bit first.
struct Writer<'a> {
    out: &'a mut Vec<u8>,
    hold: u32,
    held: u32,
}

impl Writer<'_> {
    fn put(&mut self, value: u32, bits: u32) {
        self.hold = (self.hold << bits) | value;
        self.held += bits;
        while self.held >= 8 {
            self.held -= 8;
            self.out.push((self.hold >> self.held) as u8);
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use std::f64::consts::TAU;

    /// The decoder of the same appendix: header, CRC, dequantizing and the synthesis filter. ffmpeg 9.0.2 hears the same
    /// in these frames: at bitpool 29 as many dB as in those of its own encoder (2026-12-22).
    pub struct Decoder {
        shift: [[f64; 160]; 2],
    }

    impl Default for Decoder {
        fn default() -> Self {
            Self {
                shift: [[0.; 160]; 2],
            }
        }
    }

    impl Decoder {
        /// One frame: its samples by channel and its length in bytes.
        pub fn frame(&mut self, bytes: &[u8]) -> (Vec<Vec<f64>>, usize) {
            assert_eq!(bytes[0], 0x9C);
            assert_eq!(
                bytes[1] & 0xF3,
                0xF1,
                "48 kHz, 16 blocks, loudness, 8 subbands"
            );
            let channels = if bytes[1] & 0x0C == 0 { 1 } else { 2 };
            let joint = bytes[1] & 0x0C == 0x0C;
            let mut at = 32;
            let mut read = |bits: u32| {
                (0..bits).fold(0_u32, |value, _| {
                    let bit = bytes[at / 8] >> (7 - at % 8) & 1;
                    at += 1;
                    value << 1 | u32::from(bit)
                })
            };
            let joined = if joint { read(8) } else { 0 };
            let mut scales = [0_u8; 16];
            for channel in 0..channels {
                for band in 0..8 {
                    scales[band * channels + channel] = read(4) as u8;
                }
            }
            let bits = allocate(&scales[..8 * channels], channels, i32::from(bytes[2]));
            let mut pcm = vec![Vec::new(); channels];
            for _ in 0..16 {
                let mut rows = [[0_f64; 8]; 2];
                for (channel, row) in rows.iter_mut().enumerate().take(channels) {
                    for (band, sample) in row.iter_mut().enumerate() {
                        let entry = band * channels + channel;
                        if bits[entry] > 0 {
                            let levels = f64::from((1_u32 << bits[entry]) - 1);
                            let level = f64::from(read(bits[entry]));
                            let scale = f64::from(2_u32 << scales[entry]);
                            *sample = scale * ((level * 2. + 1.) / levels - 1.);
                        }
                    }
                }
                let [left, right] = &mut rows;
                for (band, (left, right)) in left.iter_mut().zip(right).enumerate() {
                    if joined >> (7 - band) & 1 == 1 {
                        (*left, *right) = (*left + *right, *left - *right);
                    }
                }
                for channel in 0..channels {
                    let samples = self.synthesize(channel, &rows[channel]);
                    pcm[channel].extend(samples);
                }
            }
            let head = if joint { 5 } else { 4 } + 4 * channels;
            assert_eq!(bytes[3], crc(&[&bytes[1..3], &bytes[4..head]].concat()));
            (pcm, at.div_ceil(8))
        }

        fn synthesize(&mut self, channel: usize, row: &[f64; 8]) -> [f64; 8] {
            let shift = &mut self.shift[channel];
            shift.copy_within(..144, 16);
            for (k, slot) in shift[..16].iter_mut().enumerate() {
                let angle = |i: usize| (i as f64 + 0.5) * (k as f64 + 4.) * TAU / 16.;
                *slot = row
                    .iter()
                    .enumerate()
                    .map(|(i, s)| angle(i).cos() * s)
                    .sum();
            }
            let mut out = [0.; 8];
            for i in 0..5 {
                for (j, out) in out.iter_mut().enumerate() {
                    let window = |k: usize| f64::from(FILTER[k]) * -8.;
                    *out += shift[i * 32 + j] * window(i * 16 + j)
                        + shift[i * 32 + 24 + j] * window(i * 16 + 8 + j);
                }
            }
            out.map(|x| x / 32767.)
        }
    }

    /// The two filters together: 73 samples late.
    pub const DELAY: usize = 73;

    pub fn snr(sent: &[f32], heard: &[f64]) -> f64 {
        let pairs = sent.iter().zip(&heard[DELAY..]).skip(200);
        let (mut signal, mut noise) = (0., 0.);
        for (sent, heard) in pairs {
            let sent = f64::from(*sent);
            signal += sent * sent;
            noise += (sent - heard).powi(2);
        }
        10. * (signal / noise).log10()
    }

    fn encode(mode: Mode, bitpool: u8, pcm: &[f32]) -> Vec<u8> {
        let mut encoder = Encoder::new(mode, bitpool);
        let mut out = Vec::new();
        for pcm in pcm.chunks_exact(SAMPLES) {
            let before = out.len();
            encoder.encode(pcm, &mut out);
            assert_eq!(out.len() - before, encoder.frame_len());
        }
        out
    }

    fn decode(mut bytes: &[u8]) -> Vec<Vec<f64>> {
        let mut decoder = Decoder::default();
        let mut pcm = Vec::new();
        while !bytes.is_empty() {
            let (frame, length) = decoder.frame(bytes);
            pcm.resize(frame.len(), Vec::new());
            for (all, new) in pcm.iter_mut().zip(frame) {
                all.extend(new);
            }
            bytes = &bytes[length..];
        }
        pcm
    }

    fn tones() -> Vec<f32> {
        let tone = |i: usize, hz: f64, level: f64| (i as f64 * hz * TAU / 48e3).sin() * level;
        (0..SAMPLES * 150)
            .map(|i| tone(i, 83., 0.4) + tone(i, 997., 0.25) + tone(i, 5203., 0.1))
            .map(|x| x as f32)
            .collect()
    }

    fn engine() -> Vec<f32> {
        let mut demo = openpilot_engine_sound::Demo::new(3);
        let mut pcm = vec![0.; SAMPLES * 1500];
        demo.render(&mut pcm, false);
        pcm
    }

    #[test]
    fn frame_lengths_are_those_of_the_specification() {
        for (mode, bitpool, length) in [
            (Mode::Mono, 29, 66),
            (Mode::Mono, 18, 44),
            (Mode::Joint, 29, 71),
            (Mode::Joint, 51, 115),
        ] {
            assert_eq!(Encoder::new(mode, bitpool).frame_len(), length);
            assert_eq!(encode(mode, bitpool, &[0.; SAMPLES]).len(), length);
        }
    }

    #[test]
    fn a_decoded_frame_is_the_sound() {
        // Every bit in use: SBC's own filters leave about 65 dB (ffmpeg's encoder reaches no more), a wrong entry in
        // the table would leave less.
        let clean = decode(&encode(Mode::Mono, 128, &tones()));
        assert!(
            snr(&tones(), &clean[0]) > 60.,
            "{}",
            snr(&tones(), &clean[0])
        );
        for (name, pcm, least) in [("tones", tones(), 50.), ("V8", engine(), 28.)] {
            let mono = decode(&encode(Mode::Mono, 29, &pcm));
            let joint = decode(&encode(Mode::Joint, 29, &pcm));
            assert_eq!((mono.len(), joint.len()), (1, 2));
            for heard in mono.iter().chain(&joint) {
                let snr = snr(&pcm, heard);
                println!("{name}: {snr:.1} dB");
                assert!(snr > least, "{name}: {snr}");
            }
        }
    }

    #[test]
    fn silence_and_overload_make_valid_frames() {
        for level in [0., 1., -1., 40.] {
            let pcm: Vec<f32> = (0..SAMPLES * 4)
                .map(|i| if i % 3 == 0 { level } else { -level })
                .collect();
            for bitpool in [2, 29, 128] {
                for channel in decode(&encode(Mode::Joint, bitpool, &pcm)) {
                    assert!(channel.iter().all(|x| x.abs() < 1.6));
                }
            }
        }
    }

    #[test]
    fn the_whole_bitpool_is_spent() {
        for bitpool in 2..=128 {
            for scales in [
                [0; 8],
                [15; 8],
                [15, 12, 9, 7, 4, 2, 1, 0],
                [3, 0, 0, 0, 0, 0, 0, 9],
            ] {
                let bits = allocate(&scales, 1, bitpool);
                assert_eq!(bits.iter().sum::<u32>() as i32, bitpool, "{scales:?}");
                assert!(bits.iter().all(|bits| *bits <= 16));
            }
        }
    }
}
