//! What goes over the air: the SBC format agreed with the car, the packets and when they are due.
use crate::sbc::{Encoder, Mode, SAMPLES};
use openpilot_engine_sound::RATE;

/// "High quality" mono of the A2DP specification: 198 kb/s, a third of what a phone sends.
const BITPOOL: u8 = 29;
const MONO: u8 = 0x08;
const JOINT: u8 = 0x01;
const RATE_48: u8 = 0x10;
/// 16 blocks, 8 subbands, loudness.
const FORMAT: u8 = 0x15;
/// The SBC element for bluetoothd: rate and channel modes, blocks and subbands and allocation, bitpool range.
pub const CAPABILITIES: [u8; 4] = [RATE_48 | MONO | JOINT, FORMAT, 2, BITPOOL];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Format {
    pub mode: Mode,
    pub bitpool: u8,
}

/// Our pick from what the car takes. Every sink must take mono at 48 kHz; joint stereo is what phones send.
pub fn choose(car: &[u8]) -> Option<[u8; 4]> {
    let &[modes, format, low, high] = car else {
        return None;
    };
    let mode = [MONO, JOINT].into_iter().find(|mode| modes & mode != 0)?;
    let (low, bitpool) = (low.max(2), BITPOOL.min(high));
    (modes & RATE_48 != 0 && format & FORMAT == FORMAT && low <= bitpool).then_some([
        RATE_48 | mode,
        FORMAT,
        low,
        bitpool,
    ])
}

impl Format {
    /// The agreed element. The car may be the one that chose it, from `CAPABILITIES`.
    pub fn parse(agreed: &[u8]) -> Option<Self> {
        let &[modes, FORMAT, _, bitpool @ 2..=BITPOOL] = agreed else {
            return None;
        };
        let mode = match modes {
            0x18 => Mode::Mono,
            0x11 => Mode::Joint,
            _ => return None,
        };
        Some(Self { mode, bitpool })
    }
}

/// RTP packets of whole SBC frames.
pub struct Packets {
    encoder: Encoder,
    frames: usize,
    sequence: u16,
    /// Of the next sample, in samples.
    timestamp: u32,
    buffer: Vec<u8>,
}

/// RTP header and the SBC payload header.
const HEAD: usize = 13;
/// 18.7 ms: with the 60 ms below a packet never leaves more than 80 ms ahead.
const FRAMES: usize = 7;
const AHEAD: u64 = RATE as u64 * 60 / 1000;

impl Packets {
    /// None when not even one frame fits the link.
    pub fn new(format: Format, mtu: usize) -> Option<Self> {
        let encoder = Encoder::new(format.mode, format.bitpool);
        let frames = (mtu.saturating_sub(HEAD) / encoder.frame_len()).min(FRAMES);
        (frames > 0).then(|| Self {
            encoder,
            frames,
            sequence: 0,
            timestamp: 0,
            buffer: Vec::with_capacity(mtu),
        })
    }

    pub fn frames(&self) -> usize {
        self.frames
    }

    /// Samples in a packet.
    pub fn samples(&self) -> usize {
        self.frames * SAMPLES
    }

    pub fn pack(&mut self, pcm: &[f32]) -> &[u8] {
        self.buffer.clear();
        self.buffer.extend([0x80, 96]); // RTP version 2, dynamic payload type
        self.buffer.extend(self.sequence.to_be_bytes());
        self.buffer.extend(self.timestamp.to_be_bytes());
        self.buffer.extend(1_u32.to_be_bytes()); // the only source
        self.buffer.push(self.frames as u8);
        for pcm in pcm.chunks_exact(SAMPLES) {
            self.encoder.encode(pcm, &mut self.buffer);
        }
        self.sequence = self.sequence.wrapping_add(1);
        self.skip(self.frames);
        &self.buffer
    }

    /// Frames that will never be sent still take their time.
    pub fn skip(&mut self, frames: usize) {
        let samples = (frames * SAMPLES) as u32;
        self.timestamp = self.timestamp.wrapping_add(samples);
    }
}

#[derive(Debug, PartialEq, Eq)]
pub enum Due {
    Wait,
    Send,
    /// Too late for this many frames: leave them out and go on in time.
    Skip(usize),
}

/// Whether the next packet is due, `sent` and `clock` in samples since the stream began.
pub fn due(sent: u64, clock: u64) -> Due {
    if sent < clock {
        Due::Skip((clock - sent).div_ceil(SAMPLES as u64) as usize)
    } else if sent - clock < AHEAD {
        Due::Send
    } else {
        Due::Wait
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sbc::tests::{snr, Decoder};

    #[test]
    fn the_format_follows_what_the_car_takes() {
        assert_eq!(choose(&[0xFF, 0xFF, 2, 53]), Some([0x18, 0x15, 2, 29])); // the usual car
        assert_eq!(choose(&[0x3F, 0xFF, 2, 20]), Some([0x18, 0x15, 2, 20])); // a smaller limit
        assert_eq!(choose(&[0x31, 0x15, 2, 53]), Some([0x11, 0x15, 2, 29])); // no mono
        assert_eq!(choose(&[0x37, 0x15, 10, 53]), Some([0x11, 0x15, 10, 29]));
        for useless in [
            &[0x28, 0xFF, 2, 53][..], // 44.1 kHz only
            &[0x16, 0xFF, 2, 53],     // two separate channels only
            &[0xFF, 0x1A, 2, 53],     // no 8 subbands
            &[0xFF, 0xFF, 30, 53],
            &[0xFF, 0xFF, 2],
            &[],
        ] {
            assert_eq!(choose(useless), None, "{useless:02x?}");
        }
        for (agreed, mode, bitpool) in [
            ([0x18, 0x15, 2, 29], Mode::Mono, 29),
            ([0x11, 0x15, 2, 20], Mode::Joint, 20),
        ] {
            assert_eq!(Format::parse(&agreed), Some(Format { mode, bitpool }));
        }
        for wrong in [
            [0x28, 0x15, 2, 29],
            [0x19, 0x15, 2, 29],
            [0x18, 0x25, 2, 29],
            [0x18, 0x15, 2, 53],
            [0x18, 0x15, 0, 0],
        ] {
            assert_eq!(Format::parse(&wrong), None, "{wrong:02x?}");
        }
    }

    #[test]
    fn packets_fit_the_link_and_count_on() {
        let mono = Format {
            mode: Mode::Mono,
            bitpool: 29,
        };
        for (mtu, frames) in [(672, 7), (895, 7), (475, 7), (474, 6), (79, 1)] {
            let mut packets = Packets::new(mono, mtu).unwrap();
            assert_eq!(packets.frames(), frames);
            let pcm = vec![0.25; packets.samples()];
            for turn in 0..3_u32 {
                let bytes = packets.pack(&pcm).to_vec();
                assert_eq!(bytes.len(), 13 + 66 * frames);
                assert!(bytes.len() <= mtu);
                assert_eq!(bytes[..4], [0x80, 96, 0, turn as u8]);
                let time = turn * packets.samples() as u32;
                assert_eq!(
                    bytes[4..13],
                    [&time.to_be_bytes()[..], &[0, 0, 0, 1, frames as u8]].concat()
                );
            }
            packets.skip(10);
            let bytes = packets.pack(&pcm);
            let time = u32::from_be_bytes(bytes[4..8].try_into().unwrap());
            assert_eq!(time as usize, 3 * frames * SAMPLES + 10 * SAMPLES);
            assert_eq!(bytes[3], 3); // the car sees a gap in time, not a lost packet
        }
        assert!(Packets::new(mono, 78).is_none() && Packets::new(mono, 0).is_none());
    }

    #[test]
    fn a_car_that_reads_the_packets_hears_the_engine() {
        let format = Format::parse(&choose(&[0xFF, 0xFF, 2, 53]).unwrap()).unwrap();
        let mut packets = Packets::new(format, 672).unwrap();
        let mut demo = openpilot_engine_sound::Demo::new(1);
        let (mut sent, mut heard, mut car) = (Vec::new(), Vec::new(), Decoder::default());
        for _ in 0..200 {
            let mut pcm = vec![0.; packets.samples()];
            demo.render(&mut pcm, false);
            let packet = packets.pack(&pcm);
            let mut at = HEAD;
            for _ in 0..packet[12] {
                let (pcm, length) = car.frame(&packet[at..]);
                heard.extend(pcm.into_iter().flatten());
                at += length;
            }
            assert_eq!(at, packet.len());
            sent.extend(pcm);
        }
        assert!(snr(&sent, &heard) > 22., "{}", snr(&sent, &heard));
    }

    #[test]
    fn packets_leave_60_to_80_ms_ahead_and_a_stall_is_skipped() {
        let packet = (FRAMES * SAMPLES) as u64;
        let ms = |samples: u64| samples as f64 / 48.;
        let (mut sent, mut skipped, mut lead) = (0_u64, 0, Vec::new());
        let mut clock = 0;
        while clock < 48_000 * 20 {
            // The loop turns every 5 ms; for a quarter of a second the system does not let it.
            clock += if clock == 48_000 * 10 { 12_000 } else { 240 };
            loop {
                match due(sent, clock) {
                    Due::Wait => break,
                    Due::Send => sent += packet,
                    Due::Skip(frames) => {
                        skipped += frames;
                        sent += (frames * SAMPLES) as u64;
                    }
                }
            }
            lead.push(ms(sent - clock));
        }
        assert!(lead.iter().all(|lead| (55. ..80.).contains(lead)));
        // 250 ms late with at least 55 ms in hand.
        assert!((60..=75).contains(&skipped), "{skipped}");
        assert_eq!(due(1000, 1000), Due::Send);
        assert_eq!(due(1000, 1001), Due::Skip(1));
        assert_eq!(due(0, 129), Due::Skip(2));
        assert_eq!(due(AHEAD, 0), Due::Wait);
    }
}
