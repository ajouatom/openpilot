//! mp4(ISO/IEC 14496-12, 14496-15)의 상자들. 영상 한 줄기만 담는다.

/// 시각을 세는 단위. 1초에 이만큼이다.
pub const TIMESCALE: u32 = 90_000;

const TRACK: u32 = 1;
const KEY_FLAGS: u32 = 0x0200_0000;
const OTHER_FLAGS: u32 = 0x0101_0000;
/// 돌리거나 늘이지 않는다
const MATRIX: [u32; 9] = [0x1_0000, 0, 0, 0, 0x1_0000, 0, 0, 0, 0x4000_0000];

/// 한 장.
#[derive(Clone, Copy, Debug)]
pub struct Sample {
    /// 파일 처음부터의 자리
    pub offset: u64,
    pub size: u32,
    /// 화면에 머문 시간
    pub ticks: u32,
    pub key: bool,
}

/// 영상의 크기와 푸는 법.
pub struct Movie {
    pub size: [u32; 2],
    pub sps: Vec<u8>,
    pub pps: Vec<u8>,
}

type Bytes = Vec<u8>;

fn atom(out: &mut Bytes, kind: &[u8; 4], body: impl FnOnce(&mut Bytes)) {
    let start = out.len();
    out.extend([0; 4]);
    out.extend(kind);
    body(out);
    let size = (out.len() - start) as u32;
    out[start..start + 4].copy_from_slice(&size.to_be_bytes());
}

/// 판과 깃발이 앞에 붙는 상자.
fn full(out: &mut Bytes, kind: &[u8; 4], version: u8, flags: u32, body: impl FnOnce(&mut Bytes)) {
    atom(out, kind, |out| {
        put(out, &[u32::from(version) << 24 | flags]);
        body(out);
    });
}

fn put(out: &mut Bytes, values: &[u32]) {
    out.extend(values.iter().flat_map(|value| value.to_be_bytes()));
}

fn put16(out: &mut Bytes, values: &[u16]) {
    out.extend(values.iter().flat_map(|value| value.to_be_bytes()));
}

fn ftyp(out: &mut Bytes) {
    atom(out, b"ftyp", |out| {
        out.extend(b"isom");
        put(out, &[0x200]);
        out.extend(b"isomiso5iso6avc1mp41");
    });
}

impl Movie {
    /// 파일의 앞. 조각들이 뒤에 이어진다. `free` 는 [`Self::cover`]가 쓸 자리다.
    pub fn head(&self) -> Bytes {
        let mut out = Bytes::new();
        ftyp(&mut out);
        atom(&mut out, b"free", |out| put(out, &[0; 2]));
        self.moov(&mut out, &[], true);
        out
    }

    /// 전체 목차. 조각들 뒤에 붙인다.
    pub fn index(&self, samples: &[Sample]) -> Bytes {
        let mut out = Bytes::new();
        self.moov(&mut out, samples, false);
        out
    }

    /// 앞의 목차와 조각들을 통째로 자료 하나로 덮는 머리말과 그 자리. `end`는 전체 목차가 시작하는 곳이다.
    pub fn cover(&self, end: u64) -> (u64, [u8; 16]) {
        let mut before = Bytes::new();
        ftyp(&mut before);
        let at = before.len() as u64;
        let mut cover = [0; 16];
        // 크기가 1 이면 진짜 크기가 뒤에 8 바이트로 온다.
        cover[..8].copy_from_slice(b"\0\0\0\x01mdat");
        cover[8..].copy_from_slice(&(end - at).to_be_bytes());
        (at, cover)
    }

    fn moov(&self, out: &mut Bytes, samples: &[Sample], in_pieces: bool) {
        let ticks = samples.iter().fold(0_u32, |sum, sample| sum.saturating_add(sample.ticks));
        atom(out, b"moov", |out| {
            full(out, b"mvhd", 0, 0, |out| {
                put(out, &[0, 0, TIMESCALE, ticks, 0x1_0000]);
                put16(out, &[0x100, 0]);
                put(out, &[0, 0]);
                put(out, &MATRIX);
                put(out, &[0; 6]);
                put(out, &[TRACK + 1]);
            });
            atom(out, b"trak", |out| {
                full(out, b"tkhd", 0, 3, |out| {
                    put(out, &[0, 0, TRACK, 0, ticks, 0, 0, 0, 0]);
                    put(out, &MATRIX);
                    put(out, &self.size.map(|v| v << 16));
                });
                atom(out, b"mdia", |out| {
                    full(out, b"mdhd", 0, 0, |out| {
                        put(out, &[0, 0, TIMESCALE, ticks]);
                        // 말은 정하지 않는다(und)
                        put16(out, &[0x55C4, 0]);
                    });
                    full(out, b"hdlr", 0, 0, |out| {
                        put(out, &[0]);
                        out.extend(b"vide");
                        put(out, &[0; 3]);
                        out.extend(b"screen\0");
                    });
                    atom(out, b"minf", |out| {
                        full(out, b"vmhd", 0, 1, |out| put16(out, &[0; 4]));
                        atom(out, b"dinf", |out| {
                            full(out, b"dref", 0, 0, |out| {
                                put(out, &[1]);
                                full(out, b"url ", 0, 1, |_| {});
                            });
                        });
                        atom(out, b"stbl", |out| self.table(out, samples));
                    });
                });
            });
            if in_pieces {
                atom(out, b"mvex", |out| {
                    full(out, b"trex", 0, 0, |out| put(out, &[TRACK, 1, 0, 0, 0]));
                });
            }
        });
    }

    fn table(&self, out: &mut Bytes, samples: &[Sample]) {
        let count = samples.len() as u32;
        full(out, b"stsd", 0, 0, |out| {
            put(out, &[1]);
            self.avc1(out);
        });
        full(out, b"stts", 0, 0, |out| {
            let runs: Vec<_> = samples.chunk_by(|a, b| a.ticks == b.ticks).collect();
            put(out, &[runs.len() as u32]);
            runs.iter().for_each(|run| put(out, &[run.len() as u32, run[0].ticks]));
        });
        // 덩어리 하나에 한 장씩 담는다.
        full(out, b"stsc", 0, 0, |out| {
            put(out, if samples.is_empty() { &[0] } else { &[1, 1, 1, 1] });
        });
        full(out, b"stsz", 0, 0, |out| {
            put(out, &[0, count]);
            samples.iter().for_each(|sample| put(out, &[sample.size]));
        });
        full(out, b"co64", 0, 0, |out| {
            put(out, &[count]);
            samples.iter().for_each(|sample| out.extend(sample.offset.to_be_bytes()));
        });
        let keys = || (1..).zip(samples).filter(|(_, sample)| sample.key);
        full(out, b"stss", 0, 0, |out| {
            put(out, &[keys().count() as u32]);
            keys().for_each(|(number, _)| put(out, &[number]));
        });
    }

    fn avc1(&self, out: &mut Bytes) {
        atom(out, b"avc1", |out| {
            put16(out, &[0, 0, 0, 1]);
            put(out, &[0; 4]);
            put16(out, &self.size.map(|v| v as u16));
            // 72 dpi
            put(out, &[0x48_0000, 0x48_0000, 0]);
            put16(out, &[1]);
            out.extend([0; 32]);
            put16(out, &[24, 0xFFFF]);
            atom(out, b"avcC", |out| {
                let (sps, pps) = (&self.sps, &self.pps);
                out.extend([1, sps[1], sps[2], sps[3], 0xFF, 0xE1]);
                put16(out, &[sps.len() as u16]);
                out.extend(sps);
                out.push(1);
                put16(out, &[pps.len() as u16]);
                out.extend(pps);
                // High 부터는 색의 수(4:2:0)와 비트 수(8)도 적는다.
                if sps[1] >= 100 {
                    out.extend([0xFD, 0xF8, 0xF8, 0]);
                }
            });
            // BT.709, 16 ~ 235. 압축 칩은 색을 적지 않아 보는 쪽이 짐작하게 된다.
            atom(out, b"colr", |out| {
                out.extend(b"nclx");
                put16(out, &[1, 1, 1]);
                out.push(0);
            });
        });
    }
}

/// 조각 하나의 앞. 바로 뒤에 `len` 바이트의 장들이 온다.
pub fn piece(number: u32, start_ticks: u64, samples: &[Sample], len: usize) -> Bytes {
    let mut out = Bytes::new();
    let mut data_at = 0;
    atom(&mut out, b"moof", |out| {
        full(out, b"mfhd", 0, 0, |out| put(out, &[number]));
        atom(out, b"traf", |out| {
            // 자리는 이 상자의 처음부터 센다.
            full(out, b"tfhd", 0, 0x02_0000, |out| put(out, &[TRACK]));
            full(out, b"tfdt", 1, 0, |out| out.extend(start_ticks.to_be_bytes()));
            full(out, b"trun", 0, 0x701, |out| {
                put(out, &[samples.len() as u32]);
                data_at = out.len();
                put(out, &[0]);
                for sample in samples {
                    put(out, &[sample.ticks, sample.size, if sample.key { KEY_FLAGS } else { OTHER_FLAGS }]);
                }
            });
        });
    });
    let data = out.len() as u32 + 8;
    out[data_at..data_at + 4].copy_from_slice(&data.to_be_bytes());
    put(&mut out, &[len as u32 + 8]);
    out.extend(b"mdat");
    out
}
