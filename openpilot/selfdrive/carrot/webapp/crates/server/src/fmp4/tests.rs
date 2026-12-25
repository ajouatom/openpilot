use super::{
    samples::{CONFIG, DELTA, IDR},
    *,
};

fn word(data: &[u8]) -> usize {
    u32::from_be_bytes(data[..4].try_into().unwrap()) as usize
}

fn contents<'a>(mut data: &'a [u8], kind: &[u8; 4]) -> &'a [u8] {
    loop {
        let (atom, rest) = data.split_at(word(data));
        if &atom[4..8] == kind {
            return &atom[8..];
        }
        data = rest;
    }
}

#[test]
fn first_idr_emits_init_and_one_sample_then_contiguous_fragments() {
    let mut mux = Muxer::default();
    mux.configure(CONFIG, 64, 48).unwrap();
    assert!(mux.push(DELTA, 500, false).unwrap().is_none());
    let frame = mux
        .push(&[CONFIG, IDR].concat(), 600, true)
        .unwrap()
        .unwrap();
    assert_eq!(frame.mime, r#"video/mp4; codecs="avc1.42C00A""#);
    assert!(frame.keyframe);
    assert_eq!(frame.duration_ms, 200);
    let init = frame.init.unwrap();
    assert_eq!(&init[4..8], b"ftyp");
    let moov = contents(&init, b"moov");
    assert_eq!(word(&contents(moov, b"mvhd")[12..]), 90_000);
    assert_eq!(word(&contents(contents(moov, b"mvex"), b"trex")[4..]), 1);
    let mut table = moov;
    for kind in [b"trak", b"mdia", b"minf", b"stbl", b"stsd"] {
        table = contents(table, kind);
    }
    let avc1 = contents(&table[8..], b"avc1");
    assert_eq!(word(&avc1[24..]), 64 << 16 | 48);
    let avcc = contents(&avc1[78..], b"avcC");
    assert_eq!(&avcc[..8], &[1, 0x42, 0xc0, 10, 255, 225, 0, 23]);
    assert_eq!(&avcc[8..31], &CONFIG[4..27]);

    mux.configure(CONFIG, 64, 48).unwrap();
    let next = mux.push(DELTA, 700, false).unwrap().unwrap();
    assert!(next.init.is_none() && !next.keyframe);
    assert_eq!(next.duration_ms, 100);
    for (data, seq, time, duration, flags, sample) in [
        (frame.data, 1, 0, 18_000, 0x02000000, &IDR[3..]),
        (next.data, 2, 18_000, 9_000, 0x01010000, &DELTA[4..]),
    ] {
        let moof = contents(&data, b"moof");
        assert_eq!(word(&contents(moof, b"mfhd")[4..]), seq);
        let traf = contents(moof, b"traf");
        assert_eq!(word(&contents(traf, b"tfdt")[8..]), time);
        let trun = contents(traf, b"trun");
        assert_eq!(word(&trun[8..]), moof.len() + 16);
        assert_eq!(word(&trun[12..]), duration);
        assert_eq!(word(&trun[16..]), sample.len() + 4);
        assert_eq!(word(&trun[20..]), flags);
        let mdat = contents(&data, b"mdat");
        assert_eq!(word(mdat), sample.len());
        assert_eq!(&mdat[4..], sample);
    }
}

#[test]
fn length_prefixed_input_uses_declared_width_and_rejects_truncation() {
    let mut record = avc::Config::parse(CONFIG, 64, 48).unwrap().record;
    record[4] = 0xfd;
    let mut mux = Muxer::default();
    mux.configure(&record, 64, 48).unwrap();
    let idr = [&[0, 20][..], &IDR[3..]].concat();
    let frame = mux.push(&idr, 0, true).unwrap().unwrap();
    assert_eq!(word(contents(&frame.data, b"mdat")), 20);
    assert!(mux.push(&idr[..idr.len() - 1], 20, true).is_err());
    assert!(mux.configure(&record[..record.len() - 1], 64, 48).is_err());
    assert!(mux.push(&idr, 1, true).is_err());
}

#[test]
fn damaged_or_changed_stream_waits_for_clean_idr_and_restarts_clock() {
    let mut mux = Muxer::default();
    assert!(mux.configure(&CONFIG[..27], 64, 48).is_err());
    assert!(mux.configure(&[0; 65537], 64, 48).is_err());
    mux.configure(CONFIG, 64, 48).unwrap();
    assert!(mux.push(DELTA, 0, true).is_err());
    mux.push(IDR, 50, true).unwrap();
    for (stamp, duration) in [(51, 10), (u64::MAX, 250), (0, 200)] {
        assert_eq!(
            mux.push(DELTA, stamp, false).unwrap().unwrap().duration_ms,
            duration
        );
    }
    assert!(mux.push(&[0, 0, 1], 2, false).is_err());
    assert!(mux.push(DELTA, 3, false).unwrap().is_none());
    assert!(mux.push(IDR, 4, true).unwrap().unwrap().init.is_some());
    mux.configure(CONFIG, 48, 64).unwrap();
    assert!(mux.push(DELTA, 5, false).unwrap().is_none());
    assert!(mux.push(IDR, 6, true).unwrap().unwrap().init.is_some());
}

#[test]
fn the_camera_is_described_as_full_range_and_the_map_is_left_alone() {
    let plain = Config::parse(CONFIG, 64, 48).unwrap();
    let camera = Config::camera(CONFIG, 64, 48).unwrap();
    assert_eq!(plain.mime, camera.mime);
    assert!(!initialization(&plain).windows(4).any(|at| at == b"colr"));
    let init = initialization(&camera);
    let at = init.windows(8).position(|at| at == b"colrnclx").unwrap();
    assert_eq!(&init[at + 8..at + 15], [0, 1, 0, 13, 0, 6, 0x80]);
    let unit = |record: &[u8]| record[8..8 + usize::from(record[7])].to_vec();
    let described = unit(&camera.record);
    assert_ne!(described, unit(&plain.record));
    // Describing it again changes nothing more.
    assert_eq!(colour::describe(&described).unwrap(), described);
    assert!(colour::describe(&described[..6]).is_none());
    // The picture parameters behind it are untouched.
    assert!(
        camera
            .record
            .ends_with(&plain.record[plain.record.len() - 5..])
    );
}
