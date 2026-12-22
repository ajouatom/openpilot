use super::*;

#[test]
fn ustar_regular_member_fields_checksum_and_alignment() {
    let mut header = tar_header("0000000f--fffffffffe--3", "rlog.zst", 513);
    assert_eq!(header.len(), 512);
    assert!(header.starts_with(b"0000000f--fffffffffe--3/rlog.zst\0"));
    assert_eq!(&header[100..108], b"0000644\0");
    assert_eq!(&header[124..136], b"00000001001\0");
    assert_eq!(&header[154..156], b"\0 ");
    assert_eq!(header[156], b'0');
    assert_eq!(&header[257..263], b"ustar\0");
    assert_eq!(&header[263..265], b"00");
    let checksum = u32::from_str_radix(str::from_utf8(&header[148..154]).unwrap(), 8).unwrap();
    header[148..156].fill(b' ');
    assert_eq!(checksum, header.into_iter().map(u32::from).sum::<u32>());
    assert_eq!([511, 512, 513].map(padding), [1, 0, 511]);
}

#[test]
fn truncated_or_grown_source_does_not_release_last_chunk() {
    for data in [b"ab".as_slice(), b"abcd"] {
        let (tx, mut rx) = mpsc::channel(1);
        let transfer = Transfer::incoming(data, 3, 3).unwrap();
        assert!(copy_verified(&tx, transfer).is_err());
        drop(tx);
        assert!(rx.blocking_recv().is_none());
    }
}

#[test]
fn dropping_response_unblocks_worker_and_stops_reading() {
    const CHUNK: usize = 64 * 1024;
    let (tx, mut rx) = mpsc::channel(1);
    let worker = std::thread::spawn(move || {
        let data = vec![1; 16 * CHUNK];
        let total = data.len() as u64;
        let mut input = data.as_slice();
        let transfer = Transfer::incoming(&mut input, total, total).unwrap();
        assert!(copy_verified(&tx, transfer).is_err());
        data.len() - input.len()
    });
    assert_eq!(rx.blocking_recv().unwrap().unwrap().len(), CHUNK);
    drop(rx);
    // One consumed, one queued, one pending verification, one read in flight.
    assert!(worker.join().unwrap() <= 4 * CHUNK);
}
