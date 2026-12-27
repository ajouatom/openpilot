//! Uncompressed pictures with their own times, as a Matroska stream for ffmpeg.
//!
//! ffmpeg's rawvideo input knows only a fixed rate, and the shipped build has
//! no filter that could set times later. It does read Matroska.

fn size(length: usize) -> [u8; 8] {
    ((1 << 56) | length as u64).to_be_bytes()
}

fn element(ident: &[u8], data: &[u8]) -> Vec<u8> {
    [ident, &size(data.len()), data].concat()
}

fn uint(ident: &[u8], value: u64) -> Vec<u8> {
    element(ident, &value.to_be_bytes())
}

/// The start of an endless RGBA stream. Times are in milliseconds.
pub fn header(width: u32, height: u32, frame_ns: u64) -> Vec<u8> {
    let video = [
        uint(&[0xb0], width.into()),
        uint(&[0xba], height.into()),
        element(&[0x2e, 0xb5, 0x24], b"RGBA"),
    ]
    .concat();
    let track = [
        uint(&[0xd7], 1),
        uint(&[0x73, 0xc5], 1),
        uint(&[0x83], 1),
        uint(&[0x23, 0xe3, 0x83], frame_ns),
        element(&[0x86], b"V_UNCOMPRESSED"),
        element(&[0xe0], &video),
    ]
    .concat();
    [
        element(
            &[0x1a, 0x45, 0xdf, 0xa3],
            &element(&[0x42, 0x82], b"matroska"),
        ),
        // A segment of unknown length.
        vec![
            0x18, 0x53, 0x80, 0x67, 0x01, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
        ],
        element(
            &[0x15, 0x49, 0xa9, 0x66],
            &uint(&[0x2a, 0xd7, 0xb1], 1_000_000),
        ),
        element(&[0x16, 0x54, 0xae, 0x6b], &element(&[0xae], &track)),
    ]
    .concat()
}

/// What goes before the bytes of one picture.
pub fn picture(milliseconds: u64, bytes: usize) -> Vec<u8> {
    let time = uint(&[0xe7], milliseconds);
    // Track 1, at the cluster's time, a key picture.
    let block = [0x81, 0x00, 0x00, 0x80];
    let length = block.len() + bytes;
    [
        &[0x1f, 0x43, 0xb6, 0x75][..],
        &size(time.len() + 9 + length),
        &time,
        &[0xa3],
        &size(length),
        &block,
    ]
    .concat()
}
