//! carrot's `navigation/preview.py`: one small tmpfs PNG of the route map
//! shared by Carrot Web and the cluster HUD (never model input), with the
//! reason it shows what it shows.
use std::{io::Write, path::Path};

pub const PREVIEW_PATH: &str = "/dev/shm/carrot_nav_map.png";
pub const STATUS_PATH: &str = "/dev/shm/carrot_nav_status.json";
/// Carrot Web touches this while a page shows the map.
pub const WEB_DEMAND_PATH: &str = "/dev/shm/carrot_nav_web";
pub const STOCK_WEB_PATH: &str = "/dev/shm/carrot_stock_nav_web";
pub const PREVIEW_MAX_AGE: f64 = 2.;

/// `preview_fresh`: modified within 2 s by the wall clock.
pub fn fresh(path: &Path) -> bool {
    std::fs::metadata(path)
        .and_then(|meta| meta.modified())
        .ok()
        .and_then(|modified| std::time::SystemTime::now().duration_since(modified).ok())
        .is_some_and(|age| age.as_secs_f64() < PREVIEW_MAX_AGE)
}

/// Why the map shows what it shows, as `write` left it.
pub fn reason(path: &Path) -> Option<String> {
    let status: serde_json::Value = serde_json::from_slice(&std::fs::read(path).ok()?).ok()?;
    status["reason"].as_str().map(str::to_owned)
}

fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = 0xffff_ffffu32;
    for &byte in bytes {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xedb8_8320
            } else {
                crc >> 1
            };
        }
    }
    !crc
}

fn chunk(out: &mut Vec<u8>, kind: &[u8; 4], data: &[u8]) {
    out.extend((data.len() as u32).to_be_bytes());
    let start = out.len();
    out.extend_from_slice(kind);
    out.extend_from_slice(data);
    let crc = crc32(&out[start..]);
    out.extend(crc.to_be_bytes());
}

/// An 8-bit grayscale PNG (fast compression, as PIL's `compress_level=1`).
pub fn encode_gray(image: &[u8], width: u32, height: u32) -> std::io::Result<Vec<u8>> {
    if image.len() != (width * height) as usize {
        return Err(std::io::Error::other("preview size"));
    }
    let mut raw = Vec::with_capacity(image.len() + height as usize);
    for row in image.chunks_exact(width as usize) {
        raw.push(0); // filter: none
        raw.extend_from_slice(row);
    }
    let mut encoder = flate2::write::ZlibEncoder::new(Vec::new(), flate2::Compression::fast());
    encoder.write_all(&raw)?;
    let data = encoder.finish()?;
    let mut out = b"\x89PNG\r\n\x1a\n".to_vec();
    let mut header = Vec::with_capacity(13);
    header.extend(width.to_be_bytes());
    header.extend(height.to_be_bytes());
    header.extend([8, 0, 0, 0, 0]); // 8-bit, grayscale, deflate, no filter, no interlace
    chunk(&mut out, b"IHDR", &header);
    chunk(&mut out, b"IDAT", &data);
    chunk(&mut out, b"IEND", &[]);
    Ok(out)
}

fn replace(path: &Path, bytes: &[u8]) -> std::io::Result<()> {
    let temporary = path.with_extension("tmp");
    std::fs::write(&temporary, bytes)?;
    std::fs::rename(&temporary, path)
}

/// The existing web transport displays an image. Draw the same short turn
/// label as the onroad panel without requiring a font decoder in mapsd.
pub fn draw_turn_label(image: &mut [u8], size: usize, label: &str) {
    let width = label.len() * 12;
    let y = size * 4 / 5 + 5;
    if size < width + 10 || y + 18 >= size || image.len() != size * size {
        return;
    }
    let left = (size - width) / 2;
    for row in y - 4..y + 18 {
        image[row * size + left - 5..row * size + left + width + 5].fill(0);
    }
    for (i, ch) in label.bytes().enumerate() {
        let rows = match ch {
            b'0' => [14, 17, 19, 21, 25, 17, 14],
            b'1' => [4, 12, 4, 4, 4, 4, 14],
            b'2' => [14, 17, 1, 2, 4, 8, 31],
            b'3' => [30, 1, 1, 14, 1, 1, 30],
            b'4' => [2, 6, 10, 18, 31, 2, 2],
            b'5' => [31, 16, 16, 30, 1, 1, 30],
            b'6' => [6, 8, 16, 30, 17, 17, 14],
            b'7' => [31, 1, 2, 4, 8, 8, 8],
            b'8' => [14, 17, 17, 14, 17, 17, 14],
            b'9' => [14, 17, 17, 15, 1, 2, 12],
            b'C' => [14, 17, 16, 16, 16, 17, 14],
            b'D' => [30, 17, 17, 17, 17, 17, 30],
            b'H' => [17, 17, 17, 31, 17, 17, 17],
            b'O' => [14, 17, 17, 17, 17, 17, 14],
            b'W' => [17, 17, 17, 21, 21, 21, 10],
            b'M' => [17, 27, 21, 21, 17, 17, 17],
            b'L' => [16, 16, 16, 16, 16, 16, 31],
            b'A' => [14, 17, 17, 31, 17, 17, 17],
            b'S' => [15, 16, 16, 14, 1, 1, 30],
            b'F' => [31, 16, 16, 30, 16, 16, 16],
            b'K' => [17, 18, 20, 24, 20, 18, 17],
            b'E' => [31, 16, 16, 30, 16, 16, 31],
            b'X' => [17, 17, 10, 4, 10, 17, 17],
            b'I' => [14, 4, 4, 4, 4, 4, 14],
            b'T' => [31, 4, 4, 4, 4, 4, 4],
            b'U' => [17, 17, 17, 17, 17, 17, 14],
            b'R' => [30, 17, 17, 30, 20, 18, 17],
            b'N' => [17, 25, 21, 19, 17, 17, 17],
            b'P' => [30, 17, 17, 30, 16, 16, 16],
            b'G' => [14, 17, 16, 23, 17, 17, 14],
            b'<' => [1, 2, 4, 8, 4, 2, 1],
            b'>' => [16, 8, 4, 2, 4, 8, 16],
            b'?' => [14, 17, 1, 2, 4, 0, 4],
            b'.' => [0, 0, 0, 0, 0, 12, 12],
            _ => [0; 7],
        };
        for (row, bits) in rows.into_iter().enumerate() {
            for column in 0..5 {
                if bits & (16 >> column) != 0 {
                    let offset = (y + 2 * row) * size + left + 12 * i + 2 * column;
                    image[offset..offset + 2].fill(255);
                    image[offset + size..offset + size + 2].fill(255);
                }
            }
        }
    }
}

/// The web status and optional PNG form one snapshot, including when a route
/// is withdrawn. The model and cluster preview files stay independent.
pub fn write_stock_web(path: &Path, reason: &str, png: &[u8]) -> std::io::Result<()> {
    let mut bytes = Vec::with_capacity(reason.len() + 1 + png.len());
    bytes.extend_from_slice(reason.as_bytes());
    bytes.push(b'\n');
    bytes.extend_from_slice(png);
    replace(path, &bytes)
}

/// Split the optional follow layers without copying the background. The image
/// returned to ordinary map.png clients always ends at the original PNG.
pub fn follow_layers(bytes: &[u8]) -> Option<(&[u8], &[u8], &[u8])> {
    let body = bytes.strip_suffix(b"FOL1")?;
    let (body, lens) = body.split_at_checked(body.len().checked_sub(8)?)?;
    let first = u32::from_le_bytes(lens[..4].try_into().ok()?) as usize;
    let next = u32::from_le_bytes(lens[4..].try_into().ok()?) as usize;
    let (png, extra) = body.split_at_checked(first)?;
    let (background, metadata) = extra.split_at_checked(next)?;
    (!png.is_empty() && !background.is_empty() && !metadata.is_empty())
        .then_some((png, background, metadata))
}

/// `write_preview`: the image, then its reason, each replaced atomically.
pub fn write(
    image: &[u8],
    width: u32,
    height: u32,
    reason: &str,
    dir: &Path,
) -> std::io::Result<()> {
    let png = encode_gray(image, width, height)?;
    replace(&dir.join("carrot_nav_map.png"), &png)?;
    let status = serde_json::json!({"reason": reason}).to_string();
    replace(&dir.join("carrot_nav_status.json"), status.as_bytes())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_matches_the_png_reference() {
        // CRC of "IEND" with no data, as every PNG ends.
        assert_eq!(crc32(b"IEND"), 0xae42_6082);
    }

    #[test]
    fn png_has_the_signature_header_and_round_trips_through_inflate() {
        let image: Vec<u8> = (0..16u8).collect();
        let png = encode_gray(&image, 4, 4).unwrap();
        assert_eq!(&png[..8], b"\x89PNG\r\n\x1a\n");
        assert_eq!(&png[12..16], b"IHDR");
        assert_eq!(u32::from_be_bytes(png[16..20].try_into().unwrap()), 4);
        assert_eq!(&png[png.len() - 8..png.len() - 4], b"IEND");
        let length = u32::from_be_bytes(png[33..37].try_into().unwrap()) as usize;
        assert_eq!(&png[37..41], b"IDAT");
        let mut inflated = Vec::new();
        std::io::Read::read_to_end(
            &mut flate2::read::ZlibDecoder::new(&png[41..41 + length]),
            &mut inflated,
        )
        .unwrap();
        assert_eq!(inflated.len(), 4 * 5);
        assert_eq!(&inflated[1..5], &[0, 1, 2, 3]);
        assert!(encode_gray(&image, 5, 4).is_err());
    }

    #[test]
    fn write_replaces_the_image_and_the_reason() {
        let dir = std::env::temp_dir().join(format!("mapsd-preview-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        write(&[0; 4], 2, 2, "route", &dir).unwrap();
        let status = std::fs::read_to_string(dir.join("carrot_nav_status.json")).unwrap();
        assert_eq!(status, r#"{"reason":"route"}"#);
        assert_eq!(
            reason(&dir.join("carrot_nav_status.json")).as_deref(),
            Some("route")
        );
        assert!(fresh(&dir.join("carrot_nav_map.png")));
        let web = dir.join("stock_web");
        write_stock_web(&web, "ready", b"png").unwrap();
        assert_eq!(std::fs::read(&web).unwrap(), b"ready\npng");
        write_stock_web(&web, "route_recalculating", &[]).unwrap();
        assert_eq!(std::fs::read(&web).unwrap(), b"route_recalculating\n");
        assert_eq!(
            std::fs::read_to_string(dir.join("carrot_nav_status.json")).unwrap(),
            status
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
