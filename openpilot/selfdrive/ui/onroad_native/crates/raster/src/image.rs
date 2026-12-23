use core::fmt;
use std::fs::File;
use std::io::BufReader;
use std::path::Path;
use std::sync::Arc;

use scene::ImageId;

use crate::sprite::Sprite;

#[derive(Debug)]
pub struct AssetsError {
    file: &'static str,
    reason: String,
}

impl fmt::Display for AssetsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}: {}", self.file, self.reason)
    }
}

impl std::error::Error for AssetsError {}

/// 투명도를 곱한 RGBA 그림.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Picture {
    pub width: usize,
    pub height: usize,
    pub pixels: Vec<[u8; 4]>,
}

/// 화면이 쓰는 그림 파일들. 시작할 때 한 번 읽고 여러 [`Stage`](crate::Stage)가 함께 쓴다.
#[derive(Clone)]
pub struct Assets {
    pictures: Arc<[Picture]>,
}

impl Assets {
    pub fn load(folder: &Path) -> Result<Self, AssetsError> {
        let read = |image: ImageId| {
            let file = image.file_name();
            read_png(&folder.join(file)).map_err(|reason| AssetsError { file, reason })
        };
        Ok(Self { pictures: ImageId::ALL.into_iter().map(read).collect::<Result<_, _>>()? })
    }

    pub(crate) fn get(&self, image: ImageId) -> &Picture {
        &self.pictures[image as usize]
    }
}

fn read_png(path: &Path) -> Result<Picture, String> {
    let file = File::open(path).map_err(|e| e.to_string())?;
    let mut decoder = png::Decoder::new(BufReader::new(file));
    // 기존 UI 의 그림에는 색을 표로 적은 것이 있다.
    decoder.set_transformations(png::Transformations::normalize_to_color8() | png::Transformations::ALPHA);
    let mut reader = decoder.read_info().map_err(|e| e.to_string())?;
    let mut data = vec![0; reader.output_buffer_size().ok_or("너무 큰 그림")?];
    let info = reader.next_frame(&mut data).map_err(|e| e.to_string())?;
    if (info.color_type, info.bit_depth) != (png::ColorType::Rgba, png::BitDepth::Eight) {
        return Err("색이 있는 그림이 아닙니다".into());
    }
    let pixels = data.as_chunks::<4>().0.iter().map(|[r, g, b, a]| {
        let on = |v: u8| ((v as u32 * *a as u32 + 127) / 255) as u8;
        [on(*r), on(*g), on(*b), *a]
    });
    Ok(Picture { width: info.width as usize, height: info.height as usize, pixels: pixels.collect() })
}

impl Picture {
    /// 넓이 평균으로 크기를 바꾼다. 줄일 때 계단이 생기지 않는다.
    pub fn resized(&self, width: usize, height: usize) -> Self {
        let columns = shares(self.width, width);
        let rows = shares(self.height, height);
        let mut across = vec![[0f32; 4]; width * self.height];
        for y in 0..self.height {
            let source = &self.pixels[y * self.width..][..self.width];
            for (to, share) in across[y * width..][..width].iter_mut().zip(&columns) {
                for (at, k) in share {
                    for c in 0..4 {
                        to[c] += source[*at][c] as f32 * k;
                    }
                }
            }
        }
        let mut pixels = Vec::with_capacity(width * height);
        for share in &rows {
            for x in 0..width {
                let mut sum = [0f32; 4];
                for (y, k) in share {
                    for c in 0..4 {
                        sum[c] += across[y * width + x][c] * k;
                    }
                }
                pixels.push(sum.map(|v| (v + 0.5) as u8));
            }
        }
        Self { width, height, pixels }
    }

    /// 모양만 남긴 흐린 그림자. 가운데가 원점이다.
    pub fn shadow(&self, sigma: f32) -> Sprite {
        let pad = (sigma * 3.0).ceil() as usize;
        let (w, h) = (self.width + pad * 2, self.height + pad * 2);
        let mut alpha = vec![0f32; w * h];
        for y in 0..self.height {
            for x in 0..self.width {
                alpha[(y + pad) * w + x + pad] = self.pixels[y * self.width + x][3] as f32;
            }
        }
        let kernel: Vec<f32> = (0..=pad).map(|d| (-((d * d) as f32) / (2.0 * sigma * sigma)).exp()).collect();
        let across = blurred(&alpha, w, h, &kernel, 1);
        let down = blurred(&across, w, h, &kernel, w);
        Sprite {
            left: -(w as i32) / 2,
            top: -(h as i32) / 2,
            width: w,
            height: h,
            spread: 0.0,
            texels: down.iter().map(|v| [(v + 0.5) as u8, 255]).collect(),
        }
    }
}

/// 새 칸마다 원래 칸이 차지하는 몫.
fn shares(from: usize, to: usize) -> Vec<Vec<(usize, f32)>> {
    let ratio = from as f32 / to as f32;
    if ratio <= 1.0 {
        // 키울 때는 이웃 두 칸을 섞는다.
        return (0..to)
            .map(|i| {
                let at = ((i as f32 + 0.5) * ratio - 0.5).clamp(0.0, (from - 1) as f32);
                let first = at as usize;
                let k = at - first as f32;
                vec![(first, 1.0 - k), ((first + 1).min(from - 1), k)]
            })
            .collect();
    }
    (0..to)
        .map(|i| {
            let (start, end) = (i as f32 * ratio, (i + 1) as f32 * ratio);
            (start as usize..(end.ceil() as usize).min(from))
                .map(|s| (s, ((s + 1) as f32).min(end) - (s as f32).max(start)))
                .map(|(s, k)| (s, k / ratio))
                .collect()
        })
        .collect()
}

/// `step`칸 간격의 이웃과 섞는다. 1 이면 가로, 줄 폭이면 세로다.
fn blurred(source: &[f32], width: usize, height: usize, kernel: &[f32], step: usize) -> Vec<f32> {
    let total = kernel[0] + 2.0 * kernel[1..].iter().sum::<f32>();
    let (length, position): (usize, fn(usize, usize) -> usize) =
        if step == 1 { (width, |at, w| at % w) } else { (height, |at, w| at / w) };
    (0..source.len())
        .map(|at| {
            let here = position(at, width);
            let mut sum = source[at] * kernel[0];
            for (d, k) in kernel.iter().enumerate().skip(1) {
                if here >= d {
                    sum += source[at - d * step] * k;
                }
                if here + d < length {
                    sum += source[at + d * step] * k;
                }
            }
            sum / total
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plain(size: usize, value: u8) -> Picture {
        Picture { width: size, height: size, pixels: vec![[value; 4]; size * size] }
    }

    #[test]
    fn resizing_keeps_a_plain_color() {
        for size in [7, 30, 64, 90] {
            let out = plain(64, 200).resized(size, size);
            assert_eq!((out.width, out.pixels.len()), (size, size * size));
            assert!(out.pixels.iter().all(|p| p[0].abs_diff(200) <= 1), "{size}");
        }
    }

    #[test]
    fn shadow_spreads_and_keeps_its_weight() {
        let shadow = plain(20, 255).shadow(3.0);
        let total: f32 = shadow.texels.iter().map(|t| t[0] as f32 / 255.0).sum();
        assert!((total - 400.0).abs() < 8.0, "{total}");
        assert_eq!(shadow.texels[0][0], 0);
    }

    #[test]
    fn brand_images_are_readable() {
        let folder = concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/images");
        let assets = Assets::load(Path::new(folder)).unwrap();
        assert_eq!(assets.get(ImageId::WheelLane).width, 256);
        let settings = assets.get(ImageId::SidebarSettings);
        assert_eq!((settings.width, settings.height), (169, 104));
        assert_eq!(settings.pixels[0], [0; 4], "둥근 모서리 밖은 비어 있다");
    }
}
