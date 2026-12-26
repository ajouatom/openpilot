use core::fmt;
use std::io::{BufRead, Cursor, Seek};
#[cfg(not(target_arch = "wasm32"))]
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
    #[cfg(not(target_arch = "wasm32"))]
    pub fn load(folder: &Path) -> Result<Self, AssetsError> {
        Self::read(|image| {
            let file = std::fs::File::open(folder.join(image.file_name())).map_err(|e| e.to_string())?;
            read_png(std::io::BufReader::new(file))
        })
    }

    /// 이미 메모리에 있는 PNG 파일들. `file`은 그림마다 한 번 부른다.
    pub fn from_bytes<'a>(file: impl Fn(ImageId) -> &'a [u8]) -> Result<Self, AssetsError> {
        Self::read(|image| read_png(Cursor::new(file(image))))
    }

    fn read(picture: impl Fn(ImageId) -> Result<Picture, String>) -> Result<Self, AssetsError> {
        let read =
            |image: ImageId| picture(image).map_err(|reason| AssetsError { file: image.file_name(), reason });
        Ok(Self { pictures: ImageId::ALL.into_iter().map(read).collect::<Result<_, _>>()? })
    }

    pub(crate) fn get(&self, image: ImageId) -> &Picture {
        &self.pictures[image as usize]
    }
}

fn read_png(file: impl BufRead + Seek) -> Result<Picture, String> {
    let mut decoder = png::Decoder::new(file);
    // 기존 UI 의 그림에는 색을 표로 적은 것이 있다.
    decoder.set_transformations(png::Transformations::normalize_to_color8() | png::Transformations::ALPHA);
    let mut reader = decoder.read_info().map_err(|e| e.to_string())?;
    let mut pixels = vec![[0; 4]; reader.output_buffer_size().ok_or("너무 큰 그림")?.div_ceil(4)];
    let info = reader.next_frame(pixels.as_flattened_mut()).map_err(|e| e.to_string())?;
    if (info.color_type, info.bit_depth) != (png::ColorType::Rgba, png::BitDepth::Eight) {
        return Err("색이 있는 그림이 아닙니다".into());
    }
    for pixel in &mut pixels {
        let [r, g, b, a] = *pixel;
        let on = |v: u8| ((u32::from(v) * u32::from(a) + 127) / 255) as u8;
        // 거의 모든 칸은 아주 비었거나 꽉 찼다.
        *pixel = match a {
            0 => [0; 4],
            255 => *pixel,
            _ => [on(r), on(g), on(b), a],
        };
    }
    Ok(Picture { width: info.width as usize, height: info.height as usize, pixels })
}

impl Picture {
    /// 넓이 평균으로 크기를 바꾼다. 줄일 때 계단이 생기지 않는다.
    pub fn resized(&self, width: usize, height: usize) -> Self {
        let columns = shares(self.width, width);
        let rows = shares(self.height, height);
        let mut across = vec![[0f32; 4]; width * self.height];
        for (source, across) in self.pixels.chunks_exact(self.width).zip(across.chunks_exact_mut(width)) {
            for (to, share) in across.iter_mut().zip(&columns) {
                for (at, k) in share {
                    let from = source[*at].map(f32::from);
                    *to = core::array::from_fn(|c| to[c] + from[c] * k);
                }
            }
        }
        let mut pixels = Vec::with_capacity(width * height);
        let mut sum = vec![0f32; width * 4];
        for share in &rows {
            sum.fill(0.0);
            for (y, k) in share {
                add_scaled(&mut sum, across[y * width..][..width].as_flattened(), *k);
            }
            pixels.extend(sum.as_chunks::<4>().0.iter().map(|sum| sum.map(|v| (v + 0.5) as u8)));
        }
        Self { width, height, pixels }
    }

    /// 모양만 남긴 흐린 그림자. 가운데가 원점이다.
    pub fn shadow(&self, sigma: f32) -> Sprite {
        let pad = (sigma * 3.0).ceil() as usize;
        let (w, h) = (self.width + pad * 2, self.height + pad * 2);
        let kernel: Vec<f32> = (0..=pad).map(|d| (-((d * d) as f32) / (2.0 * sigma * sigma)).exp()).collect();
        let total = kernel[0] + 2.0 * kernel[1..].iter().sum::<f32>();

        // 그림이 있는 줄만 가로로 흐린다. 나머지 줄은 모두 비어 있다.
        let mut across = vec![0f32; w * self.height];
        let mut alpha = vec![0f32; w + pad * 2];
        for (source, across) in self.pixels.chunks_exact(self.width).zip(across.chunks_exact_mut(w)) {
            for (to, pixel) in alpha[pad * 2..].iter_mut().zip(source) {
                *to = f32::from(pixel[3]);
            }
            for (d, k) in kernel.iter().enumerate() {
                add_scaled(across, &alpha[pad - d..][..w], *k);
                if d > 0 {
                    add_scaled(across, &alpha[pad + d..][..w], *k);
                }
            }
            across.iter_mut().for_each(|v| *v /= total);
        }

        let mut texels = Vec::with_capacity(w * h);
        let mut sum = vec![0f32; w];
        for y in 0..h {
            sum.fill(0.0);
            let mut add = |y: Option<usize>, k: f32| {
                if let Some(y) = y.and_then(|y| y.checked_sub(pad)).filter(|y| *y < self.height) {
                    add_scaled(&mut sum, &across[y * w..][..w], k);
                }
            };
            for (d, k) in kernel.iter().enumerate() {
                add(y.checked_sub(d), *k);
                if d > 0 {
                    add(Some(y + d), *k);
                }
            }
            texels.extend(sum.iter().map(|v| [(v / total + 0.5) as u8, 255]));
        }
        Sprite { left: -(w as i32) / 2, top: -(h as i32) / 2, width: w, height: h, spread: 0.0, texels }
    }
}

fn add_scaled(sum: &mut [f32], line: &[f32], k: f32) {
    for (sum, value) in sum.iter_mut().zip(line) {
        *sum += value * k;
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
