//! 화면에 보이게 될 하늘과 바닥의 밝기. 받는 화면의 글자 바탕이 여기에 맞춰진다.
//!
//! 기기의 화면(`app/src/brightness.rs`)은 영상을 깐 자리에서 재지만 여기에는 화면이 없다. 웹이 늘 그리는
//! C3 배치에서, 소실점이 가운데 있을 때의 자리로 어림한다.

use components::Eye;
use ingest::{Brightness, CameraFrame};
use model::Device;

/// 화면 안에서 재는 자리의 왼쪽 · 위 · 오른쪽 · 아래 비율. 기기의 화면과 같다.
const SKY: [f32; 4] = [0.0, 0.0, 1.0, 0.25];
const GROUND: [f32; 4] = [0.2, 0.65, 0.8, 0.92];

pub fn measure(frame: &CameraFrame<'_>, eye: Eye) -> Option<Brightness> {
    let size = [frame.width as f32, frame.height as f32];
    let shown = shown(size, eye);
    // SAFETY: 방금 받은 장면이고 바로 읽는다. 겹쳐 쓰이더라도 밝기만 조금 틀린다.
    let picture = Picture { luma: unsafe { frame.pixels() }, size, stride: frame.stride };
    Some(Brightness { sky: picture.mean(part(shown, SKY))?, ground: picture.mean(part(shown, GROUND))? })
}

/// 영상에서 화면에 보이는 가운데. `components`의 `road::projection`과 같은 배율이다.
fn shown([width, height]: [f32; 2], eye: Eye) -> [f32; 4] {
    let zoom = components::road::zoom(Device::C3)
        * match eye {
            Eye::Road => 1.1,
            Eye::Wide => 2.0,
        };
    let (screen_width, screen_height) = components::size(Device::C3);
    let half = |screen: f32, picture: f32| (screen / (picture * zoom)).min(1.0) / 2.0;
    let (x, y) = (half(screen_width, width), half(screen_height, height));
    [0.5 - x, 0.5 - y, 0.5 + x, 0.5 + y]
}

fn part([x0, y0, x1, y1]: [f32; 4], [left, top, right, bottom]: [f32; 4]) -> [f32; 4] {
    let (w, h) = (x1 - x0, y1 - y0);
    [x0 + w * left, y0 + h * top, x0 + w * right, y0 + h * bottom]
}

struct Picture<'a> {
    luma: &'a [u8],
    size: [f32; 2],
    stride: usize,
}

impl Picture<'_> {
    /// `area`에 고르게 놓은 점들의 평균 밝기 0 ~ 1.
    fn mean(&self, [left, top, right, bottom]: [f32; 4]) -> Option<f32> {
        const COLUMNS: usize = 24;
        const ROWS: usize = 8;
        let mut total = 0;
        for row in 0..ROWS {
            let y = top + (bottom - top) * (row as f32 + 0.5) / ROWS as f32;
            let line = (y * self.size[1]) as usize * self.stride;
            for column in 0..COLUMNS {
                let x = left + (right - left) * (column as f32 + 0.5) / COLUMNS as f32;
                total += u32::from(*self.luma.get(line + (x * self.size[0]) as usize)?);
            }
        }
        Some(total as f32 / (COLUMNS * ROWS * 255) as f32)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_the_part_on_the_screen_counts() {
        // 광각은 가운데만 보인다. 그 위쪽 1/4 은 영상 전체의 위쪽 절반 안에 있다.
        let (width, height, stride) = (1928, 1208, 2048);
        let mut luma = vec![0; stride * height];
        luma[..stride * height / 2].fill(255);
        luma[..stride * height / 5].fill(0);
        let picture = Picture { luma: &luma, size: [width as f32, height as f32], stride };
        let wide = shown(picture.size, Eye::Wide);
        assert_eq!(picture.mean(part(wide, SKY)), Some(1.0));
        assert_eq!(picture.mean(part(wide, GROUND)), Some(0.0));
        let whole = shown([1344.0, 760.0], Eye::Road);
        assert_eq!([whole[0], whole[2]], [0.0, 1.0], "영상보다 넓은 화면");
        assert_eq!(Picture { luma: &luma[..stride], ..picture }.mean(part(wide, GROUND)), None);
    }
}
