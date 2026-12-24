//! 화면에 깔린 카메라 영상에서 재는 하늘과 바닥의 밝기.

use ingest::{Brightness, CameraFrame};
use scene::{Rect, Scene};

/// 하늘을 재는 자리. 영상이 보이는 곳의 왼쪽 · 위 · 오른쪽 · 아래 비율이다. 위쪽 글자가 놓이는 곳이다.
const SKY: [f32; 4] = [0.0, 0.0, 1.0, 0.25];
/// 바닥을 재는 자리. 내 차로와 양옆 차선이 놓이는 곳이다.
const GROUND: [f32; 4] = [0.2, 0.65, 0.8, 0.92];

/// `scene`에 깔 `frame`의 밝기. 카메라마다 영상의 다른 곳이 보이므로 보이는 자리에서만 잰다.
pub fn measure(frame: &CameraFrame<'_>, scene: &Scene) -> Option<Brightness> {
    let camera = scene.camera.as_ref()?;
    // SAFETY: 방금 받은 장면이고 바로 읽는다. 겹쳐 쓰이더라도 밝기만 조금 틀린다.
    let luma = unsafe { frame.pixels() };
    let picture =
        Picture { luma, width: frame.width, height: frame.height, stride: frame.stride, rect: camera.rect };
    let clip = camera.clip;
    let (left, top) = (clip.x.max(0.0), clip.y.max(0.0));
    let (right, bottom) = (clip.right().min(scene.width), clip.bottom().min(scene.height));
    let seen = Rect::new(left, top, right - left, bottom - top);
    Some(Brightness { sky: picture.mean(part(seen, SKY))?, ground: picture.mean(part(seen, GROUND))? })
}

fn part(of: Rect, [left, top, right, bottom]: [f32; 4]) -> Rect {
    Rect::new(of.x + of.w * left, of.y + of.h * top, of.w * (right - left), of.h * (bottom - top))
}

/// 화면의 `rect`에 놓인 영상.
struct Picture<'a> {
    luma: &'a [u8],
    width: usize,
    height: usize,
    stride: usize,
    rect: Rect,
}

impl Picture<'_> {
    /// 화면의 `area`에 고르게 놓은 점들의 평균 밝기 0 ~ 1.
    fn mean(&self, area: Rect) -> Option<f32> {
        const COLUMNS: usize = 24;
        const ROWS: usize = 8;
        let (mut total, mut count) = (0, 0);
        for row in 0..ROWS {
            let y = area.y + area.h * (row as f32 + 0.5) / ROWS as f32;
            let Some(y) = pixel(y - self.rect.y, self.rect.h, self.height) else { continue };
            for column in 0..COLUMNS {
                let x = area.x + area.w * (column as f32 + 0.5) / COLUMNS as f32;
                let Some(x) = pixel(x - self.rect.x, self.rect.w, self.width) else { continue };
                total += u32::from(*self.luma.get(y * self.stride + x)?);
                count += 1;
            }
        }
        (count > 0).then(|| total as f32 / (count * 255) as f32)
    }
}

/// `length`로 늘인 영상에서 `at`만큼 들어간 자리의 px 번호. 영상 밖이면 없다.
fn pixel(at: f32, length: f32, pixels: usize) -> Option<usize> {
    let share = at / length;
    (0.0..1.0).contains(&share).then_some((share * pixels as f32) as usize)
}

#[cfg(test)]
mod tests {
    use super::*;

    const WIDTH: usize = 64;
    const HEIGHT: usize = 40;
    const STRIDE: usize = 80;

    /// 위쪽 `rows`줄만 하얀 영상.
    fn white_top(rows: usize) -> Vec<u8> {
        let mut luma = vec![0; STRIDE * HEIGHT];
        luma[..STRIDE * rows].fill(255);
        luma
    }

    fn picture(luma: &[u8], rect: Rect) -> Picture<'_> {
        Picture { luma, width: WIDTH, height: HEIGHT, stride: STRIDE, rect }
    }

    #[test]
    fn only_the_asked_part_counts() {
        let luma = white_top(10);
        let screen = Rect::new(0.0, 0.0, 640.0, 400.0);
        let picture = picture(&luma, screen);
        assert_eq!(picture.mean(part(screen, SKY)), Some(1.0));
        assert_eq!(picture.mean(part(screen, GROUND)), Some(0.0));
    }

    #[test]
    fn the_part_of_the_picture_above_the_screen_is_ignored() {
        // 광각처럼 두 배로 키워 위쪽 1/4 이 화면 위로 벗어났다.
        let luma = white_top(10);
        let screen = Rect::new(0.0, 0.0, 640.0, 400.0);
        let picture = picture(&luma, Rect::new(-320.0, -200.0, 1280.0, 800.0));
        assert_eq!(picture.mean(part(screen, SKY)), Some(0.0));
    }

    #[test]
    fn a_broken_picture_has_no_brightness() {
        let luma = white_top(10);
        let screen = Rect::new(0.0, 0.0, 640.0, 400.0);
        assert_eq!(picture(&luma[..STRIDE], screen).mean(part(screen, GROUND)), None);
        assert_eq!(picture(&luma, Rect::default()).mean(screen), None);
        assert_eq!(picture(&luma, Rect::new(900.0, 0.0, 640.0, 400.0)).mean(screen), None);
    }
}
