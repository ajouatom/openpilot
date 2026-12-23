use super::Area;
use crate::panel::Mount;

/// 카메라 plane 에 줄 값. 원본에서 잘라 낼 곳과 패널에 놓을 곳.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Placement {
    /// 원본 px 의 x, y, 폭, 높이
    pub source: [u32; 4],
    /// 패널 px 의 x, y, 폭, 높이
    pub panel: [i32; 4],
    /// 회전기가 내놓는 폭과 높이
    pub rotated: [u32; 2],
}

/// 회전기의 축소는 2의 거듭제곱이고, 이보다 더 줄여야 하면 plane 으로 걸지 않는다.
const MAX_SHRINK: u32 = 8;

/// 원본 px 로 이만큼은 오차로 본다.
const SLACK: f32 = 0.01;

/// 보이는 부분이 없거나 너무 작게 줄여야 하면 `None`.
pub fn place(frame: [u32; 2], video: Area, clip: Area, screen: [i32; 2], mount: Mount) -> Option<Placement> {
    let across = Span::visible([video.x, video.w], [clip.x, clip.w], screen[0], frame[0])?;
    let down = Span::visible([video.y, video.h], [clip.y, clip.h], screen[1], frame[1])?;
    let shrink = across.shrink().max(down.shrink());
    if shrink > MAX_SHRINK {
        return None;
    }
    let ([x, w], [y, h]) = (across.source(shrink)?, down.source(shrink)?);
    let seen = [across.start, down.start, across.length, down.length];
    Some(Placement {
        source: [x, y, w, h],
        panel: mount.to_panel(seen, screen),
        rotated: [h / shrink, w / shrink],
    })
}

/// 한 축에서 보이는 곳.
struct Span {
    /// 화면 px
    start: i32,
    length: i32,
    /// 그 자리에 해당하는 원본의 시작과 끝
    from: f32,
    to: f32,
    /// 원본의 길이
    limit: u32,
}

impl Span {
    fn visible(video: [f32; 2], clip: [f32; 2], screen: i32, limit: u32) -> Option<Self> {
        let start = video[0].max(clip[0]).round().max(0.0) as i32;
        let end = ((video[0] + video[1]).min(clip[0] + clip[1]).round() as i32).min(screen);
        if end <= start || video[1] <= 0.0 {
            return None;
        }
        let source = |at: i32| ((at as f32 - video[0]) / video[1] * limit as f32).clamp(0.0, limit as f32);
        Some(Self { start, length: end - start, from: source(start), to: source(end), limit })
    }

    /// 회전기가 줄일 배수. 이 패널에서는 회전한 뒤 1.1배 이상 줄이는 것이 거절된다(`sde_plane_rot_atomic_check`).
    fn shrink(&self) -> u32 {
        let ratio = (self.to - self.from) / self.length as f32;
        let mut shrink = 1;
        while shrink <= MAX_SHRINK && ratio / shrink as f32 >= 1.05 {
            shrink *= 2;
        }
        shrink
    }

    /// 원본의 시작과 길이. 색이 두 px 에 하나라 짝수여야 하고, 줄인 뒤에도 짝수여야 한다. 모자라지 않게 바깥으로 맞춘다.
    fn source(&self, shrink: u32) -> Option<[u32; 2]> {
        let step = 2 * shrink;
        // 소수 오차로 한 칸을 더 잡으면 그림이 눌린다.
        let from = (self.from + SLACK) as u32 / step * step;
        let to = ((self.to - SLACK).ceil() as u32).next_multiple_of(step).min(self.limit / step * step);
        (to > from).then(|| [from, to - from])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const C3: [i32; 2] = [2160, 1080];

    fn area(x: f32, y: f32, w: f32, h: f32) -> Area {
        Area { x, y, w, h }
    }

    #[test]
    fn an_enlarged_video_is_cropped_to_the_screen() {
        // 1928 x 1208 을 1.2 배로, 위아래와 옆이 넘치게
        let video = area(-76.8, -184.8, 2313.6, 1449.6);
        let placed =
            place([1928, 1208], video, area(0.0, 0.0, 2160.0, 1080.0), C3, Mount::Clockwise).unwrap();
        assert_eq!(placed.source, [64, 154, 1800, 900]);
        assert_eq!(placed.panel, [0, 0, 1080, 2160]);
        assert_eq!(placed.rotated, [900, 1800]);
    }

    #[test]
    fn the_sidebar_leaves_a_narrower_road() {
        let full = area(0.0, 0.0, 2160.0, 1080.0);
        let clip = area(300.0, 0.0, 1860.0, 1080.0);
        let right = place([1080, 540], full, clip, C3, Mount::Clockwise).unwrap();
        assert_eq!((right.source, right.panel), ([150, 0, 930, 540], [0, 300, 1080, 1860]));
        let left = place([1080, 540], full, clip, C3, Mount::Counterclockwise).unwrap();
        assert_eq!((left.source, left.panel), ([150, 0, 930, 540], [0, 0, 1080, 1860]));
    }

    #[test]
    fn a_small_panel_shrinks_in_the_rotator_first() {
        // C4: 1344 x 760 → 536 x 303
        let video = area(0.0, -31.0, 536.0, 303.0);
        let clip = area(0.0, 0.0, 536.0, 240.0);
        let placed = place([1344, 760], video, clip, [536, 240], Mount::Counterclockwise).unwrap();
        assert_eq!(placed.panel, [0, 0, 240, 536]);
        let [_, _, w, h] = placed.source;
        assert_eq!(placed.rotated, [h / 4, w / 4]);
        for (rotated, shown) in placed.rotated.into_iter().zip([240, 536]) {
            assert_eq!(rotated % 2, 0);
            assert!(rotated * 10 < shown * 11, "{rotated} → {shown}");
        }
    }

    #[test]
    fn the_source_stays_inside_the_frame() {
        for width in 500..560 {
            let video = area(-3.3, 0.0, width as f32, 270.0);
            let placed =
                place([1926, 1208], video, area(0.0, 0.0, 536.0, 240.0), [536, 240], Mount::Clockwise)
                    .unwrap();
            let [x, y, w, h] = placed.source;
            assert!(x + w <= 1926 && y + h <= 1208, "{placed:?}");
            assert!([x, y, w, h].iter().all(|v| v % 2 == 0));
        }
    }

    #[test]
    fn nothing_to_show_is_not_placed() {
        let screen = area(0.0, 0.0, 2160.0, 1080.0);
        let away = area(3000.0, 0.0, 100.0, 100.0);
        assert_eq!(place([1928, 1208], away, screen, C3, Mount::Clockwise), None);
        assert_eq!(place([1928, 1208], area(0.0, 0.0, 0.0, 0.0), screen, C3, Mount::Clockwise), None);
        let tiny = area(0.0, 0.0, 60.0, 40.0);
        assert_eq!(place([1928, 1208], tiny, screen, C3, Mount::Clockwise), None);
    }
}
