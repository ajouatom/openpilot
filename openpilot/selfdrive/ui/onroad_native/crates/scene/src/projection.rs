//! 도로 좌표를 화면 좌표로 바꾼다. openpilot 의 계산을 그대로 옮긴 것이다.
//!   selfdrive/ui/onroad/augmented_road_view.py  _calc_frame_matrix
//!   selfdrive/ui/onroad/model_renderer.py       _map_to_screen
//!   selfdrive/ui/onroad/path_geometry.py        project_path
//!   common/transformations/{camera,orientation}.py

use crate::{Point, Rect};

type Matrix = [[f64; 3]; 3];

fn multiply(a: Matrix, b: Matrix) -> Matrix {
    a.map(|row| [0, 1, 2].map(|c| row[0] * b[0][c] + row[1] * b[1][c] + row[2] * b[2][c]))
}

/// Rz(yaw) · Ry(pitch) · Rx(roll)
fn rotation([roll, pitch, yaw]: [f64; 3]) -> Matrix {
    let ((sx, cx), (sy, cy), (sz, cz)) = (roll.sin_cos(), pitch.sin_cos(), yaw.sin_cos());
    let rx = [[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]];
    let ry = [[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]];
    let rz = [[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]];
    multiply(rz, multiply(ry, rx))
}

/// 차 기준(앞·오른쪽·아래) → 카메라 기준(오른쪽·아래·앞)
const VIEW_FROM_DEVICE: Matrix = [[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]];

/// 카메라 영상의 크기와 초점 거리(px).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lens {
    pub width: f64,
    pub height: f64,
    pub focal: f64,
}

/// 영상을 어떻게 놓을지.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct View {
    pub lens: Lens,
    pub zoom: f64,
    /// 소실점을 더 내리는 양
    pub shift_y: f64,
    pub content: Rect,
    /// 영상 가장자리가 `content` 안으로 들어오지 않게 남기는 폭
    pub margin: f64,
    pub rpy: [f32; 3],
    /// 광각 카메라일 때만
    pub wide_from_device: Option<[f32; 3]>,
}

/// 화면 밖으로 이만큼까지는 그릴 점으로 친다
const OUTSIDE: f32 = 500.0;

#[derive(Clone, Copy, Debug)]
pub struct RoadProjection {
    matrix: [[f32; 3]; 3],
    video: Rect,
    content: Rect,
    /// 이 밖의 점은 버린다
    near: Rect,
}

impl RoadProjection {
    pub fn new(view: View) -> Self {
        let Lens { width, height, focal } = view.lens;
        let zoom = view.zoom;
        let mut calibration = rotation(view.rpy.map(f64::from));
        if let Some(wide) = view.wide_from_device {
            calibration = multiply(rotation(wide.map(f64::from)), calibration);
        }
        let (cx, cy) = (width / 2.0, height / 2.0);
        let intrinsic = [[focal, 0.0, cx], [0.0, focal, cy], [0.0, 0.0, 1.0]];
        let transform = multiply(intrinsic, multiply(VIEW_FROM_DEVICE, calibration));

        let content = view.content;
        let [x, y, w, h] = [content.x, content.y, content.w, content.h].map(f64::from);
        let vanish = transform.map(|row| row[0] * 1000.0);
        let (mut offset_x, mut offset_y) = (0.0, 0.0);
        if vanish[2].abs() > 1e-6 {
            offset_x = clip_offset((vanish[0] / vanish[2] - cx) * zoom, cx * zoom - w / 2.0 - view.margin);
            offset_y = clip_offset(
                (vanish[1] / vanish[2] - cy) * zoom + view.shift_y,
                cy * zoom - h / 2.0 - view.margin,
            );
        }
        let left = w / 2.0 + x - offset_x - cx * zoom;
        let top = h / 2.0 + y - offset_y - cy * zoom;
        let matrix = multiply([[zoom, 0.0, left], [0.0, zoom, top], [0.0, 0.0, 1.0]], transform);
        Self {
            matrix: matrix.map(|row| row.map(|v| v as f32)),
            video: Rect::new(left as f32, top as f32, (width * zoom) as f32, (height * zoom) as f32),
            content,
            near: content.grown(OUTSIDE),
        }
    }

    /// 도로 그림이 놓이는 자리.
    pub fn content(&self) -> Rect {
        self.content
    }

    /// 카메라 영상을 놓을 자리. 도로 그림과 배율이 같아서 선이 영상 속 길에 그대로 얹힌다.
    ///
    /// openpilot 의 C3 화면은 영상만 테두리 폭만큼 더 키워서 아래로 갈수록 선과 어긋난다. 그것은 따라 하지 않는다.
    pub fn video_rect(&self) -> Rect {
        self.video
    }

    /// 화면 밖이어도 그대로 돌려준다. 카메라 뒤쪽 점이면 `None`
    #[inline]
    pub fn project(&self, x: f32, y: f32, z: f32) -> Option<Point> {
        let m = &self.matrix;
        let depth = m[2][0] * x + m[2][1] * y + m[2][2] * z;
        if !depth.is_finite() || depth < 1e-6 {
            return None;
        }
        Some(Point::new(
            (m[0][0] * x + m[0][1] * y + m[0][2] * z) / depth,
            (m[1][0] * x + m[1][1] * y + m[1][2] * z) / depth,
        ))
    }

    /// 화면에서 너무 먼 점은 버린다.
    #[inline]
    pub fn visible(&self, x: f32, y: f32, z: f32) -> Option<Point> {
        self.project(x, y, z).filter(|p| {
            let c = &self.near;
            p.x >= c.x && p.x <= c.right() && p.y >= c.y && p.y <= c.bottom()
        })
    }
}

/// 한계가 음수면 openpilot(numpy.clip)과 같이 늘 한계값이 된다.
fn clip_offset(value: f64, limit: f64) -> f64 {
    if limit < 0.0 { limit } else { value.clamp(-limit, limit) }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn level() -> RoadProjection {
        RoadProjection::new(View {
            lens: Lens { width: 1928.0, height: 1208.0, focal: 2648.0 },
            zoom: 1.1,
            shift_y: 0.0,
            content: Rect::new(30.0, 30.0, 2100.0, 1020.0),
            margin: 5.0,
            rpy: [0.0; 3],
            wide_from_device: None,
        })
    }

    #[test]
    fn straight_ahead_is_the_middle() {
        let p = level().project(1000.0, 0.0, 0.0).unwrap();
        assert!((p.x - 1080.0).abs() < 0.1 && (p.y - 540.0).abs() < 0.1);
    }

    #[test]
    fn right_is_right_and_ground_is_below() {
        let p = level().project(20.0, 2.0, 1.22).unwrap();
        assert!(p.x > 1080.0 && p.y > 540.0);
    }

    #[test]
    fn the_road_lies_on_the_video() {
        let projection = level();
        let video = projection.video_rect();
        for (x, y) in [(7.0, -1.8), (12.0, 1.8), (60.0, 0.0)] {
            let p = projection.project(x, y, 1.22).unwrap();
            let pixel = ((p.x - video.x) / video.w * 1928.0, (p.y - video.y) / video.h * 1208.0);
            let seen = (964.0 + 2648.0 * y / x, 604.0 + 2648.0 * 1.22 / x);
            assert!((pixel.0 - seen.0).abs() < 0.1 && (pixel.1 - seen.1).abs() < 0.1, "{pixel:?} {seen:?}");
        }
    }

    #[test]
    fn far_outside_points_are_dropped() {
        assert!(level().visible(1.0, 3.0, 1.22).is_none());
        assert!(level().visible(30.0, 3.0, 1.22).is_some());
    }
}
