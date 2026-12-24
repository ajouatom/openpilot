use scene::CameraView;

use super::{Bounds, Canvas};
use crate::Nv12;

const LEVELS: usize = 1024;

/// 카메라 영상을 까는 단계. 밝기 곡선은 바뀔 때만 다시 만든다.
#[derive(Default)]
pub(super) struct CameraPass {
    curve: Vec<u8>,
    curve_for: [f32; 4],
}

/// 화면 px 하나가 영상에서 읽는 두 칸과 섞는 비율.
#[derive(Clone, Copy)]
struct Sample {
    first: usize,
    second: usize,
    k: f32,
}

impl CameraPass {
    pub fn draw(&mut self, view: &CameraView, frame: Nv12<'_>, whole: Bounds, canvas: &mut Canvas) {
        self.prepare_curve(view);
        let area = Bounds::of(view.clip, whole);
        let (rect, w, h) = (view.rect, frame.width, frame.height);
        let samples = |from: i32, to: i32, start: f32, length: f32, size: usize| -> Vec<Sample> {
            let last = (size - 1) as f32;
            (from..to)
                .map(|at| {
                    let at = ((at as f32 + 0.5 - start) / length * size as f32 - 0.5).clamp(0.0, last);
                    let first = at as usize;
                    Sample { first, second: (first + 1).min(size - 1), k: at.fract() }
                })
                .collect()
        };
        let columns = samples(area.left, area.right, rect.x, rect.w, w);
        let color_columns = samples(area.left, area.right, rect.x, rect.w, w / 2);
        let rows = samples(area.top, area.bottom, rect.y, rect.h, h);
        let color_rows = samples(area.top, area.bottom, rect.y, rect.h, h / 2);
        for (y, (row, color_row)) in rows.iter().zip(&color_rows).enumerate() {
            let line = |plane, row| -> &[u8] {
                let plane: &[u8] = plane;
                &plane[row * frame.stride..][..frame.stride]
            };
            let (y0, y1) = (line(frame.y, row.first), line(frame.y, row.second));
            let (c0, c1) = (line(frame.uv, color_row.first), line(frame.uv, color_row.second));
            let target = &mut canvas.row(area.top as usize + y)[area.left as usize..];
            for ((pixel, at), color_at) in target.iter_mut().zip(&columns).zip(&color_columns) {
                let read = |a: &[u8], b: &[u8], at: &Sample, k: f32, step: usize, offset: usize| {
                    let (i, j) = (at.first * step + offset, at.second * step + offset);
                    let top = a[i] as f32 * (1.0 - at.k) + a[j] as f32 * at.k;
                    let bottom = b[i] as f32 * (1.0 - at.k) + b[j] as f32 * at.k;
                    (top * (1.0 - k) + bottom * k) / 255.0
                };
                let luma = read(y0, y1, at, row.k, 1, 0);
                let cb = read(c0, c1, color_at, color_row.k, 2, 0) - 128.0 / 255.0;
                let cr = read(c0, c1, color_at, color_row.k, 2, 1) - 128.0 / 255.0;
                let [r, g, b] = self.graded(
                    [luma + 1.402 * cr, luma - 0.344136 * cb - 0.714136 * cr, luma + 1.772 * cb],
                    view.saturation,
                );
                *pixel = [r, g, b, 255];
            }
        }
    }

    fn graded(&self, color: [f32; 3], saturation: f32) -> [u8; 3] {
        let color = color.map(|v| v.clamp(0.0, 1.0));
        let gray = color[0] * 0.299 + color[1] * 0.587 + color[2] * 0.114;
        color.map(|v| {
            let v = (gray + (v - gray) * saturation).clamp(0.0, 1.0);
            self.curve[(v * (LEVELS - 1) as f32 + 0.5) as usize]
        })
    }

    fn prepare_curve(&mut self, view: &CameraView) {
        let wanted = [view.contrast, view.offset, view.gamma, view.brightness];
        if self.curve_for == wanted && !self.curve.is_empty() {
            return;
        }
        self.curve_for = wanted;
        self.curve.clear();
        self.curve.extend((0..LEVELS).map(|i| {
            let v = i as f32 / (LEVELS - 1) as f32 * view.contrast + view.offset;
            (v.clamp(0.0, 1.0).powf(view.gamma) * view.brightness * 255.0 + 0.5) as u8
        }));
    }
}
