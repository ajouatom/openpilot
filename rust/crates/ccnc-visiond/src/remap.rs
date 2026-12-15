//! Wide side view: OpenCV-compatible `cv2.remap(img, mx, my, INTER_LINEAR, borderValue=0)`.

use crate::pre::Img;

pub struct Map {
    pub w: usize,
    pub h: usize,
    pub mx: Vec<f32>,
    pub my: Vec<f32>,
}

pub fn remap_linear(src: &Img, m: &Map) -> Img {
    let (sw, sh) = (src.w as i64, src.h as i64);
    let mut data = vec![0u8; m.w * m.h * 3];
    for i in 0..m.w * m.h {
        let (x, y) = (m.mx[i], m.my[i]);
        let (x0, y0) = (x.floor(), y.floor());
        let (fx, fy) = (x - x0, y - y0);
        let (sx, sy) = (x0 as i64, y0 as i64);
        let px = |x: i64, y: i64, c: usize| -> f32 {
            if x >= 0 && y >= 0 && x < sw && y < sh {
                src.data[((y * sw + x) * 3) as usize + c] as f32
            } else {
                0.0
            }
        };
        for c in 0..3 {
            let (p00, p01, p10, p11) = (
                px(sx, sy, c),
                px(sx + 1, sy, c),
                px(sx, sy + 1, c),
                px(sx + 1, sy + 1, c),
            );
            let t = p00 + (p01 - p00) * fx;
            let b = p10 + (p11 - p10) * fx;
            let v = t + (b - t) * fy;
            data[i * 3 + c] = v.round_ties_even().clamp(0.0, 255.0) as u8;
        }
    }
    Img {
        w: m.w,
        h: m.h,
        data,
    }
}
