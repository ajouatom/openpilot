use super::*;

// RGB8 -> HSV8. Fixed-point reciprocals round to nearest even, including hue wrap.
const fn reciprocals(n: i32) -> [i32; 256] {
    let mut out = [0; 256];
    let mut i = 1;
    while i < 256 {
        let q = n / i;
        let twice = 2 * (n % i);
        out[i as usize] = q + ((twice > i || (twice == i && q % 2 != 0)) as i32);
        i += 1;
    }
    out
}
pub fn hsv([r, g, b]: [i32; 3]) -> [i32; 3] {
    const S: [i32; 256] = reciprocals(255 << 12);
    const H: [i32; 256] = reciprocals(30 << 12);
    let v = r.max(g).max(b);
    let d = v - r.min(g).min(b);
    let sat = (d * S[v as usize] + 2048) >> 12;
    let hue = if v == r {
        g - b
    } else if v == g {
        b - r + 2 * d
    } else {
        r - g + 4 * d
    };
    let mut h = (hue * H[d as usize] + 2048) >> 12;
    if h < 0 {
        h += 180
    }
    [h, sat, v]
}
pub fn color([h, s, v]: [i32; 3], limit: i32, min: i32) -> Color {
    if v < min {
        return Unknown;
    }
    if (h <= 12 || h >= 170) && s >= 90 {
        Red
    } else if (38..=limit).contains(&h) && s >= 65 {
        Green
    } else {
        Unknown
    }
}
fn lerp(lo: f64, hi: f64, frac: f64) -> f64 {
    if frac >= 0.5 {
        hi - (hi - lo) * (1. - frac)
    } else {
        lo + (hi - lo) * frac
    }
}
pub fn percentile(mut data: Vec<i32>, p: f64, scale: f64) -> f64 {
    let pos = f((data.len() - 1) as i32) * p;
    let k = pos as usize;
    let (_, lo, rest) = data.select_nth_unstable(k);
    let a = f(*lo) / scale;
    if pos.fract() == 0. {
        return a;
    }
    let b = f(*rest.iter().min().unwrap()) / scale;
    lerp(a, b, pos.fract())
}
pub fn median(data: Vec<i32>) -> f64 {
    percentile(data, 0.5, 1.)
}
pub fn dark(gray: &[u8]) -> bool {
    let mut hist = [0usize; 256];
    for &v in gray {
        hist[v as usize] += 1
    }
    let rank = 0.7 * ((gray.len() - 1) as f64);
    let mut total = 0;
    let mut low = None;
    for (i, n) in hist.into_iter().enumerate() {
        total += n;
        if total > rank as usize {
            low.get_or_insert(i);
        }
        if total > rank.ceil() as usize {
            return lerp(low.unwrap() as f64, i as f64, rank.fract()) <= 45.;
        }
    }
    false
}
pub struct Blob {
    pub w: i32,
    pub h: i32,
    pub x: f64,
    pub y: f64,
    pub points: Vec<usize>,
}
impl Blob {
    fn compact(&self) -> bool {
        self.points.len() >= 2 && (0.4..=2.5).contains(&(f(self.w) / f(self.h)))
    }
}
// Small 8-connected masks. Scan in 2x2 block order to retain the first maximum on equal areas.
pub fn blobs(mut mask: Vec<u8>, w: i32, h: i32) -> Vec<Blob> {
    let mut out = vec![];
    for by in (0..h).step_by(2) {
        for bx in (0..w).step_by(2) {
            for sy in by..(by + 2).min(h) {
                for sx in bx..(bx + 2).min(w) {
                    let i = (sy * w + sx) as usize;
                    if mask[i] == 0 {
                        continue;
                    }
                    mask[i] = 0;
                    let mut points = vec![i];
                    let mut n = 0;
                    let (mut lx, mut rx, mut ly, mut ry) = (sx, sx, sy, sy);
                    let (mut ax, mut ay) = (0, 0);
                    while n < points.len() {
                        let j = points[n] as i32;
                        n += 1;
                        let (x, y) = (j % w, j / w);
                        lx = lx.min(x);
                        rx = rx.max(x);
                        ly = ly.min(y);
                        ry = ry.max(y);
                        ax += x;
                        ay += y;
                        for v in (y - 1).max(0)..=(y + 1).min(h - 1) {
                            for u in (x - 1).max(0)..=(x + 1).min(w - 1) {
                                let k = (v * w + u) as usize;
                                if mask[k] != 0 {
                                    mask[k] = 0;
                                    points.push(k)
                                }
                            }
                        }
                    }
                    out.push(Blob {
                        w: rx - lx + 1,
                        h: ry - ly + 1,
                        x: f(ax) / n as f64,
                        y: f(ay) / n as f64,
                        points,
                    });
                }
            }
        }
    }
    out
}
impl Frame<'_> {
    pub fn illuminated(&self, b: Rect) -> bool {
        let (w, h) = (f(b.w), f(b.h));
        let mut mask = vec![];
        let mut greens = vec![];
        let mut diffs = vec![];
        let mut housing = vec![];
        let mut base = vec![];
        for (u, v) in b.coords() {
            let (x, y) = (f(u - b.x), f(v - b.y));
            let [r, g, blue] = self.pixel(u, v);
            let row = y >= 0.18 * h && y < 0.82 * h;
            if row && x >= 0.35 * w && x < 0.70 * w {
                housing.push(g);
                base.push(g - r)
            }
            let lit = g >= 70
                && g - r >= 30
                && f(g) >= 0.9 * f(blue)
                && (f(g) >= 0.98 * f(blue) || g - r >= 60);
            mask.push((row && x >= 0.70 * w && x < 0.97 * w && lit) as u8);
            greens.push(g);
            diffs.push(g - r);
        }
        if housing.is_empty() {
            return false;
        }
        let (bg, delta) = (median(housing), median(base));
        blobs(mask, b.w, b.h).iter().any(|k| {
            let peak = |a: &[i32]| percentile(k.points.iter().map(|&i| a[i]).collect(), 0.8, 1.);
            k.compact() && peak(&greens) - bg >= 18. && peak(&diffs) - delta >= 12.
        })
    }
    pub fn evidence(&self, b: Rect, source: &'static str) -> Detection {
        let (w, h) = (f(b.w), f(b.h));
        let pixels: Vec<_> = b.coords().map(|(x, y)| hsv(self.pixel(x, y))).collect();
        let mut peaks = [0.; 4];
        for (j, target) in [Red, Green].into_iter().enumerate() {
            let xc = target.xc();
            let mask: Vec<_> = b
                .coords()
                .zip(&pixels)
                .map(|((u, v), &a)| {
                    let (x, y) = (f(u - b.x), f(v - b.y));
                    (x >= (xc - 0.13) * w
                        && x <= (xc + 0.13) * w
                        && y >= 0.15 * h
                        && y <= 0.85 * h
                        && color(a, self.cfg.green_limit, 95) == target) as u8
                })
                .collect();
            if mask.iter().filter(|&&v| v != 0).take(2).count() < 2 {
                continue;
            }
            let mut best = 0.0f64;
            for k in blobs(mask, b.w, b.h) {
                if !k.compact() {
                    continue;
                }
                let pos = (1. - (k.x / w - xc).abs() / 0.22).max(0.)
                    * (1. - (k.y / h - 0.5).abs() / 0.6).max(0.);
                let strength =
                    percentile(k.points.iter().map(|&i| pixels[i][2]).collect(), 0.8, 1.) / 255.;
                best = best
                    .max(pos * strength * (k.points.len() as f64 / (h * h * 0.12).max(2.)).min(1.));
            }
            peaks[j] = best;
        }
        let (r, g) = (peaks[0], peaks[1]);
        let raw = if r >= 0.18 && g < 0.12 {
            Red
        } else if g >= 0.18 && r < 0.12 {
            Green
        } else {
            Unknown
        };
        if raw != Unknown || source == "causal_template" {
            let gray: Vec<_> = b.coords().map(|(x, y)| self.gray(x, y) as i32).collect();
            let mid = percentile(gray.clone(), 0.5, 255.);
            for (j, xc) in [0.125, 0.875].into_iter().enumerate() {
                let samples = b
                    .coords()
                    .zip(&gray)
                    .filter_map(|((u, v), &val)| {
                        let x = f(u - b.x) + 0.5 - xc * w;
                        let y = f(v - b.y) + 0.5 - 0.5 * h;
                        (x * x + y * y <= (0.32 * h).max(1.).powi(2)).then_some(val)
                    })
                    .collect();
                peaks[j + 2] = (percentile(samples, 0.85, 255.) - mid).max(0.);
            }
        }
        Detection {
            rect: b,
            raw,
            quality: r.max(g),
            source,
            peaks,
            ..Default::default()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn corners() {
        assert_eq!(hsv([255, 0, 0]), [0, 255, 255]);
        assert_eq!(hsv([0, 255, 255]), [90, 255, 255]);
        assert_eq!(hsv([123; 3]), [0, 0, 123]);
    }
    #[test]
    fn dark_boundary() {
        assert!(dark(&[45; 100]));
        assert!(!dark(&[46; 100]));
        assert!(!dark(&[45, 46]));
    }
    #[test]
    fn diagonal() {
        let a = blobs(vec![1, 0, 0, 1], 2, 2);
        assert_eq!(a.len(), 1);
        assert_eq!(a[0].x, 0.5);
    }
}
