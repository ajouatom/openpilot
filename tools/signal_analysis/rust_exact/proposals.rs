use super::*;
use pixels::{blobs, color, dark, hsv, median, Blob};

fn inferred(cx: f64, cy: f64, diam: i32, c: Color) -> Rect {
    let width = f(4 * diam);
    let half = f(diam.max(3));
    let xc = c.xc();
    Rect::edges(
        (cx - width * xc) as i32,
        (cy - half) as i32,
        (cx + width * (1. - xc)) as i32,
        (cy + half) as i32,
    )
}

impl Frame<'_> {
    pub fn forward(&self) -> Rect {
        Rect::edges(
            (f(self.w) * 0.25) as i32,
            (f(self.h) * 0.08) as i32,
            (f(self.w) * 0.80) as i32,
            (f(self.h) * 0.52) as i32,
        )
    }
    fn contrast(&self, r: Rect, interior: Rect, rows: i32) -> (f64, f64) {
        let mid = median(
            interior
                .coords()
                .map(|(x, y)| self.gray(x, y) as i32)
                .collect(),
        );
        let mut buf = vec![];
        for y in (r.y - 3..r.y).chain(r.bottom()..(r.bottom() + 3).min(rows)) {
            for x in interior.x..interior.right() {
                buf.push(self.gray(x, y) as i32)
            }
        }
        (mid, median(buf) - mid)
    }
    fn housings(&self, forward: bool) -> Result<Vec<Detection>, ()> {
        let end = (f(self.h) * 0.6) as i32;
        let r = if forward {
            self.forward()
        } else {
            Rect::new(0, 0, self.w, end)
        };
        let closed = self.cv.morph(&self.gray, self.w, r, false, 3, 2)?;
        let mut candidates = vec![];
        for threshold in [45, 70, 100, 130] {
            for [bx, by, bw, bh, area] in self.cv.contours(&closed, r, threshold)? {
                let (x, y, w, h) = (bx as i32 + r.x, by as i32 + r.y, bw as i32, bh as i32);
                if forward && (x <= r.x || y <= r.y || x + w >= r.right() || y + h >= r.bottom()) {
                    continue;
                }
                if !(16..=220).contains(&w)
                    || !(4..=65).contains(&h)
                    || !(2.6..=6.8).contains(&(bw / bh))
                {
                    continue;
                }
                if f(x) < f(self.w) * 0.04 || f(x + w) > f(self.w) * 0.96 || y < 3 || y + h >= end {
                    continue;
                }
                let fill = area / (bw * bh);
                if fill < 0.5 {
                    continue;
                }
                let b = Rect::new(x, y, w, h);
                let mut d = self.evidence(b, "detected");
                if d.raw == Unknown || self.contrast(b, b, end).1 < 8. {
                    continue;
                }
                d.quality *= (fill / 0.75).min(1.);
                if d.quality >= 0.25 {
                    candidates.push(d)
                }
            }
        }
        candidates.sort_by(|a, b| b.quality.total_cmp(&a.quality));
        let mut kept: Vec<Detection> = vec![];
        for d in candidates {
            if kept.iter().all(|k| d.rect.overlap(k.rect) < 0.35) {
                kept.push(d)
            }
            if kept.len() == 20 {
                break;
            }
        }
        Ok(kept)
    }
    fn day(&self) -> Result<Vec<Detection>, ()> {
        let r = self.forward();
        let mut val = Vec::with_capacity(r.area() as usize);
        for y in r.y..r.bottom() {
            let start = ((y * self.w + r.x) * 3) as usize;
            for p in self.rgb[start..start + (r.w * 3) as usize].chunks_exact(3) {
                val.push(p[0].max(p[1]).max(p[2]))
            }
        }
        let top = self
            .cv
            .morph(&val, r.w, Rect::new(0, 0, r.w, r.h), true, 15, 15)?;
        let mut red = vec![0u8; val.len()];
        let mut mask = vec![0; val.len()];
        for (i, (&t, &v)) in top.iter().zip(&val).enumerate() {
            if t < 70 || v < 140 {
                continue;
            }
            let (x, y) = (i as i32 % r.w + r.x, i as i32 / r.w + r.y);
            let c = color(hsv(self.pixel(x, y)), self.cfg.green_limit, 140);
            red[i] = (c == Red) as u8;
            mask[i] = (c != Unknown) as u8;
        }
        let mut ids = vec![0; val.len()];
        let mut out = vec![];
        for (j, [x, y, cw, ch, area, cx, cy]) in self
            .cv
            .components(&mask, r, &mut ids)?
            .into_iter()
            .enumerate()
        {
            if !(3.0..=30.).contains(&cw)
                || !(3.0..=25.).contains(&ch)
                || !(5.0..=400.).contains(&area)
                || !(0.55..=1.7).contains(&(cw / ch))
                || area / (cw * ch) < 0.35
            {
                continue;
            }
            let region = Rect::new(x as i32, y as i32, cw as i32, ch as i32);
            let mut count = 0;
            let mut values = vec![];
            for (u, v) in region.coords() {
                let i = (v * r.w + u) as usize;
                if ids[i] == (j + 1) as i32 {
                    count += red[i] as i32
                }
                values.push(val[i]);
            }
            let c = if f(count) >= area * 0.9 {
                Red
            } else if f(count) <= area * 0.1 {
                Green
            } else {
                continue;
            };
            let cut = 95f64.max(*values.iter().max().unwrap() as f64 * 0.85);
            let core = values
                .into_iter()
                .map(|v| (v as f64 >= cut) as u8)
                .collect();
            let Some(k) = blobs(core, region.w, region.h)
                .into_iter()
                .min_by_key(|k: &Blob| std::cmp::Reverse(k.points.len()))
            else {
                continue;
            };
            if !(3..=18).contains(&k.w)
                || !(3..=18).contains(&k.h)
                || !(0.6..=1.6).contains(&(f(k.w) / f(k.h)))
                || k.points.len() as f64 / f(k.w * k.h) < 0.55
            {
                continue;
            }
            let (ux, uy) = (k.x + x + f(r.x), k.y + y + f(r.y));
            if (ux - (cx + f(r.x))).abs() > cw * 0.25 || (uy - (cy + f(r.y))).abs() > ch * 0.25 {
                continue;
            }
            let diam = k.w.max(k.h);
            let b = inferred(ux, uy, diam, c);
            if b.x < 0 || b.y < 3 || b.right() > self.w || b.bottom() + 3 > self.h {
                continue;
            }
            let (l, rr) = if c == Red {
                ((ux + f(diam) * 0.75) as i32, b.right())
            } else {
                (b.x, (ux - f(diam) * 0.75) as i32)
            };
            let interior = Rect::edges(
                l,
                (uy - f(diam) * 0.35) as i32,
                rr,
                (uy + f(diam) * 0.35) as i32 + 1,
            );
            if interior.w <= 0 || interior.h <= 0 {
                continue;
            }
            let (mid, contrast) = self.contrast(b, interior, self.h);
            if contrast < 8. || mid > 80. {
                continue;
            }
            let mut d = self.evidence(b, "day_color_core");
            if d.raw == c && d.quality >= 0.25 {
                d.contrast = Some(contrast);
                out.push(d)
            }
        }
        Ok(out)
    }

    fn ring(&self, cx: f64, cy: f64, diam: i32, end: i32, target: Color) -> (bool, [f64; 4], i32) {
        let d = f(diam);
        let region = Rect::edges(
            ((cx - 1.4 * d) as i32).max(0),
            ((cy - 1.4 * d) as i32).max(0),
            ((cx + 1.4 * d) as i32 + 1).min(self.w),
            ((cy + 1.4 * d) as i32 + 1).min(end),
        );
        let mut count = [0; 4];
        let mut total = [0; 4];
        let mut outside = 0;
        for (x, y) in region.coords() {
            let dx = f(x) - cx;
            let dy = f(y) - cy;
            let dist = dx * dx + dy * dy;
            if dist > d * d && self.gray(x, y) > 180 {
                outside += 1
            }
            if dist < 0.35f64.powi(2) * (d * d) || dist > 1.3f64.powi(2) * (d * d) {
                continue;
            }
            let q = (dx >= 0.) as usize + 2 * (dy >= 0.) as usize;
            total[q] += 1;
            if color(hsv(self.pixel(x, y)), self.cfg.green_limit, 110) == target {
                count[q] += 1
            }
        }
        let ok = f(count.iter().sum()) >= 8f64.max(f(total.iter().sum()) * 0.22);
        (
            ok,
            std::array::from_fn(|i| f(count[i]) / f(total[i])),
            outside,
        )
    }
    fn night(&self) -> Result<Vec<Detection>, ()> {
        let (w, h) = (f(self.w), f(self.h));
        let end = (h * 0.55) as i32;
        let r = Rect::edges(
            ((0.12 * w) as i32 - 38).max(0),
            ((0.08 * h) as i32 - 22).max(0),
            self.w.min((0.88 * w).ceil() as i32 + 38),
            end.min((0.52 * h).ceil() as i32 + 22),
        );
        let mut mask = Vec::with_capacity(r.area() as usize);
        for y in r.y..r.bottom() {
            let start = (y * self.w + r.x) as usize;
            mask.extend(
                self.gray[start..start + r.w as usize]
                    .iter()
                    .map(|&v| (v > 180) as u8),
            );
        }
        let mut out = vec![];
        for [x, y, cw, ch, area, mx, my] in self.cv.components(&mask, r, &mut [])? {
            if !(3.0..=38.).contains(&cw)
                || !(3.0..=22.).contains(&ch)
                || !(7.0..=350.).contains(&area)
                || !(0.4..=3.5).contains(&(cw / ch))
                || area / (cw * ch) < 0.35
            {
                continue;
            }
            let (mut cx, mut cy) = (mx + f(r.x), my + f(r.y));
            if !(cx > 0.12 * w && cx < 0.88 * w && cy > 0.08 * h && cy < 0.52 * h) {
                continue;
            }
            let mut diam = cw.max(ch) as i32;
            let (red, coverage, outside) = self.ring(cx, cy, diam, end, Red);
            let c = if red {
                if !(0.65..=1.55).contains(&(cw / ch)) || area / (cw * ch) < 0.55 {
                    continue;
                }
                let lo = coverage.into_iter().fold(1., f64::min);
                let hi = coverage.into_iter().fold(0., f64::max);
                if lo < 0.4 || hi - lo > 0.45 || f(outside) > area * 0.3 {
                    continue;
                }
                Red
            } else {
                let core = Rect::new(x as i32 + r.x, y as i32 + r.y, cw as i32, ch as i32);
                let [radius, lx, ly] = self.cv.disk(&self.gray, self.w, core, 180)?;
                if radius < 1.5 {
                    continue;
                }
                cx = f(core.x) + lx - 1.;
                cy = f(core.y) + ly - 1.;
                diam = ((2. * radius).round_ties_even() as i32).max(3);
                if !self.ring(cx, cy, diam, end, Green).0 {
                    continue;
                }
                Green
            };
            let b = inferred(cx, cy, diam, c);
            if b.x < 0 || b.y < 0 || b.right() >= self.w || b.bottom() >= end {
                continue;
            }
            let mut d = self.evidence(b, "night_lamp_core");
            if d.raw == c {
                d.diam = Some(diam);
                d.quality = d.quality.max(0.25);
                out.push(d)
            }
        }
        Ok(out)
    }
    pub fn detect(&self) -> Result<Vec<Detection>, ()> {
        let low = dark(&self.gray[..((f(self.h) * 0.55) as i32 * self.w) as usize]);
        let forward = self.cfg.day && !low;
        let mut out = self.housings(forward)?;
        let extra = if forward {
            self.day()?
        } else if low {
            self.night()?
        } else {
            vec![]
        };
        for d in extra {
            if out.len() >= 20 {
                break;
            }
            if out.iter().all(|k| d.rect.overlap(k.rect) < 0.35) {
                out.push(d)
            }
        }
        Ok(out)
    }
}
