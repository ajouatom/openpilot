//! Local dim-lamp check. A geometry match alone never supplies a color vote.
use super::temporal::{Track, VISIBLE};
use super::*;

#[derive(Default)]
pub struct Dim {
    reference: Option<(Rect, f64, i32)>,
    streak: Option<(f64, f64, f64, f64, u32)>,
}

fn usable(b: Rect) -> bool {
    (24..=180).contains(&b.w) && (9..=48).contains(&b.h) && (2.6..=5.5).contains(&(f(b.w) / f(b.h)))
}
fn portion(b: Rect, left: f64, right: f64) -> Rect {
    Rect::edges(
        b.x + (left * f(b.w)).ceil() as i32,
        b.y + (f(b.h) * 0.18).ceil() as i32,
        b.x + (right * f(b.w)) as i32,
        b.bottom() - (f(b.h) * 0.18).ceil() as i32,
    )
}
fn red_pixels(frame: &Frame, b: Rect) -> usize {
    portion(b, 0.02, 0.30)
        .coords()
        .filter(|&(x, y)| {
            let [r, g, blue] = frame.pixel(x, y);
            r >= 70 && r - g >= 30 && r - blue >= 25
        })
        .count()
}
fn off_level(frame: &Frame, b: Rect) -> i32 {
    let samples = portion(b, 0.72, 0.96)
        .coords()
        .map(|(x, y)| frame.pixel(x, y)[1])
        .collect();
    pixels::percentile(samples, 0.8, 1.).ceil() as i32
}

// Search the interior of the last lamp only, away from cyan sky at the edges.
// Compare against both the current housing and the same lamp when it was dark.
fn light(frame: &Frame, b: Rect, off: i32) -> Option<(f64, f64)> {
    let middle = portion(b, 0.30, 0.65);
    let housing = pixels::median(middle.coords().map(|(x, y)| frame.pixel(x, y)[1]).collect());
    if housing > 70. {
        return None;
    }
    let region = portion(b, 0.68, 0.97);
    let mut mask = Vec::with_capacity(region.area() as usize);
    let min_g = 50.max(off + 18).max(housing.ceil() as i32 + 20);
    for (x, y) in region.coords() {
        let [r, g, blue] = frame.pixel(x, y);
        mask.push((g >= min_g && g - r >= 35 && g - blue >= 8 && 2 * r < g) as u8);
    }
    let mut point = None;
    for blob in pixels::blobs(mask, region.w, region.h) {
        let area = blob.points.len() as i32;
        if area < 6.max(b.h * b.h / 18)
            || area * 2 < blob.w * blob.h
            || blob.w < 3
            || blob.h < 3
            || !(0.55..=1.8).contains(&(f(blob.w) / f(blob.h)))
        {
            continue;
        }
        let x = f(region.x - b.x) + blob.x;
        let y = f(region.y - b.y) + blob.y;
        if !(0.74..=0.91).contains(&(x / f(b.w))) || !(0.30..=0.70).contains(&(y / f(b.h))) {
            continue;
        }
        if blob.points.iter().any(|&i| {
            let u = i as i32 % region.w;
            let v = i as i32 / region.w;
            u == 0 || u == region.w - 1 || v == 0 || v == region.h - 1
        }) {
            continue;
        }
        if point.is_some() {
            return None;
        }
        point = Some((x + f(b.x), y + f(b.y)));
    }
    point
}

impl Dim {
    fn observe(
        &mut self,
        ts: f64,
        frame: &Frame,
        d: &Detection,
        red: bool,
        conflict: bool,
    ) -> bool {
        let b = d.rect;
        if !usable(b) || d.rejected.is_some() {
            *self = Self::default();
            return false;
        }
        if d.raw == Red {
            *self = Self::default();
            if red && d.peaks[0] >= 0.20 && red_pixels(frame, b) >= 6 {
                let level = off_level(frame, b);
                if level <= 65 {
                    self.reference = Some((b, ts, level))
                }
            }
            return false;
        }
        let previous = self.streak.take();
        let Some((origin, when, off)) = self.reference else {
            return false;
        };
        if conflict
            || d.raw != Unknown
            || d.source != "causal_template"
            || d.score.unwrap_or(0.) < 0.95
            || d.peaks[0] >= 0.05
            || origin.overlap(b) < 0.80
            || red_pixels(frame, b) >= 2
            || ts <= when
            || ts - when > 2.0
        {
            self.reference = None;
            return false;
        }
        let Some((x, y)) = light(frame, b, off) else {
            return false;
        };
        let (start, count) = match previous {
            Some((first, last, px, py, n))
                if ts > last
                    && ts - last <= 0.21
                    && (px - x).abs() <= 2.
                    && (py - y).abs() <= 2. =>
            {
                (first, n + 1)
            }
            _ if ts - when <= 0.35 => (ts, 1),
            _ => return false,
        };
        self.streak = Some((start, ts, x, y, count));
        count >= 3 && ts - start >= 0.095 - 1e-6
    }
}

pub fn apply(ts: f64, frame: &Frame, tracks: &mut [Track], enabled: bool) {
    // An old red can remain visible briefly after the lamp turns off.
    // Count current pixels during that hold, but never replace a visible red.
    let conflict = tracks.iter().any(|t| t.last == ts && t.pending == Red);
    let holding = tracks
        .iter()
        .any(|t| ts - t.last <= VISIBLE && t.state == Red);
    for t in tracks {
        if !enabled || t.last != ts || !t.seen_red {
            t.dim = Dim::default();
        } else if t
            .dim
            .observe(ts, frame, &t.evidence, t.state == Red, conflict)
            && t.state == Unknown
            && !holding
            && t.supplement.is_none()
        {
            t.supplement = Some("dim_green");
        }
    }
}
