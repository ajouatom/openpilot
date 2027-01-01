//! Optional causal checks for the offline experiment. Never change an ID or
//! give a synthetic red vote to the ordinary tracker.
use super::temporal::Track;
use super::*;
use std::collections::VecDeque;

#[derive(Clone, Copy)]
struct Spot {
    x: i32,
    y: i32,
    d: i32,
}

impl Spot {
    fn near(self, b: Self) -> bool {
        let tol = 2.max(self.d.min(b.d) / 3);
        (self.x - b.x).abs() <= tol
            && (self.y - b.y).abs() <= tol
            && 3 * self.d <= 4 * b.d
            && 3 * b.d <= 4 * self.d
    }
    fn square(self) -> Rect {
        let h = (self.d / 4).max(1);
        Rect::new(self.x - h, self.y - h, 2 * h + 1, 2 * h + 1)
    }
    fn from(t: &Track) -> Option<Self> {
        let b = t.evidence.rect;
        if t.evidence.source == "causal_template" || t.evidence.quality < 0.55 {
            return None;
        }
        let d = (b.h / 2).min((b.w + 2) / 4);
        if !(4..=18).contains(&d) {
            return None;
        }
        Some(Self {
            x: b.right() - (b.w + 4) / 8,
            y: b.y + b.h / 2,
            d,
        })
    }
}
struct Image {
    ts: f64,
    roi: Rect,
    rgb: Vec<u8>,
}
impl Image {
    fn pixel(&self, x: i32, y: i32) -> [i32; 3] {
        let i = ((y - self.roi.y) * self.roi.w + x - self.roi.x) as usize * 3;
        [
            self.rgb[i] as i32,
            self.rgb[i + 1] as i32,
            self.rgb[i + 2] as i32,
        ]
    }
    // A red halo must contain real red, even if the saturated center looks yellow.
    // Reject an already illuminated green lamp or more than one plausible red.
    fn prior(&self, g: Spot) -> Option<Spot> {
        let Spot { x, y, d } = g;
        let scan = Rect::edges(x - 6 * d, y - d, x - d, y + d + 1);
        if !self.roi.contains(scan.x, scan.y) || !self.roi.contains(x + d, y + d) {
            return None;
        }
        if mean(g, |x, y| self.pixel(x, y))[1] > 145 {
            return None;
        }
        let mut mask = Vec::with_capacity(scan.area() as usize);
        let mut red = vec![];
        for (u, v) in scan.coords() {
            let [h, s, val] = pixels::hsv(self.pixel(u, v));
            mask.push(((h <= 28 || h >= 170) && s >= 75 && val >= 155) as u8);
            red.push((h <= 12 || h >= 170) && s >= 90);
        }
        let mut found = None;
        for b in pixels::blobs(mask, scan.w, scan.h) {
            let area = b.points.len() as i32;
            if 4 * area < d * d
                || area > 2 * d * d
                || 2 * b.w < b.h
                || 2 * b.h < b.w
                || area * 3 < b.w * b.h
            {
                continue;
            }
            if b.points.iter().filter(|&&i| red[i]).count() as i32 * 6 < d * d {
                continue;
            }
            let r = Spot {
                x: scan.x + b.x.round() as i32,
                y: scan.y + b.y.round() as i32,
                d,
            };
            if (r.y - y).abs() * 3 > 2 * d || (x - r.x) * 10 < 21 * d || (x - r.x) * 10 > 47 * d {
                continue;
            }
            if !self.roi.contains(r.x - d / 2, r.y - d / 2)
                || !self.roi.contains(r.x + d / 2, r.y + d / 2)
                || found.is_some()
            {
                return None;
            }
            if mean(r, |x, y| self.pixel(x, y))[0] < 180 {
                return None;
            }
            // A dark span must already join both lamps before the change.
            if !bar(r, g, |x, y| self.pixel(x, y)) {
                return None;
            }
            found = Some(r);
        }
        found
    }
}
fn mean(s: Spot, read: impl Fn(i32, i32) -> [i32; 3]) -> [i32; 3] {
    let rect = s.square();
    let mut sums = [0; 3];
    for (x, y) in rect.coords() {
        let p = read(x, y);
        for i in 0..3 {
            sums[i] += p[i]
        }
    }
    sums.map(|v| v / rect.area())
}
fn bar(r: Spot, g: Spot, read: impl Fn(i32, i32) -> [i32; 3]) -> bool {
    (2..=8)
        .filter(|&i| {
            let p = read(r.x + (g.x - r.x) * i / 10, r.y + (g.y - r.y) * i / 10);
            p.iter().sum::<i32>() <= 3 * 130
        })
        .count()
        >= 5
}
#[derive(Clone, Copy)]
struct Switch {
    green: Spot,
    red: Option<Spot>,
    id: u64,
    armed: f64,
    start: f64,
    count: u32,
}
#[derive(Default)]
pub struct Guard {
    history: VecDeque<Image>,
    pending: Vec<Switch>,
    last: Option<f64>,
}
impl Guard {
    fn remember(&mut self, ts: f64, frame: &Frame) {
        // Cap the cache at six forward crops, including during high-rate replays.
        let roi = frame.forward();
        let mut rgb = if self.history.len() == 6 {
            self.history.pop_front().unwrap().rgb
        } else {
            Vec::new()
        };
        rgb.clear();
        for y in roi.y..roi.bottom() {
            let start = ((y * frame.w + roi.x) * 3) as usize;
            rgb.extend_from_slice(&frame.rgb[start..start + roi.w as usize * 3]);
        }
        self.history.push_back(Image { ts, roi, rgb });
    }
    fn recover(&self, ts: f64, g: Spot) -> Option<Spot> {
        let mut newest: Option<Spot> = None;
        let mut count = 0;
        let mut last = 0.;
        for im in self.history.iter().rev() {
            if ts - im.ts > 0.65 {
                break;
            }
            let Some(r) = im.prior(g) else {
                // Allow one blank switching image before the first red observation.
                if count == 0 && self.history.back().is_some_and(|b| b.ts == im.ts) {
                    continue;
                }
                break;
            };
            if let Some(a) = newest {
                if !a.near(r) {
                    return None;
                }
            } else {
                if ts - im.ts > 0.25 {
                    return None;
                }
                newest = Some(r);
                last = im.ts;
            }
            count += 1;
            if count >= 3 && last - im.ts >= 0.095 {
                return newest;
            }
        }
        None
    }
    fn valid(frame: &Frame, g: Spot, r: Spot) -> bool {
        let p = mean(r, |x, y| frame.pixel(x, y));
        let q = mean(g, |x, y| frame.pixel(x, y));
        p[0] < 135
            && p[0] - p[1] < 30
            && q[1] >= 160
            && q[1] - q[0] >= 55
            && (2..=5).all(|i| {
                let a = frame.pixel(r.x + (g.x - r.x) * i / 10, r.y + (g.y - r.y) * i / 10);
                a.iter().sum::<i32>() < 3 * 140
            })
    }
    pub fn apply(&mut self, ts: f64, frame: &Frame, tracks: &mut [Track], allow: bool) {
        let cfg = frame.cfg;
        if !allow || self.last.is_some_and(|last| ts <= last || ts - last > 0.25) {
            *self = Self::default()
        }
        if !allow {
            return;
        }
        self.last = Some(ts);
        let mut next = vec![];
        let mut slots = vec![];
        // Preserve both visible red and the ordinary conflict result. Do not
        // count faster votes during a competing live red observation.
        let conflict = tracks.iter().any(|t| {
            (t.last == ts && t.pending == Red)
                || (ts - t.last <= super::temporal::VISIBLE && t.state == Red)
        });
        for (i, t) in tracks.iter().enumerate() {
            if t.last != ts || t.pending != Green {
                continue;
            }
            let Some(g) = Spot::from(t) else { continue };
            let roi = frame.forward();
            if !roi.contains(g.x - g.d, g.y - g.d) || !roi.contains(g.x + g.d, g.y + g.d) {
                continue;
            }
            // If the inferred box becomes a detected housing at the exact
            // same lamp center, keep only the verified pixel pair, never the
            // previous ID or its green count. Require a unique match.
            let mut candidates = self.pending.iter().filter(|s| {
                s.green.near(g)
                    && (s.id == t.id
                        || (s.red.is_some()
                            && !t.seen_red
                            && g.x == s.green.x
                            && g.y == s.green.y
                            && t.n == 1))
            });
            let s = if let Some(old) = candidates.next() {
                if candidates.next().is_some() {
                    continue;
                }
                if old.id != t.id {
                    Switch {
                        green: g,
                        id: t.id,
                        start: ts,
                        count: 1,
                        ..*old
                    }
                } else {
                    Switch {
                        count: old.count + 1,
                        ..*old
                    }
                }
            } else {
                let red = if cfg.recover && !t.seen_red && t.evidence.source != "night_lamp_core" {
                    self.recover(ts, g)
                } else {
                    None
                };
                if !t.seen_red && red.is_none() {
                    continue;
                }
                // Existing IDs can tolerate considerable motion. Only accelerate
                // if the right lamp predicted by the last red housing stayed aligned.
                if t.seen_red {
                    let Some(b) = t.red_box else { continue };
                    let tol = (g.d / 2).max(2);
                    if (b.right() - (b.w + 4) / 8 - g.x).abs() > tol
                        || (b.y + b.h / 2 - g.y).abs() > tol
                    {
                        continue;
                    }
                }
                Switch {
                    green: g,
                    red,
                    id: t.id,
                    armed: ts,
                    start: ts,
                    count: 1,
                }
            };
            if let Some(r) = s.red {
                if ts - s.armed > 2. || !Self::valid(frame, g, r) {
                    continue;
                }
            } else if !t.seen_red {
                continue;
            }
            if conflict && t.seen_red {
                continue;
            }

            next.push(s);
            slots.push(i);
        }
        for (n, s) in next.iter().enumerate() {
            let t = &mut tracks[slots[n]];
            // 95 ms accommodates timestamp jitter at 20 Hz. Never accept
            // two observations, even for multiple agreeing housings.
            if conflict
                || s.count < 3
                || ts - s.start < (if cfg.faster { 0.095 } else { 0.15 }) - 1e-6
            {
                continue;
            }
            // Duplicate detections or two greens drawing on one old red cannot corroborate each other.
            if next.iter().enumerate().any(|(j, q)| {
                n != j
                    && (s.green.near(q.green) || s.red.zip(q.red).is_some_and(|(r, b)| r.near(b)))
            }) {
                continue;
            }
            if s.red.is_some()
                || (cfg.faster
                    && t.state != Green
                    && t.red_at.is_some_and(|v| ts - v <= 0.6)
                    && t.count >= 3)
            {
                t.supplement = Some(if s.red.is_some() {
                    "rechecked_red"
                } else {
                    "stable_green"
                });
            }
        }
        self.pending = next;
        if cfg.recover {
            self.remember(ts, frame)
        }
    }
}
