//! Green confirmations for the screen alone, and the waiting pace at a red. Port of carrot-wip
//! tools/signal_analysis/rust_exact/{dim,transition}.rs and runtime.py (2513e8342). It reads the
//! tracker's result and never changes it: no start or stop decision sees what is found here.
use crate::{
    components::{components, RED},
    detector::hue_saturation,
    pixels::Rgb,
};
use openpilot_plannerd::signal::statistics::{median, percentile};
use serde_json::{Map, Value};
use std::collections::{BTreeMap, VecDeque};

#[derive(Clone, Copy, Debug)]
struct Rect {
    x: i32,
    y: i32,
    w: i32,
    h: i32,
}
impl Rect {
    fn edges(x: i32, y: i32, x2: i32, y2: i32) -> Self {
        Self {
            x,
            y,
            w: x2 - x,
            h: y2 - y,
        }
    }
    fn right(self) -> i32 {
        self.x + self.w
    }
    fn bottom(self) -> i32 {
        self.y + self.h
    }
    fn contains(self, x: i32, y: i32) -> bool {
        x >= self.x && x < self.right() && y >= self.y && y < self.bottom()
    }
    fn overlap(self, b: Self) -> f64 {
        let inter = (self.right().min(b.right()) - self.x.max(b.x)).max(0)
            * (self.bottom().min(b.bottom()) - self.y.max(b.y)).max(0);
        f(inter) / f((self.w * self.h + b.w * b.h - inter).max(1))
    }
    fn coords(self) -> impl Iterator<Item = (i32, i32)> {
        (self.y..self.bottom()).flat_map(move |y| (self.x..self.right()).map(move |x| (x, y)))
    }
    /// Between `left` and `right` of the width, without the top and bottom rims.
    fn portion(self, left: f64, right: f64) -> Self {
        Self::edges(
            self.x + (left * f(self.w)).ceil() as i32,
            self.y + (f(self.h) * 0.18).ceil() as i32,
            self.x + (right * f(self.w)) as i32,
            self.bottom() - (f(self.h) * 0.18).ceil() as i32,
        )
    }
}
fn f(v: i32) -> f64 {
    f64::from(v)
}
/// `rgb` holds every box the tracker saw in this frame.
fn pixel(rgb: &Rgb, x: i32, y: i32) -> [i32; 3] {
    let i = (y as usize * rgb.width as usize + x as usize) * 3;
    [0, 1, 2].map(|c| i32::from(rgb.data[i + c]))
}
fn hsv(p: [i32; 3]) -> [i32; 3] {
    let [h, s] = hue_saturation(&p.map(|v| v as u8));
    [h.into(), s.into(), p[0].max(p[1]).max(p[2])]
}
fn green_of(rgb: &Rgb, area: Rect) -> Vec<f64> {
    area.coords().map(|(x, y)| f(pixel(rgb, x, y)[1])).collect()
}

/// One track of this frame.
struct Seen<'a> {
    id: u64,
    b: Rect,
    current: bool,
    state: &'a str,
    pending: &'a str,
    raw: &'a str,
    source: &'a str,
    rejected: bool,
    seen_red: bool,
    count: u64,
    observations: u64,
    quality: f64,
    red_score: f64,
    match_score: f64,
}
impl<'a> Seen<'a> {
    fn read(t: &'a Value, rgb: &Rgb) -> Option<Self> {
        let e = &t["evidence"];
        let mut v = [0; 4];
        for (i, v) in v.iter_mut().enumerate() {
            *v = t["box"][i].as_f64()? as i32;
        }
        let [x, y, x2, y2] = v;
        if x < 0 || y < 0 || x >= x2 || y >= y2 || x2 > rgb.width as i32 || y2 > rgb.height as i32 {
            return None;
        }
        Some(Self {
            id: t["id"].as_u64()?,
            b: Rect::edges(x, y, x2, y2),
            current: t["age"].as_f64() == Some(0.),
            state: t["state"].as_str()?,
            pending: t["support_state"].as_str()?,
            raw: e["raw"].as_str().unwrap_or("unknown"),
            source: e["source"].as_str().unwrap_or_default(),
            rejected: ["green_rejected", "red_rejected", "horizon_rejected"]
                .iter()
                .any(|key| e.get(*key).is_some()),
            seen_red: t["seen_red"] == true,
            count: t["support_count"].as_u64().unwrap_or(0),
            observations: t["observations"].as_u64().unwrap_or(0),
            quality: e["quality"].as_f64().unwrap_or(0.),
            red_score: e["red_score"].as_f64().unwrap_or(0.),
            match_score: e["match_score"].as_f64().unwrap_or(0.),
        })
    }
}

// --- A dim green lamp while standing ---

#[derive(Debug, Default)]
struct Dim {
    reference: Option<(Rect, f64, i32)>,
    /// First, last, x, y, count.
    streak: Option<(f64, f64, f64, f64, u32)>,
}
fn red_pixels(rgb: &Rgb, b: Rect) -> usize {
    b.portion(0.02, 0.30)
        .coords()
        .filter(|&(x, y)| {
            let [r, g, blue] = pixel(rgb, x, y);
            r >= 70 && r - g >= 30 && r - blue >= 25
        })
        .count()
}
/// Search the interior of the last lamp only, away from cyan sky at the edges.
/// Compare against both the current housing and the same lamp when it was dark.
fn light(rgb: &Rgb, b: Rect, off: i32) -> Option<(f64, f64)> {
    let housing = median(&green_of(rgb, b.portion(0.30, 0.65)))?;
    if housing > 70. {
        return None;
    }
    let region = b.portion(0.68, 0.97);
    let min_g = 50.max(off + 18).max(housing.ceil() as i32 + 20);
    let mask: Vec<u8> = region
        .coords()
        .map(|(x, y)| {
            let [r, g, blue] = pixel(rgb, x, y);
            u8::from(g >= min_g && g - r >= 35 && g - blue >= 8 && 2 * r < g)
        })
        .collect();
    let mut point = None;
    for (blob, _) in components(&mask, region.w as usize) {
        let [u, v, w, h] = blob.bounds;
        if blob.area < 6.max(b.h * b.h / 18)
            || blob.area * 2 < w * h
            || w < 3
            || h < 3
            || !(0.55..=1.8).contains(&(f(w) / f(h)))
        {
            continue;
        }
        let x = f(region.x - b.x) + blob.center[0];
        let y = f(region.y - b.y) + blob.center[1];
        if !(0.74..=0.91).contains(&(x / f(b.w)))
            || !(0.30..=0.70).contains(&(y / f(b.h)))
            || u == 0
            || v == 0
            || u + w == region.w
            || v + h == region.h
        {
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
    /// A geometry match alone never supplies a color vote.
    fn observe(&mut self, ts: f64, rgb: &Rgb, t: &Seen, conflict: bool) -> bool {
        let b = t.b;
        let usable = (24..=180).contains(&b.w)
            && (9..=48).contains(&b.h)
            && (2.6..=5.5).contains(&(f(b.w) / f(b.h)));
        if !usable || t.rejected {
            *self = Self::default();
            return false;
        }
        if t.raw == "red" {
            *self = Self::default();
            if t.state == "red" && t.red_score >= 0.20 && red_pixels(rgb, b) >= 6 {
                let off = percentile(&green_of(rgb, b.portion(0.72, 0.96)), 80.);
                if let Some(off) = off.map(|v| v.ceil() as i32).filter(|v| *v <= 65) {
                    self.reference = Some((b, ts, off));
                }
            }
            return false;
        }
        let previous = self.streak.take();
        let Some((origin, when, off)) = self.reference else {
            return false;
        };
        if conflict
            || t.raw != "unknown"
            || t.source != "causal_template"
            || t.match_score < 0.95
            || t.red_score >= 0.05
            || origin.overlap(b) < 0.80
            || red_pixels(rgb, b) >= 2
            || ts <= when
            || ts - when > 2.0
        {
            self.reference = None;
            return false;
        }
        let Some((x, y)) = light(rgb, b, off) else {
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

// --- Red traced back, and a quicker green ---

#[derive(Clone, Copy, Debug)]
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
        Rect::edges(self.x - h, self.y - h, self.x + h + 1, self.y + h + 1)
    }
    fn from(t: &Seen) -> Option<Self> {
        let b = t.b;
        if t.source == "causal_template" || t.quality < 0.55 {
            return None;
        }
        let d = (b.h / 2).min((b.w + 2) / 4);
        (4..=18).contains(&d).then(|| Self {
            x: b.right() - (b.w + 4) / 8,
            y: b.y + b.h / 2,
            d,
        })
    }
}
fn mean(s: Spot, read: impl Fn(i32, i32) -> [i32; 3]) -> [i32; 3] {
    let rect = s.square();
    let mut sums = [0; 3];
    for (x, y) in rect.coords() {
        let p = read(x, y);
        for i in 0..3 {
            sums[i] += p[i];
        }
    }
    sums.map(|v| v / (rect.w * rect.h))
}
fn dark_between(r: Spot, g: Spot, i: i32, limit: i32, read: impl Fn(i32, i32) -> [i32; 3]) -> bool {
    let p = read(r.x + (g.x - r.x) * i / 10, r.y + (g.y - r.y) * i / 10);
    p.iter().sum::<i32>() <= 3 * limit
}
/// The forward part of an earlier picture.
#[derive(Debug)]
struct Image {
    ts: f64,
    roi: Rect,
    rgb: Vec<u8>,
}
fn forward(rgb: &Rgb) -> Rect {
    let (w, h) = (f64::from(rgb.width), f64::from(rgb.height));
    Rect::edges(
        (w * 0.25) as i32,
        (h * 0.08) as i32,
        (w * 0.80) as i32,
        (h * 0.52) as i32,
    )
}
impl Image {
    fn pixel(&self, x: i32, y: i32) -> [i32; 3] {
        let i = ((y - self.roi.y) * self.roi.w + x - self.roi.x) as usize * 3;
        [0, 1, 2].map(|c| i32::from(self.rgb[i + c]))
    }
    /// A red halo must contain real red, even if the saturated center looks yellow.
    /// Reject an already illuminated green lamp or more than one plausible red.
    fn prior(&self, g: Spot) -> Option<Spot> {
        let Spot { x, y, d } = g;
        let scan = Rect::edges(x - 6 * d, y - d, x - d, y + d + 1);
        if !self.roi.contains(scan.x, scan.y)
            || !self.roi.contains(x + d, y + d)
            || mean(g, |x, y| self.pixel(x, y))[1] > 145
        {
            return None;
        }
        let mask: Vec<u8> = scan
            .coords()
            .map(|(u, v)| {
                let [h, s, val] = hsv(self.pixel(u, v));
                if !((h <= 28 || h >= 170) && s >= 75 && val >= 155) {
                    0
                } else if (h <= 12 || h >= 170) && s >= 90 {
                    RED
                } else {
                    1
                }
            })
            .collect();
        let mut found = None;
        for (blob, red) in components(&mask, scan.w as usize) {
            let [_, _, w, h] = blob.bounds;
            let area = blob.area;
            if 4 * area < d * d
                || area > 2 * d * d
                || 2 * w < h
                || 2 * h < w
                || area * 3 < w * h
                || (red as i32) * 6 < d * d
            {
                continue;
            }
            let r = Spot {
                x: scan.x + blob.center[0].round() as i32,
                y: scan.y + blob.center[1].round() as i32,
                d,
            };
            if (r.y - y).abs() * 3 > 2 * d || (x - r.x) * 10 < 21 * d || (x - r.x) * 10 > 47 * d {
                continue;
            }
            // A dark span must already join both lamps before the change.
            if !self.roi.contains(r.x - d / 2, r.y - d / 2)
                || !self.roi.contains(r.x + d / 2, r.y + d / 2)
                || found.is_some()
                || mean(r, |x, y| self.pixel(x, y))[0] < 180
                || (2..=8)
                    .filter(|&i| dark_between(r, g, i, 130, |x, y| self.pixel(x, y)))
                    .count()
                    < 5
            {
                return None;
            }
            found = Some(r);
        }
        found
    }
}
#[derive(Clone, Copy, Debug)]
struct Switch {
    green: Spot,
    red: Option<Spot>,
    id: u64,
    armed: f64,
    start: f64,
    count: u32,
}
fn still_valid(rgb: &Rgb, g: Spot, r: Spot) -> bool {
    let read = |x, y| pixel(rgb, x, y);
    let p = mean(r, read);
    let q = mean(g, read);
    p[0] < 135
        && p[0] - p[1] < 30
        && q[1] >= 160
        && q[1] - q[0] >= 55
        && (2..=5).all(|i| {
            let a = read(r.x + (g.x - r.x) * i / 10, r.y + (g.y - r.y) * i / 10);
            a.iter().sum::<i32>() < 3 * 140
        })
}

/// The last confirmed red of one track, and its dim lamp.
#[derive(Debug, Default)]
struct Lamp {
    red: Option<(f64, Rect)>,
    dim: Dim,
}

#[derive(Debug, Default)]
pub struct Confirm {
    last: Option<f64>,
    lamps: BTreeMap<u64, Lamp>,
    history: VecDeque<Image>,
    pending: Vec<Switch>,
    wait_last: Option<u64>,
    wait_red: Option<u64>,
}
impl Confirm {
    /// Track ids of `result` to show green, with why. `rgb` is the picture of that result,
    /// `allow` as given to the tracker, `stopped` standing in D.
    pub fn apply(
        &mut self,
        ts: f64,
        rgb: &Rgb,
        result: &Value,
        allow: bool,
        stopped: bool,
    ) -> Map<String, Value> {
        let tracks: Vec<Seen> = result["tracks"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(|t| Seen::read(t, rgb))
            .collect();
        let contiguous = self.last.is_some_and(|last| ts > last && ts - last <= 0.25);
        if !allow || self.last.is_some() && !contiguous {
            self.history.clear();
            self.pending.clear();
        }
        self.last = Some(ts);
        self.lamps
            .retain(|id, _| tracks.iter().any(|t| t.id == *id));
        for t in &tracks {
            let lamp = self.lamps.entry(t.id).or_default();
            if t.current && t.state == "red" && t.raw == "red" {
                lamp.red = Some((ts, t.b));
            }
        }
        let mut found = Map::new();
        if allow {
            self.switches(ts, rgb, &tracks, &mut found);
        }
        // An old red can remain visible briefly after the lamp turns off.
        // Count current pixels during that hold, but never replace a visible red.
        let conflict = tracks.iter().any(|t| t.current && t.pending == "red");
        let holding = tracks.iter().any(|t| t.state == "red");
        for t in &tracks {
            let Some(lamp) = self.lamps.get_mut(&t.id) else {
                continue;
            };
            if !(allow && stopped && contiguous) || !t.current || !t.seen_red {
                lamp.dim = Dim::default();
            } else if lamp.dim.observe(ts, rgb, t, conflict) && t.state == "unknown" && !holding {
                found.entry(t.id.to_string()).or_insert("dim_green".into());
            }
        }
        found
    }

    fn switches(&mut self, ts: f64, rgb: &Rgb, tracks: &[Seen], found: &mut Map<String, Value>) {
        let roi = forward(rgb);
        // Preserve both visible red and the ordinary conflict result. Do not
        // count faster votes during a competing live red observation.
        let conflict = tracks
            .iter()
            .any(|t| t.current && t.pending == "red" || t.state == "red");
        let mut next: Vec<(Switch, usize)> = Vec::new();
        for (i, t) in tracks.iter().enumerate() {
            if !t.current || t.pending != "green" {
                continue;
            }
            let Some(g) = Spot::from(t) else { continue };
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
                            && t.observations == 1))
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
                let red = if !t.seen_red && t.source != "night_lamp_core" {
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
                    let Some((_, b)) = self.lamps.get(&t.id).and_then(|l| l.red) else {
                        continue;
                    };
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
                if ts - s.armed > 2. || !still_valid(rgb, g, r) {
                    continue;
                }
            } else if !t.seen_red {
                continue;
            }
            if conflict && t.seen_red {
                continue;
            }
            next.push((s, i));
        }
        for (n, (s, i)) in next.iter().enumerate() {
            let t = &tracks[*i];
            // 95 ms accommodates timestamp jitter at 20 Hz. Never accept
            // two observations, even for multiple agreeing housings.
            if conflict || s.count < 3 || ts - s.start < 0.095 - 1e-6 {
                continue;
            }
            // Duplicate detections or two greens drawing on one old red cannot corroborate each other.
            if next.iter().enumerate().any(|(j, (q, _))| {
                n != j
                    && (s.green.near(q.green) || s.red.zip(q.red).is_some_and(|(r, b)| r.near(b)))
            }) {
                continue;
            }
            let red_at = self.lamps.get(&t.id).and_then(|l| l.red).map(|r| r.0);
            if s.red.is_some()
                || (t.state != "green" && red_at.is_some_and(|v| ts - v <= 0.6) && t.count >= 3)
            {
                let why = if s.red.is_some() {
                    "rechecked_red"
                } else {
                    "stable_green"
                };
                found.insert(t.id.to_string(), why.into());
            }
        }
        self.pending = next.into_iter().map(|(s, _)| s).collect();
        self.remember(ts, rgb);
    }

    fn remember(&mut self, ts: f64, frame: &Rgb) {
        // Cap the cache at six forward crops, including during high-rate replays.
        let roi = forward(frame);
        let mut rgb = if self.history.len() == 6 {
            self.history
                .pop_front()
                .map_or_else(Vec::new, |image| image.rgb)
        } else {
            Vec::new()
        };
        rgb.clear();
        for y in roi.y..roi.bottom() {
            let start = (y as usize * frame.width as usize + roi.x as usize) * 3;
            rgb.extend_from_slice(&frame.data[start..start + roi.w as usize * 3]);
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

    /// Whether to sample faster: from a fresh confirmed red while standing in D, through the
    /// brief unlit interval, never carrying a color. `green`: this frame shows one.
    pub fn waiting(&mut self, eof_ns: u64, stopped: bool, result: &Value, green: bool) -> bool {
        if self
            .wait_last
            .is_none_or(|last| eof_ns <= last || eof_ns - last > 250_000_000)
        {
            self.wait_red = None;
        }
        self.wait_last = Some(eof_ns);
        if !stopped || green || result["state"] == "green" {
            self.wait_red = None;
        } else if result["state"] == "red"
            && result["tracks"].as_array().is_some_and(|tracks| {
                tracks.iter().any(|t| {
                    t["age"].as_f64() == Some(0.)
                        && t["state"] == "red"
                        && t["support_state"] == "red"
                        && t["seen_red"] == true
                })
            })
        {
            self.wait_red = Some(eof_ns);
        }
        self.wait_red.is_some_and(|red| eof_ns - red <= 600_000_000)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::process::Process;
    use openpilot_opencv_runtime as cv;
    use serde_json::json;

    // The pictures of carrot-wip's test_dim.py and test_transitions.py, drawn like cv2.
    fn blank(level: u8) -> Rgb {
        Rgb {
            width: 640,
            height: 360,
            data: vec![level; 640 * 360 * 3],
        }
    }
    fn fill(image: &mut Rgb, (x1, y1, x2, y2): (i32, i32, i32, i32), color: [u8; 3]) {
        for y in y1..y2 {
            for x in x1..x2 {
                let i = (y * 640 + x) as usize * 3;
                image.data[i..i + 3].copy_from_slice(&color);
            }
        }
    }
    /// Half widths of cv2.circle(radius, -1), from the middle row outwards.
    fn circle(image: &mut Rgb, (cx, cy): (i32, i32), radius: i32, color: [u8; 3]) {
        let half: &[i32] = match radius {
            3 => &[3, 2, 2, 0],
            4 => &[4, 3, 3, 2, 0],
            _ => &[5, 4, 4, 4, 3, 0],
        };
        for (dy, &w) in half.iter().enumerate() {
            for y in [cy - dy as i32, cy + dy as i32] {
                fill(image, (cx - w, y, cx + w + 1, y + 1), color);
            }
        }
    }

    /// Steps of (picture, time, allow). The result with its confirmations applied, and them.
    fn observe(
        steps: &[(Rgb, f64, bool)],
        stopped: bool,
        extend: bool,
    ) -> Vec<(String, Value, Map<String, Value>)> {
        cv::initialize(1).unwrap();
        let mut p = Process::default();
        steps
            .iter()
            .map(|(rgb, ts, allow)| {
                let result = p.process(rgb, *ts, *allow).unwrap();
                let found = if extend {
                    p.confirm.apply(*ts, rgb, &result, *allow, stopped)
                } else {
                    Map::new()
                };
                let mut states: Vec<&str> = Vec::new();
                let mut tracks = result["tracks"].as_array().unwrap().clone();
                for t in &mut tracks {
                    if found.contains_key(&t["id"].to_string()) {
                        t["state"] = "green".into();
                    }
                    let state = t["state"].as_str().unwrap();
                    if state != "unknown" && t["observations"].as_u64() >= Some(3) {
                        states.push(if state == "red" { "red" } else { "green" });
                    }
                }
                states.dedup();
                let state = match states.as_slice() {
                    [one] => (*one).to_string(),
                    _ => "unknown".into(),
                };
                (state, Value::Array(tracks), found)
            })
            .collect()
    }

    const DIM: [u8; 3] = [5, 82, 64];
    fn scene(red: bool, color: Option<[u8; 3]>, dx: i32) -> Rgb {
        let mut image = blank(150);
        fill(&mut image, (275, 90, 339, 110), [18; 3]);
        if red {
            circle(&mut image, (283, 100), 5, [180, 20, 20]);
        }
        if let Some(color) = color {
            circle(&mut image, (328 + dx, 100), 4, color);
        }
        image
    }
    struct Options {
        prior: Rgb,
        stopped: bool,
        enabled: bool,
        veto: usize,
        gap: f64,
    }
    impl Default for Options {
        fn default() -> Self {
            Self {
                prior: scene(true, None, 0),
                stopped: true,
                enabled: true,
                veto: usize::MAX,
                gap: 0.,
            }
        }
    }
    fn tail(frames: &[&Rgb], o: Options) -> Vec<(String, Value, Map<String, Value>)> {
        let copy = |r: &Rgb| Rgb {
            width: r.width,
            height: r.height,
            data: r.data.clone(),
        };
        let mut steps: Vec<_> = (0..5)
            .map(|i| (copy(&o.prior), 1. + f(i) * 0.05, true))
            .collect();
        steps.extend(
            frames
                .iter()
                .enumerate()
                .map(|(i, rgb)| (copy(rgb), 1.25 + f(i as i32) * 0.05 + o.gap, i != o.veto)),
        );
        observe(&steps, o.stopped, o.enabled).split_off(5)
    }
    fn green(results: &[(String, Value, Map<String, Value>)]) -> bool {
        results.iter().any(|r| r.0 == "green")
    }
    fn dimmed(results: &[(String, Value, Map<String, Value>)]) -> bool {
        results
            .iter()
            .any(|r| r.2.values().any(|why| why == "dim_green"))
    }

    #[test]
    fn dim_confirmed_only_after_steady_change() {
        let on = scene(false, Some(DIM), 0);
        let frames = [&on; 5];
        for o in [
            Options {
                enabled: false,
                ..Options::default()
            },
            Options {
                stopped: false,
                ..Options::default()
            },
            Options {
                prior: scene(false, None, 0),
                ..Options::default()
            },
            Options {
                gap: 0.30,
                ..Options::default()
            },
            Options {
                veto: 1,
                ..Options::default()
            },
        ] {
            assert!(!green(&tail(&frames, o)));
        }
        let results = tail(&frames, Options::default());
        let states: Vec<_> = results.iter().map(|r| r.0.as_str()).collect();
        assert_eq!(states, ["red", "red", "green", "green", "green"]);
        assert_eq!(results[2].2["1"], "dim_green");
    }

    #[test]
    fn no_sky_arrow_rim_or_simultaneous_red() {
        for image in [
            scene(false, Some([91, 131, 138]), 0),
            scene(false, Some([105, 137, 153]), 0),
            scene(false, Some(DIM), -15),
            scene(false, Some(DIM), 7),
            scene(true, Some(DIM), 0),
            scene(false, Some([0, 36, 12]), 0),
        ] {
            assert!(!dimmed(&tail(&[&image; 5], Options::default())));
        }
    }

    #[test]
    fn lost_or_flickering_light() {
        let (on, off) = (scene(false, Some(DIM), 0), scene(false, None, 0));
        let flicker = [&on, &on, &off, &on, &on, &off];
        assert!(!green(&tail(&flicker, Options::default())));
        let lost = tail(&[&on, &on, &on, &on, &off], Options::default());
        assert_ne!(lost.last().unwrap().0, "green");
    }

    /// Yellow-clipped center and thin red halo. The old red proposal misses it.
    fn lamp(red: bool, green: bool, extra: bool) -> Rgb {
        let mut image = blank(160);
        fill(&mut image, (292, 110, 337, 126), [24; 3]);
        fill(&mut image, (334, 110, 400, 185), [24; 3]);
        for (on, x) in [(red, 300), (extra, 314)] {
            if on {
                circle(&mut image, (x, 118), 4, [255, 10, 10]);
                circle(&mut image, (x, 118), 3, [255, 225, 110]);
            }
        }
        if green {
            circle(&mut image, (330, 118), 3, [10, 240, 110]);
        }
        image
    }
    struct Run {
        step: f64,
        extend: bool,
        veto: usize,
        gap: f64,
    }
    impl Default for Run {
        fn default() -> Self {
            Self {
                step: 0.05,
                extend: true,
                veto: usize::MAX,
                gap: 0.,
            }
        }
    }
    fn run(frames: Vec<Rgb>, o: Run) -> Vec<(String, Value, Map<String, Value>)> {
        let steps: Vec<_> = frames
            .into_iter()
            .enumerate()
            .map(|(i, rgb)| {
                let gap = if i >= 4 { o.gap } else { 0. };
                (rgb, 1. + f(i as i32) * o.step + gap, i != o.veto)
            })
            .collect();
        observe(&steps, false, o.extend)
    }
    fn sequence(parts: &[(&dyn Fn() -> Rgb, usize)]) -> Vec<Rgb> {
        parts
            .iter()
            .flat_map(|(make, n)| (0..*n).map(move |_| make()))
            .collect()
    }
    fn red() -> Rgb {
        lamp(true, false, false)
    }
    fn lit() -> Rgb {
        lamp(false, true, false)
    }

    #[test]
    fn a_red_seen_only_afterwards_is_traced_back() {
        let frames = || sequence(&[(&red, 4), (&lit, 5)]);
        let without = run(
            frames(),
            Run {
                extend: false,
                ..Run::default()
            },
        );
        assert!(!green(&without));
        let results = run(frames(), Run::default());
        let start = results.iter().position(|r| r.0 == "green").unwrap();
        assert_eq!(start, 6);
        let track = &results[start].1[0];
        assert_eq!(results[start].2[&track["id"].to_string()], "rechecked_red");
        assert_eq!(track["seen_red"], false);
        assert!(track["support_count"].as_u64() >= Some(3));
    }

    #[test]
    fn ambiguous_missing_or_still_lit() {
        let shifted = || {
            let image = lit();
            let mut moved = lit();
            for y in 0..360_usize {
                for x in 0..640_usize {
                    let (to, from) = ((y * 640 + (x + 35) % 640) * 3, (y * 640 + x) * 3);
                    moved.data[to..to + 3].copy_from_slice(&image.data[from..from + 3]);
                }
            }
            moved
        };
        let blank_lamp = || lamp(false, false, false);
        let two = || lamp(true, false, true);
        let both = || lamp(true, true, false);
        let cases: [(&dyn Fn() -> Rgb, &dyn Fn() -> Rgb); 5] = [
            (&blank_lamp, &lit),
            (&two, &lit),
            (&red, &both),
            (&both, &lit),
            (&red, &shifted),
        ];
        for (prior, current) in cases {
            let frames = sequence(&[(prior, 4), (current, 6)]);
            assert!(!green(&run(frames, Run::default())));
        }
    }

    #[test]
    fn offset_housing_keeps_original_timing() {
        // The conventional tracker keeps its ID despite a five-pixel shift.
        // A competing strong red proposal must not shorten its confirmation.
        let prior = || {
            let mut image = red();
            circle(&mut image, (314, 118), 3, [255, 10, 10]);
            image
        };
        let frames = || sequence(&[(&prior, 4), (&lit, 6)]);
        let plain = run(
            frames(),
            Run {
                extend: false,
                ..Run::default()
            },
        );
        assert_eq!(
            (plain[6].0.as_str(), plain[7].0.as_str()),
            ("unknown", "green")
        );
        assert_eq!(plain, run(frames(), Run::default()));
    }

    #[test]
    fn flash_history_reset_and_motion_veto() {
        for step in [0.05, 0.1, 0.15] {
            let frames = sequence(&[(&red, 4), (&lit, 2), (&red, 3)]);
            let o = Run {
                step,
                ..Run::default()
            };
            assert!(!green(&run(frames, o)));
        }
        for o in [
            Run {
                gap: 0.3,
                ..Run::default()
            },
            Run {
                gap: -0.2,
                ..Run::default()
            },
            Run {
                veto: 5,
                ..Run::default()
            },
        ] {
            assert!(!green(&run(sequence(&[(&red, 4), (&lit, 6)]), o)));
        }
        let short = sequence(&[(&red, 2), (&lit, 6)]);
        assert!(!green(&run(short, Run::default())));
    }

    #[test]
    fn no_stale_supplement() {
        let off = || lamp(false, false, false);
        let frames = sequence(&[(&red, 4), (&lit, 4), (&off, 1), (&lit, 2), (&red, 1)]);
        let results = run(frames, Run::default());
        assert_eq!(results[7].0, "green");
        assert!(!green(&results[8..]));
    }

    #[test]
    fn two_reliable_lamps_do_not_bypass_count() {
        let pair = |is_green: bool| {
            let mut image = lamp(false, false, false);
            for dx in [0, 85] {
                fill(&mut image, (292 + dx, 110, 337 + dx, 126), [24; 3]);
                fill(&mut image, (334 + dx, 110, 360 + dx, 185), [24; 3]);
                let (x, color) = if is_green {
                    (330, [10, 240, 10])
                } else {
                    (309, [255, 0, 0])
                };
                circle(&mut image, (x + dx, 118), 3, color);
            }
            image
        };
        let (stop, go) = (|| pair(false), || pair(true));
        let frames = sequence(&[(&stop, 4), (&go, 2), (&stop, 3)]);
        let o = Run {
            step: 0.1,
            ..Run::default()
        };
        let results = run(frames, o);
        let count = |i: usize, key: &str, value: &str| {
            let tracks = results[i].1.as_array().unwrap();
            tracks.iter().filter(|t| t[key] == value).count()
        };
        assert_eq!(count(3, "state", "red"), 2);
        assert_eq!(count(5, "support_state", "green"), 2);
        assert!(!green(&results));
    }

    /// This branch reads a signal picture every 0.1 s, not every 0.05 s as the source did.
    #[test]
    fn both_confirmations_work_at_10_hz() {
        let dim = || scene(false, Some(DIM), 0);
        let prior = || scene(true, None, 0);
        let steps = sequence(&[(&prior, 5), (&dim, 5)])
            .into_iter()
            .enumerate()
            .map(|(i, rgb)| (rgb, 1. + f(i as i32) * 0.1, true))
            .collect::<Vec<_>>();
        assert!(dimmed(&observe(&steps, true, true)));
        let o = Run {
            step: 0.1,
            ..Run::default()
        };
        let results = run(sequence(&[(&red, 4), (&lit, 5)]), o);
        assert!(results
            .iter()
            .any(|r| r.2.values().any(|why| why == "rechecked_red")));
    }

    #[test]
    fn faster_from_a_fresh_red_while_standing() {
        const MS: u64 = 1_000_000;
        let mut c = Confirm::default();
        let red = json!({"state":"red","tracks":[{"age":0.0,"seen_red":true,"state":"red","support_state":"red"}]});
        let unknown = json!({"state":"unknown","tracks":[]});
        let mut update = |ms: u64, stopped, result: &Value, green| {
            c.waiting(1_000 * MS + ms * MS, stopped, result, green)
        };
        assert!(!update(0, true, &unknown, false));
        assert!(!update(10, false, &red, false));
        assert!(update(20, true, &red, false));
        for i in 1..4 {
            assert!(update(20 + 200 * i, true, &unknown, false));
        }
        assert!(!update(640, true, &unknown, false));
        assert!(update(720, true, &red, false));
        assert!(!update(750, true, &unknown, true));
        assert!(update(800, true, &red, false));
        assert!(!update(810, false, &unknown, false));
        assert!(update(830, true, &red, false));
        assert!(!update(830, true, &unknown, false));
        assert!(update(880, true, &red, false));
        assert!(!update(1_200, true, &unknown, false));
        let mut old = red.clone();
        old["tracks"][0]["age"] = json!(0.1);
        assert!(!update(1_300, true, &old, false));
    }
}
