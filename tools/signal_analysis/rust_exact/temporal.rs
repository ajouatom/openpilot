use super::*;
const GAP: f64 = 0.25;
pub(super) const VISIBLE: f64 = 0.125;
impl Config {
    fn identity(self) -> f64 {
        if self.robust {
            0.5
        } else {
            GAP
        }
    }
}
#[derive(Default)]
pub struct Tracker {
    guard: transition::Guard,
    pub tracks: Vec<Track>,
    next: u64,
    last: Option<f64>,
    prev: Vec<u8>,
    shape: (i32, i32),
}
#[derive(Default)]
pub struct Track {
    pub(super) dim: dim::Dim,
    pub(super) id: u64,
    pub(super) last: f64,
    pub(super) state: Color,
    pub(super) pending: Color,
    since: f64,
    pub(super) n: u64,
    pub(super) count: u64,
    pub(super) seen_red: bool,
    support: f64,
    pub(super) red_at: Option<f64>,
    pub(super) red_box: Option<Rect>,
    pub(super) evidence: Detection,
    pub(super) supplement: Option<&'static str>,
}
impl Track {
    fn clear(&mut self) {
        self.state = Unknown;
        self.pending = Unknown;
        self.count = 0
    }
    fn pair(&self, ts: f64, d: &Detection, cfg: Config) -> Option<f64> {
        if d.continuity.is_some_and(|id| id != self.id) {
            return None;
        }
        let a = self.evidence.rect;
        let b = d.rect;
        let wr = f(b.w) / f(a.w);
        let hr = f(b.h) / f(a.h);
        let dist = (f(a.x + a.right() - b.x - b.right()) / 2.)
            .hypot(f(a.y + a.bottom() - b.y - b.bottom()) / 2.);
        let same = d.continuity == Some(self.id);
        let iou = a.overlap(b);
        if ts - self.last > GAP
            && !same
            && (d.source == "causal_template"
                || !(0.8..=1.25).contains(&wr)
                || !(0.75..=1.33).contains(&hr)
                || dist > (f(a.w) * 0.15).max(2.)
                || iou < 0.6)
        {
            return None;
        }
        let limit = if same {
            f(10.max(a.w / 5) + 1)
        } else {
            (f(a.w) * 0.3).max(6.)
        };
        let motion = cfg.verified
            && same
            && d.motion
            && d.raw == Red
            && self.pending == Red
            && d.score.unwrap_or(0.) >= 0.9
            && ts - self.last <= GAP;
        ((0.65..=1.55).contains(&wr)
            && (0.5..=2.).contains(&hr)
            && dist < limit
            && (iou > 0.12 || motion))
            .then_some(dist)
    }
    fn observe(&mut self, ts: f64, d: Detection, cfg: Config) {
        let gap = ts - self.last;
        self.last = ts;
        self.n += 1;
        let raw = d.raw;
        self.evidence = d;
        let max_gap = if cfg.verified && raw == Red {
            cfg.identity()
        } else {
            GAP
        };
        if raw == Unknown {
            self.pending = Unknown;
            self.count = 0;
            if ts - self.support > 0.15 {
                self.state = Unknown
            }
        } else if raw != self.pending || gap > max_gap {
            self.pending = raw;
            self.since = ts;
            self.count = 1;
            if raw != self.state || gap > max_gap {
                self.state = Unknown
            }
        } else {
            self.count += 1;
            let hold = if raw == Red { 0.10 } else { 0.15 };
            if ts - self.since >= hold - 1e-6 && self.count >= 3 {
                self.seen_red |= raw == Red;
                self.state = if self.seen_red { raw } else { Unknown };
            }
        }
        if raw == self.state && raw != Unknown {
            self.support = ts;
            if raw == Red {
                self.red_at = Some(ts);
                self.red_box = Some(self.evidence.rect)
            }
        }
    }
}
impl Tracker {
    fn update(&mut self, ts: f64, detections: Vec<Detection>, cfg: Config) {
        if let Some(last) = self.last {
            if ts <= last || ts - last > cfg.identity() {
                self.tracks.clear()
            }
            if ts - last > GAP {
                for t in &mut self.tracks {
                    if !(cfg.verified && t.pending == Red) {
                        t.clear()
                    }
                }
            }
        }
        self.last = Some(ts);
        self.tracks.retain(|t| {
            ts - t.last
                <= if t.seen_red || (cfg.verified && t.pending == Red) {
                    cfg.identity()
                } else {
                    GAP
                }
        });
        let mut used = vec![false; self.tracks.len()];
        for d in detections {
            let mut best = None;
            let mut min = f64::INFINITY;
            let mut n = 0;
            let mut late = false;
            for (i, t) in self.tracks.iter().enumerate() {
                if used[i] {
                    continue;
                }
                if let Some(dist) = t.pair(ts, &d, cfg) {
                    n += 1;
                    late |= ts - t.last > GAP;
                    if dist < min {
                        best = Some(i);
                        min = dist
                    }
                }
            }
            if n > 1 && late {
                best = None
            }
            let idx = best.unwrap_or_else(|| {
                self.next += 1;
                self.tracks.push(Track {
                    id: self.next,
                    last: ts,
                    ..Default::default()
                });
                used.push(false);
                used.len() - 1
            });
            used[idx] = true;
            self.tracks[idx].observe(ts, d, cfg);
        }
    }
    fn result(&self, ts: f64) -> String {
        let mut s = String::from("{\"tracks\":[");
        let (mut red, mut green) = (false, false);
        for (i, t) in self.tracks.iter().enumerate() {
            let age = ts - t.last;
            let state = if t.supplement.is_some() {
                Green
            } else if age <= VISIBLE {
                t.state
            } else {
                Unknown
            };
            if t.n >= 3 {
                red |= state == Red;
                green |= state == Green
            }
            if i > 0 {
                s.push(',')
            }
            let b = t.evidence.rect;
            write!(s,r#"{{"id":{},"box":[{},{},{},{}],"state":"{}","age":{:?},"observations":{},"seen_red":{},"support_state":"{}","support_since":{:?},"support_count":{},"evidence":"#,t.id,b.x,b.y,b.right(),b.bottom(),state.name(),age,t.n,t.seen_red,t.pending.name(),t.since,t.count).unwrap();
            t.evidence.write(&mut s);
            if let Some(v) = t.supplement {
                write!(
                    s,
                    r#","confirmation":"{v}","base_state":"{}""#,
                    t.state.name()
                )
                .unwrap()
            }
            s.push('}');
        }
        let state = if red == green {
            Unknown
        } else if red {
            Red
        } else {
            Green
        };
        let reason = if state == Unknown {
            "conflict_or_unconfirmed"
        } else {
            "agreeing_visible_tracks"
        };
        write!(s, r#"],"state":"{}","reason":"{}"}}"#, state.name(), reason).unwrap();
        s
    }
    fn templates(&self, frame: &Frame, ts: f64, out: &mut Vec<Detection>) -> Result<(), ()> {
        let Some(last) = self.last else { return Ok(()) };
        let cfg = frame.cfg;
        if ts <= last || ts - last > cfg.identity() {
            return Ok(());
        }
        let bridge = ts - last > GAP;
        for track in &self.tracks {
            let night = track.evidence.source == "night_lamp_core";
            let pending = cfg.verified && track.pending == Red && track.n >= 2 && night;
            if (!track.seen_red && !pending) || track.last != last {
                continue;
            }
            let b = track.evidence.rect;
            if !bridge && out.iter().any(|d| b.overlap(d.rect) > 0.25) {
                continue;
            }
            let mut t = b.pad(6.max(b.h / 2), frame.w, frame.h);
            let search = t.pad(10.max(b.w / 5), frame.w, frame.h);
            t.h = t.h.min(self.prev.len() as i32 / frame.w - t.y);
            if t.h <= 0 || search.h < t.h || search.w < t.w {
                continue;
            }
            let mut n = 0.;
            let mut sum = 0.;
            let mut sq = 0.;
            if cfg.robust {
                for (x, y) in t.coords() {
                    if b.contains(x, y) {
                        continue;
                    }
                    let g = self.prev[(y * frame.w + x) as usize] as f64;
                    n += 1.;
                    sum += g;
                    sq += g * g;
                }
            }
            let masked = n >= 24. && sq * n - sum * sum >= 64. * n * n;
            if !masked && bridge {
                continue;
            }
            let scores = frame.cv.scores(
                &frame.gray,
                &self.prev,
                frame.w,
                search,
                t,
                masked.then_some(b),
            )?;
            let mut best = -1.;
            let mut pos = 0;
            for (i, &v) in scores.iter().enumerate() {
                if v.is_finite() && v > best {
                    best = v;
                    pos = i as i32
                }
            }
            let score = best as f64;
            if score < if masked { 0.85 } else { 0.75 } {
                continue;
            }
            let sw = search.w - t.w + 1;
            let (lx, ly) = (pos % sw, pos / sw);
            let rect = Rect::new(
                b.x + search.x + lx - t.x,
                b.y + search.y + ly - t.y,
                b.w,
                b.h,
            );
            if rect.bottom() > frame.h || rect.right() > frame.w {
                continue;
            }
            let mut d = frame.evidence(rect, "causal_template");
            if cfg.verified
                && !bridge
                && d.raw == Red
                && track.pending == Red
                && score >= 0.9
                && night
            {
                let mut alt = -1f32;
                for (i, &v) in scores.iter().enumerate() {
                    if ((i as i32 % sw - lx).abs() > 2 || (i as i32 / sw - ly).abs() > 2)
                        && v.is_finite()
                    {
                        alt = alt.max(v)
                    }
                }
                d.motion = score - alt as f64 >= 0.05;
            }
            if bridge {
                out.retain(|other| rect.overlap(other.rect) <= 0.35)
            }
            if bridge || d.motion {
                d.continuity = Some(track.id)
            }
            d.score = Some(score);
            out.push(d);
        }
        Ok(())
    }
    pub fn process(
        &mut self,
        frame: Frame,
        ts: f64,
        allow: bool,
        stopped: bool,
    ) -> Result<String, ()> {
        let cfg = frame.cfg;
        if self.shape != (frame.w, frame.h) {
            self.tracks.clear();
            self.last = None;
            self.guard = Default::default();
            self.shape = (frame.w, frame.h);
        }
        let mut out = frame.detect()?;
        self.templates(&frame, ts, &mut out)?;
        if !allow {
            for t in &mut self.tracks {
                if t.state == Green {
                    t.state = Unknown
                }
                if t.pending == Green {
                    t.pending = Unknown;
                    t.count = 0
                }
            }
        }
        for d in &mut out {
            if d.raw != Green {
                continue;
            }
            if !allow {
                d.rejected = Some("motion_context")
            } else if cfg.verified && !frame.illuminated(d.rect) {
                d.rejected = Some("unlit_or_border")
            }
            if d.rejected.is_some() {
                d.raw = Unknown
            }
        }
        let contiguous = self.last.is_some_and(|prev| ts > prev && ts - prev <= GAP);
        self.update(ts, out, cfg);
        if cfg.recover || cfg.faster || cfg.dim {
            for t in &mut self.tracks {
                t.supplement = None
            }
            if cfg.recover || cfg.faster {
                self.guard.apply(ts, &frame, &mut self.tracks, allow);
            }
            if cfg.dim {
                dim::apply(ts, &frame, &mut self.tracks, allow && stopped && contiguous)
            }
        }
        self.prev = frame.gray;
        Ok(self.result(ts))
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    const CFG: Config = Config {
        day: true,
        robust: true,
        verified: true,
        recover: false,
        faster: false,
        dim: false,
        green_limit: 105,
    };
    fn observe(tracker: &mut Tracker, ts: f64, raw: Color, x: i32) {
        let d = Detection {
            source: "detected",
            rect: Rect::new(x, 10, 40, 10),
            raw,
            ..Default::default()
        };
        tracker.update(ts, vec![d], CFG);
    }
    #[test]
    fn green_requires_red_history_and_both_time_and_count() {
        let mut t = Tracker::default();
        for i in 0..3 {
            observe(&mut t, f(i) * 0.1, Green, 10)
        }
        assert_eq!(t.tracks[0].state, Unknown);
        for i in 3..6 {
            observe(&mut t, f(i) * 0.1, Red, 10)
        }
        assert_eq!(t.tracks[0].state, Red);
        for ts in [0.6, 0.65, 0.70] {
            observe(&mut t, ts, Green, 10)
        }
        assert_eq!(t.tracks[0].state, Unknown);
        observe(&mut t, 0.75, Green, 10);
        assert_eq!(t.tracks[0].state, Green);
        observe(&mut t, 0.8, Red, 10);
        assert_eq!(t.tracks[0].state, Unknown);
    }
    #[test]
    fn late_green_does_not_inherit_streak() {
        let mut t = Tracker::default();
        for i in 0..3 {
            observe(&mut t, f(i) * 0.1, Red, 10)
        }
        for ts in [0.3, 0.4, 0.7] {
            observe(&mut t, ts, Green, 10)
        }
        assert!(t.tracks[0].seen_red);
        assert_eq!(t.tracks[0].count, 1);
        assert_eq!(t.tracks[0].state, Unknown);
        observe(&mut t, 1.21, Green, 10);
        assert!(!t.tracks[0].seen_red);
    }
    #[test]
    fn no_cross_lamp_transfer() {
        let mut t = Tracker::default();
        for i in 0..3 {
            observe(&mut t, f(i) * 0.1, Red, 10)
        }
        for i in 3..6 {
            observe(&mut t, f(i) * 0.1, Green, 150)
        }
        assert_eq!(t.tracks.len(), 2);
        assert!(!t.tracks[1].seen_red);
        assert_eq!(t.tracks[1].state, Unknown);
    }
}
