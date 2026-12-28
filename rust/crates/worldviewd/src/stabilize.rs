//! 100 ms per observation, as in planner_v2. Missing observations are not repeated.
use crate::*;
#[derive(Clone, Copy)]
struct Track {
    a: Agent,
    n: i32,
    miss: i32,
    ok: bool,
    birth: f32,
    slip: f32,
    c: f32,
    m: f32,
}
fn speed(a: &Agent) -> f32 {
    a[4].hypot(a[5])
}
fn range(a: &Agent) -> f32 {
    a[0].hypot(a[1])
}
impl Track {
    fn predict(&mut self, dx: f32, dq: f32) {
        let (s, c) = dq.sin_cos();
        let same = self.a[4] > 2. && self.a[4] > 0.8 * speed(&self.a);
        for v in self.a[..40].chunks_exact_mut(8) {
            v[0] += v[4] * 0.1 - dx;
            v[1] += v[5] * 0.1;
            for j in (0..if same { 2 } else { 6 }).step_by(2) {
                (v[j], v[j + 1]) = (v[j] * c + v[j + 1] * s, -v[j] * s + v[j + 1] * c);
            }
        }
    }
    fn coast(&mut self) -> bool {
        let a = &mut self.a;
        let x = a[0];
        let y = a[1].abs();
        let s = speed(a);
        let seen = self.n - if self.birth < 0. { 12 } else { 0 };
        let sure = self.ok && (seen >= 11 || seen >= 4 && (self.birth > 32. || x > 32. || s > 1.));
        let blind = x < 6. && y > 1.5 && a[4] > 2.;
        let lim = if blind && y < 5.5 && self.n >= 4 {
            30
        } else if !sure {
            2
        } else if s < 0.5 && x > 0. {
            40
        } else if x > 0. && a[43] > 0.5 {
            35
        } else if x > 0. && (y < 2. || a[5].abs() > 2.) && self.n >= 10 {
            25
        } else {
            15
        };
        if blind {
            a[5] = 0.
        }
        a[50] = 1.;
        a[45] = (a[45] + 0.1).min(3.);
        a[44] *= 0.97;
        self.slip = 0.;
        self.miss += 1;
        self.miss <= lim && x > -16.
    }
}
#[derive(Default)]
struct Objects {
    tracks: Vec<Track>,
}
impl Objects {
    fn step(&mut self, t: &mut Tokens, c: &mut Context, first: bool, dx: f32, dq: f32) {
        let mut next = Vec::with_capacity(64);
        let mut used = [false; 32];
        let mut dup = [false; 32];
        for tr in &mut self.tracks {
            tr.predict(dx, dq)
        }
        let cost = |a: &Agent, p: &Agent| {
            let d = (a[0] - p[0]).hypot(a[1] - p[1]);
            let v = (a[4] - p[4]).hypot(a[5] - p[5]);
            (d + 0.5 * v + 10000. * b(v > 7.), d, v)
        };
        let active = |i: &usize| t.mask[96 + *i];
        for i in (0..32).filter(active) {
            let a = t.agent[i];
            let r = range(&a);
            let still = speed(&a) < 0.5;
            let mut tr = Track {
                a,
                n: if first { 12 } else { 1 },
                miss: 0,
                ok: first,
                birth: if first {
                    if still {
                        -1.
                    } else {
                        10000.
                    }
                } else {
                    r
                },
                slip: 0.,
                c: 0.,
                m: 0.,
            };
            let mut best = f32::INFINITY;
            let mut idx = None;
            for (j, p) in self.tracks.iter().enumerate() {
                let (k, d, v) = cost(&a, &p.a);
                dup[j] |= d < 2. && v < 1.5;
                if k < best {
                    best = k;
                    idx = Some((j, d, v))
                }
            }
            if let Some((j, d, dv)) = idx {
                let p = self.tracks[j];
                if d < 3. + 0.05 * r
                    && dv <= 7.
                    && (a[1] - p.a[1]).abs() <= 1.2 + 0.03 * r + 0.2 * a[5].abs()
                    && (0..32).filter(active).min_by(|&i, &j| {
                        cost(&t.agent[i], &p.a)
                            .0
                            .total_cmp(&cost(&t.agent[j], &p.a).0)
                    }) == Some(i)
                {
                    used[j] = true;
                    tr.n = p.n + 1;
                    tr.birth = p.birth;
                    tr.ok = p.ok
                        || tr.n
                            >= if !still {
                                2
                            } else if a[47] < 0.5 && r < 35. {
                                6
                            } else {
                                3
                            };
                    let delta = a[0] - p.a[0];
                    tr.slip = 0.7 * p.slip + 0.3 * delta / 0.1;
                    let f = (-dx / 10.).exp();
                    tr.c = p.c * f + delta.clamp(-0.8 * dx, 0.8 * dx);
                    tr.m = p.m * f + dx;
                }
            }
            next.push(tr);
            if first {
                c.tracks[i] = a;
                c.on[i] = true;
            }
        }
        if first {
            self.tracks = next;
            return;
        }
        next.sort_by(|a, b| range(&a.a).total_cmp(&range(&b.a)));
        let start = next.len();
        for (j, p) in self.tracks.iter_mut().enumerate() {
            if !dup[j] && !used[j] && p.coast() {
                next.push(*p)
            }
        }
        next[start..].sort_by(|a, b| range(&a.a).total_cmp(&range(&b.a)));
        next.truncate(32);
        t.agent.fill([0.; 52]);
        t.mask[96..128].fill(false);
        for (i, p) in next.iter_mut().enumerate() {
            p.a[48] = (p.n as f32 * 0.1).min(5.);
            let mut a = p.a;
            let still = speed(&a) < 0.5;
            let v = dx / 0.1;
            let fake = still && p.n >= 3 && v > 4. && p.slip > 0.45 * v;
            let factor = if still && a[0] > 0. {
                1. + (-p.c / (p.m + 3.)).clamp(0., 0.5)
            } else {
                1.
            };
            for z in a[..40].chunks_exact_mut(8) {
                if fake {
                    z[4] += v
                }
                z[0] /= factor;
                z[1] /= factor
            }
            c.tracks[i] = a;
            c.on[i] = true;
            c.young[i] = p.ok && still && p.n < 12 && p.birth < 32.;
            if p.ok {
                t.agent[i] = a;
                t.mask[96 + i] = !c.young[i]
            }
        }
        self.tracks = next;
    }
}
#[derive(Default)]
struct Flash {
    n: u32,
    on: bool,
    runs: [u32; 6],
    first: bool,
    alien: u32,
    flag: bool,
}
impl Flash {
    fn reset(&mut self) {
        self.runs.fill(99);
        self.flag = false
    }
    fn step(&mut self, seen: usize, color: usize) -> bool {
        let on = seen == color;
        if self.n == 0 {
            self.n = 1;
            self.first = true;
            self.on = on;
            self.reset();
            return false;
        }
        if self.on != on {
            self.runs.rotate_left(1);
            self.runs[5] = if self.first { 99 } else { self.n };
            self.first = false;
            self.n = 1;
            self.on = on
        } else {
            self.n += 1
        }
        self.alien = if seen != 0 && !on { self.alien + 1 } else { 0 };
        self.flag |= self.n <= 13
            && (0..2).all(|i| {
                let q = [self.runs[i], self.runs[i + 2], self.runs[i + 4]];
                let lo = *q.iter().min().unwrap();
                let hi = *q.iter().max().unwrap();
                lo >= 2 && hi <= 13 && hi - lo <= 3
            });
        if on && self.n > 18 {
            self.flag = false
        }
        if self.alien >= 3 {
            self.reset()
        }
        self.flag
    }
}
#[derive(Clone, Copy)]
struct Line {
    x: f32,
    s: f32,
    c: f32,
    m: f32,
    n: f32,
}
impl Default for Line {
    fn default() -> Self {
        Self {
            x: f32::NAN,
            s: 0.,
            c: 0.,
            m: 0.,
            n: 0.,
        }
    }
}
impl Line {
    fn gate(&self, x: f32) -> f32 {
        3.5 + 0.05 * x.max(0.) + (0.25 * self.n).min(6.)
    }
    fn step(&mut self, x: f32, dx: f32, hit: bool) {
        self.c *= (-dx / 10.).exp();
        self.m *= (-dx / 10.).exp();
        self.n += 1.;
        if hit {
            let d = 0.5 * (x - self.x);
            self.x += d;
            self.s += 1.;
            self.c += d.clamp(-0.8 * dx, 0.8 * dx);
            self.m += dx;
            self.n = 0.
        }
    }
}
#[derive(Default)]
pub struct Stabilizer {
    v: Option<(f32, f32)>,
    objects: Objects,
    bsd: Vec<[f32; 2]>,
    a: Line,
    b: Line,
    gone: u32,
    light: [f32; 14],
    color: usize,
    pc: usize,
    pn: u32,
    dark: u32,
    red: Flash,
    amber: Flash,
    phase: usize,
    dwell: f32,
    wait: f32,
    clear_n: u32,
    left: f32,
    elapsed: f32,
}
#[derive(Clone)]
pub struct Context {
    pub tracks: [Agent; 32],
    pub on: [bool; 32],
    pub young: [bool; 32],
    pub d: f32,
    pub scale: f32,
    pub color: usize,
    pub phase: usize,
    pub flash: usize,
    pub easing: usize,
    pub warn: bool,
    pub clear: bool,
    pub arrow: bool,
    pub hold: bool,
    pub proceed: bool,
}
impl Stabilizer {
    fn line(&mut self, x: f32, dx: f32, first: bool) -> (f32, f32) {
        let (a, b) = (&mut self.a, &mut self.b);
        let has = x.is_finite();
        if first {
            a.x = x;
            a.s = crate::b(has);
            return (x, 1.);
        }
        a.x -= dx;
        b.x -= dx;
        if has {
            a.s *= 0.98;
            b.s *= 0.98;
            self.gone = 0
        } else {
            self.gone += 1
        }
        let da = (x - a.x).abs().min(10000.);
        let db = (x - b.x).abs().min(10000.);
        let new = has && (!a.x.is_finite() || da > 40.);
        let ha = has && !new && da < a.gate(x) && da * b.gate(x) <= db * a.gate(x);
        let hb = has && !new && !ha && db < b.gate(x);
        a.step(x, dx, ha);
        b.step(x, dx, hb);
        let init = Line {
            x,
            s: 1.,
            ..Line::default()
        };
        if new {
            *a = init;
            *b = Line::default()
        } else if has && !ha && !hb {
            *b = init
        }
        if b.s > a.s + 20. * crate::b(b.x < FRONT && a.x > FRONT + 2.) {
            std::mem::swap(a, b)
        }
        if self.gone > 20 {
            a.x = f32::NAN;
            b.x = f32::NAN;
            a.s = 0.;
            b.s = 0.
        }
        let scale = 1. + (-a.c / (a.m + 3.)).clamp(-0.4, 0.6);
        (a.x / scale, scale)
    }
    pub fn step(&mut self, t: &mut Tokens) -> Context {
        let v = t.ego[0].max(0.);
        let dq = v * t.ego[2] * 0.1;
        let first = self.v.is_none();
        let (old, od) = self.v.replace((v, dq)).unwrap_or((v, dq));
        let dx = (v + old) * 0.05;
        let mut c = Context {
            tracks: [[0.; 52]; 32],
            on: [false; 32],
            young: [false; 32],
            d: 0.,
            scale: 1.,
            color: 0,
            phase: 0,
            flash: 0,
            easing: 0,
            warn: false,
            clear: true,
            arrow: false,
            hold: false,
            proceed: false,
        };
        self.objects.step(t, &mut c, first, dx, (dq + od) * 0.5);
        let (left, right) = (t.turn(5), t.turn(6));
        let e = &mut t.element;
        let m = &mut t.mask[128..144];
        let si = (0..16)
            .filter(|&i| m[i] && e[i][0] > 0.5)
            .min_by(|&i, &j| e[i][6].total_cmp(&e[j][6]));
        let raw = si.map_or(f32::NAN, |i| e[i][6]);
        let (x, scale) = self.line(raw, dx, first);
        let d = x.min(10000.) - FRONT;
        c.d = d;
        c.scale = scale;
        let li = (0..16).find(|&i| m[i] && e[i][2] > 0.5);
        if first || li.is_some() {
            self.light = e[li.unwrap_or(0)]
        } else {
            self.light[6] -= dx
        }
        let mut seen = 0;
        let mut high = 0.5;
        if li.is_some() {
            for i in 1..=3 {
                if self.light[i + 7] > high {
                    high = self.light[i + 7];
                    seen = i
                }
            }
        }
        if first {
            self.color = seen;
            self.pc = seen
        } else {
            let need =
                [[0, 4, 2, 2], [99, 0, 5, 4], [99, 1, 0, 5], [99, 18, 1, 0]][self.color][seen];
            self.pn = if self.pc == seen { self.pn + 1 } else { 1 };
            self.pc = seen;
            self.dark = if seen == 0 { self.dark + 1 } else { 0 };
            let near = d > 0. && d < 60.;
            let mut lim = if self.color == 1 && v < 4. && d < 20. && d > -2. {
                60
            } else {
                15
            };
            if self.color == 2 && self.dark > 15 && near {
                self.color = 1
            }
            if self.color == 1 && near {
                lim = lim.max(25)
            }
            if self.dark > lim || (seen == 0 && self.light[6] < 0. && !(d > 0. && d < 5000.)) {
                self.color = 0
            } else if seen != 0 && self.pn >= need {
                self.color = seen
            }
        }
        let red = self.red.step(seen, 1);
        let yellow = self.amber.step(seen, 2);
        let still = v < 0.15 && d > -6. && d < 8.;
        self.dwell = if still { self.dwell + 0.1 } else { 0. };
        let mut person = false;
        let mut moving = false;
        for (i, a) in c.tracks.iter().enumerate() {
            if !c.on[i] {
                continue;
            }
            let sp = speed(a);
            let ex = (a[6] * a[2].abs() + a[7] * a[3].abs()) * 0.5;
            let ey = (a[6] * a[3].abs() + a[7] * a[2].abs()) * 0.5;
            person |= a[42] + a[43] > 0.5
                && sp <= 0.5
                && a[0] > FRONT - 0.5
                && a[0] < FRONT + 14.
                && a[1].abs() < 2.4;
            if sp > 0.5 && a[4] <= 0.7 * sp {
                for k in 0..=14 {
                    let t = k as f32 * 0.25;
                    let x = a[0] + a[4] * t;
                    let y = a[1] + a[5] * t;
                    moving |= x + ex > FRONT - 0.5
                        && x - ex < FRONT + 22.
                        && y + ey > if right { -7. } else { -2.2 }
                        && y - ey < if left { 7. } else { 2.2 };
                }
            }
        }
        self.wait = if still && person { self.wait + 0.1 } else { 0. };
        c.clear = !(moving || person && self.wait < 5.);
        self.clear_n = if c.clear { self.clear_n + 1 } else { 0 };
        let p = &mut self.phase;
        if *p == 0 && red && d < 150. && d > -3. {
            *p = 1
        }
        if *p != 3 && (!red || d <= -6.) {
            *p = 0
        }
        if *p == 1 && self.dwell > 1.1999 {
            *p = 2
        }
        if *p == 2 && v > 0.5 {
            *p = 1
        }
        let go = *p == 2 && self.clear_n >= 5;
        if go {
            *p = 3;
            self.left = d + 12.;
            self.elapsed = 0.
        } else {
            self.left -= dx;
            self.elapsed += 0.1
        }
        if *p == 3 {
            if !go && d > 0.3 && d < 5000. && (v < 0.15 && !c.clear || self.elapsed > 15.) {
                *p = if self.elapsed > 15. { 1 } else { 2 }
            } else if self.left <= 0. || self.elapsed > 15. || seen == 3 {
                *p = 0;
                self.red.reset()
            }
        }
        c.phase = *p;
        c.hold = *p == 1 || *p == 2;
        c.proceed = *p == 3;
        c.flash = if red || *p != 0 {
            1
        } else if yellow {
            2
        } else {
            0
        };
        c.color = if c.proceed || c.flash == 2 {
            0
        } else if c.hold {
            1
        } else {
            self.color
        };
        let drop = c.proceed || c.flash == 2 || red && d <= -6.;
        let free = |m: &[bool]| m.iter().position(|x| !*x).unwrap_or(0);
        if si.is_some() || d < 5000. && d > -2. && !drop {
            let i = si.unwrap_or_else(|| free(m));
            if si.is_none() {
                e[i] = [0.; 14];
                e[i][0] = 1.;
                e[i][13] = 0.5
            }
            if d < 5000. {
                e[i][6] = d + FRONT
            }
            m[i] = !(drop && d < 60.);
        }
        let mut l = self.light;
        if li.is_some() && (l[6] - raw).abs() < 0.5 {
            l[6] = d + FRONT
        }
        l[8] = b(c.color == 1);
        l[9] = b(c.color == 2 || c.hold);
        l[10] = b(c.color == 3);
        if li.is_some() || c.color != 0 {
            let i = li.unwrap_or_else(|| free(m));
            e[i] = l;
            m[i] = !drop
        }
        c.arrow = left && li.is_some() && l[11] > 0.5;
        if self.color == 1 && !c.hold {
            c.easing = if self.pc == 3 && self.pn >= 2 {
                2
            } else {
                usize::from(self.dark >= 2)
            }
        }
        c.warn = self.color == 3 && self.pc == 1 && self.pn >= 4;
        self.bsd.push([t.ego[60], t.ego[61]]);
        if self.bsd.len() > 5 {
            self.bsd.remove(0);
        }
        for i in 0..2 {
            t.ego[60 + i] =
                b(self.bsd.iter().map(|a| a[i]).sum::<f32>() >= self.bsd.len() as f32 * 0.5)
        }
        for j in (0..60).step_by(6) {
            t.ego[j + 1] = 0.;
            t.ego[j + 5] = 0.
        }
        c
    }
}
