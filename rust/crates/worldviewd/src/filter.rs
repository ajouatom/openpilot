//! Reference candidate ranking and safety filter for worldview plans.
use crate::{stabilize::Context, *};
type Path = [[f32; 3]; 16];
#[derive(Default)]
pub struct Filter {
    pub allow_no_bsd: bool,
    bends: Vec<f32>,
    last: Option<f32>,
    release: i32,
    stop: bool,
    amber: bool,
    going: bool,
    seconds: f32,
    initial: f32,
}
#[derive(Default, Clone)]
pub struct Plan {
    pub pick: usize,
    pub k: f32,
    pub a: f32,
    pub path: Path,
    pub blocked: bool,
    pub lat_blocked: bool,
    pub stay_fallback: bool,
}
fn sq(x: f32) -> f32 {
    x * x
}
fn wrap(t: f32) -> f32 {
    t.sin().atan2(t.cos()).abs()
}
fn nearest(p: &[[f32; 4]], x: f32, y: f32) -> (f32, f32) {
    let q = p
        .iter()
        .min_by(|a, d| {
            let f = |v: &&[f32; 4]| sq(x - v[0]) + sq(y - v[1]);
            f(a).total_cmp(&f(d))
        })
        .unwrap();
    (
        -(x - q[0]) * q[3] + (y - q[1]) * q[2],
        ((x - q[0]) * q[2] + (y - q[1]) * q[3]).abs(),
    )
}
struct Road {
    p: Vec<[f32; 4]>,
    ok: bool,
    w: f32,
    l: f32,
    bend: f32,
    blocked: [bool; 2],
    neighbors: [bool; 2],
    turn: [bool; 2],
}
impl Road {
    fn read(t: &Tokens, c: &Context, allow_no_bsd: bool) -> Self {
        let active = |i: usize| t.mask[i] && t.lane[i][53] < 0.5;
        let points = |i: usize| {
            t.lane[i][..40]
                .chunks_exact(4)
                .map(|s| s.try_into().unwrap())
                .collect::<Vec<[f32; 4]>>()
        };
        let mut idx = 0;
        let mut cost = 10000.;
        let mut lanes = Vec::new();
        for i in (0..96).filter(|i| active(*i)) {
            let (l, d) = nearest(&points(i), 6., 0.);
            if d < 6. {
                lanes.push(-l)
            }
            let val = l.abs() + 100. * b(t.lane[i][54] > 0.5);
            if l.abs() < 2.5 && d < 4. && val < cost {
                idx = i;
                cost = val
            }
        }
        let mut p = points(idx);
        let ok = cost < 5000.;
        let mut gap = 1.5;
        let mut second = None;
        for i in (0..96).filter(|i| active(*i) && (t.lane[*i][54] > 0.5) == (t.lane[idx][54] > 0.5))
        {
            let d = (t.lane[i][0] - p[9][0]).hypot(t.lane[i][1] - p[9][1]);
            if d < gap {
                gap = d;
                second = Some(i)
            }
        }
        if let Some(i) = second {
            p.extend(points(i))
        }
        let w = if ok {
            t.lane[idx][40].clamp(2.6, 4.)
        } else {
            3.25
        };
        let l = if ok { nearest(&p, 0., 0.).0 } else { 0. };
        let inside: Vec<_> = p.iter().filter(|q| q[0] > -3. && q[0] < 35.).collect();
        let mut bend = 0.;
        if let (Some(a), Some(d)) = (inside.first(), inside.last()) {
            let len = (a[0] - d[0]).hypot(a[1] - d[1]);
            if ok && len > 8. {
                let q = d[3].atan2(d[2]) - a[3].atan2(a[2]);
                bend = (q.sin().atan2(q.cos()) / len).clamp(-0.05, 0.05)
            }
        }
        let mut neighbors = [false; 2];
        let mut blocked = [false; 2];
        let v = t.ego[0];
        for (j, s) in [1., -1.].into_iter().enumerate() {
            neighbors[j] = lanes.iter().any(|z| (z + l - s * w).abs() < 0.4 * w);
            blocked[j] = (!allow_no_bsd && t.ego[62] < 0.5) || t.ego[60 + j] > 0.5;
            for (i, q) in c.tracks.iter().enumerate() {
                if !c.on[i] || q[2] <= 0.5 || q[0] <= -15. || q[0] >= 25. {
                    continue;
                }
                let (y, d) = nearest(&p, q[0], q[1]);
                let y = if ok && d < 4. { y } else { q[1] + l };
                let a = q[0] - q[6] / 2. - FRONT;
                let g = -q[0] - q[6] / 2. - 0.79;
                let risk = a < 2. + 0.15 * v && g < 2.5 + 0.25 * v.min(20.)
                    || a > 0. && a < 3. * (v - q[4])
                    || g > 0. && g < 3. * (q[4] - v);
                blocked[j] |= risk && (y - s * w).abs() < 2.2 && s * (y - l) > 1.2
            }
        }
        Self {
            p,
            ok,
            w,
            l,
            bend,
            blocked,
            neighbors,
            turn: [t.turn(5), t.turn(6)],
        }
    }
    fn follow(&self, v: f32) -> f32 {
        let dist =
            |q: &&[f32; 4]| (q[0].hypot(q[1]) - (1.2 * v).max(6.)).abs() + 10000. * b(q[0] < 1.);
        let q = self
            .p
            .iter()
            .min_by(|a, d| dist(a).total_cmp(&dist(d)))
            .unwrap();
        (2. * q[1] / (sq(q[0]) + sq(q[1])).max(1.)).clamp(-0.2, 0.2)
    }
}
pub fn restore(src: &[f32], v: f32) -> Path {
    std::array::from_fn(|j| {
        [
            src[3 * j] + v * ((j + 1) as f32 * 0.5),
            src[3 * j + 1],
            src[3 * j + 2] + v,
        ]
    })
}
fn command(tr: &Path, v: f32, k: f32) -> (f32, f32) {
    let mut far = 0.;
    let (mut x, mut y) = (0., 0.);
    let mut lens = [0.; 16];
    for (i, q) in tr.iter().enumerate() {
        far += (q[0] - x).hypot(q[1] - y);
        lens[i] = far;
        x = q[0];
        y = q[1]
    }
    let look = (0.9 * v).max(4.).min(far.max(0.01));
    let j = lens.partition_point(|l| *l < look).min(15);
    let (s, p) = if j == 0 {
        (0., [0.; 3])
    } else {
        (lens[j - 1], tr[j - 1])
    };
    let f = ((look - s) / (lens[j] - s).max(0.001)).clamp(0., 1.);
    x = p[0] + f * (tr[j][0] - p[0]);
    y = p[1] + f * (tr[j][1] - p[1]);
    let k = if far < 1.5 {
        k
    } else {
        2. * y / (x * x + y * y).max(1.)
    };
    let a = if v < 1. && tr[1][2] < 0.3 {
        -1.
    } else {
        (tr[0][2] - v + 0.5 * (tr[1][2] - v)) * 1.1
    };
    (k.clamp(-0.2, 0.2), a.clamp(-4., 2.))
}
fn heading(x: f32, y: f32, last: &mut [f32; 3]) -> (f32, f32, f32) {
    let dx = x - last[0];
    let dy = y - last[1];
    let d = dx.hypot(dy);
    let yaw = if d < 0.15 { last[2] } else { dy.atan2(dx) };
    let delta = wrap(yaw - last[2]);
    *last = [x, y, yaw];
    (yaw, d, delta)
}
fn overlap(p: [f32; 3], a: &Agent, t: f32, bend: f32) -> (bool, bool) {
    let sp = a[4].hypot(a[5]);
    let cross = a[4] < 0.7 * sp && sp > 1.;
    let turn = if a[4] > 0.8 * sp && sp > 2. {
        bend * sp * t * t * 0.5
    } else {
        0.
    };
    let (sa, ca) = p[2].sin_cos();
    let (sb, cb) = a[3].atan2(a[2]).sin_cos();
    let dx = a[0] + a[4] * t - turn * a[5] - p[0] - 1.5275 * ca;
    let dy = a[1] + a[5] * t + turn * a[4] - p[1] - 1.5275 * sa;
    let c = (ca * cb + sa * sb).abs();
    let s = (sa * cb - ca * sb).abs();
    let ha = 2.9175;
    let hb = a[6] * 0.5 + 0.1 * sp * t * b(cross);
    let wb = a[7] * 0.5;
    let test = |margin: f32| {
        let wa = 0.945 + margin + 0.35 * b(a[42] + a[43] > 0.5);
        (dx * ca + dy * sa).abs() <= ha + hb * c + wb * s
            && (-dx * sa + dy * ca).abs() <= wa + hb * s + wb * c
            && (dx * cb + dy * sb).abs() <= hb + ha * c + wa * s
            && (-dx * sb + dy * cb).abs() <= wb + ha * s + wa * c
    };
    let hit = test(0.05);
    (hit, !hit && test((0.25 - 0.05 * t).max(0.05)))
}
#[derive(Default, Clone)]
struct Candidate {
    plan: Plan,
    hit: bool,
    firm: bool,
    thin: bool,
    dist: f32,
    score: f32,
    confirmed: f32,
    lat: bool,
    bend: bool,
    new: bool,
}
fn candidate(
    t: &Tokens,
    c: &Context,
    r: &Road,
    stop: bool,
    tr: Path,
    id: usize,
    score: f32,
) -> Candidate {
    let v = t.ego[0];
    let (k, a) = command(&tr, v, t.ego[2]);
    let mut q = Candidate {
        plan: Plan {
            pick: id,
            k,
            a,
            path: tr,
            blocked: false,
            lat_blocked: false,
            stay_fallback: false,
        },
        ..Default::default()
    };
    let mut last = [0.; 3];
    let mut curv = false;
    let mut fine = [[0.; 3]; 16];
    for (i, p) in tr.iter().take(8).enumerate() {
        fine[2 * i] = [(p[0] + last[0]) * 0.5, (p[1] + last[1]) * 0.5, 0.];
        fine[2 * i + 1] = [p[0], p[1], 0.];
        let (_, ds, delta) = heading(p[0], p[1], &mut last);
        let kap = delta / ds.max(0.5);
        let speed = p[2].max(1.);
        if i < 6 {
            curv |= kap > 0.23
                || sq(speed) * kap > 1.1 * (4.5 - 1.5 * ((speed * 3.6 - 80.) / 40.).clamp(0., 1.))
        }
        q.bend |= delta / ds.max(1.) * sq(p[2]) > 0.8
    }
    let mut far = [0f32; 2];
    let mut dist = [0.; 17];
    last = [0.; 3];
    for (i, p) in fine.iter_mut().enumerate() {
        let (yaw, ds, _) = heading(p[0], p[1], &mut last);
        p[2] = yaw;
        dist[i + 1] = dist[i] + ds;
        if i < 12 && r.ok {
            let (l, d) = nearest(&r.p, p[0], p[1]);
            if d < 4. {
                far[0] = far[0].max(l - r.l).min(5.);
                far[1] = far[1].max(r.l - l).min(5.)
            }
        }
    }
    let mut back = 0.;
    let mut edge = 0.;
    let mut leave = false;
    for (j, &distance) in far.iter().enumerate() {
        let l = if j == 0 { r.l } else { -r.l };
        let out =
            !r.turn[j] && distance + l > (r.w * 0.5 - 0.945 + 0.15).max(l + 0.1) || id / 4 == j + 1;
        leave |= out;
        if out && r.blocked[j] {
            back += 100. * distance;
            q.lat = true
        }
        if r.ok && !r.neighbors[j] && !r.turn[j] {
            edge += (distance + l - (r.w * 0.5 - 0.945 - 0.1).max(l + 0.05)).max(0.)
        }
    }
    let mut pen = 0.;
    let mut firm = 0.;
    for (j, z) in t.agent.iter().enumerate() {
        if !(t.mask[96 + j] || c.young[j]) || z[0] < 1. && z[1].abs() < 1.6 {
            continue;
        }
        let beside = z[1].abs() > 2.2 && z[4] > 2. && z[4] >= 0.7 * z[4].hypot(z[5]);
        for (i, p) in fine.iter().enumerate() {
            if beside && !leave && i >= 8 {
                break;
            }
            let (h, thin) = overlap(*p, z, (i + 1) as f32 * 0.25, r.bend);
            q.thin |= thin && !c.young[j];
            if h {
                let price = 1000. + 50. * (16 - i) as f32 / 16.;
                if price > pen {
                    pen = price;
                    q.dist = dist[i]
                }
                if !c.young[j] {
                    firm = f32::max(firm, price)
                }
                break;
            }
        }
    }
    q.hit = pen > 0.;
    q.firm = firm > 0.;
    q.new = pen > firm;
    let over = stop && dist[16] > (c.d - 0.5).max(0.3);
    let rest = 300. * b(q.thin)
        + 400. * b(q.lat)
        + back
        + 20. * b(edge > 0.)
        + 60. * edge
        + 1100. * b(edge > 0.8)
        + 200. * b(over)
        + 60. * b(curv);
    q.score = score - pen - rest;
    q.confirmed = score - firm - rest;
    q.plan.blocked = q.hit || q.lat || curv || over || edge > 0.;
    q.plan.lat_blocked = curv || edge > 0.8;
    q
}
impl Filter {
    fn line(&mut self, c: &Context, v: f32) {
        let d = c.d;
        let need = sq(v) / (2. * (d - 0.7).max(0.3));
        let there = d > -1.5 && d < 120.;
        let red = there && (c.color == 1 && !c.arrow || c.hold);
        let amber = there && c.color == 2 && !c.hold;
        if !self.amber {
            self.initial = v
        }
        let shy = sq(v) / (2. * (0.88 * d - 0.7).max(0.3));
        let go = shy > 3.4 || shy > 2.4 && d < 2.2 * v;
        let dt = ((self.initial - 14.) / 6.).clamp(0., 1.);
        self.stop = red && (need <= 3.9 || self.stop || v < 3.)
            || amber
                && (self.stop
                    && (need < 3.2
                        || self.seconds + d / (v.max(1.) * c.scale) > 2.7 + dt
                        || v < 0.75 * self.initial
                        || c.scale < 1.04)
                    || !self.amber && !go
                    || self.going && self.seconds + d / v.max(1.) > 3. + dt && need < 3.4);
        self.seconds = if c.color == 2 || c.color == 1 && self.seconds > 0. {
            self.seconds + 0.1
        } else {
            0.
        };
        self.going = amber && !self.stop;
        self.amber = amber || self.amber && red;
    }
    fn floor(&self, t: &Tokens, c: &Context, r: &Road, q: &Candidate, v: f32) -> f32 {
        let reach = 12. + 3. * v;
        let mut lead = 0f32;
        let mut wary = false;
        if matches!(q.plan.pick / 4, 1 | 2) || v < 1. {
            return -10000.;
        }
        for (i, a) in c.tracks.iter().enumerate() {
            if !c.on[i] && !c.young[i] {
                continue;
            }
            let (x, y, vx, vy) = (a[0], a[1], a[4], a[5]);
            let gap = x - a[6] / 2. - FRONT;
            let near =
                gap < 4. + 1.2 * v || sq((v - vx).max(0.)) / (2. * (gap - 3.).max(0.5)) > 0.3;
            let (l, d) = nearest(&r.p, x, y);
            let band = if vy.abs() < 0.3 && vx > 1. { 2.3 } else { 2.9 };
            let ey = if d < 4. && r.ok {
                (l - r.l).abs()
            } else {
                y.abs()
            };
            let path = x > -2.
                && x < reach
                && near
                && (ey < band + if d < 4. && r.ok { 0. } else { 0.08 * x.max(0.) }
                    || y.abs() < band);
            let enter = x > -8.
                && x < reach + v
                && y.abs() < 30.
                && vy.abs() > 0.4
                && vy * y < 0.
                && (vx.abs() < 0.8 * vx.hypot(vy) || y.abs() < 6. && near);
            let soft = a[42] + a[43] > 0.5;
            if enter || a[43] > 0.5 && x > 0. && x < reach && y.abs() < 5.5 {
                return -10000.;
            }
            if path {
                if soft || vy.abs() >= 0.8 || ey >= 1.6 {
                    return -10000.;
                }
                lead = lead.min(
                    -1.3 * sq((v - (vx - 3.).max(0.)).max(0.)) / (2. * (0.9 * gap - 2.5).max(0.5))
                        - 0.4,
                )
            }
            wary |= x > -8. && vy.abs() > 0.6 && vx.abs() < 2. * vy.abs()
                || soft && x > 0. && x < reach + v && y.abs() < 8.
                || x > 0. && x < reach && y.abs() < 4.5 && v - vx > 8.;
        }
        let limit = (0..96)
            .filter(|i| t.mask[*i])
            .map(|i| t.lane[i][49])
            .fold(0., f32::max);
        wary |= limit > 0. && v > limit + 0.5
            || (0..16).any(|i| t.mask[128 + i] && t.element[i][6] > 0. && t.element[i][6] < 120.);
        let road = if (r.turn[0] || r.turn[1]) && !self.stop {
            if v > 8. {
                -2.8
            } else {
                -1.4
            }
        } else if q.bend {
            -1.4
        } else {
            0.
        };
        lead.min(road).min(if self.stop {
            (-1.3 * v * v / (2. * (c.d - 2.2).max(0.5)) - 0.3).min(-1.2)
        } else if self.going {
            -0.2
        } else if wary {
            -1.2
        } else {
            -0.6
        })
    }
    pub fn step(
        &mut self,
        t: &Tokens,
        c: &Context,
        res: &[f32],
        mode: &[f32],
        costs: &[f32],
    ) -> Plan {
        let v = t.ego[0];
        self.line(c, v);
        let mut r = Road::read(t, c, self.allow_no_bsd);
        self.bends.push(r.bend);
        if self.bends.len() > 5 {
            self.bends.remove(0);
        }
        let mut sorted = self.bends.clone();
        sorted.sort_by(f32::total_cmp);
        r.bend = sorted[(sorted.len() - 1) / 2];
        let mut best = None;
        let mut fallback = None;
        let mut collision = false;
        let mut new = false;
        let mut stay = true;
        for i in 0..24 {
            let mut score = mode[i];
            for (j, w) in [2., 1., 0.2, 1.5, 0.3, 0., 0.5, 0.5]
                .into_iter()
                .enumerate()
            {
                score -= w / (1. + (-costs[8 * i + j]).exp())
            }
            let q = candidate(t, c, &r, self.stop, restore(&res[i * 48..], v), i, score);
            collision |= q.hit;
            new |= q.new;
            stay &= q.lat;
            if fallback
                .as_ref()
                .is_none_or(|p: &Candidate| p.confirmed < q.confirmed)
            {
                fallback = Some(q.clone())
            }
            if best.as_ref().is_none_or(|p: &Candidate| p.score < q.score) {
                best = Some(q)
            }
        }
        let q = best.unwrap();
        let ps = fallback.unwrap();
        let only = new && !ps.firm;
        let em = q.hit && !only;
        let d = c.d;
        let mut a = q.plan.a;
        if q.hit {
            a = a.min(-(v * v / (2. * (q.dist - 1.).max(0.5)) * 1.15).clamp(0.5, 4.))
        } else if q.thin && v > 6. {
            a = a.min(-1.2)
        }
        if only {
            a = ps.plan.a.min(a.max(-1.4))
        }
        if !em {
            a = a.max(self.floor(t, c, &r, &q, v))
        }
        let ds = d - 0.1 * (d - 4.).clamp(0., 60.);
        if self.stop {
            let gap = (ds - 2.2).max(v * v / 7.).min(ds - 0.7).max(0.05);
            let nd = v * v / (2. * gap);
            let mut cap = if nd > 1.8 { -nd * 1.1 } else { 9. };
            if ds < 14. {
                cap = cap.min(((2.2 * (ds - 2.2).max(0.)).sqrt() - v) * 2.)
            }
            if v < 0.3 && ds < 8. {
                cap = -0.5
            }
            a = a.min(cap)
        }
        let near = |dist: f32| {
            (0..32).any(|i| {
                let z = t.agent[i];
                (t.mask[96 + i] || c.young[i]) && z[0] > 2. && z[0] < dist && z[1].abs() < 2.
            })
        };
        let nd = v * v / (2. * (d - 2.2).max(0.5));
        let free = !em && !near(8. + 1.5 * v);
        if free && c.easing == 2 && nd < 2.2 {
            a = a.max(-1.)
        }
        if free && c.easing == 1 && d > 0. {
            let far = nd < 1.3 + 1.4 * (d / 50.).clamp(0., 1.) && d > 10.;
            a = a.max(if far {
                -1.4
            } else {
                (-1.1 * v * v / (2. * (ds - 2.).max(0.5))).min(-1.4)
            })
        }
        if c.phase == 1
            && !near(12.)
            && !em
            && v < (0.25 * (d - 2.6)).clamp(0.8, 4.)
            && d > 2.6
            && d < 150.
            && !(v < 0.15 && d < 3.4)
        {
            a = a.max(0.45)
        }
        if c.warn && v > 3. && d > 0. && d < 120. && nd > 0.7 {
            a = a.min(-1.2)
        }
        if v > 5.
            && c.tracks.iter().enumerate().any(|(i, z)| {
                c.on[i]
                    && z[43] > 0.5
                    && z[50] > 0.5
                    && z[0] > 4.
                    && z[0] < 3.5 * v + 4.
                    && z[1].abs() < 5.
                    && z[1] * z[5] < 0.5
            })
        {
            a = a.min(-1.)
        }
        let depart = c.proceed && c.clear && !near(12.) && v < 3. && !self.stop && !em;
        if depart {
            a = a.max(0.7)
        }
        let prev = self.last.unwrap_or(a);
        self.release = if em || prev < -1.5 && collision && !only {
            5
        } else {
            self.release - 1
        };
        if self.release > 0 && !em && !depart {
            a = a.min(prev + if collision { 0.4 } else { 1. })
        }
        let mut plan = q.plan;
        plan.a = a.clamp(-4., 2.);
        self.last = Some(plan.a);
        if stay && r.ok && v > 3. {
            plan.k = r.follow(v);
            plan.stay_fallback = true;
            plan.lat_blocked = false;
        }
        plan
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::stabilize::Stabilizer;

    fn straight_tokens(bsd_equipped: bool, left_bsd: bool, adjacent_car: bool) -> Tokens {
        let mut t = Tokens::default();
        t.ego[0] = 15.;
        t.ego[60] = b(left_bsd);
        t.ego[62] = b(bsd_equipped);
        t.mask[160] = true;
        for (idx, y) in [(0, 0.0f32), (1, 3.3f32)] {
            for j in 0..10 {
                t.lane[idx][4 * j..4 * j + 4].copy_from_slice(&[j as f32 * 5., y, 1., 0.]);
            }
            t.lane[idx][40] = 3.3;
            t.mask[idx] = true;
        }
        if adjacent_car {
            t.agent[0][..8].copy_from_slice(&[6., 3.3, 1., 0., 15., 0., 4.6, 1.9]);
            t.agent[0][40] = 1.;
            t.mask[96] = true;
        }
        t
    }

    fn lc_left_inputs() -> (Vec<f32>, Vec<f32>, Vec<f32>) {
        let mut res = vec![0.0f32; 24 * 48];
        // Mode 4 (id/4 == 1 => left lane change): smooth +3.3m shift over 8s.
        for j in 0..16 {
            let f = ((j + 1) as f32 / 10.).clamp(0., 1.);
            res[4 * 48 + 3 * j + 1] = 3.3 * f;
        }
        let mut mode = vec![0.0f32; 24];
        mode[4] = 5.0;
        let costs = vec![-10.0f32; 24 * 8];
        (res, mode, costs)
    }

    #[test]
    fn allow_no_bsd_enables_unequipped_lc_while_keeping_bsd_and_ttc_guards() {
        let (res, mode, costs) = lc_left_inputs();

        // Default (allow_no_bsd = false): bsd_equipped=0 blocks left lane change.
        let mut t = straight_tokens(false, false, false);
        let c = Stabilizer::default().step(&mut t);
        let p_strict = Filter::default().step(&t, &c, &res, &mode, &costs);
        assert_ne!(p_strict.pick / 4, 1);

        // allow_no_bsd = true: bsd_equipped=0 permits left lane change when clear.
        let mut t = straight_tokens(false, false, false);
        let c = Stabilizer::default().step(&mut t);
        let mut f = Filter {
            allow_no_bsd: true,
            ..Filter::default()
        };
        let p_open = f.step(&t, &c, &res, &mode, &costs);
        assert_eq!(p_open.pick, 4);
        assert!(!p_open.blocked);

        // allow_no_bsd = true still respects an active BSD alert if present.
        let mut t = straight_tokens(false, true, false);
        let c = Stabilizer::default().step(&mut t);
        let mut f = Filter {
            allow_no_bsd: true,
            ..Filter::default()
        };
        assert_ne!(f.step(&t, &c, &res, &mode, &costs).pick / 4, 1);

        // allow_no_bsd = true still respects visible adjacent vehicle gap/TTC guard.
        let mut t = straight_tokens(false, false, true);
        let c = Stabilizer::default().step(&mut t);
        let mut f = Filter {
            allow_no_bsd: true,
            ..Filter::default()
        };
        assert_ne!(f.step(&t, &c, &res, &mode, &costs).pick / 4, 1);
    }
}
