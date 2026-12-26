//! Short memories of the drawings on the road, after `motion.rs` of
//! `onroad_native` (by jominki354). Each one moves once and stops; after a gap
//! in time it starts at the end state.
use super::mesh::lerp;

/// A jump back or a longer pause than this restarts a memory, s.
const GAP: f64 = 0.6;
fn jumped(dt: f64) -> bool {
    !(-0.02..=GAP).contains(&dt)
}
pub fn ease_out(u: f32) -> f32 {
    1. - (1. - u.clamp(0., 1.)).powi(3)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shown {
    pub on: bool,
    /// How much shows, 0 to 1.
    pub k: f32,
    /// How far the light that passes once has come.
    pub flow: Option<f32>,
}
impl Shown {
    /// Readable from the first frame, gone gradually.
    pub fn presence(&self) -> f32 {
        if self.on {
            self.k.max(0.35)
        } else {
            self.k
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Phase {
    last: Option<f64>,
    on: bool,
    since: Option<f64>,
    from: f32,
    k: f32,
}
impl Phase {
    pub fn follow(&mut self, time: f64, on: bool) -> Shown {
        let goal = f32::from(u8::from(on));
        if self.last.is_none_or(|last| jumped(time - last)) {
            *self = Self {
                last: None,
                on,
                since: None,
                from: goal,
                k: goal,
            };
        }
        if self.on != on {
            (self.on, self.since, self.from) = (on, Some(time), self.k);
        }
        self.last = Some(time);
        let Some(since) = self.since else {
            return Shown {
                on,
                k: self.k,
                flow: None,
            };
        };
        let age = (time - since) as f32;
        let k = if on {
            ease_out(age / 0.2)
        } else {
            (age / 0.25).clamp(0., 1.)
        };
        self.k = self.from + (goal - self.from) * k;
        let flow = age / if on { 0.7 } else { 0.5 };
        Shown {
            on,
            k: self.k,
            flow: (0. ..1.).contains(&flow).then_some(flow),
        }
    }
}

/// On at once, off only after `hold` seconds; slides between 0 and 1.
#[derive(Clone, Copy, Debug, Default)]
pub struct Linger {
    last: Option<f64>,
    lit: Option<f64>,
    k: f32,
}
impl Linger {
    pub fn follow(&mut self, time: f64, on: bool, hold: f64, fade: f32) -> f32 {
        let step = self.last.map(|last| time - last).filter(|dt| !jumped(*dt));
        if on || step.is_none() {
            self.lit = on.then_some(time);
        }
        let held = self.lit.is_some_and(|lit| time - lit <= hold);
        self.k = match step {
            None => f32::from(u8::from(on)),
            Some(dt) => {
                let moved = dt.max(0.) as f32 / fade;
                (self.k + if held { moved } else { -moved }).clamp(0., 1.)
            }
        };
        self.last = Some(time);
        self.k * self.k * (3. - 2. * self.k)
    }
}

/// Takes a new value after it lasted `wait` seconds, then blends for `fade`.
/// Gives the value before, the value now and how far the blend has come.
#[derive(Clone, Copy, Debug)]
pub struct Settle<T> {
    now: Option<Settling<T>>,
}
#[derive(Clone, Copy, Debug)]
struct Settling<T> {
    from: T,
    value: T,
    k: f32,
    want: T,
    run: f32,
    time: f64,
}
impl<T> Default for Settle<T> {
    fn default() -> Self {
        Self { now: None }
    }
}
impl<T: Copy + PartialEq> Settle<T> {
    pub fn follow(&mut self, time: f64, value: T, wait: f32, fade: f32) -> (T, T, f32) {
        let mut now = match self.now.filter(|now| !jumped(time - now.time)) {
            Some(now) => now,
            None => Settling {
                from: value,
                value,
                k: 1.,
                want: value,
                run: 0.,
                time,
            },
        };
        let dt = (time - now.time).max(0.) as f32;
        now.k = (now.k + dt / fade.max(1e-3)).min(1.);
        now.run = if value == now.want { now.run + dt } else { 0. };
        (now.want, now.time) = (value, time);
        if value != now.value && now.run >= wait - 1e-3 {
            (now.from, now.value, now.k) = (now.value, value, 0.);
        }
        self.now = Some(now);
        (now.from, now.value, now.k)
    }
}

/// Changes a trembling number only every `interval` seconds, or at a jump.
#[derive(Clone, Copy, Debug, Default)]
pub struct Hold(Option<(f64, f32)>);
impl Hold {
    pub fn follow(&mut self, time: f64, value: f32, interval: f64, jump: f32) -> f32 {
        if let Some((since, held)) = self.0 {
            if (0. ..interval).contains(&(time - since)) && (value - held).abs() <= jump {
                return held;
            }
        }
        self.0 = Some((time, value));
        value
    }
}

/// How far the path reaches: quick when a lead gets nearer, slow when it goes.
#[derive(Clone, Copy, Debug, Default)]
pub struct Reach(Option<(f64, f32)>);
impl Reach {
    pub fn follow(&mut self, time: f64, lead: Option<f32>) -> f32 {
        const FARTHEST: f32 = 110.;
        let want = 1. / lead.filter(|d| *d > 2.).unwrap_or(FARTHEST).min(FARTHEST);
        let near = match self.0 {
            Some((last, near)) if (0. ..=0.3).contains(&(time - last)) => {
                lerp(near, want, if want > near { 0.4 } else { 0.16 })
            }
            _ => want,
        };
        self.0 = Some((time, near));
        1. / near
    }
}
