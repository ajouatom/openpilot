//! One running engine, sample by sample.
//!
//! A sum of engine orders, as car makers do it: each order is a tone that rises with
//! the revs, and its level follows the revs and the pedal (`Spec::orders`). The first
//! version (12-22) sent pulses through an exhaust pipe instead. The pipe's own notes
//! were louder than the engine's, so the strongest tone stayed between 130 and 330 Hz
//! from 1,000 to 5,000 rpm, and the owner heard one register for all speeds.
use crate::{
    effects::{Effects, Now},
    spec::{self, Spec, ORDERS},
    Drive, Tone, RATE,
};
use std::f32::consts::TAU;

const FS: f32 = RATE as f32;
pub(crate) const DT: f32 = 1. / FS;
const IDLE: f32 = 800.;
/// Where the limiter starts to cut and what counts as full speed.
const LIMITER: f32 = 6650.;
const REDLINE: f32 = 6700.;
/// From the paddle to the jolt the car makes: the ignition cut belongs there.
const JOLT: f32 = 0.2;
const CUT: f32 = 0.08;
/// The levels of the orders are worked out this often, in samples.
const BLOCK: usize = 32;

pub(crate) fn pole(seconds: f32) -> f32 {
    1. - (-1. / (seconds * FS)).exp()
}

fn corner(hz: f32) -> f32 {
    1. - (-TAU * hz / FS).exp()
}

fn gain(db: f32) -> f32 {
    10_f32.powf(db / 20.)
}

#[derive(Clone, Copy, Default)]
struct Biquad {
    b: [f32; 3],
    a: [f32; 2],
    z: [f32; 2],
}

impl Biquad {
    fn new(b: [f32; 3], a: [f32; 3]) -> Self {
        Self {
            b: b.map(|v| v / a[0]),
            a: [a[1] / a[0], a[2] / a[0]],
            z: [0.; 2],
        }
    }
    fn peak([hz, q, db]: [f32; 3]) -> Self {
        let (w, g) = (TAU * hz / FS, 10_f32.powf(db / 40.));
        let (al, c) = (w.sin() / (2. * q), w.cos());
        Self::new(
            [1. + al * g, -2. * c, 1. - al * g],
            [1. + al / g, -2. * c, 1. - al / g],
        )
    }
    fn high_pass(hz: f32, q: f32) -> Self {
        let w = TAU * hz / FS;
        let (al, c) = (w.sin() / (2. * q), w.cos());
        let k = f32::midpoint(1., c);
        Self::new([k, -2. * k, k], [1. + al, -2. * c, 1. - al])
    }
    fn run(&mut self, x: f32) -> f32 {
        let y = self.b[0] * x + self.z[0];
        self.z[0] = self.b[1] * x - self.a[0] * y + self.z[1];
        self.z[1] = self.b[2] * x - self.a[1] * y;
        y
    }
}

/// A band of noise whose place moves with the revs (state variable filter).
#[derive(Clone, Copy, Default)]
pub(crate) struct Band {
    low: f32,
    band: f32,
}

impl Band {
    pub fn run(&mut self, x: f32, hz: f32, damping: f32) -> f32 {
        let f = 2. * (std::f32::consts::PI * hz / FS).sin();
        self.low += f * self.band;
        let high = x - self.low - damping * self.band;
        self.band += f * high;
        self.band
    }
}

/// Fuel that burns in the exhaust: a thump that falls in pitch, and some hiss.
#[derive(Clone, Copy, Default)]
struct Pop {
    level: f32,
    age: f32,
    hz: f32,
    phase: f32,
}

pub struct Engine {
    spec: &'static Spec,
    /// `Tone`, 0 to 1.
    pops_tone: f32,
    low_tone: f32,
    rough_tone: f32,
    noise: u32,
    drive: Drive,
    rpm: f32,
    load: f32,
    /// Fades the voice in and out.
    on: f32,
    /// Seconds since the engine was started.
    age: f32,
    phase: f32,
    firing: usize,
    /// Strength of the present firing and what is heard of it.
    fire: [f32; 2],
    wander: f32,
    /// sin and cos part of every order, and their change per sample.
    level: [[f32; 2]; ORDERS + 1],
    step: [[f32; 2]; ORDERS + 1],
    tick: usize,
    /// Seconds until the next thing happens: ignition cut, its end, the blip.
    cut_in: f32,
    cut_left: f32,
    blip_in: f32,
    blip_left: f32,
    /// How hot the exhaust is, the fuel left in it after lifting off, and the pops.
    heat: f32,
    fuel: f32,
    wait: f32,
    again: f32,
    pops: [Pop; 4],
    pop_low: f32,
    pulled: f32,
    boost: f32,
    vent: f32,
    whistle: f32,
    limiter: f32,
    rush: Band,
    intake: Band,
    vent_band: Band,
    rumble: Biquad,
    body: [Biquad; 2],
    shelf: f32,
    small: [Biquad; 2],
    partials: [f32; 16],
    muffler: [f32; 2],
    jolt: f32,
    pub(crate) effects: Option<Effects>,
}

impl Engine {
    pub fn new(id: u8) -> Self {
        let spec = spec::of(id);
        Self {
            spec,
            pops_tone: 0.5,
            low_tone: 0.5,
            rough_tone: 0.5,
            noise: 0x9E37_79B9,
            drive: Drive::default(),
            rpm: IDLE,
            load: 0.,
            on: 0.,
            age: 0.,
            phase: 0.,
            firing: 0,
            fire: [1.; 2],
            wander: 0.,
            level: [[0.; 2]; ORDERS + 1],
            step: [[0.; 2]; ORDERS + 1],
            tick: 0,
            cut_in: -1.,
            cut_left: 0.,
            blip_in: -1.,
            blip_left: 0.,
            heat: 0.,
            fuel: 0.,
            wait: 0.,
            again: 0.,
            pops: [Pop::default(); 4],
            pop_low: 0.,
            pulled: 0.,
            boost: 0.,
            vent: 0.,
            whistle: 0.,
            limiter: 0.,
            rush: Band::default(),
            intake: Band::default(),
            vent_band: Band::default(),
            rumble: Biquad::high_pass(30., 0.7),
            body: spec.body.map(Biquad::peak),
            shelf: 0.,
            small: [Biquad::high_pass(210., 0.8), Biquad::peak([1500., 0.7, 5.])],
            partials: [0.; 16],
            muffler: [0.; 2],
            jolt: JOLT,
            effects: spec.effects.then(Effects::new),
        }
    }

    /// Takes the time the sound needs to the ear off the wait for the jolt.
    pub fn latency(&mut self, seconds: f32) {
        self.jolt = (JOLT - seconds).max(0.);
    }

    pub fn tone(&mut self, tone: Tone) {
        let part = |percent: u8| f32::from(percent) / 100.;
        self.pops_tone = part(tone.pops);
        self.low_tone = part(tone.low);
        self.rough_tone = part(tone.rough);
    }

    pub fn set(&mut self, drive: Drive) {
        let drive = Drive {
            rpm: if drive.rpm.is_finite() {
                drive.rpm.clamp(0., 9000.)
            } else {
                IDLE
            },
            load: if drive.load.is_finite() {
                drive.load.clamp(0., 1.)
            } else {
                0.
            },
            ..drive
        };
        let (from, to) = (self.drive.gear, drive.gear);
        if from == 0 && to > 0 {
            if self.silent() {
                self.age = 0.;
                self.rpm = drive.rpm.max(IDLE);
            }
        } else if to > from {
            self.cut_in = self.jolt;
        } else if to > 0 && to < from {
            self.blip_in = (self.jolt - 0.06).max(0.);
        }
        self.drive = drive;
    }

    pub fn silent(&self) -> bool {
        self.drive.gear == 0 && self.on < 1e-4
    }

    /// Overwrites `out`. `small_speaker` drops what a phone-size speaker cannot
    /// play and leans on the overtones, from which the ear rebuilds the pitch.
    pub fn render(&mut self, out: &mut [f32], small_speaker: bool) {
        for x in out {
            *x = if self.silent() {
                self.on = 0.;
                0.
            } else {
                self.sample(small_speaker)
            };
        }
    }

    fn white(&mut self) -> f32 {
        self.noise ^= self.noise << 13;
        self.noise ^= self.noise >> 17;
        self.noise ^= self.noise << 5;
        self.noise as f32 / 2_147_483_648. - 1.
    }

    /// 0 to 1.
    fn chance(&mut self) -> f32 {
        self.white().abs()
    }

    /// How sporty the exhaust is: nothing in eco, everything in sport.
    fn sport(&self) -> f32 {
        [0., 0.45, 1.][usize::from(self.drive.range.min(2))]
    }

    /// Shift, blip and limiter: the pedal the engine feels now (0 to 1) and how
    /// strongly it fires.
    fn events(&mut self) -> (f32, f32) {
        let (mut pedal, mut firing) = (self.drive.load, 1.);
        if self.cut_in >= 0. {
            self.cut_in -= DT;
            if self.cut_in < 0. {
                self.cut_left = CUT;
                if let Some(effects) = &mut self.effects {
                    effects.upshift(self.drive.load.max(self.load));
                }
                self.vent = self.vent.max(self.boost * 0.6);
            }
        }
        if self.cut_left > 0. {
            self.cut_left -= DT;
            (pedal, firing) = (0., 0.12);
            if self.cut_left <= 0. && self.drive.load > 0.45 && self.rpm > 3000. {
                // The fuel of the cut goes off at once, and only after a hard pull.
                let level = 0.75 * self.drive.load * self.sport();
                self.pop(level);
            }
        }
        if self.blip_in >= 0. {
            self.blip_in -= DT;
            if self.blip_in < 0. {
                self.blip_left = 0.18;
                if let Some(effects) = &mut self.effects {
                    effects.downshift();
                }
            }
        }
        if self.blip_left > 0. {
            self.blip_left -= DT;
            pedal = pedal.max(0.6);
        }
        if self.rpm > LIMITER && self.drive.load > 0.2 {
            self.limiter = (self.limiter + 14. * DT).fract();
            if self.limiter < 0.4 {
                firing *= 0.15;
            }
        }
        (pedal, firing)
    }

    fn pop(&mut self, level: f32) {
        let hz = 130. + 110. * self.chance();
        let level = level * self.spec.pops * self.pops_tone * 2.;
        let oldest = self.pops.iter_mut().max_by(|a, b| a.age.total_cmp(&b.age));
        if let Some(pop) = oldest {
            *pop = Pop {
                level,
                age: 0.,
                hz,
                phase: 0.,
            };
        }
    }

    /// Once a firing. After a hard pull the exhaust is hot and unburnt fuel is left in
    /// it when the foot lifts: it goes off here and there, in clusters, for a second or
    /// two. A light foot, low revs, the pedal down again: nothing.
    fn overrun(&mut self) {
        if self.fuel < 0.03 || self.wait > 0. || self.drive.load > 0.08 || self.rpm < 2400. {
            self.again = 0.;
            return;
        }
        let revs = ((self.rpm - 2400.) / 3600.).clamp(0., 1.);
        let likely = 0.24 * self.fuel * (0.35 + 0.65 * revs) + self.again;
        if self.chance() < likely {
            let size = self.chance();
            self.pop((0.25 + 0.75 * size * size) * (0.35 + 0.65 * self.fuel));
            self.fuel *= 0.93;
            self.again = if self.again > 0. { 0.18 } else { 0.42 };
        } else {
            self.again = 0.;
        }
    }

    fn heat(&mut self) {
        let speed = ((self.rpm - IDLE) / (REDLINE - IDLE)).clamp(0., 1.);
        let pull = self.drive.load * speed;
        let seconds = if pull > self.heat { 0.9 } else { 3.5 };
        self.heat += (pull - self.heat) * (DT / seconds);
        // The hardest pull of the last moments, against the pedal now.
        self.pulled = (self.pulled - DT * 1.6).max(self.drive.load);
        if self.pulled > 0.4 && self.drive.load < 0.06 && self.drive.gear > 0 {
            self.fuel = self.fuel.max((self.heat * 1.7).min(1.) * self.sport());
            self.wait = 0.12;
            self.vent = self.vent.max(self.boost);
            self.pulled = 0.;
        }
        self.wait = (self.wait - DT).max(0.);
        self.fuel *= 1. - DT / 1.1;
    }

    fn burst(&mut self, white: f32) -> f32 {
        let mut y = 0.;
        for pop in &mut self.pops {
            if pop.level < 1e-3 || pop.age > 0.2 {
                pop.level = 0.;
                pop.age += DT;
                continue;
            }
            let t = pop.age;
            let hz = pop.hz * (0.55 + 0.45 * (-t / 0.02).exp());
            pop.phase += hz * DT;
            let start = (t / 0.0012).min(1.);
            let thump = (pop.phase * TAU).sin() * (-t / 0.026).exp();
            let hiss = white * (-t / 0.007).exp();
            y += pop.level * start * (thump + 0.55 * hiss);
            pop.age += DT;
        }
        // The muffler takes the edge off.
        self.pop_low += (y - self.pop_low) * corner(1500.);
        self.pop_low
    }

    fn sample(&mut self, small_speaker: bool) -> f32 {
        let (pedal, firing) = self.events();
        self.heat();
        let fading = if self.drive.gear > 0 { 1. } else { 0. };
        self.on += (fading - self.on) * pole(0.035);
        self.age += DT;
        self.load += (pedal - self.load) * pole(0.045);
        // Started engines flare and settle; no engine turns perfectly evenly.
        let flare = 900. * (-self.age / 0.32).exp();
        self.rpm += (self.drive.rpm.max(IDLE) + flare - self.rpm) * pole(0.018);
        let white = self.white();
        self.wander += (white - self.wander) * pole(0.06);
        let rpm = self.rpm * (1. + self.wander * 0.3);
        let speed = ((rpm - IDLE) / (REDLINE - IDLE)).clamp(0., 1.1);
        let mut y = if self.spec.electric {
            self.electric(rpm, firing)
        } else {
            self.combustion(rpm, speed, firing, white)
        };
        y = self.muffle(y, speed);
        for body in &mut self.body {
            y = body.run(y);
        }
        y = self.rumble.run(y);
        // More or less bass, below 140 Hz.
        self.shelf += (y - self.shelf) * corner(140.);
        y += self.shelf * (2.4 * self.low_tone - 1.2);
        let loud = 0.3 + 0.32 * speed + 0.38 * self.load;
        y = y * loud * self.spec.gain + self.breath(speed, white);
        let sport = self.sport();
        if let Some(effects) = &mut self.effects {
            let now = Now {
                gas: self.drive.load,
                rpm,
                speed,
                sport,
                pops: self.pops_tone,
                free: self.drive.free,
            };
            y = effects.over(y, &now);
        } else {
            y += 0.28 * self.burst(white);
        }
        if small_speaker {
            let thin = self.small[0].run((2.6 * y).tanh());
            y = self.small[1].run(thin);
        }
        (1.15 * y).tanh() * 0.9 * self.on
    }

    /// The levels of the orders for these revs and this pedal.
    fn balance(&mut self, speed: f32) {
        let half = 8. * self.rough_tone - 4.;
        // Off the pedal the high orders fade; with it down loud waves steepen on their
        // way through the exhaust, which lifts them.
        let slope = 2.4 * (1. - self.load)
            - self.spec.rasp * (0.2 + 1.6 * self.rough_tone) * self.load * speed.min(1.);
        for &(order, idle, redline) in self.spec.orders {
            let fires = order as f32 % self.spec.fires == 0.;
            let octaves = (order as f32 / self.spec.fires).max(1.).log2();
            let softer = 2. * (1. - self.load) + slope * octaves;
            let db =
                idle + (redline - idle) * speed.min(1.) - softer + if fires { 0. } else { half };
            // The firing orders add up to one push a firing, the others stand beside it.
            let turn = if fires {
                TAU * 0.25 + 0.05 * order as f32
            } else {
                2.4 * order as f32
            };
            let to = [gain(db) * turn.cos(), gain(db) * turn.sin()];
            for part in 0..2 {
                self.step[order][part] = (to[part] - self.level[order][part]) / BLOCK as f32;
            }
        }
    }

    /// The exhaust.
    fn combustion(&mut self, rpm: f32, speed: f32, firing: f32, white: f32) -> f32 {
        let spec = self.spec;
        self.phase = (self.phase + rpm * spec.rev / 120. * DT).fract();
        let beat = self.phase * spec.fires;
        if beat as usize != self.firing {
            self.firing = beat as usize;
            // No two firings are alike, least of all at idle.
            let uneven = spec.rough * (0.4 + 1.2 * self.rough_tone) * (1.6 - 0.9 * speed.min(1.));
            self.fire[0] = 1. + uneven * (self.white() + 0.5 * self.white());
            self.overrun();
        }
        // Heard within a fifth of a firing.
        let turn = rpm * spec.rev / 120. * spec.fires * 5. * DT;
        self.fire[1] += (self.fire[0] * firing - self.fire[1]) * turn.min(1.);
        if self.tick == 0 {
            self.balance(speed);
        }
        self.tick = (self.tick + 1) % BLOCK;
        let (sin, cos) = (self.phase * TAU).sin_cos();
        let (mut re, mut im) = (1_f32, 0_f32);
        let (mut main, mut side) = (0., 0.);
        let fires = spec.fires as usize;
        for order in 1..=ORDERS {
            (re, im) = (re * cos - im * sin, re * sin + im * cos);
            let (level, step) = (&mut self.level[order], self.step[order]);
            level[0] += step[0];
            level[1] += step[1];
            let y = im * level[0] + re * level[1];
            if order % fires == 0 {
                main += y;
            } else {
                side += y;
            }
        }
        // The gas comes in puffs, brighter with the revs.
        let puff = {
            let x = 1. - beat.fract();
            x * x
        };
        let rush = self.rush.run(white, 260. + 1100. * speed, 1.1);
        let rush = rush * puff * spec.rush * (0.12 + 0.88 * self.load) * (0.3 + 0.7 * speed);
        main * self.fire[1] + side * firing.max(0.4) + rush * self.fire[1]
    }

    /// Opens with the revs and the pedal, for every engine alike.
    fn muffle(&mut self, mut y: f32, speed: f32) -> f32 {
        let [low, high] = self.spec.muffler;
        let open = 0.1 + 0.45 * self.load + 0.45 * speed;
        let k = corner(low * (high / low).powf(open.min(1.)));
        for z in &mut self.muffler {
            *z += (y - *z) * k;
            y = *z;
        }
        y
    }

    /// Two detuned stacks of partials with a slow ring in them.
    fn electric(&mut self, rpm: f32, firing: f32) -> f32 {
        const RATIOS: [f32; 8] = [1., 2., 3.01, 4., 5.98, 8.03, 12.05, 16.1];
        let base = 38. + 190. * rpm / REDLINE;
        let mut y = 0.;
        for (i, phase) in self.partials.iter_mut().enumerate() {
            let k = i % 8;
            let detune = if i < 8 { 0.9965 } else { 1.0035 };
            *phase = (*phase + base * RATIOS[k] * detune / FS).fract();
            let bright = 0.35 + 0.65 * self.load;
            let level = bright.powf(k as f32 * 0.35) / (1. + 0.55 * k as f32);
            y += (*phase * TAU).sin() * level;
        }
        self.phase = (self.phase + base * 0.5 / FS).fract();
        let ring = 1. + 0.45 * (self.phase * TAU).sin() * (0.4 + 0.6 * self.load);
        y * ring * 0.8 * (0.2 + 0.8 * firing.min(1.))
    }

    /// Intake, and without `Effects` the turbo whistle and the valve that lets the boost go.
    fn breath(&mut self, speed: f32, white: f32) -> f32 {
        let pull = self.load * speed;
        let mut y = 0.05 * pull * self.intake.run(white, 700. + 1500. * speed, 0.9);
        let turbo = self.spec.turbo;
        if turbo > 0. && self.effects.is_none() {
            let want = self.load * (speed * 1.6).min(1.);
            self.boost += (want - self.boost) * pole(if want > self.boost { 0.45 } else { 0.12 });
            self.whistle = (self.whistle + (4200. + 5200. * self.boost) / FS).fract();
            y += 0.012 * turbo * self.boost * self.boost * (self.whistle * TAU).sin();
            if self.vent > 1e-3 {
                self.vent *= 1. - 1. / (0.11 * FS);
                y += 0.09 * turbo * self.vent * self.vent_band.run(white, 2300., 0.8);
            }
        }
        y
    }
}
