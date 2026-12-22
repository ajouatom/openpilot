//! One running engine, sample by sample.
use crate::{
    spec::{self, Spec},
    Drive, RATE,
};
use std::f32::consts::TAU;

const FS: f32 = RATE as f32;
const IDLE: f32 = 800.;
/// Where the limiter starts to cut and what counts as full speed.
const LIMITER: f32 = 6650.;
const REDLINE: f32 = 6700.;
/// Speed of sound in the hot exhaust, m/s.
const SOUND: f32 = 510.;
const PIPE: usize = 2048;
/// Pulse tables, two entries a degree of a 720 degree cycle.
const TABLE: usize = 1440;
/// From the paddle to the jolt the car makes: the bang belongs there.
const JOLT: f32 = 0.2;
const CUT: f32 = 0.09;

fn pole(seconds: f32) -> f32 {
    1. - (-1. / (seconds * FS)).exp()
}

fn corner(hz: f32) -> f32 {
    1. - (-TAU * hz / FS).exp()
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
    fn band(hz: f32, q: f32) -> Self {
        let w = TAU * hz / FS;
        let (al, c) = (w.sin() / (2. * q), w.cos());
        Self::new([al, 0., -al], [1. + al, -2. * c, 1. - al])
    }
    fn run(&mut self, x: f32) -> f32 {
        let y = self.b[0] * x + self.z[0];
        self.z[0] = self.b[1] * x - self.a[0] * y + self.z[1];
        self.z[1] = self.b[2] * x - self.a[1] * y;
        y
    }
}

/// An exhaust bank: the pulse runs to the open end and comes back upside down.
struct Pipe {
    line: Vec<f32>,
    length: usize,
    damp: f32,
}

impl Pipe {
    fn new(meters: f32) -> Self {
        Self {
            line: vec![0.; PIPE],
            length: ((2. * meters / SOUND * FS) as usize).clamp(1, PIPE - 1),
            damp: 0.,
        }
    }
    fn run(&mut self, at: usize, x: f32, reflect: f32) -> f32 {
        let back = self.line[(at + PIPE - self.length) % PIPE];
        self.damp += (back - self.damp) * 0.42;
        let y = x - reflect * self.damp;
        self.line[at % PIPE] = y;
        y
    }
}

/// A bang: a push and a burst of hiss that dies away.
#[derive(Clone, Copy, Default)]
struct Bang {
    level: f32,
    fall: f32,
}

pub struct Engine {
    spec: &'static Spec,
    push: Vec<f32>,
    crack: Vec<f32>,
    noise: u32,
    drive: Drive,
    rpm: f32,
    load: f32,
    /// Fades the voice in and out.
    on: f32,
    /// Seconds since the engine was started.
    age: f32,
    phase: f32,
    last: [f32; 10],
    fire: [f32; 10],
    wander: f32,
    at: usize,
    pipes: [Pipe; 2],
    bang: Bang,
    /// Seconds until the next thing happens: ignition cut, its end, the blip.
    cut_in: f32,
    cut_left: f32,
    after_cut: f32,
    blip_in: f32,
    blip_left: f32,
    crackle: f32,
    boost: f32,
    vent: f32,
    whistle: f32,
    limiter: f32,
    hiss: f32,
    flow: f32,
    rumble: Biquad,
    muffler: [f32; 2],
    body: [Biquad; 2],
    vent_band: Biquad,
    small: [Biquad; 2],
    partials: [f32; 16],
    jolt: f32,
}

impl Engine {
    pub fn new(id: u8) -> Self {
        let spec = spec::of(id);
        let degrees = |i: usize| i as f32 * 720. / TABLE as f32;
        let push = (0..=TABLE)
            .map(degrees)
            .map(|a| match a {
                a if a < 220. => (a / 220. * TAU / 2.).sin().powi(2),
                a if a < 440. => -0.3 * ((a - 220.) / 220. * TAU / 2.).sin().powi(2),
                _ => 0.,
            })
            .collect();
        let crack = (0..=TABLE)
            .map(degrees)
            .map(|a| a / spec.width * (1. - a / spec.width).exp())
            .collect();
        Self {
            spec,
            push,
            crack,
            noise: 0x9E37_79B9,
            drive: Drive::default(),
            rpm: IDLE,
            load: 0.,
            on: 0.,
            age: 0.,
            phase: 0.,
            last: [0.; 10],
            fire: [1.; 10],
            wander: 0.,
            at: 0,
            pipes: spec.pipe.map(Pipe::new),
            bang: Bang::default(),
            cut_in: -1.,
            cut_left: 0.,
            after_cut: 0.,
            blip_in: -1.,
            blip_left: 0.,
            crackle: 0.,
            boost: 0.,
            vent: 0.,
            whistle: 0.,
            limiter: 0.,
            hiss: 0.,
            flow: 0.,
            rumble: Biquad::high_pass(24., 0.7),
            muffler: [0.; 2],
            body: spec.body.map(Biquad::peak),
            vent_band: Biquad::band(2600., 0.8),
            small: [Biquad::high_pass(210., 0.8), Biquad::peak([1500., 0.7, 5.])],
            partials: [0.; 16],
            jolt: JOLT,
        }
    }

    /// Takes the time the sound needs to the ear off the wait for the jolt.
    #[must_use]
    pub fn latency(mut self, seconds: f32) -> Self {
        self.jolt = (JOLT - seconds).max(0.);
        self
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
            gear: drive.gear,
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
        // Lifting off a hard pull: the turbo vents and unburnt fuel crackles.
        if self.drive.load > 0.35 && drive.load < 0.05 && to > 0 && to == from {
            self.crackle = 1.1;
            self.vent = self.vent.max(self.boost);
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

    /// Shift, blip, limiter and crackle: the pedal the engine feels now (0 to 1)
    /// and how strongly it fires.
    fn events(&mut self) -> (f32, f32) {
        const DT: f32 = 1. / FS;
        let (mut pedal, mut firing) = (self.drive.load, 1.);
        if self.cut_in >= 0. {
            self.cut_in -= DT;
            if self.cut_in < 0. {
                self.cut_left = CUT;
                self.vent = self.vent.max(self.boost * 0.7);
            }
        }
        if self.cut_left > 0. {
            self.cut_left -= DT;
            (pedal, firing) = (0., 0.06);
            if self.cut_left <= 0. {
                let hard = 0.55 + 0.45 * self.drive.load;
                self.bang(5.5 * hard, 0.024);
                self.after_cut = 0.12;
            }
        }
        if self.after_cut > 0. {
            self.after_cut -= DT;
            firing = 1. + 3. * self.after_cut;
        }
        if self.blip_in >= 0. {
            self.blip_in -= DT;
            if self.blip_in < 0. {
                self.blip_left = 0.2;
            }
        }
        if self.blip_left > 0. {
            self.blip_left -= DT;
            pedal = pedal.max(0.85);
            if self.blip_left <= 0. {
                self.crackle = self.crackle.max(0.45);
            }
        }
        if self.crackle > 0. {
            self.crackle -= DT;
            let chance = 17. * (self.rpm / REDLINE) * self.crackle.min(0.8);
            if self.rpm > 2600. && self.white().abs() < chance * DT {
                let level = 1.4 + 2.2 * self.white().abs();
                self.bang(level, 0.011);
            }
        }
        if self.rpm > LIMITER && self.drive.load > 0.2 {
            self.limiter = (self.limiter + 13. * DT).fract();
            if self.limiter < 0.45 {
                firing *= 0.08;
            } else if self.limiter < 0.45 + 13. * DT {
                self.bang(2.2, 0.012);
            }
        }
        (pedal, firing)
    }

    fn bang(&mut self, level: f32, seconds: f32) {
        self.bang = Bang {
            level: level * self.spec.pops,
            fall: (-1. / (seconds * FS)).exp(),
        };
    }

    fn burst(&mut self) -> f32 {
        if self.bang.level <= 1e-3 {
            return 0.;
        }
        let x = self.bang.level * (0.55 + 0.9 * self.hiss);
        self.bang.level *= self.bang.fall;
        x
    }

    fn sample(&mut self, small_speaker: bool) -> f32 {
        let (pedal, firing) = self.events();
        let fading = if self.drive.gear > 0 { 1. } else { 0. };
        self.on += (fading - self.on) * pole(0.035);
        self.age += 1. / FS;
        self.load += (pedal - self.load) * pole(0.035);
        // Started engines flare and settle; no engine turns perfectly evenly.
        let flare = 1100. * (-self.age / 0.32).exp();
        self.rpm += (self.drive.rpm.max(IDLE) + flare - self.rpm) * pole(0.018);
        let white = self.white();
        self.wander += (white - self.wander) * pole(0.05);
        self.hiss += (white - self.hiss) * 0.3;
        let calm = (self.rpm / 2500.).clamp(0.3, 1.);
        let rpm = self.rpm * (1. + self.wander * 0.35 * (1.05 - calm));
        let speed = ((rpm - IDLE) / (REDLINE - IDLE)).clamp(0., 1.1);
        let dry = if self.spec.electric {
            self.electric(rpm, speed, firing)
        } else {
            self.combustion(rpm, speed, firing)
        };
        let [mut y, corner_hz] = dry;
        let k = corner(corner_hz);
        for z in &mut self.muffler {
            *z += (y - *z) * k;
            y = *z;
        }
        for body in &mut self.body {
            y = body.run(y);
        }
        y = self.rumble.run(y) + self.breath(speed, white);
        let loud = 0.62 + 0.13 * speed + 0.25 * self.load;
        y *= loud * self.spec.gain;
        if small_speaker {
            let thin = self.small[0].run((2.6 * y).tanh());
            y = self.small[1].run(thin);
        }
        (1.1 * y).tanh() * 0.9 * self.on
    }

    /// The exhaust: pressure at the tail pipe and the muffler corner.
    fn combustion(&mut self, rpm: f32, speed: f32, firing: f32) -> [f32; 2] {
        let spec = self.spec;
        self.phase = (self.phase + rpm * spec.rev / 120. / FS).fract();
        let idle = (1. - speed * 3.).clamp(0., 1.) * (1. - self.load);
        let push = (0.62 + 0.18 * self.load) * firing;
        let crack = spec.crack * (0.45 + 0.55 * self.load) * firing;
        let mut banks = [0.; 2];
        for (i, &(start, bank, level)) in spec.cylinders.iter().enumerate() {
            let mut a = self.phase - start;
            if a < 0. {
                a += 1.;
            }
            if a < self.last[i] {
                let scatter = spec.rough * (1. + 2.5 * idle);
                let mut fire = level * (1. + scatter * self.white());
                // A cold, lumpy idle: now and then a cylinder hardly fires.
                if self.white().abs() < idle * spec.rough * 0.9 {
                    fire *= 0.35;
                }
                self.fire[i] = fire;
            }
            self.last[i] = a;
            let x = a * TABLE as f32;
            let (n, f) = (x as usize, x.fract());
            let look = |t: &[f32]| t[n] + (t[(n + 1).min(TABLE)] - t[n]) * f;
            let sharp = look(&self.crack);
            banks[bank] += self.fire[i]
                * (push * look(&self.push) + crack * sharp * (1. + spec.gas * self.hiss));
        }
        let bang = self.burst();
        self.at = (self.at + 1) % PIPE;
        let mut flow = 0.;
        for (bank, pipe) in self.pipes.iter_mut().enumerate() {
            flow += pipe.run(self.at, banks[bank] + bang, spec.reflect);
        }
        // What leaves the pipe is heard as the change of the flow, which grows
        // with the revs; the ear must still get the idle, so most of that goes.
        let even = (3000. / rpm).sqrt().min(1.9);
        let out = (3.2 * (flow - self.flow) + 0.16 * flow) * even;
        self.flow = flow;
        let [low, high] = spec.muffler;
        let open = (0.12 + 0.6 * self.load + 0.3 * speed + 0.35 * bang.abs().min(1.)).min(1.);
        [out, low + (high - low) * open]
    }

    /// Two detuned stacks of partials with a slow ring in them.
    fn electric(&mut self, rpm: f32, speed: f32, firing: f32) -> [f32; 2] {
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
        let [low, high] = self.spec.muffler;
        [
            y * ring * 0.5 * (0.2 + 0.8 * firing.min(1.)) + self.burst(),
            low + (high - low) * (0.6 * self.load + 0.4 * speed).min(1.),
        ]
    }

    /// Turbo whistle and vent.
    fn breath(&mut self, speed: f32, white: f32) -> f32 {
        let turbo = self.spec.turbo;
        if turbo == 0. {
            return 0.;
        }
        let want = self.load * (speed * 1.6).min(1.);
        self.boost += (want - self.boost) * pole(if want > self.boost { 0.45 } else { 0.12 });
        self.whistle = (self.whistle + (4200. + 6200. * self.boost) / FS).fract();
        let mut y = 0.045 * self.boost * self.boost * (self.whistle * TAU).sin();
        if self.vent > 1e-3 {
            self.vent *= 1. - 1. / (0.13 * FS);
            let flutter = 1. + 0.7 * (self.age * 27. * TAU).sin();
            y += self.vent_band.run(white) * self.vent * flutter * 0.85;
        }
        y * turbo
    }
}
