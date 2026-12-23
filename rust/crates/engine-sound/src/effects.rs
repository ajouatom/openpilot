//! What the turbo four does beside its engine tone (`Spec::effects`): the brap and the grip
//! of an upshift, the blip and the breath of a downshift, the turbine with its blow-off, and
//! what is left of the fuel going off when the foot lifts.
//!
//! The owner liked the engine tone of the first version ("A") best and wanted only these
//! three made anew (12-23). This is the set that he picked by ear in Codex's simulator
//! ("A+"). It lies on top of the tone: oscillators, revs, filters, limiter and the random
//! numbers of the tone are those of A, sample for sample. No samples in here either.
use crate::voice::{pole, Band, DT};
use std::f32::consts::TAU;

/// What `Drive` and the engine say in this sample.
pub(crate) struct Now {
    /// The accelerator pedal, 0 to 1.
    pub gas: f32,
    pub rpm: f32,
    /// 0 at idle, 1 at the redline.
    pub speed: f32,
    /// 0 in eco, 1 in sport.
    pub sport: f32,
    /// How loud the user wants the pops, 0 to 1.
    pub pops: f32,
    /// P or N: the engine turns only itself.
    pub free: bool,
}

#[derive(Default)]
pub(crate) struct Effects {
    /// Its own, so that the tone keeps its random numbers.
    noise: u32,
    /// Seconds since the ignition cut of an upshift and since the blip of a downshift.
    cut: f32,
    blip: f32,
    /// The pedal at the cut.
    power: f32,
    phase: f32,
    exhaust: Band,
    crackle: Band,
    inlet: Band,
    /// How fast the shaft turns, the pressure it has built up and what the valve lets go.
    spool: f32,
    pressure: f32,
    dump: f32,
    rotor: f32,
    turbine: Band,
    air: Band,
    bypass: Band,
    /// The load of the last moments, the heat in the exhaust and the fuel left in it.
    charge: f32,
    hot: f32,
    fuel: f32,
    armed: bool,
    /// Seconds since the foot lifted and until the next pop at the earliest.
    elapsed: f32,
    next: f32,
    /// How many of the pops may still be hard ones.
    hard: u8,
    tick: f32,
    /// The pop that sounds: its age, size, pitch and kind.
    hit: f32,
    tail: f32,
    hz: f32,
    pop_phase: f32,
    sharp: bool,
    gurgle: Band,
}

impl Effects {
    pub fn new() -> Self {
        Self {
            cut: 1.,
            blip: 1.,
            hit: 1.,
            noise: 0x87a2_1c57,
            ..Self::default()
        }
    }

    /// The ignition is cut now, with this pedal.
    pub fn upshift(&mut self, power: f32) {
        (self.cut, self.phase, self.blip, self.power) = (0., 0., 1., power);
    }

    /// The engine blips now.
    pub fn downshift(&mut self) {
        (self.blip, self.cut) = (0., 1.);
    }

    /// `y` is the engine without them.
    pub fn over(&mut self, mut y: f32, now: &Now) -> f32 {
        let white = self.random() * 2. - 1.;
        let shift = self.shift(white, now);
        let turbo = self.turbo(white, now);
        let pop = self.afterfire(white, now);
        // The tone swells with the blip, and once more when the next gear grips.
        if self.blip < 0.235 {
            let t = self.blip;
            let swell = (t / 0.052).min(1.) * ((0.235 - t) / 0.112).clamp(0., 1.);
            y *= 1. + (1. - now.gas) * swell * (0.13 + 0.23 * now.sport);
        }
        if self.cut < 0.24 {
            let grip = (1. - ((self.cut - 0.151) / 0.068).abs()).max(0.);
            y *= 1. + self.power * grip * now.gas * 0.12;
        }
        y + (shift + turbo + pop)
    }

    /// 0 to 1.
    fn random(&mut self) -> f32 {
        self.noise ^= self.noise << 13;
        self.noise ^= self.noise >> 17;
        self.noise ^= self.noise << 5;
        self.noise as f32 * (1. / 4_294_967_296.)
    }

    /// Up: a short brap as long as the cut, and the next gear gripping. Down: the air that
    /// the blip draws in.
    fn shift(&mut self, white: f32, now: &Now) -> f32 {
        let (gas, speed) = (now.gas, now.speed);
        let valve = 0.40 + 0.60 * now.sport;
        let mut y = 0.;
        if self.cut < 0.29 {
            let t = self.cut;
            let brap = (t / 0.009).min(1.) * ((0.112 - t) / 0.075).clamp(0., 1.);
            let grip = (1. - ((t - 0.154) / 0.086).abs()).max(0.);
            let pitch = 155. + 105. * speed + 175. * (-t / 0.028).exp();
            self.phase = (self.phase + pitch * DT).fract();
            let pulse = (TAU * self.phase).sin();
            let body = self.exhaust.run(white, 300. + speed * 205., 0.62);
            let rasp = self.crackle.run(white, 950. + 620. * speed, 0.83);
            let growl =
                body * 0.72 + rasp * 0.38 + pulse * (0.20 + 0.09 * (TAU * self.phase * 2.).cos());
            y += valve
                * self.power
                * (0.33 + 0.67 * speed)
                * (1.18 * brap * growl + grip * gas * (0.62 * body + 0.16 * pulse));
            self.cut += DT;
        }
        if self.blip < 0.24 {
            let t = self.blip;
            let draw = (t / 0.024).min(1.) * ((0.195 - t) / 0.088).clamp(0., 1.);
            let air = self.inlet.run(white, 560. + speed * 690., 0.7);
            y += draw * valve * (1. - gas) * (0.085 + 0.205 * speed) * air;
            self.blip += DT;
        }
        y
    }

    /// The shaft speeds up and slows down by its own weight. The pressure it builds goes
    /// faster than the shaft slows, and what the shut throttle holds back is blown off.
    fn turbo(&mut self, white: f32, now: &Now) -> f32 {
        // Revving in P or N pulls nothing.
        let load = now.gas * if now.free { 0.25 } else { 1. };
        let spin =
            (load * (0.16 + 1.25 * now.speed)).min(1.) * if self.cut < 0.08 { 0.65 } else { 1. };
        self.spool += (spin - self.spool) * pole(if spin > self.spool { 0.32 } else { 0.48 });
        let demand = load * self.spool * self.spool;
        let release = (self.pressure - demand - 0.05).max(0.);
        self.dump += (release - self.dump) * pole(if release > self.dump { 0.008 } else { 0.090 });
        self.pressure +=
            (demand - self.pressure) * pole(if demand > self.pressure { 0.12 } else { 0.062 });
        let hz = 1020. + 1820. * self.spool;
        self.rotor = (self.rotor + hz * DT).fract();
        let shaft = self.turbine.run(white, hz, 0.048);
        let flow = self.air.run(white, 1700. + 1670. * self.spool, 0.68);
        let hiss = self.bypass.run(white, 1120. + 1740. * self.spool, 0.71);
        (0.018 * shaft + 0.012 * (TAU * self.rotor).sin())
            * self.spool
            * (0.17 * self.spool + 0.83 * self.pressure)
            + 0.043 * flow * self.pressure
            + 0.176 * hiss * self.dump
    }

    /// After a pull a foot that lifts at once leaves fuel in a hot exhaust: at most two hard
    /// pops, then small ones, for 1.45 s. A slow foot leaves less. The pedal down again takes
    /// what is left. None in eco, at low revs or in P and N.
    fn afterfire(&mut self, white: f32, now: &Now) -> f32 {
        let (gas, rpm, sport) = (now.gas, now.rpm, now.sport);
        let load = gas * if now.free { 0.25 } else { 1. };
        let pull = load * now.speed.min(1.);
        self.hot += (pull - self.hot) * pole(if pull > self.hot { 0.86 } else { 3.4 });
        self.charge += (load - self.charge) * pole(if load > self.charge { 0.145 } else { 0.12 });
        self.elapsed = (self.elapsed + DT).min(2.);
        self.next = (self.next - DT).max(0.);
        if sport == 0. || rpm < 2350. || now.free {
            self.fuel = 0.;
            self.armed = false;
        } else if gas > 0.08 {
            self.fuel = 0.;
            self.armed |= gas > 0.40 && self.charge > 0.38;
        } else if self.armed && gas < 0.06 {
            self.armed = false;
            // How fast the foot came up: the load of a moment ago is still there.
            let snap = ((self.charge - 0.12 - gas) / 0.56).clamp(0., 1.);
            self.fuel = (self.hot * 1.7).min(1.) * snap * sport;
            self.hard = u8::from(self.fuel > 0.28) + u8::from(self.fuel > 0.7);
            self.next = 0.112;
            self.elapsed = 0.;
        }
        if self.blip < 0.18 || self.elapsed > 1.45 || self.fuel < 0.025 {
            self.fuel = 0.;
        }
        self.fuel *= 1. - DT / 0.59;
        // Once a firing of a four.
        let rate = (rpm / 30.).max(1.);
        self.tick += rate * DT;
        if self.tick >= 1. {
            self.tick -= 1.;
            if self.fuel > 0. && self.next <= 0. && self.cut > 0.11 {
                self.ignite(rate, sport);
            }
        }
        for state in [
            &mut self.hot,
            &mut self.charge,
            &mut self.spool,
            &mut self.dump,
            &mut self.pressure,
        ] {
            if *state < 1e-18 {
                *state = 0.;
            }
        }
        if self.hit >= 0.122 || self.tail <= 0. {
            return 0.;
        }
        let age = self.hit;
        let tone = self.hz * (0.54 + 0.46 * (-age / 0.018).exp());
        self.pop_phase = (self.pop_phase + tone * DT).fract();
        let (body, seconds, level) = if self.sharp {
            (1150., 0.017, 0.35)
        } else {
            (330., 0.023, 0.145)
        };
        let noise = self.gurgle.run(white, body, 0.65);
        let ring = (age / 0.0017).min(1.) * (-age / seconds).exp();
        self.hit += DT;
        self.tail * ring * now.pops * level * (0.90 * (TAU * self.pop_phase).sin() + noise * 1.55)
    }

    /// Whether the fuel goes off in this firing, hard or small.
    fn ignite(&mut self, rate: f32, sport: f32) {
        let available = self.fuel * (self.elapsed / 0.17).min(1.);
        let hard = self.hard > 0 && self.elapsed < 0.56 && self.random() < 30. * available / rate;
        if !hard && self.random() >= 32. * available / rate {
            return;
        }
        (self.hit, self.pop_phase, self.sharp) = (0., 0., hard);
        let (low, wide) = if hard { (222., 125.) } else { (145., 95.) };
        self.hz = low + wide * self.random();
        self.tail = (0.4 + 0.6 * available) * sport.sqrt();
        let (least, more) = if hard { (0.097, 0.055) } else { (0.052, 0.049) };
        self.next = least + more * self.random();
        self.hard -= u8::from(hard);
        self.fuel *= if hard { 0.73 } else { 0.94 };
    }
}
