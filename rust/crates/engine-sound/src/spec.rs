//! The engines: numbers only.

/// One cylinder: where it fires in the 720 degree cycle (0 to 1), the exhaust
/// bank it blows into and how loud it is. Unequal cylinders and banks bring the
/// half orders that make an engine sound like metal instead of an organ.
pub type Cylinder = (f32, usize, f32);

pub struct Spec {
    /// Turns the ear hears per turn shown: the gauge is that of a 6,700 rpm four.
    pub rev: f32,
    pub cylinders: &'static [Cylinder],
    /// Exhaust length per bank, m.
    pub pipe: [f32; 2],
    /// How much of a pulse the open end sends back.
    pub reflect: f32,
    /// The crack when a valve opens against the push of the piston, and how many
    /// crank degrees it takes to peak.
    pub crack: f32,
    pub width: f32,
    /// Hiss of the gas inside a pulse.
    pub gas: f32,
    /// How much one firing differs from the next.
    pub rough: f32,
    /// Muffler corner, Hz: foot off and foot down.
    pub muffler: [f32; 2],
    /// Two broad resonances: Hz, Q, dB.
    pub body: [[f32; 3]; 2],
    pub turbo: f32,
    /// Bangs on lift-off and on shifts.
    pub pops: f32,
    pub gain: f32,
    pub electric: bool,
}

const FOUR: &[Cylinder] = &[
    (0., 0, 1.),
    (0.25, 0, 0.88),
    (0.5, 0, 1.07),
    (0.75, 0, 0.93),
];
const SIX: &[Cylinder] = &[
    (0., 0, 1.),
    (1. / 6., 1, 0.78),
    (2. / 6., 0, 0.95),
    (3. / 6., 1, 0.82),
    (4. / 6., 0, 1.04),
    (5. / 6., 1, 0.76),
];
// Cross-plane firing order 1-8-4-3-6-5-7-2: the banks get L R R L R L L R, which
// is the burble.
const EIGHT: &[Cylinder] = &[
    (0., 0, 1.),
    (0.125, 1, 0.92),
    (0.25, 1, 1.05),
    (0.375, 0, 0.95),
    (0.5, 1, 0.97),
    (0.625, 0, 1.06),
    (0.75, 0, 0.9),
    (0.875, 1, 1.02),
];
const TEN: &[Cylinder] = &[
    (0., 0, 1.),
    (0.1, 1, 0.86),
    (0.2, 0, 0.97),
    (0.3, 1, 0.9),
    (0.4, 0, 1.03),
    (0.5, 1, 0.84),
    (0.6, 0, 0.96),
    (0.7, 1, 0.88),
    (0.8, 0, 1.02),
    (0.9, 1, 0.87),
];
const ROTORS: &[Cylinder] = &[(0., 0, 1.), (0.25, 1, 0.9), (0.5, 0, 0.94), (0.75, 1, 1.05)];

/// By preset id; an unknown id gets the first.
pub fn of(id: u8) -> &'static Spec {
    SPECS
        .get(usize::from(id).wrapping_sub(1))
        .unwrap_or(&SPECS[0])
}

const SPECS: [Spec; 6] = [
    Spec {
        rev: 1.,
        cylinders: FOUR,
        pipe: [2.7, 2.7],
        reflect: 0.62,
        crack: 1.5,
        width: 13.,
        gas: 0.6,
        rough: 0.07,
        muffler: [700., 2900.],
        body: [[115., 1.1, 5.], [480., 0.9, 5.]],
        turbo: 1.,
        pops: 1.,
        gain: 1.5,
        electric: false,
    },
    Spec {
        rev: 1.05,
        cylinders: SIX,
        pipe: [2.1, 2.5],
        reflect: 0.58,
        crack: 1.35,
        width: 14.,
        gas: 0.5,
        rough: 0.05,
        muffler: [800., 3300.],
        body: [[170., 1., 4.], [760., 0.9, 5.]],
        turbo: 0.,
        pops: 0.8,
        gain: 1.45,
        electric: false,
    },
    Spec {
        rev: 1.,
        cylinders: EIGHT,
        pipe: [2.5, 3.2],
        reflect: 0.66,
        crack: 1.6,
        width: 17.,
        gas: 0.6,
        rough: 0.1,
        muffler: [520., 2300.],
        body: [[78., 1., 6.], [260., 0.9, 5.]],
        turbo: 0.,
        pops: 1.,
        gain: 1.0,
        electric: false,
    },
    Spec {
        rev: 1.28,
        cylinders: TEN,
        pipe: [1.5, 1.7],
        reflect: 0.52,
        crack: 1.5,
        width: 17.,
        gas: 0.4,
        rough: 0.04,
        muffler: [1000., 4400.],
        body: [[340., 0.9, 3.], [1500., 0.9, 5.]],
        turbo: 0.,
        pops: 0.8,
        gain: 1.1,
        electric: false,
    },
    Spec {
        rev: 1.25,
        cylinders: ROTORS,
        pipe: [1.2, 1.35],
        reflect: 0.7,
        crack: 1.7,
        width: 24.,
        gas: 0.5,
        rough: 0.16,
        muffler: [950., 4000.],
        body: [[420., 1., 4.], [2100., 1., 5.]],
        turbo: 0.35,
        pops: 1.4,
        gain: 0.95,
        electric: false,
    },
    Spec {
        rev: 1.,
        cylinders: &[],
        pipe: [1., 1.],
        reflect: 0.,
        crack: 0.,
        width: 10.,
        gas: 0.,
        rough: 0.,
        muffler: [900., 6000.],
        body: [[140., 0.9, 4.], [1200., 0.8, 3.]],
        turbo: 0.,
        pops: 0.9,
        gain: 0.36,
        electric: true,
    },
];
