//! The engines: numbers only.

/// Level of one engine order in dB, at idle and at the redline, with the pedal
/// down. The order counts half ones (4 is the second order): one cycle of a four
/// stroke is two turns.
pub type Order = (usize, f32, f32);

pub struct Spec {
    /// Turns the ear hears per turn shown: the gauge is that of a 6,700 rpm four.
    pub rev: f32,
    /// Firings in a cycle of two turns.
    pub fires: f32,
    pub orders: &'static [Order],
    /// How much one firing differs from the next.
    pub rough: f32,
    /// How steep the waves get with the pedal down: the rasp.
    pub rasp: f32,
    /// Gas rushing through the exhaust.
    pub rush: f32,
    /// Corner of the muffler, Hz: idling off the pedal, and wide open.
    pub muffler: [f32; 2],
    /// Two broad resonances of the car: Hz, Q, dB. Weak, or every speed would sound
    /// like them.
    pub body: [[f32; 3]; 2],
    pub turbo: f32,
    /// How readily the exhaust pops.
    pub pops: f32,
    pub gain: f32,
    pub electric: bool,
}

/// The highest order used, in halves.
pub const ORDERS: usize = 64;

/// By preset id; an unknown id gets the first.
pub fn of(id: u8) -> &'static Spec {
    SPECS
        .get(usize::from(id).wrapping_sub(1))
        .unwrap_or(&SPECS[0])
}

const SPECS: [Spec; 6] = [
    // Avante N, 2.0 turbo four: the second order leads and rises with the revs, the
    // fourth catches up with it, and the half orders between them growl.
    Spec {
        rev: 1.,
        fires: 4.,
        orders: &[
            (1, -20., -34.),
            (2, -16., -26.),
            (3, -12., -20.),
            (4, 0., -4.),
            (5, -12., -9.),
            (6, -16., -13.),
            (7, -13., -6.),
            (8, -3., 0.),
            (9, -13., -5.),
            (10, -18., -10.),
            (11, -14., -5.),
            (12, -7., -2.),
            (13, -16., -5.),
            (14, -20., -11.),
            (15, -17., -6.),
            (16, -9., -3.),
            (17, -18., -6.),
            (19, -20., -7.),
            (20, -11., -3.),
            (21, -21., -8.),
            (23, -23., -8.),
            (24, -13., -4.),
            (27, -25., -10.),
            (28, -14., -5.),
            (31, -27., -11.),
            (32, -15., -5.),
            (36, -16., -6.),
            (37, -30., -13.),
            (40, -17., -6.),
            (43, -33., -15.),
            (44, -18., -6.),
            (48, -19., -7.),
            (52, -19., -7.),
            (56, -20., -7.),
            (60, -20., -8.),
            (64, -21., -8.),
        ],
        rough: 0.13,
        rasp: 3.2,
        rush: 1.,
        muffler: [700., 5200.],
        body: [[95., 0.9, 3.], [420., 0.8, 2.5]],
        turbo: 1.,
        pops: 1.,
        gain: 0.2,
        electric: false,
    },
    // V6: third order, smooth, howls at the top.
    Spec {
        rev: 1.05,
        fires: 6.,
        orders: &[
            (3, -8., -12.),
            (6, 0., -2.),
            (9, -12., -6.),
            (12, -4., 0.),
            (15, -17., -7.),
            (18, -8., -2.),
            (21, -21., -9.),
            (24, -10., -3.),
            (27, -25., -11.),
            (30, -12., -3.),
            (33, -29., -13.),
            (36, -14., -4.),
            (42, -15., -5.),
            (48, -16., -5.),
            (54, -17., -6.),
            (60, -18., -6.),
        ],
        rough: 0.08,
        rasp: 2.6,
        rush: 0.8,
        muffler: [800., 4500.],
        body: [[130., 0.9, 2.5], [600., 0.8, 2.5]],
        turbo: 0.,
        pops: 0.8,
        gain: 0.2,
        electric: false,
    },
    // Cross-plane V8: each bank fires unevenly, which is the burble.
    Spec {
        rev: 1.,
        fires: 8.,
        orders: &[
            (1, -14., -26.),
            (3, -3., -10.),
            (5, -4., -7.),
            (8, 0., -1.),
            (11, -8., -6.),
            (13, -10., -6.),
            (16, -5., 0.),
            (19, -14., -8.),
            (21, -16., -9.),
            (24, -9., -2.),
            (27, -20., -11.),
            (29, -22., -12.),
            (32, -11., -3.),
            (35, -26., -14.),
            (37, -27., -15.),
            (40, -13., -4.),
            (48, -15., -5.),
            (56, -16., -5.),
            (64, -17., -6.),
        ],
        rough: 0.14,
        rasp: 3.,
        rush: 0.9,
        muffler: [520., 3000.],
        body: [[80., 0.9, 3.5], [300., 0.8, 2.5]],
        turbo: 0.,
        pops: 1.,
        gain: 0.2,
        electric: false,
    },
    // V10: fifth order, turns higher than the gauge.
    Spec {
        rev: 1.28,
        fires: 10.,
        orders: &[
            (5, -7., -8.),
            (10, 0., -1.),
            (15, -12., -4.),
            (20, -5., 0.),
            (25, -18., -7.),
            (30, -9., -1.),
            (35, -23., -10.),
            (40, -11., -2.),
            (45, -28., -13.),
            (50, -13., -3.),
            (60, -15., -4.),
        ],
        rough: 0.06,
        rasp: 2.8,
        rush: 0.7,
        muffler: [1000., 6000.],
        body: [[180., 0.9, 2.], [900., 0.8, 3.]],
        turbo: 0.,
        pops: 0.8,
        gain: 0.2,
        electric: false,
    },
    // Two rotors: a four's rhythm, all edge.
    Spec {
        rev: 1.25,
        fires: 4.,
        orders: &[
            (2, -8., -11.),
            (4, 0., -3.),
            (6, -10., -8.),
            (8, -2., 0.),
            (10, -12., -8.),
            (12, -4., -1.),
            (14, -14., -9.),
            (16, -6., -2.),
            (18, -16., -10.),
            (20, -7., -3.),
            (22, -18., -11.),
            (24, -8., -3.),
            (26, -20., -12.),
            (28, -9., -4.),
            (32, -10., -4.),
            (36, -11., -4.),
            (40, -11., -5.),
            (44, -12., -5.),
            (48, -12., -5.),
            (52, -13., -5.),
            (56, -13., -6.),
            (60, -14., -6.),
            (64, -14., -6.),
        ],
        rough: 0.22,
        rasp: 3.6,
        rush: 1.2,
        muffler: [900., 5500.],
        body: [[260., 0.9, 2.5], [1300., 0.8, 3.]],
        turbo: 0.35,
        pops: 1.3,
        gain: 0.2,
        electric: false,
    },
    Spec {
        rev: 1.,
        fires: 1.,
        orders: &[],
        rough: 0.,
        rasp: 0.6,
        rush: 0.,
        muffler: [900., 6000.],
        body: [[140., 0.9, 3.], [1200., 0.8, 2.]],
        turbo: 0.,
        pops: 0.,
        gain: 0.36,
        electric: true,
    },
];
