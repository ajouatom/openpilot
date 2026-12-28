//! Physical units, rear axle ground origin. No actuator publisher.
pub mod filter;
pub mod map;
pub mod observe;
pub mod stabilize;
pub mod watchdog;
pub const FRONT: f32 = 3.845;
pub type Agent = [f32; 52];
#[derive(Clone)]
pub struct Tokens {
    pub lane: [[f32; 56]; 96],
    pub agent: [Agent; 32],
    pub element: [[f32; 14]; 16],
    pub route: [[f32; 12]; 16],
    pub ego: [f32; 68],
    pub mask: [bool; 162],
}
impl Default for Tokens {
    fn default() -> Self {
        Self {
            lane: [[0.; 56]; 96],
            agent: [[0.; 52]; 32],
            element: [[0.; 14]; 16],
            route: [[0.; 12]; 16],
            ego: [0.; 68],
            mask: [false; 162],
        }
    }
}
impl Tokens {
    pub fn turn(&self, k: usize) -> bool {
        (0..16).any(|i| self.mask[144 + i] && self.route[i][k] > 0.5)
    }
}
pub fn b(x: bool) -> f32 {
    u8::from(x) as f32
}
pub fn fresh<'a>(
    s: &'a openpilot_messaging::state::State,
    name: &str,
    now: u64,
    ttl: u64,
) -> Option<openpilot_cereal::log_capnp::event::WhichReader<'a>> {
    let t = s.topic(name).ok()?;
    if !t.valid || !t.seen || now.checked_sub(t.log_mono_time)? > ttl * 1_000_000 {
        return None;
    }
    t.event().ok()?.which().ok()
}
