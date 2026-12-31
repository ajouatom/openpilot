//! Physical units, rear axle ground origin. No actuator publisher.
pub mod filter;
pub mod map;
pub mod map_sync;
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

/// Fixed binary codec for stabilized `Tokens + Context` stored inside `/dev/shm/worldview-tokens-v1.bin`
/// so `drivingd` can execute `Filter::step` in-process on unified `WorldView-LS2` frames.
pub fn encode_filter_state(t: &Tokens, c: &stabilize::Context) -> Vec<u8> {
    let mut out = Vec::with_capacity(38_000);
    let push_f32 = |buf: &mut Vec<u8>, v: f32| buf.extend_from_slice(&v.to_le_bytes());
    for row in &t.lane {
        for &v in row {
            push_f32(&mut out, v);
        }
    }
    for row in &t.agent {
        for &v in row {
            push_f32(&mut out, v);
        }
    }
    for row in &t.element {
        for &v in row {
            push_f32(&mut out, v);
        }
    }
    for row in &t.route {
        for &v in row {
            push_f32(&mut out, v);
        }
    }
    for &v in &t.ego {
        push_f32(&mut out, v);
    }
    for &m in &t.mask {
        out.push(u8::from(m));
    }
    for row in &c.tracks {
        for &v in row {
            push_f32(&mut out, v);
        }
    }
    for &m in &c.on {
        out.push(u8::from(m));
    }
    for &m in &c.young {
        out.push(u8::from(m));
    }
    push_f32(&mut out, c.d);
    push_f32(&mut out, c.scale);
    for &v in &[c.color, c.phase, c.flash, c.easing] {
        out.extend_from_slice(&(v as u32).to_le_bytes());
    }
    for &m in &[c.warn, c.clear, c.arrow, c.hold, c.proceed] {
        out.push(u8::from(m));
    }
    out
}

pub fn decode_filter_state(bytes: &[u8]) -> Option<(Tokens, stabilize::Context)> {
    let mut at = 0usize;
    let take_f32 = |at: &mut usize| -> Option<f32> {
        let s = bytes.get(*at..*at + 4)?;
        *at += 4;
        Some(f32::from_le_bytes([s[0], s[1], s[2], s[3]]))
    };
    let take_u32 = |at: &mut usize| -> Option<u32> {
        let s = bytes.get(*at..*at + 4)?;
        *at += 4;
        Some(u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
    };
    let take_bool = |at: &mut usize| -> Option<bool> {
        let b = *bytes.get(*at)?;
        *at += 1;
        (b <= 1).then_some(b != 0)
    };
    let mut t = Tokens::default();
    for row in &mut t.lane {
        for v in row.iter_mut() {
            *v = take_f32(&mut at)?;
        }
    }
    for row in &mut t.agent {
        for v in row.iter_mut() {
            *v = take_f32(&mut at)?;
        }
    }
    for row in &mut t.element {
        for v in row.iter_mut() {
            *v = take_f32(&mut at)?;
        }
    }
    for row in &mut t.route {
        for v in row.iter_mut() {
            *v = take_f32(&mut at)?;
        }
    }
    for v in &mut t.ego {
        *v = take_f32(&mut at)?;
    }
    for m in &mut t.mask {
        *m = take_bool(&mut at)?;
    }
    let mut tracks = [[0.0f32; 52]; 32];
    for row in &mut tracks {
        for v in row.iter_mut() {
            *v = take_f32(&mut at)?;
        }
    }
    let mut on = [false; 32];
    for m in &mut on {
        *m = take_bool(&mut at)?;
    }
    let mut young = [false; 32];
    for m in &mut young {
        *m = take_bool(&mut at)?;
    }
    let d = take_f32(&mut at)?;
    let scale = take_f32(&mut at)?;
    let color = take_u32(&mut at)? as usize;
    let phase = take_u32(&mut at)? as usize;
    let flash = take_u32(&mut at)? as usize;
    let easing = take_u32(&mut at)? as usize;
    let warn = take_bool(&mut at)?;
    let clear = take_bool(&mut at)?;
    let arrow = take_bool(&mut at)?;
    let hold = take_bool(&mut at)?;
    let proceed = take_bool(&mut at)?;
    if at != bytes.len() {
        return None;
    }
    Some((
        t,
        stabilize::Context {
            tracks,
            on,
            young,
            d,
            scale,
            color,
            phase,
            flash,
            easing,
            warn,
            clear,
            arrow,
            hold,
            proceed,
        },
    ))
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
    if !t.valid || !t.seen || now.saturating_sub(t.log_mono_time) > ttl * 1_000_000 {
        return None;
    }
    t.event().ok()?.which().ok()
}
