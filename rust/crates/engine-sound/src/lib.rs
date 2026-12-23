//! Engine sounds for the virtual gears (`VirtualShiftTest`): one mono voice that
//! follows the shown engine speed, the accelerator pedal and the gear.
//!
//! No samples and no dependencies. Every cylinder pushes a pressure pulse into
//! its exhaust bank. What tells a V8 from a four is only which bank gets which
//! pulse, how long the pipes are and how much the muffler lets through (`Spec`).
mod demo;
mod effects;
pub mod gears;
mod spec;
#[cfg(test)]
mod tests;
mod voice;

pub use demo::Demo;
pub use voice::Engine;

/// Samples a second of everything rendered here.
pub const RATE: u32 = 48_000;

pub struct Preset {
    pub id: u8,
    pub ko: &'static str,
    pub en: &'static str,
    pub zh: &'static str,
}

const fn preset(id: u8, ko: &'static str, en: &'static str, zh: &'static str) -> Preset {
    Preset { id, ko, en, zh }
}

/// `VirtualShiftSound` holds the id; 0 there means no sound.
pub const PRESETS: &[Preset] = &[
    preset(1, "4기통 터보", "Turbo four", "四缸涡轮"),
    preset(2, "V6", "V6", "V6"),
    preset(3, "V8", "V8", "V8"),
    preset(4, "V10", "V10", "V10"),
    preset(5, "로터리", "Rotary", "转子"),
    preset(6, "전자음", "Electric", "电子音"),
];

/// What the car does now. `load` is the accelerator pedal (0 to 1); gear 0 means
/// the engine mode is off and the voice fades out.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Drive {
    pub rpm: f32,
    pub load: f32,
    pub gear: u8,
    /// `VirtualShiftRange`: eco (0) never pops, sport (2) does.
    pub range: u8,
    /// The lever is in P or N: the pedal revs an engine that pulls nothing.
    pub free: bool,
}

/// What the user turns, in percent; 50 is the engine as it was made
/// (`VirtualShiftTone`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tone {
    pub pops: u8,
    pub low: u8,
    pub rough: u8,
}

impl Default for Tone {
    fn default() -> Self {
        Self {
            pops: 50,
            low: 50,
            rough: 50,
        }
    }
}

impl Tone {
    /// Three numbers from 0 to 100, separated by commas: pops, bass, roughness.
    pub fn parse(text: &str) -> Option<Self> {
        let numbers = text.split(',').map(|number| number.trim().parse().ok());
        let numbers = numbers.collect::<Option<Vec<u8>>>()?;
        let [pops, low, rough] = numbers.try_into().ok()?;
        (pops <= 100 && low <= 100 && rough <= 100).then_some(Self { pops, low, rough })
    }
}
