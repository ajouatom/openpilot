//! 패널 색 보정을 우리가 해야 하는지와 그 값.
//!
//! 기존 화면은 raylib(post103)이 켜질 때 보정값을 읽어 다 그린 화면에 셰이더로 건다. C3X 의 AGNOS 20.8 은 `magic`이
//! 화면 하드웨어에 걸어 두므로, 그때 또 걸면 두 번 걸린다. 고르는 규칙은 `system/ui/lib/display_calibration.py`와
//! raylib `rcore_comma.c`의 `init_color_correction`과 같다.

mod magic;

use std::env;
use std::ffi::{OsStr, OsString};
use std::fs::File;
use std::io::Read;
use std::path::Path;

use crate::{device, panel};

/// raylib 이 찾는 차례
const PATHS: [&str; 3] = [
    "/data/misc/display/color_cal/color_cal",
    "/sys/devices/platform/soc/894000.i2c/i2c-2/2-0017/color_cal",
    "/persist/comma/color_cal",
];

/// 파일에 든 반정밀도 수: 감마 1, 행렬 9, 색별 세기 3
const FILE_SIZE: usize = 26;

/// 색 보정 값. 화면 색 `c`(0 ~ 1)에 이렇게 건다:
/// `pow(max(matrix * pow(c, 2.2), 0), exponent)`
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Correction {
    /// 3x3, 열 우선. 색별 세기까지 곱해 두었다
    pub matrix: [f32; 9],
    pub exponent: f32,
}

/// 보정을 고르는 데 필요한 것.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
struct Situation {
    /// `DISABLE_COLOR_CORRECTION`
    disabled: bool,
    /// `COLOR_CORRECTION_PATH`
    path: Option<OsString>,
    /// raylib 이 보정하지 않는 패널. `panel::Mount::Counterclockwise`
    uncalibrated_panel: bool,
    device: Option<String>,
    os: Option<String>,
}

/// 우리가 걸 보정. 하드웨어가 이미 했거나 보정이 필요 없는 기기면 `None`.
/// 명령을 부르고 파일을 읽어 1초 가까이 걸릴 수 있으니 켤 때 한 번만 부른다.
pub fn correction() -> Option<Correction> {
    let situation = Situation::read();
    if !situation.needs_correction(magic::calibrated) {
        return None;
    }
    let first = situation.path.as_deref();
    first.into_iter().chain(PATHS.iter().map(OsStr::new)).find_map(|path| parse(&load(Path::new(path))?))
}

impl Situation {
    fn read() -> Self {
        Self {
            disabled: env::var_os("DISABLE_COLOR_CORRECTION").is_some(),
            path: env::var_os("COLOR_CORRECTION_PATH"),
            uncalibrated_panel: panel::Mount::detect() == panel::Mount::Counterclockwise,
            device: device::name(),
            os: std::fs::read_to_string("/VERSION").ok().map(|text| text.trim().to_owned()),
        }
    }

    /// `by_magic`은 느려서 꼭 필요할 때만 묻는다.
    fn needs_correction(&self, by_magic: impl FnOnce() -> bool) -> bool {
        if self.uncalibrated_panel || self.disabled {
            return false;
        }
        // 값을 직접 골라 준 사람은 그 값이 걸리기를 바란다.
        self.path.is_some() || !(self.may_have_magic() && by_magic())
    }

    fn may_have_magic(&self) -> bool {
        matches!(self.device.as_deref(), Some("tizi" | "c3x"))
            && self.os.as_deref() == Some("20.8-carrot-bt1")
    }
}

fn load(path: &Path) -> Option<[u8; FILE_SIZE]> {
    let mut bytes = [0; FILE_SIZE];
    File::open(path).ok()?.read_exact(&mut bytes).ok()?;
    Some(bytes)
}

/// 쓸 수 없는 값이면 `None`. 검은 화면보다 보정하지 않은 화면이 낫다.
fn parse(bytes: &[u8; FILE_SIZE]) -> Option<Correction> {
    let value = |index: usize| half(u16::from_le_bytes([bytes[index * 2], bytes[index * 2 + 1]]));
    let gamma = value(0);
    let matrix = core::array::from_fn(|at| value(1 + at) / value(10 + at / 3));
    let exponent = 1.0 / (gamma * 2.2);
    let usable = exponent.is_finite() && exponent > 0.0 && matrix.iter().all(|v: &f32| v.is_finite());
    usable.then_some(Correction { matrix, exponent })
}

/// IEEE 754 반정밀도.
fn half(bits: u16) -> f32 {
    let sign = if bits >> 15 == 1 { -1.0 } else { 1.0 };
    let fraction = f32::from(bits & 0x3ff) / 1024.0;
    sign * match i32::from(bits >> 10 & 0x1f) {
        0 => fraction * 2_f32.powi(-14),
        0x1f if fraction == 0.0 => f32::INFINITY,
        0x1f => f32::NAN,
        exponent => (1.0 + fraction) * 2_f32.powi(exponent - 15),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ONE: u16 = 0x3c00;

    fn file(values: [u16; 13]) -> [u8; FILE_SIZE] {
        let mut bytes = [0; FILE_SIZE];
        for (out, value) in bytes.chunks_exact_mut(2).zip(values) {
            out.copy_from_slice(&value.to_le_bytes());
        }
        bytes
    }

    fn c3x() -> Situation {
        Situation { device: Some("tizi".into()), os: Some("20.8-carrot-bt1".into()), ..Situation::default() }
    }

    #[test]
    fn reads_half_floats() {
        for (bits, value) in
            [(0, 0.0), (ONE, 1.0), (0xc000, -2.0), (0x3555, 0.333_251_95), (1, 5.960_464_5e-8)]
        {
            assert_eq!(half(bits), value, "{bits:#x}");
        }
        assert!(half(0x7c00).is_infinite() && half(0x7e00).is_nan());
    }

    #[test]
    fn gains_divide_the_column_of_their_color() {
        // 감마 1, 단위 행렬, 세기 2 · 1 · 0.5
        let bytes = file([ONE, ONE, 0, 0, 0, ONE, 0, 0, 0, ONE, 0x4000, ONE, 0x3800]);
        let correction = parse(&bytes).unwrap();
        assert_eq!(correction.matrix, [0.5, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 2.0]);
        assert!((correction.exponent - 1.0 / 2.2).abs() < 1e-6);
    }

    #[test]
    fn broken_values_are_not_used() {
        assert_eq!(parse(&[0; FILE_SIZE]), None);
        assert_eq!(parse(&[0xff; FILE_SIZE]), None);
    }

    #[test]
    fn correction_is_applied_once() {
        assert!(!c3x().needs_correction(|| true));
        assert!(c3x().needs_correction(|| false));
        let unasked = || panic!("magic 에 물을 필요가 없다");
        assert!(Situation { device: Some("tici".into()), ..c3x() }.needs_correction(unasked));
        assert!(Situation { os: Some("19.8-carrot-bt1".into()), ..c3x() }.needs_correction(unasked));
        assert!(!Situation { uncalibrated_panel: true, ..c3x() }.needs_correction(unasked));
    }

    #[test]
    fn overrides_win_like_raylib() {
        let unasked = || panic!("magic 에 물을 필요가 없다");
        assert!(!Situation { disabled: true, ..c3x() }.needs_correction(unasked));
        assert!(Situation { path: Some("x".into()), ..c3x() }.needs_correction(unasked));
        assert!(!Situation { disabled: true, path: Some("x".into()), ..c3x() }.needs_correction(unasked));
    }
}
