//! C4 calibration progress in the GPS row.

/// carrot-man speed_calib.rs MIN_SAMPLES.
const MIN_SAMPLES: f64 = 300.0;

/// GpsSpeedCalib on but nothing learned yet: "속도 보정 중 40%". Progress =
/// stored samples / MIN_SAMPLES (saved every 60 s), at most 99 % until the
/// ratio is published.
pub(super) fn calibrating_text(enabled: bool, ratio: f64, samples: f64) -> String {
    if !enabled || ratio > 0.0 {
        return String::new();
    }
    let percent = (samples.max(0.0) * 100.0 / MIN_SAMPLES).trunc().min(99.0);
    format!("속도 보정 중 {percent:.0}%")
}

#[cfg(test)]
mod tests {
    use super::calibrating_text;

    #[test]
    fn calibrating_text_until_learned() {
        // toggle off
        assert_eq!(calibrating_text(false, 0.0, 120.0), "");
        // The badge disappears once the calibration is available.
        assert_eq!(calibrating_text(true, 0.978, 500.0), "");
        assert_eq!(calibrating_text(true, 0.0, 120.0), "속도 보정 중 40%");
        assert_eq!(calibrating_text(true, 0.0, 0.0), "속도 보정 중 0%");
        // never 100 % before the ratio is published
        assert_eq!(calibrating_text(true, 0.0, 400.0), "속도 보정 중 99%");
    }
}
