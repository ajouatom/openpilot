//! GpsSpeedCalib learning state for the calibration popup, from
//! joongyu01/carrot-wip-dev `server/services/device_info.py`
//! (get_gps_speed_calib_status). carrot-man speed_calib.rs writes these
//! Params every 60 s.
use crate::Value;
use openpilot_params::Params;
use std::collections::BTreeMap;

// carrot-man speed_calib.rs.
const BIN_LO: f64 = 0.90;
const BIN_STEP: f64 = 0.0005;
const MIN_SAMPLES: i64 = 300;

pub fn status(params: Option<&Params>) -> Value {
    let Some(params) = super::fresh::reopen(params).ok().flatten() else {
        return state(false, 0.0, &[]);
    };
    let bytes = |key| params.get(key).ok().flatten().unwrap_or_default();
    state(
        params.get_bool("GpsSpeedCalib").unwrap_or(false),
        openpilot_calibrationd::parameters::parse_float(&bytes("GpsSpeedRatio")).unwrap_or(0.0),
        &bytes("GpsSpeedHist"),
    )
}

/// The popup's fields from the toggle, GpsSpeedRatio and GpsSpeedHist (raw
/// JSON {bin: count}): the samples stored and the p10 / p90 ratios.
fn state(enabled: bool, ratio: f64, hist: &[u8]) -> Value {
    let mut bins: BTreeMap<i64, f64> = serde_json::from_slice(hist).unwrap_or_default();
    bins.retain(|_, count| *count > 0.0);
    let total: f64 = bins.values().sum();
    let quantile = |q: f64| {
        let mut acc = 0.0;
        for (bin, count) in &bins {
            acc += count;
            if acc >= q * total {
                let ratio = BIN_LO + *bin as f64 * BIN_STEP;
                return Value::Float(format!("{ratio:.4}").parse().unwrap_or(ratio));
            }
        }
        Value::Null
    };
    Value::object([
        ("enabled", Value::Bool(enabled)),
        ("ratio", Value::Float(ratio)),
        ("samples", Value::integer(total.round_ties_even() as i64)),
        ("min_samples", Value::integer(MIN_SAMPLES)),
        ("p10", quantile(0.1)),
        ("p90", quantile(0.9)),
    ])
}

#[cfg(test)]
mod tests {
    use super::state;
    use crate::Value;

    #[test]
    fn popup_fields_from_the_stored_histogram() {
        let hist = br#"{"150": 150.0, "156": 700.0, "160": 150.4, "170": 0.0}"#;
        let learned = state(true, 0.978, hist);
        assert!(learned.get("enabled").truth());
        assert_eq!(learned.get("ratio").float().unwrap(), 0.978);
        assert!(learned.get("samples").number_eq(1000));
        assert!(learned.get("min_samples").number_eq(300));
        assert_eq!(learned.get("p10").float().unwrap(), 0.975);
        assert_eq!(learned.get("p90").float().unwrap(), 0.98);
    }

    #[test]
    fn nothing_stored_or_a_bad_histogram_reads_as_no_samples() {
        for hist in [&b""[..], b"garbage", b"[1, 2]", b"{\"156\": 0.0}"] {
            let empty = state(false, 0.0, hist);
            assert!(!empty.get("enabled").truth());
            assert!(empty.get("samples").number_eq(0));
            assert!(matches!(empty.get("p10"), Value::Null));
            assert!(matches!(empty.get("p90"), Value::Null));
        }
    }
}
