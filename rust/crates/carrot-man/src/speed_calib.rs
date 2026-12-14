//! GPS speed calibration (GpsSpeedCalib), from joongyu01/carrot-wip-dev
//! `selfdrive/carrot/speed_calib.py`.
//!
//! Learns k = true speed / carState.vEgo from the GPS Doppler speed, so the
//! HUD can show the real speed and the speed-camera decel can aim at it
//! ([`camera_target_kph`]).
//!
//! - The GPS speed lags vEgo by 0.35 s (owner's car, 12-08 log): a GPS sample
//!   is compared with the vEgo of 0.35 s earlier (ring buffer of carState
//!   samples keyed by logMonoTime).
//! - Only steady, straight, flat, good-fix samples count: wheel speed and
//!   ground speed differ in turns, on grades and under slip.
//! - One histogram of the ratios over all drives (GpsSpeedHist, sparse
//!   {bin: count}); k is its median. Past W_CAP every count is scaled down so
//!   old drives fade and new samples keep moving the median.
//! - Saved every 60 s while driving and at the end: the comma four loses
//!   power with the ignition. The histogram is loaded once at drive start and
//!   each save rewrites the whole state, so nothing is counted twice.
//! - Learning always runs; the GpsSpeedCalib toggle only gates the use.
//!
//! The struct does no I/O: the caller hands it the stored state at drive
//! start and writes what [`GpsSpeedCalib::update`] returns.
use std::collections::{BTreeMap, VecDeque};

const GPS_LAG_NS: i64 = 350_000_000;
/// The loop is 20 Hz: the nearest carState sample is within one loop.
const MATCH_TOL_NS: i64 = 60_000_000;
/// m/s, both GPS and vEgo.
const MIN_SPEED: f64 = 10.0;
const MAX_ACCEL: f64 = 0.3;
const MAX_STEER_DEG: f64 = 5.0;
/// |vNED down| / speed.
const MAX_GRADE: f64 = 0.02;
const MAX_H_ACC: f64 = 5.0;
const MAX_SPEED_ACC: f64 = 0.5;

/// Bins cover 0.90 .. 1.10.
pub const BIN_LO: f64 = 0.90;
pub const BIN_STEP: f64 = 0.0005;
pub const N_BINS: i64 = 401;
/// About 5 min of qualifying highway samples (about 1/s pass the filters).
pub const MIN_SAMPLES: f64 = 300.0;
const SAVE_PERIOD_NS: i64 = 60_000_000_000;
pub const W_CAP: f64 = 30000.0;
pub const K_MIN: f64 = 0.90;
pub const K_MAX: f64 = 1.05;
/// 32 x 50 ms covers the 0.35 s lag.
const CS_BUF: usize = 32;

/// The ratio's bin, or none outside the histogram (or not a number).
pub fn bin_of(ratio: f64) -> Option<i64> {
    let bin = ((ratio - BIN_LO) / BIN_STEP).round_ties_even();
    (bin >= 0.0 && bin < N_BINS as f64).then_some(bin as i64)
}

/// Median ratio of a sparse {bin: count} histogram, 0.0 when empty.
pub fn hist_median(hist: &BTreeMap<i64, f64>) -> f64 {
    let half = hist.values().sum::<f64>() / 2.0;
    let mut acc = 0.0;
    for (bin, count) in hist {
        acc += count;
        if acc >= half && half > 0.0 {
            return BIN_LO + *bin as f64 * BIN_STEP;
        }
    }
    0.0
}

/// True-speed camera target -> cluster km/h for carrotMan.desiredSpeed.
///
/// desiredSpeed is cluster km/h (v_cruise = kph / 3.6 * vCluRatio -> vEgo
/// m/s; vCluRatio = vEgo / vEgoCluster) and true speed = vEgo * k, so for
/// true speed == target: cluster = target / (k * vCluRatio). k <= 0 (not
/// learned), an implausible vCluRatio or the 250 "none" target leave the
/// target unchanged.
pub fn camera_target_kph(target_kph: f64, k: f64, v_clu_ratio: f64) -> f64 {
    if !(k > 0.0 && v_clu_ratio > 0.5 && target_kph < 250.0) {
        return target_kph;
    }
    target_kph / (k * v_clu_ratio)
}

/// carState of this loop.
#[derive(Clone, Copy, Debug, Default)]
pub struct CarSample {
    pub ns: i64,
    pub v_ego: f64,
    pub a_ego: f64,
    pub steering_angle_deg: f64,
    pub standstill: bool,
}

/// The GPS fix of this loop; `v_down` is vNED[2] when vNED has 3 values.
#[derive(Clone, Copy, Debug, Default)]
pub struct GpsSample {
    pub ns: i64,
    pub has_fix: bool,
    pub horizontal_accuracy: f64,
    pub speed_accuracy: f64,
    pub speed: f64,
    pub v_down: Option<f64>,
}

/// One loop of the owner: `car` and `gps` are set when that service updated.
#[derive(Clone, Copy, Debug, Default)]
pub struct Sample {
    /// deviceState alive and started.
    pub started: bool,
    /// deviceState logMonoTime.
    pub device_ns: i64,
    pub car: Option<CarSample>,
    pub gps: Option<GpsSample>,
}

/// What the Params hold at drive start.
#[derive(Clone, Debug, Default)]
pub struct Stored {
    /// GpsSpeedHist, raw JSON.
    pub hist: Option<Vec<u8>>,
    pub ratio: f64,
    pub weight: f64,
}

impl Stored {
    pub fn read(params: &openpilot_params::Params) -> Self {
        let float = |key| {
            let bytes = params.get(key).ok().flatten().unwrap_or_default();
            openpilot_calibrationd::parameters::parse_float(&bytes).unwrap_or(0.0)
        };
        Self {
            hist: params.get("GpsSpeedHist").ok().flatten(),
            ratio: float("GpsSpeedRatio"),
            weight: float("GpsSpeedRatioWeight"),
        }
    }
}

/// The whole cumulative state, to be written.
#[derive(Clone, Debug, PartialEq)]
pub struct Saved {
    pub hist: BTreeMap<i64, f64>,
    /// 0 below MIN_SAMPLES, else within [K_MIN, K_MAX].
    pub ratio: f64,
    pub weight: f64,
}

impl Saved {
    /// (key, value) as the Python Params wrote them: json.dumps for the
    /// histogram, std::to_string(float) for the two floats.
    pub fn params(&self) -> [(&'static str, String); 3] {
        [
            (
                "GpsSpeedHist",
                serde_json::to_string(&self.hist).unwrap_or_else(|_| "{}".into()),
            ),
            ("GpsSpeedRatio", format!("{:.6}", self.ratio as f32)),
            ("GpsSpeedRatioWeight", format!("{:.6}", self.weight as f32)),
        ]
    }
}

/// Python round(count, 2): the nearest 2-decimal value of the exact double.
fn round2(count: f64) -> f64 {
    format!("{count:.2}").parse().unwrap_or(0.0)
}

#[derive(Debug, Default)]
pub struct GpsSpeedCalib {
    /// bin -> count, all drives (loaded at drive start).
    hist: BTreeMap<i64, f64>,
    /// Samples added this drive / at the last save.
    n: u64,
    n_saved: u64,
    /// (logMonoTime, ok, vEgo).
    cs_buf: VecDeque<(i64, bool, f64)>,
    started: bool,
    last_gps_ns: i64,
    last_save_ns: i64,
}

impl GpsSpeedCalib {
    /// Drive start: the stored histogram, or a seed from the old single
    /// value (GpsSpeedHist empty but GpsSpeedRatio > 0).
    pub fn load(&mut self, stored: &Stored) {
        let mut hist = match stored.hist.as_deref().filter(|raw| !raw.is_empty()) {
            Some(raw) => serde_json::from_slice::<BTreeMap<i64, f64>>(raw).unwrap_or_else(|_| {
                eprintln!("GpsSpeedCalib: bad GpsSpeedHist, starting empty");
                BTreeMap::new()
            }),
            None => BTreeMap::new(),
        };
        hist.retain(|bin, count| (0..N_BINS).contains(bin) && *count > 0.0);
        if hist.is_empty() && stored.ratio > 0.0 && stored.weight > 0.0 {
            if let Some(bin) = bin_of(stored.ratio) {
                hist.insert(bin, stored.weight.min(W_CAP));
            }
        }
        self.hist = hist;
        self.n = 0;
        self.n_saved = 0;
    }

    pub fn add_ratio(&mut self, ratio: f64) {
        if let Some(bin) = bin_of(ratio) {
            *self.hist.entry(bin).or_insert(0.0) += 1.0;
            self.n += 1;
        }
    }

    pub fn median(&self) -> f64 {
        hist_median(&self.hist)
    }

    /// One loop. `load` reads the stored state and is called at drive start
    /// only. Returns the state to write: every 60 s while driving and when
    /// the drive ends, when a sample was added since the last save.
    pub fn update(&mut self, sample: &Sample, load: impl FnOnce() -> Stored) -> Option<Saved> {
        if self.started && !sample.started {
            self.started = false;
            return self.finish();
        }
        if sample.started && !self.started {
            self.load(&load());
            self.last_save_ns = sample.device_ns;
        }
        self.started = sample.started;
        if !sample.started {
            return None;
        }
        let mut saved = None;
        if sample.device_ns - self.last_save_ns > SAVE_PERIOD_NS {
            saved = self.save();
            if saved.is_some() {
                self.last_save_ns = sample.device_ns;
            }
        }
        if let Some(car) = &sample.car {
            let ok = car.v_ego > MIN_SPEED
                && car.a_ego.abs() < MAX_ACCEL
                && car.steering_angle_deg.abs() < MAX_STEER_DEG
                && !car.standstill;
            if self.cs_buf.len() == CS_BUF {
                self.cs_buf.pop_front();
            }
            self.cs_buf.push_back((car.ns, ok, car.v_ego));
        }
        let Some(gps) = sample.gps.as_ref().filter(|g| g.ns != self.last_gps_ns) else {
            return saved;
        };
        self.last_gps_ns = gps.ns;
        let flat = gps
            .v_down
            .is_some_and(|down| down.abs() < MAX_GRADE * gps.speed);
        if !(gps.has_fix
            && gps.horizontal_accuracy < MAX_H_ACC
            && gps.speed_accuracy < MAX_SPEED_ACC
            && gps.speed > MIN_SPEED
            && flat)
        {
            return saved;
        }
        let want = gps.ns - GPS_LAG_NS;
        let best = self.cs_buf.iter().min_by_key(|s| (s.0 - want).abs());
        if let Some(&(ns, true, v_ego)) = best {
            if (ns - want).abs() <= MATCH_TOL_NS {
                self.add_ratio(gps.speed / v_ego);
            }
        }
        saved
    }

    /// The cumulative state to write, or none when no sample was added since
    /// the last save.
    pub fn save(&mut self) -> Option<Saved> {
        if self.n <= self.n_saved {
            return None;
        }
        let total: f64 = self.hist.values().sum();
        if total > W_CAP {
            // Fade old drives so new samples keep moving the median.
            for count in self.hist.values_mut() {
                *count = *count * W_CAP / total;
            }
        }
        // 2 decimals: small JSON.
        for count in self.hist.values_mut() {
            *count = round2(*count);
        }
        self.hist.retain(|_, count| *count > 0.0);
        let weight: f64 = self.hist.values().sum();
        let ratio = if weight >= MIN_SAMPLES {
            self.median().max(K_MIN).min(K_MAX)
        } else {
            0.0
        };
        self.n_saved = self.n;
        Some(Saved {
            hist: self.hist.clone(),
            ratio,
            weight,
        })
    }

    /// End of drive (offroad transition or process exit): the final save,
    /// then reset for the next drive.
    pub fn finish(&mut self) -> Option<Saved> {
        let out = self.save();
        self.n = 0;
        self.n_saved = 0;
        self.cs_buf.clear();
        out
    }
}

#[cfg(test)]
mod tests {
    //! The scenarios of selfdrive/carrot/tests/test_speed_calib.py.
    use super::*;

    const NS: i64 = 1_000_000_000;

    /// FakeParams: what the three keys hold, written as the device writes them.
    #[derive(Default)]
    struct Params {
        hist: Option<Vec<u8>>,
        ratio: f64,
        weight: f64,
    }

    impl Params {
        fn with_hist(bin: i64, count: f64) -> Self {
            Self {
                hist: Some(format!("{{\"{bin}\": {count:?}}}").into_bytes()),
                ..Self::default()
            }
        }
        fn stored(&self) -> Stored {
            Stored {
                hist: self.hist.clone(),
                ratio: self.ratio,
                weight: self.weight,
            }
        }
        /// The JSON / float text round trip of a save.
        fn put(&mut self, saved: Option<Saved>) {
            if let Some(saved) = saved {
                let [(_, hist), (_, ratio), (_, weight)] = saved.params();
                self.hist = Some(hist.into_bytes());
                self.ratio = f64::from(ratio.parse::<f32>().unwrap());
                self.weight = f64::from(weight.parse::<f32>().unwrap());
            }
        }
        fn total(&self) -> f64 {
            let raw = self.hist.as_deref().unwrap();
            serde_json::from_slice::<BTreeMap<i64, f64>>(raw)
                .unwrap()
                .values()
                .sum()
        }
    }

    #[derive(Clone, Copy)]
    struct Drive {
        k_true: f64,
        a: f64,
        steer: f64,
        down: f64,
        h_acc: f64,
        s_acc: f64,
        fix: bool,
    }

    const GOOD: Drive = Drive {
        k_true: 0.978,
        a: 0.0,
        steer: 0.0,
        down: 0.0,
        h_acc: 1.0,
        s_acc: 0.2,
        fix: true,
    };

    /// 20 Hz loop; GPS (10 Hz) reports the true speed of 0.35 s ago.
    fn drive(
        cal: &mut GpsSpeedCalib,
        params: &mut Params,
        n_gps: i64,
        v: impl Fn(f64) -> f64,
        d: Drive,
    ) {
        for i in 0..n_gps * 2 {
            let t = i * NS / 20;
            let seconds = t as f64 / NS as f64;
            let gps = (i % 2 == 0 && seconds > 0.4).then(|| GpsSample {
                ns: t,
                has_fix: d.fix,
                horizontal_accuracy: d.h_acc,
                speed_accuracy: d.s_acc,
                speed: d.k_true * v(seconds - 0.35),
                v_down: Some(d.down),
            });
            let sample = Sample {
                started: true,
                device_ns: t,
                car: Some(CarSample {
                    ns: t,
                    v_ego: v(seconds),
                    a_ego: d.a,
                    steering_angle_deg: d.steer,
                    standstill: false,
                }),
                gps,
            };
            let saved = cal.update(&sample, || params.stored());
            params.put(saved);
        }
    }

    /// Offroad transition: the final save.
    fn offroad(cal: &mut GpsSpeedCalib, params: &mut Params) {
        let saved = cal.update(&Sample::default(), Stored::default);
        params.put(saved);
    }

    fn near(a: f64, b: f64, tolerance: f64) -> bool {
        (a - b).abs() <= tolerance
    }

    fn bin(ratio: f64) -> i64 {
        bin_of(ratio).unwrap()
    }

    #[test]
    fn lag_compensation_learns_the_true_ratio_under_a_ramp() {
        let (mut cal, mut p) = (GpsSpeedCalib::default(), Params::default());
        // |a| 0.25 < 0.3, speed keeps changing
        drive(&mut cal, &mut p, 1000, |t| 20.0 + 0.25 * (t % 20.0), GOOD);
        assert!(cal.n > 900, "{}", cal.n);
        assert!(near(cal.median(), 0.978, 0.001), "{}", cal.median());
    }

    #[test]
    fn filters_drop_bad_samples() {
        let bad = [
            Drive { a: 0.5, ..GOOD },
            Drive { steer: 8.0, ..GOOD },
            Drive { down: 1.0, ..GOOD },
            Drive { h_acc: 6.0, ..GOOD },
            Drive { s_acc: 0.8, ..GOOD },
            Drive { fix: false, ..GOOD },
        ];
        for d in bad {
            let (mut cal, mut p) = (GpsSpeedCalib::default(), Params::default());
            drive(&mut cal, &mut p, 50, |_| 25.0, d);
            assert_eq!(cal.n, 0);
        }
    }

    #[test]
    fn slow_speed_and_a_gps_without_vned_are_dropped() {
        let (mut cal, mut p) = (GpsSpeedCalib::default(), Params::default());
        drive(&mut cal, &mut p, 50, |_| 9.0, GOOD);
        assert_eq!(cal.n, 0);
        // len(vNED) != 3
        let car = CarSample {
            ns: 0,
            v_ego: 25.0,
            ..CarSample::default()
        };
        let gps = GpsSample {
            ns: 350_000_000,
            has_fix: true,
            horizontal_accuracy: 1.0,
            speed_accuracy: 0.2,
            speed: 24.0,
            v_down: None,
        };
        let sample = Sample {
            started: true,
            device_ns: 350_000_000,
            car: Some(car),
            gps: Some(gps),
        };
        cal.update(&sample, Stored::default);
        assert_eq!(cal.n, 0);
        // the same fix with a flat vNED counts, once: the same logMonoTime again does not
        let flat = GpsSample {
            ns: 350_000_001,
            v_down: Some(0.0),
            ..gps
        };
        for _ in 0..2 {
            let sample = Sample {
                gps: Some(flat),
                car: None,
                ..sample
            };
            cal.update(&sample, Stored::default);
        }
        assert_eq!(cal.n, 1);
    }

    #[test]
    fn short_drives_accumulate_and_offroad_saves() {
        let (mut cal, mut p) = (GpsSpeedCalib::default(), Params::default());
        drive(&mut cal, &mut p, 100, |_| 25.0, GOOD);
        let n1 = cal.n as f64;
        offroad(&mut cal, &mut p);
        // kept, not published yet
        assert_eq!(p.ratio, 0.0);
        assert!(p.total() == n1 && n1 < MIN_SAMPLES);
        drive(&mut cal, &mut p, 800, |_| 25.0, GOOD);
        let n2 = cal.n as f64;
        offroad(&mut cal, &mut p);
        assert_eq!(p.total(), n1 + n2);
        assert_eq!(p.weight, n1 + n2);
        assert_eq!(cal.n, 0);
        assert!(near(p.ratio, 0.978, 0.001), "{}", p.ratio);
    }

    #[test]
    fn periodic_save_and_two_drives_without_double_count() {
        // comma four loses power with the ignition: the value must already be stored mid-drive
        let mut p = Params::with_hist(bin(0.97), 1000.0);
        let mut cal = GpsSpeedCalib::default();
        // 200 s: several 60 s saves, no offroad transition
        drive(&mut cal, &mut p, 2000, |_| 25.0, GOOD);
        assert!(cal.started);
        assert!(1000.0 + MIN_SAMPLES < p.total() && p.total() <= 1000.0 + cal.n as f64);
        assert_eq!(p.total(), p.weight);
        let n1 = cal.n as f64;
        offroad(&mut cal, &mut p);
        // rewritten whole each save, never re-added
        assert_eq!(p.total(), 1000.0 + n1);
        let faster = Drive {
            k_true: 0.99,
            ..GOOD
        };
        drive(&mut cal, &mut p, 600, |_| 25.0, faster);
        let n2 = cal.n as f64;
        offroad(&mut cal, &mut p);
        assert_eq!(p.total(), 1000.0 + n1 + n2);
        // median of ALL counts (bin of 0.978); a weighted mean of the drives would be ~0.9778
        let median = BIN_LO + bin(0.978) as f64 * BIN_STEP;
        assert!(near(p.ratio, median, 1e-6), "{}", p.ratio);
    }

    #[test]
    fn cap_scaling_keeps_the_median_moving() {
        let p = Params::with_hist(bin(0.98), W_CAP);
        let mut cal = GpsSpeedCalib::default();
        cal.load(&p.stored());
        let mut ks = Vec::new();
        // tires changed: 0.98 -> 0.97, 3000 samples per drive
        for _ in 0..10 {
            for _ in 0..3000 {
                cal.add_ratio(0.97);
            }
            let saved = cal.save().unwrap();
            ks.push((saved.ratio * 1e4).round() / 1e4);
            assert!(near(saved.weight, W_CAP, 1.0), "{}", saved.weight);
        }
        // without the cap 30000 old vs 30000 new would never cross
        assert_eq!((ks[0], ks[9]), (0.98, 0.97), "{ks:?}");
    }

    #[test]
    fn migration_seed_bad_hist_and_clamp() {
        let mut p = Params {
            hist: None,
            ratio: 0.985,
            weight: 50000.0,
        };
        let mut cal = GpsSpeedCalib::default();
        let seed = BTreeMap::from([(bin(0.985), W_CAP)]);
        cal.load(&p.stored());
        assert_eq!(cal.hist, seed);
        for garbage in [
            "\"garbage\"",
            "garbage",
            "[1, 2]",
            "{\"x\": 1.0}",
            "{\"1\": \"x\"}",
            "null",
            "",
        ] {
            p.hist = Some(garbage.into());
            cal.load(&p.stored());
            assert_eq!(cal.hist, seed, "{garbage}");
        }
        // a stored histogram wins over the old value
        p.hist = Params::with_hist(bin(0.97), 500.0).hist;
        cal.load(&p.stored());
        assert_eq!(cal.hist, BTreeMap::from([(bin(0.97), 500.0)]));
        // no new sample: nothing written
        assert_eq!(cal.finish(), None);
        // bins outside the histogram and empty bins are dropped
        let high = bin(1.08);
        p.hist =
            Some(format!("{{\"-1\": 5.0, \"401\": 5.0, \"7\": 0.0, \"{high}\": 1000.0}}").into());
        cal.load(&p.stored());
        assert_eq!(cal.hist, BTreeMap::from([(high, 1000.0)]));
        cal.add_ratio(1.08);
        cal.add_ratio(f64::NAN);
        cal.add_ratio(1.2);
        let saved = cal.save().unwrap();
        assert_eq!((saved.ratio, saved.weight), (K_MAX, 1001.0));
    }

    #[test]
    fn saved_params_are_written_as_the_python_wrote_them() {
        let saved = Saved {
            hist: BTreeMap::from([(156, 12.0), (157, 2.73)]),
            ratio: 0.978,
            weight: 14.73,
        };
        assert_eq!(
            saved.params(),
            [
                ("GpsSpeedHist", "{\"156\":12.0,\"157\":2.73}".to_owned()),
                ("GpsSpeedRatio", "0.978000".to_owned()),
                ("GpsSpeedRatioWeight", "14.730000".to_owned()),
            ]
        );
        // round(c, 2) of the exact double, not of c * 100
        assert_eq!(round2(1.115), 1.11);
        assert_eq!(round2(0.125), 0.12);
        assert_eq!(round2(0.004), 0.0);
    }

    #[test]
    fn camera_target_means_true_speed() {
        // owner's car: vEgo +2.2 % vs GPS, cluster +6.3 % -> k = 1/1.022, vCluRatio = 1.022/1.063
        let (k, r) = (1.0 / 1.022, 1.022 / 1.063);
        let clu = camera_target_kph(100.0, k, r);
        assert!(near(clu, 106.3, 1e-9), "{clu}");
        // carrot_functions: v_cruise = desiredSpeed / 3.6 * vCluRatio
        let v_ego = clu / 3.6 * r;
        assert!(near(v_ego * k * 3.6, 100.0, 1e-9));
        let unchanged = [
            (0.0, r, 100.0),
            (k, 0.0, 100.0),
            (k, r, 250.0),
            (f64::NAN, r, 100.0),
        ];
        for (k, r, target) in unchanged {
            assert_eq!(camera_target_kph(target, k, r), target);
        }
    }
}
