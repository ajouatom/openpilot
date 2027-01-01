//! carrot `dash_speed.py`: how much a Tesla's screen overstates the speed, usually by 1.2 %.
//! Learned at steady speeds in ten bands, kept in a file carrot-wip reads as well, and
//! taken off the cruise target, so that 100 set shows 100.
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

/// TeslaFlags.DASH_SPEED
pub const FLAG: u32 = 1024;
const MPH: f64 = 0.44704;
const BANDS: usize = 10;
const WIDTH: f64 = 4.;
const START: f64 = 4.;
/// 30 s at the planner's rate.
const MIN_SAMPLES: u32 = 600;
const MAX_SAMPLES: u32 = 6000;
const MAX_SAMPLE: f64 = 3. * MPH;
const SAVE_SECONDS: f64 = 120.;

#[derive(Clone, Serialize, Deserialize)]
struct Learned {
    version: u32,
    band_starts_mps: Vec<f64>,
    means_mps: Vec<f64>,
    counts: Vec<u32>,
}

impl Learned {
    fn new() -> Self {
        Self {
            version: 1,
            band_starts_mps: (0..BANDS).map(|i| START + i as f64 * WIDTH).collect(),
            means_mps: vec![0.; BANDS],
            counts: vec![0; BANDS],
        }
    }
    fn load(path: &Path) -> Option<Self> {
        let mut saved: Self = serde_json::from_slice(&std::fs::read(path).ok()?).ok()?;
        let new = Self::new();
        if saved.version != new.version
            || saved.band_starts_mps != new.band_starts_mps
            || saved.means_mps.len() != BANDS
            || saved.counts.len() != BANDS
        {
            return None;
        }
        for (mean, count) in saved.means_mps.iter_mut().zip(&mut saved.counts) {
            if mean.abs() > MAX_SAMPLE {
                (*mean, *count) = (0., 0);
            }
            *count = (*count).min(MAX_SAMPLES);
        }
        Some(saved)
    }
    fn write(mut self, path: &Path) -> std::io::Result<()> {
        for mean in &mut self.means_mps {
            *mean = (*mean * 1e5).round() / 1e5;
        }
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent)?;
        }
        let temporary = path.with_extension("tmp");
        std::fs::write(&temporary, serde_json::to_string_pretty(&self)? + "\n")?;
        std::fs::rename(temporary, path)
    }
}

pub struct DashSpeed {
    path: PathBuf,
    learned: Learned,
    dirty: bool,
    last_save: f64,
}

impl DashSpeed {
    pub fn load(car: &str) -> Self {
        let data = Path::new("/data");
        let root = if data.is_dir() {
            data.to_owned()
        } else {
            PathBuf::from(std::env::var_os("HOME").unwrap_or_default()).join(".comma")
        };
        Self::open(root.join("carrot").join(format!("{car}_dash_speed.json")))
    }

    fn open(path: PathBuf) -> Self {
        Self {
            learned: Learned::load(&path).unwrap_or_else(Learned::new),
            path,
            dirty: false,
            last_save: 0.,
        }
    }

    /// One new carState: true speed, the screen's and the acceleration.
    pub fn observe(&mut self, speed: f64, shown: f64, acceleration: f64, standstill: bool) {
        let over = shown - speed;
        // A car without its own display speed copies the true one.
        if standstill
            || ![speed, shown, acceleration].iter().all(|v| v.is_finite())
            || !(START..START + BANDS as f64 * WIDTH).contains(&speed)
            || shown <= 0.
            || shown == speed
            || acceleration.abs() > 0.15
            || over.abs() > MAX_SAMPLE
        {
            return;
        }
        let band = (((speed - START) / WIDTH) as usize).min(BANDS - 1);
        let count = (self.learned.counts[band] + 1).min(MAX_SAMPLES);
        let mean = &mut self.learned.means_mps[band];
        *mean += (over - *mean) / f64::from(count);
        self.learned.counts[band] = count;
        self.dirty = true;
    }

    /// Writes every two minutes, beside the planner. What a failed write leaves out the next has.
    pub fn save(&mut self, now: f64) {
        if !self.dirty || now - self.last_save < SAVE_SECONDS {
            return;
        }
        self.last_save = now;
        self.dirty = false;
        let (learned, path) = (self.learned.clone(), self.path.clone());
        // Without a thread the planner goes on; the next write has it all.
        let writer = std::thread::Builder::new().name("dash-speed".into());
        let _ = writer.spawn(move || learned.write(&path));
    }

    /// What the screen shows too much at this true speed, m/s.
    fn overread(&self, speed: f64) -> f64 {
        let centre = |band: usize| START + (band as f64 + 0.5) * WIDTH;
        let ready: Vec<(f64, f64)> = (0..BANDS)
            .filter(|&band| self.learned.counts[band] >= MIN_SAMPLES)
            .map(|band| (centre(band), self.learned.means_mps[band]))
            .collect();
        let (Some(&first), Some(&last)) = (ready.first(), ready.last()) else {
            return 0.;
        };
        let over = if speed <= 0. {
            return 0.;
        } else if speed <= first.0 {
            first.1 * (speed / first.0)
        } else if speed >= last.0 {
            last.1 * (speed / last.0)
        } else {
            ready
                .windows(2)
                .find(|pair| speed <= pair[1].0)
                .map_or(last.1, |pair| {
                    let share = (speed - pair[0].0) / (pair[1].0 - pair[0].0);
                    pair[0].1 + share * (pair[1].1 - pair[0].1)
                })
        };
        over.min(MAX_SAMPLE.min(speed * 0.03 + MPH)).max(0.)
    }

    /// The true speed at which the screen shows `selected`, never above it.
    pub fn target(&self, selected: f64) -> f64 {
        if !selected.is_finite() || selected < 15. * MPH {
            return selected;
        }
        let target = (0..4).fold(selected, |target, _| selected - self.overread(target));
        target.clamp(0., selected)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// opendbc test_carrot_sync.py `test_dash_only_lowers_learned_speed`.
    #[test]
    fn a_learned_overread_lowers_the_target_and_is_kept() {
        let temp = tempfile::tempdir().unwrap();
        let path = temp.path().join("carrot/TESLA_MODEL_3_dash_speed.json");
        let mut dash = DashSpeed::open(path.clone());
        for _ in 0..599 {
            dash.observe(26., 26.31, 0., false);
        }
        // Pulling away, standing and a car without a display speed teach nothing.
        dash.observe(26., 26.31, 0.2, false);
        dash.observe(26., 26.31, 0., true);
        dash.observe(26., 26., 0., false);
        dash.observe(26., f64::NAN, 0., false);
        assert_eq!(dash.target(26.), 26.);
        dash.observe(26., 26.31, 0., false);
        assert!(dash.target(26.) < 25.71);
        dash.learned.clone().write(&path).unwrap();
        let target = DashSpeed::open(path.clone()).target(26.);
        assert!((25.68..25.71).contains(&target), "{target}");

        std::fs::write(&path, "{\"version\": 1}").unwrap();
        assert_eq!(DashSpeed::open(path).target(26.), 26.);
    }

    /// Nothing is shown too low on purpose: a screen that understates changes nothing.
    #[test]
    fn a_screen_that_shows_too_little_leaves_the_target() {
        let mut dash = DashSpeed::open(PathBuf::from("/nonexistent/x.json"));
        for _ in 0..600 {
            dash.observe(26., 25.9, 0., false);
        }
        assert_eq!(dash.target(26.), 26.);
    }
}
