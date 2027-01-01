//! joongyu01 `_update_vehicle_navi_merge_and_cam_state` / `_vehicle_navi_recent_merge_without_start_cam`:
//! after merging from an IC/JC ramp (or a non-freeway road onto a freeway), a section that
//! starts without a genuine start-camera approach (>= 100 m or >= 4 s of its warning) or a
//! recent start-camera pass was joined mid-section; its average is not controlled.

const WINDOW_M: f64 = 1000.0;
const WINDOW_NS: i128 = 60_000_000_000;
const START_CAM_MIN_APPROACH_M: f64 = 100.0;
const START_CAM_MIN_APPROACH_NS: i128 = 4_000_000_000;
const START_CAM_CONFIRM_M: f64 = 150.0;
const START_CAM_CONFIRM_NS: i128 = 15_000_000_000;

fn elapsed(now: u64, since: u64) -> i128 {
    if now > 0 && since > 0 {
        i128::from(now) - i128::from(since)
    } else {
        0
    }
}

#[derive(Debug, Default)]
pub struct MergeGuard {
    prev_link_class: Option<u8>,
    pub pending: bool,
    merge_distance: f64,
    merge_ns: u64,
    warning: bool,
    warning_speed: f64,
    warning_start_distance: f64,
    warning_start_ns: u64,
    /// (odometer, speed, ns) where the last camera warning ended.
    last_pass: Option<(f64, f64, u64)>,
}

impl MergeGuard {
    pub fn update(
        &mut self,
        (link_class, hda_fresh): (u8, bool),
        (warning, speed): (bool, f64),
        now: u64,
        total: f64,
    ) {
        if hda_fresh {
            if let Some(previous) = self
                .prev_link_class
                .filter(|previous| *previous != link_class)
            {
                let ramp_to_main = matches!(previous, 2 | 3) && !matches!(link_class, 2 | 3);
                let onto_freeway = matches!(previous, 0 | 4 | 5) && link_class == 1;
                if ramp_to_main || onto_freeway {
                    self.pending = true;
                    self.merge_distance = total;
                    self.merge_ns = now;
                    self.last_pass = None;
                    if warning {
                        self.warning_start_distance = total;
                        self.warning_start_ns = now;
                    }
                }
            }
            self.prev_link_class = Some(link_class);
        }
        if self.pending
            && (total - self.merge_distance > WINDOW_M || elapsed(now, self.merge_ns) > WINDOW_NS)
        {
            self.pending = false;
        }
        if warning {
            let changed =
                speed > 0. && self.warning_speed > 0. && (speed - self.warning_speed).abs() >= 1.;
            if !self.warning || changed {
                self.warning_start_distance = total;
                self.warning_start_ns = now;
            }
            self.warning = true;
            if speed > 0. {
                self.warning_speed = speed;
            }
        } else if self.warning {
            // A falling warning is where the camera was passed, a lost signal is not.
            if hda_fresh {
                self.last_pass = Some((total, self.warning_speed, now));
                self.pending = false;
            }
            self.warning = false;
            self.warning_speed = 0.;
        }
    }

    fn start_camera_passed_recently(&self, section_speed: f64, now: u64, total: f64) -> bool {
        self.last_pass.is_some_and(|(distance, speed, at)| {
            (0.0..=START_CAM_CONFIRM_M).contains(&(total - distance))
                && (now == 0 || at == 0 || (0..=START_CAM_CONFIRM_NS).contains(&elapsed(now, at)))
                && (speed <= 0. || section_speed <= 0. || (speed - section_speed).abs() < 1.)
        })
    }

    /// The warning of the start camera has just ended.
    pub fn start_camera_passed(&self, section_speed: f64, now: u64, total: f64) -> bool {
        !self.warning && self.start_camera_passed_recently(section_speed, now, total)
    }

    fn start_camera_approached(&self, section_speed: f64, now: u64, total: f64) -> bool {
        if self.start_camera_passed_recently(section_speed, now, total) {
            return true;
        }
        if !self.warning
            || (self.warning_speed > 0.
                && section_speed > 0.
                && (self.warning_speed - section_speed).abs() >= 1.)
        {
            return false;
        }
        total - self.warning_start_distance >= START_CAM_MIN_APPROACH_M
            || elapsed(now, self.warning_start_ns) >= START_CAM_MIN_APPROACH_NS
    }

    pub fn recent_merge_without_start_camera(
        &self,
        section_speed: f64,
        now: u64,
        total: f64,
    ) -> bool {
        self.pending && !self.start_camera_approached(section_speed, now, total)
    }
}

#[cfg(test)]
mod tests {
    use super::MergeGuard;

    const S: u64 = 1_000_000_000;

    #[test]
    fn section_right_after_an_ic_merge_needs_a_start_camera() {
        let mut guard = MergeGuard::default();
        guard.update((2, true), (false, 0.), S, 0.);
        guard.update((1, true), (false, 0.), 2 * S, 100.);
        assert!(guard.pending);
        // Section reported 200 m after the merge, no start-camera warning seen.
        assert!(guard.recent_merge_without_start_camera(100., 3 * S, 300.));
        // A matching warning held 4 s is a genuine start-camera approach.
        guard.update((1, true), (true, 100.), 4 * S, 350.);
        assert!(guard.recent_merge_without_start_camera(100., 5 * S, 380.));
        assert!(!guard.recent_merge_without_start_camera(100., 8 * S, 400.));
    }

    #[test]
    fn passing_the_start_camera_clears_the_merge() {
        let mut guard = MergeGuard::default();
        guard.update((5, true), (false, 0.), S, 0.);
        guard.update((1, true), (true, 100.), 2 * S, 50.);
        assert!(guard.pending);
        guard.update((1, true), (false, 0.), 3 * S, 120.);
        assert!(!guard.pending);
        assert!(!guard.recent_merge_without_start_camera(100., 3 * S, 150.));
    }

    #[test]
    fn merge_window_ends_after_one_kilometre_or_a_minute() {
        let mut guard = MergeGuard::default();
        guard.update((3, true), (false, 0.), S, 0.);
        guard.update((1, true), (false, 0.), 2 * S, 10.);
        guard.update((1, true), (false, 0.), 3 * S, 1011.);
        assert!(!guard.pending);
        guard.update((2, true), (false, 0.), 4 * S, 1100.);
        guard.update((1, true), (false, 0.), 5 * S, 1110.);
        guard.update((1, true), (false, 0.), 66 * S, 1200.);
        assert!(!guard.pending);
        // Stale HDA never records a link change.
        guard.update((2, false), (false, 0.), 67 * S, 1300.);
        guard.update((1, true), (false, 0.), 68 * S, 1310.);
        assert!(!guard.pending);
    }
}
