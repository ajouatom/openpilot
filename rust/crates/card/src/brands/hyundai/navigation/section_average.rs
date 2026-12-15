//! joongyu01 `section_average.py`: always-on flexible section-camera average speed.
//!
//! Inside a section the running-average target is the safety-factored limit. Time banked
//! below it, `(allowed_distance - actual_distance) / target_ms`, is spent automatically up
//! to the cruise set speed; actual <= allowed holds throughout, so the average never
//! exceeds the target whatever the remaining length.
use serde::{Deserialize, Serialize};

const SECTION_END_DEBOUNCE_S: f64 = 3.0;
const SPEND_HORIZON_M: f64 = 1000.0;
const MIN_HORIZON_M: f64 = 250.0;
const MIN_BANK_S: f64 = 0.2;
const MAX_ALLOWANCE_KPH: f64 = 250.0;

#[derive(Default, Deserialize, Serialize)]
#[serde(default)]
pub struct SectionAverage {
    pub active: bool,
    pub unlocked: bool,
    pub section_key: Option<f64>,
    pub limit_kph: f64,
    pub start_time: f64,
    pub start_distance: f64,
    pub last_time: f64,
    pub last_distance: f64,
    pub allowed_distance: f64,
    pub actual_distance: f64,
    pub inactive_since: Option<f64>,
}

impl SectionAverage {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// `section_key` is the section limit; a small drift of the target keeps the bank.
    pub fn update(
        &mut self,
        section_active: bool,
        limit_kph: f64,
        now: f64,
        total: f64,
        section_key: f64,
    ) {
        if section_active && limit_kph > 0. {
            self.inactive_since = None;
            if !self.active || self.section_key != Some(section_key) {
                self.reset();
                self.active = true;
                self.section_key = Some(section_key);
                self.limit_kph = limit_kph;
                self.start_time = now;
                self.start_distance = total;
                self.last_time = now;
                self.last_distance = total;
            } else {
                let dt = (now - self.last_time).max(0.);
                let dd = (total - self.last_distance).max(0.);
                self.limit_kph = limit_kph;
                self.allowed_distance += self.limit_ms() * dt;
                self.actual_distance += dd;
                self.last_time = now;
                self.last_distance = total;
            }
            self.unlocked = true;
        } else if self.active {
            // 0x4B4 can drop for a frame; a real section end or exit lasts longer.
            match self.inactive_since {
                None => self.inactive_since = Some(now),
                Some(since) if now - since >= SECTION_END_DEBOUNCE_S => self.reset(),
                Some(_) => {}
            }
        }
    }

    fn limit_ms(&self) -> f64 {
        (self.limit_kph / 3.6).max(1.)
    }

    pub fn bank_seconds(&self, now: f64, total: f64) -> f64 {
        if !self.active {
            return 0.;
        }
        let speed = self.limit_ms();
        let allowed = self.allowed_distance + speed * (now - self.last_time).max(0.);
        let actual = self.actual_distance + (total - self.last_distance).max(0.);
        (allowed - actual) / speed
    }

    /// Target vEgo speed (km/h) that spends the bank over the horizon; 0 when locked or empty.
    pub fn allowance_kph(&self, now: f64, total: f64, remaining: Option<f64>) -> f64 {
        if !self.unlocked {
            return 0.;
        }
        let bank = self.bank_seconds(now, total);
        if bank <= MIN_BANK_S {
            return 0.;
        }
        let horizon = match remaining {
            Some(remaining) if remaining > 0. => remaining.clamp(MIN_HORIZON_M, SPEND_HORIZON_M),
            _ => SPEND_HORIZON_M,
        };
        let remaining_time = horizon / self.limit_ms() - bank;
        if remaining_time <= horizon / (MAX_ALLOWANCE_KPH / 3.6) {
            return MAX_ALLOWANCE_KPH;
        }
        MAX_ALLOWANCE_KPH.min(horizon / remaining_time * 3.6)
    }
}

#[cfg(test)]
mod tests {
    use super::{SectionAverage, SECTION_END_DEBOUNCE_S};

    /// joongyu01 test_section_average.py `_drive`: the allowance caps each step.
    fn drive(avg: &mut SectionAverage, speeds: &[f64], target: f64) -> (f64, f64) {
        let (mut now, mut distance) = (0., 0.);
        for &requested in speeds {
            avg.update(true, target, now, distance, 80.);
            let allowance = avg.allowance_kph(now, distance, None);
            let speed = requested.min(target.max(allowance));
            now += 0.05;
            distance += speed / 3.6 * 0.05;
        }
        (now, distance)
    }

    #[test]
    fn auto_unlock_is_active_immediately_on_entry() {
        let mut avg = SectionAverage::default();
        avg.update(true, 88., 0., 0., 80.);
        assert!(avg.active && avg.unlocked);
    }

    #[test]
    fn no_bank_means_no_allowance() {
        let mut avg = SectionAverage::default();
        avg.update(true, 88., 0., 0., 80.);
        assert_eq!(avg.allowance_kph(10., 88. / 3.6 * 10., None), 0.);
    }

    #[test]
    fn congestion_banks_time_and_allows_more_than_the_target() {
        let mut avg = SectionAverage::default();
        let (now, distance) = drive(&mut avg, &[30.; 1200], 88.);
        let expected = 60. - 500. / (88. / 3.6);
        assert!((avg.bank_seconds(now, distance) - expected).abs() < expected * 0.01);
        assert!(avg.allowance_kph(now, distance, None) > 88.);
    }

    #[test]
    fn running_average_never_exceeds_the_target_while_spending_the_bank() {
        let mut avg = SectionAverage::default();
        let target = 88.;
        let (mut now, mut distance) = drive(&mut avg, &[20.; 1800], target);
        for _ in 0..12_000 {
            avg.update(true, target, now, distance, 80.);
            let allowance = avg.allowance_kph(now, distance, None);
            if allowance == 0. {
                break;
            }
            now += 0.05;
            distance += 130_f64.min(target.max(allowance)) / 3.6 * 0.05;
            assert!(distance / now * 3.6 <= target + 0.2);
        }
        assert!(avg.bank_seconds(now, distance) <= 0.5);
    }

    #[test]
    fn small_target_drift_does_not_reset_the_bank() {
        let mut avg = SectionAverage::default();
        avg.update(true, 84., 0., 0., 80.);
        avg.update(true, 84.2, 60., 30. / 3.6 * 60., 80.);
        assert_eq!(avg.start_time, 0.);
        assert!(avg.bank_seconds(60., 30. / 3.6 * 60.) > 35.);
    }

    #[test]
    fn section_key_change_resets_the_section_and_keeps_auto_unlock() {
        let mut avg = SectionAverage::default();
        let (now, distance) = drive(&mut avg, &[30.; 1200], 88.);
        avg.update(true, 110., now, distance, 100.);
        assert!(avg.unlocked && avg.section_key == Some(100.) && avg.start_time == now);
        assert!(avg.bank_seconds(now, distance).abs() < 1e-9);
    }

    #[test]
    fn short_dropout_keeps_the_section_but_a_real_exit_resets() {
        let mut avg = SectionAverage::default();
        avg.update(true, 88., 0., 0., 80.);
        avg.update(false, 0., 10., 100., 0.);
        avg.update(true, 88., 10. + SECTION_END_DEBOUNCE_S / 2., 110., 80.);
        assert!(avg.active && avg.unlocked && avg.start_time == 0.);
        avg.update(false, 0., 20., 200., 0.);
        avg.update(false, 0., 20. + SECTION_END_DEBOUNCE_S, 210., 0.);
        assert!(!avg.active && !avg.unlocked);
    }

    #[test]
    fn remaining_distance_shortens_the_spend_horizon() {
        let mut avg = SectionAverage::default();
        avg.update(true, 88., 0., 0., 80.);
        let (t, d) = (10., 88. / 3.6 * 5.);
        avg.update(true, 88., t, d, 80.);
        let far = avg.allowance_kph(t, d, Some(2000.));
        let near = avg.allowance_kph(t, d, Some(500.));
        assert!(near > far && far > 88.);
    }
}
