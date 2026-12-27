//! carrot-wip `lead_margin.py`: a little more deceleration while closing on a
//! same-lane radar lead with less than the wanted gap. It only ever deepens an
//! already negative target, down to -1.8 m/s² at most.
use crate::lead::Lead;

#[derive(Debug, Default)]
pub struct LeadMargin {
    track: Option<i32>,
    last: f64,
    age: f64,
    trim: f64,
}

impl LeadMargin {
    fn start(&mut self, track: Option<i32>, now: f64) {
        *self = Self {
            track,
            last: now,
            ..Self::default()
        };
    }

    /// `minimum` is the planner's lowest allowed acceleration this cycle.
    #[allow(clippy::too_many_arguments)]
    pub fn apply(
        &mut self,
        now: f64,
        target: f64,
        enabled: bool,
        lead: &Lead,
        ego: f64,
        desired: f64,
        minimum: f64,
    ) -> f64 {
        if !minimum.is_finite() {
            self.start(None, 0.);
            return target;
        }
        let proposed = self.step(now, target, enabled, lead, ego, desired);
        target.min(proposed.max(minimum))
    }

    fn step(
        &mut self,
        now: f64,
        target: f64,
        enabled: bool,
        lead: &Lead,
        ego: f64,
        desired: f64,
    ) -> f64 {
        let finite = [
            now, target, ego, desired, lead.d_rel, lead.v_rel, lead.y_rel,
        ]
        .into_iter()
        .all(f64::is_finite);
        let inside = |value: f64, low: f64, high: f64| low < value && value < high;
        if !(enabled
            && lead.status
            && lead.radar
            && lead.radar_track_id >= 0
            && finite
            && inside(ego, 4., 22.)
            && inside(lead.d_rel, 3., 55.)
            && inside(desired, 4., 65.)
            && lead.y_rel.abs() < 1.2)
        {
            self.start(None, 0.);
            return target;
        }
        let dt = now - self.last;
        if self.track != Some(lead.radar_track_id) || !(dt > 0. && dt <= 0.15) {
            self.start(Some(lead.radar_track_id), now);
            return target;
        }
        self.last = now;
        self.age += dt;
        // Correct only a persistent closing deficit.
        let deficit = (desired - lead.d_rel - 0.25).max(0.);
        let closing = (-lead.v_rel - 0.20).max(0.);
        let request = if self.age >= 0.5 && target < 0. {
            0.45_f64.min(0.105 * deficit).min(0.75 * closing) * ((target + 1.8) / 0.8).clamp(0., 1.)
        } else {
            0.
        };
        self.trim = (self.trim - 0.55 * dt).max(request.min(self.trim + 0.35 * dt));
        if target >= 0. {
            self.trim = 0.;
            return target;
        }
        target.min((target - self.trim).max(-1.8))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Run {
        margin: LeadMargin,
        lead: Lead,
        ego: f64,
        now: f64,
    }
    impl Run {
        fn new() -> Self {
            Self {
                margin: LeadMargin::default(),
                lead: Lead {
                    status: true,
                    radar: true,
                    radar_track_id: 44,
                    d_rel: 8.,
                    v_rel: -1.,
                    y_rel: 0.2,
                    ..Lead::default()
                },
                ego: 9.,
                now: 0.,
            }
        }
        fn step(&mut self, target: f64, minimum: f64, enabled: bool) -> f64 {
            self.now += 0.05;
            self.margin.apply(
                self.now, target, enabled, &self.lead, self.ego, 14., minimum,
            )
        }
        fn settled() -> Self {
            let mut run = Self::new();
            let mut previous = -0.3;
            for i in 0..41 {
                let value = run.step(-0.3, -2., true);
                assert!(i >= 10 || value == -0.3);
                assert!((value - previous).abs() <= 0.35 * 0.05 + 1e-8);
                previous = value;
            }
            assert_eq!(previous, -0.75);
            run
        }
    }

    #[test]
    fn it_only_deepens_braking_inside_its_limits() {
        assert_eq!(Run::settled().step(-0.3, -0.35, true), -0.35);
        assert!(Run::settled().step(-1.7, -2., true) >= -1.8);
        assert_eq!(Run::settled().step(-3.1, -4., true), -3.1);
        assert_eq!(Run::settled().step(0.25, -2., true), 0.25);
        assert_eq!(Run::settled().step(-0.3, -2., false), -0.3);
        assert_eq!(Run::settled().step(-0.3, f64::NAN, true), -0.3);
        let mut late = Run::settled();
        late.now += 0.2;
        assert_eq!(late.step(-0.3, -2., true), -0.3);
    }

    #[test]
    fn it_needs_the_same_lead_in_its_own_lane_and_range() {
        type Change = fn(&mut Run);
        let changes: [Change; 9] = [
            |r| r.lead.radar_track_id = 45,
            |r| r.lead.radar_track_id = -1,
            |r| r.lead.status = false,
            |r| r.lead.radar = false,
            |r| r.lead.y_rel = 1.3,
            |r| r.lead.v_rel = f64::NAN,
            |r| r.lead.d_rel = f64::INFINITY,
            |r| r.ego = 4.,
            |r| r.ego = 22.,
        ];
        for (i, change) in changes.into_iter().enumerate() {
            let mut run = Run::settled();
            change(&mut run);
            assert_eq!(run.step(-0.3, -2., true), -0.3, "change {i}");
        }
        let mut open = Run::new();
        open.lead.v_rel = 1.;
        assert!((0..40).all(|_| open.step(-0.3, -2., true) == -0.3));
    }
}
