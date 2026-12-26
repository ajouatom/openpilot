//! Braking for the car that a lane change is leaving.
//!
//! radard keeps the old lead for about two seconds of a change, and the MPC
//! brakes for it as if the car were to stay behind it. `Leaving` lets the car
//! hold the speed that the change began with instead. It does not try to prove
//! that the car leaves. It keeps what a change that is given up would need:
//! - After half a second, 1 m/s² is enough to fall in behind the old lead, as
//!   long as that lead does not go on slowing down.
//! - The relief holds a speed. It never asks for more than the car had.
//! - It goes no farther than the car ahead in the target lane allows.
//!
//! Every other car, the time gap and the costs stay as they are.
use crate::{
    lead::Lead,
    longitudinal_mpc::{stopped_equivalence, TIMES},
};
use openpilot_control_policy::math::{clip, maximum, minimum};

/// 50 km/h. In slower traffic the lead is so near that there is little to hold.
const MINIMUM_SPEED: f64 = 50. / 3.6;
/// A lead that brakes harder than this (m/s²) keeps the full gap. The room to
/// give the change up is too short behind a lead that goes on braking.
const LEAD_BRAKING: f64 = -0.5;

/// A car's distance and speed at each of the MPC's `TIMES`.
pub(crate) type Path = [[f64; 2]; 13];

#[derive(Debug, Default)]
pub struct Leaving {
    direction: i32,
    /// Our speed at the start of the change (m/s).
    speed: f64,
    /// The lead at the start of the change as it was last seen, and when (s).
    lead: Option<(Lead, f64)>,
    /// `lead_one` is that car now, and we may hold our speed behind it.
    pub(crate) active: bool,
}

impl Leaving {
    /// The full gap for as long as the change is in doubt. The start stays: a
    /// lamp or a frame that drops out must not make the next lead the old one.
    pub fn suspend(&mut self) {
        self.active = false;
    }

    /// `direction` is -1 for a change to the left and 1 for one to the right.
    pub fn update(&mut self, now: f64, direction: i32, speed: f64, lead: &Lead) {
        let lead = Some(lead).filter(|lead| lead.status && lead.radar);
        if direction != self.direction {
            *self = Self {
                direction,
                speed,
                lead: lead.map(|lead| (*lead, now)),
                active: false,
            };
        }
        // The track number changes on one and the same car: go by its place
        // and speed.
        let same = lead.filter(|lead| {
            self.lead.is_some_and(|(old, seen)| {
                let elapsed = now - seen;
                let slack = 2. + elapsed;
                (lead.d_rel - old.d_rel - old.v_rel * elapsed).abs() < slack
                    && (lead.v_lead - old.v_lead).abs() < slack
            })
        });
        if let Some(lead) = same {
            self.lead = Some((*lead, now));
        }
        self.active = speed >= MINIMUM_SPEED && same.is_some_and(|l| l.a_lead_k >= LEAD_BRAKING);
    }

    pub const fn direction(&self) -> i32 {
        self.direction
    }

    /// Metres to move the old lead ahead in the MPC, at each of its times.
    ///
    /// `setting` is DynamicTFollowLC / 100: nothing at 1 and at 0, all of it
    /// at 0.8 and below. `planned` are our speeds in the last solution, and
    /// `wanted` is the distance that the MPC keeps at a speed.
    pub(crate) fn relief(
        &self,
        setting: f64,
        lead: &Path,
        beside: Option<&Path>,
        planned: &[f64; 13],
        stop_distance: f64,
        wanted: impl Fn(f64) -> f64,
    ) -> [f64; 13] {
        if !self.active || setting <= 0. {
            return [0.; 13];
        }
        let strength = clip((1. - setting) / 0.2, 0., 1.);
        std::array::from_fn(|i| {
            let [distance, speed] = lead[i];
            let closing = maximum(0., planned[i] - speed);
            let room = stop_distance + 0.25 * planned[i] + 0.5 * closing + closing.powi(2) / 2.;
            let mut limit = minimum(
                distance - room + wanted(planned[i]),
                self.speed * TIMES[i] + wanted(self.speed),
            );
            if let Some(beside) = beside {
                limit = minimum(limit, beside[i][0] + stopped_equivalence(beside[i][1]));
            }
            strength * maximum(0., limit - distance - stopped_equivalence(speed))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::longitudinal_mpc::safe_distance;

    const STOP: f64 = 4.;

    fn wanted(speed: f64) -> f64 {
        safe_distance(speed, 0.95, 2.5, STOP)
    }

    fn lead(distance: f64, speed: f64, ours: f64) -> Lead {
        Lead {
            status: true,
            radar: true,
            radar_track_id: 7,
            d_rel: distance,
            v_lead: speed,
            v_rel: speed - ours,
            ..Lead::default()
        }
    }

    fn path(distance: f64, speed: f64) -> Path {
        TIMES.map(|time| [distance + speed * time, speed])
    }

    fn changing(lead: &Lead, ours: f64) -> Leaving {
        let mut leaving = Leaving::default();
        leaving.update(10., -1, ours, lead);
        leaving
    }

    /// Where the MPC sees the old lead, less the distance it keeps at `ours`:
    /// the place it lets the car go to.
    fn allowed(relief: [f64; 13], lead: &Path, ours: f64) -> [f64; 13] {
        std::array::from_fn(|i| {
            relief[i] + lead[i][0] + stopped_equivalence(lead[i][1]) - wanted(ours)
        })
    }

    #[test]
    fn the_car_holds_its_speed_as_far_as_the_change_can_be_given_up() {
        // 100 km/h, closing at 5 m/s: 4 + 7 + 2.5 + 12.5 m of room.
        let (ours, theirs) = (28., 23.);
        let room = 26.;
        for distance in [120., 60., 40., 27., 20.] {
            let lead = lead(distance, theirs, ours);
            let ahead = path(distance, theirs);
            let relief = changing(&lead, ours).relief(0.6, &ahead, None, &[ours; 13], STOP, wanted);
            let before = allowed([0.; 13], &ahead, ours);
            for (i, place) in allowed(relief, &ahead, ours).into_iter().enumerate() {
                let hold = ours * TIMES[i];
                let expected = hold.min(ahead[i][0] - room).max(before[i]);
                assert!((place - expected).abs() < 1e-9, "{distance} {i}");
            }
        }
    }

    #[test]
    fn at_the_speed_of_the_lead_the_stop_distance_and_a_quarter_second_stay() {
        let lead = lead(12., 23., 28.);
        let ahead = path(12., 23.);
        let relief = changing(&lead, 28.).relief(0.6, &ahead, None, &[23.; 13], STOP, wanted);
        for (i, place) in allowed(relief, &ahead, 23.).into_iter().enumerate() {
            assert!((place - (ahead[i][0] - 9.75)).abs() < 1e-9);
        }
    }

    #[test]
    fn the_car_ahead_in_the_target_lane_limits_it() {
        let lead = lead(120., 23., 28.);
        let leaving = changing(&lead, 28.);
        let ahead = path(120., 23.);
        let alone = leaving.relief(0.6, &ahead, None, &[28.; 13], STOP, wanted);
        for (distance, speed) in [(300., 30.), (122., 23.), (60., 20.)] {
            let beside = path(distance, speed);
            let relief = leaving.relief(0.6, &ahead, Some(&beside), &[28.; 13], STOP, wanted);
            for i in 0..13 {
                let to_it = beside[i][0] + stopped_equivalence(speed)
                    - ahead[i][0]
                    - stopped_equivalence(23.);
                assert!((relief[i] - alone[i].min(to_it).max(0.)).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn the_setting_scales_it_and_100_and_0_turn_it_off() {
        let lead = lead(60., 23., 28.);
        let leaving = changing(&lead, 28.);
        let ahead = path(60., 23.);
        let at = |setting| leaving.relief(setting, &ahead, None, &[28.; 13], STOP, wanted);
        let full = at(0.6);
        assert!(full[6] > 1.);
        for (setting, strength) in [(0.8, 1.), (0.9, 0.5)] {
            for (metres, all) in at(setting).into_iter().zip(full) {
                assert!((metres - strength * all).abs() < 1e-9, "{setting}");
            }
        }
        for off in [1., 1.2, 0., -0.1] {
            assert_eq!(at(off), [0.; 13], "{off}");
        }
    }

    #[test]
    fn only_the_lead_of_the_start_is_let_go() {
        let first = lead(60., 23., 28.);
        let mut leaving = changing(&first, 28.);
        assert!(leaving.active);
        // The same car under another number, then a gap in the radar.
        let mut car = Lead {
            radar_track_id: 31,
            ..lead(59.7, 23.2, 28.)
        };
        leaving.update(10.05, -1, 28., &car);
        assert!(leaving.active);
        leaving.update(10.1, -1, 28., &Lead::default());
        assert!(!leaving.active);
        // The car ahead in the target lane, faster or farther, is not it.
        for other in [
            lead(58., 27., 28.),
            lead(75., 23., 28.),
            lead(35., 23., 28.),
        ] {
            leaving.update(10.15, -1, 28., &other);
            assert!(!leaving.active);
        }
        car.d_rel = 59.7 - 5. * 0.5;
        leaving.update(10.55, -1, 28., &car);
        assert!(leaving.active);
        // It is followed while it slows down.
        for step in 1..=40 {
            let slower = f64::from(step) * 0.2;
            let elapsed = f64::from(step) * 0.05;
            car.v_lead = 23. - slower;
            car.v_rel = car.v_lead - 28.;
            car.d_rel = 57.2 - (5. + slower / 2.) * elapsed;
            leaving.update(10.55 + elapsed, -1, 28., &car);
            assert!(leaving.active, "{step}");
        }
        // A change the other way starts again with the lead of that moment.
        leaving.update(12.6, 1, 26., &lead(75., 23., 26.));
        assert!(leaving.active);
        assert_eq!((leaving.direction(), leaving.speed), (1, 26.));
    }

    #[test]
    fn a_braking_lead_slow_traffic_or_no_radar_lead_keep_the_full_gap() {
        let good = lead(60., 23., 28.);
        let slowing = |a_lead_k| Lead { a_lead_k, ..good };
        let braking = slowing(-0.6);
        let camera = Lead {
            radar: false,
            ..good
        };
        let broken = Lead {
            v_rel: f64::NAN,
            ..good
        };
        assert!(changing(&good, 28.).active);
        assert!(changing(&slowing(-0.4), 28.).active);
        assert!(!changing(&braking, 28.).active);
        assert!(!changing(&camera, 28.).active);
        assert!(!changing(&broken, 28.).active);
        assert!(!changing(&lead(20., 10., 13.8), 13.8).active);
        // Without a lead at the start there is no car to leave.
        let mut leaving = changing(&Lead::default(), 28.);
        leaving.update(10.05, -1, 28., &good);
        assert!(!leaving.active);
        // A lead that brakes only later takes the relief back at once.
        let mut leaving = changing(&good, 28.);
        leaving.update(10.05, -1, 28., &braking);
        assert!(!leaving.active);
        assert_eq!(
            leaving.relief(0.6, &path(60., 23.), None, &[28.; 13], STOP, wanted),
            [0.; 13]
        );
    }
}
