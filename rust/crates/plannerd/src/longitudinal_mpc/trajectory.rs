use crate::lead::Lead;
pub use crate::lead::{stopped_equivalence, TIMES};
use openpilot_control_policy::math::clip;

pub fn safe_distance(speed: f64, follow: f64, brake: f64, stop: f64) -> f64 {
    speed.powi(2) / (2. * brake) + follow * speed + stop
}
// NumPy scalar **2 follows libm pow, whereas ndarray **2 uses multiplication.
// The scalar current-following display must retain that rare one-ULP distinction.
pub(super) fn scalar_desired_distance(
    speed: f64,
    lead: f64,
    follow: f64,
    brake: f64,
    stop: f64,
) -> f64 {
    speed.powf(std::hint::black_box(2.)) / (2. * brake) + follow * speed + stop
        - lead.powf(std::hint::black_box(2.)) / 5.
}

pub fn desired_distance(speed: f64, lead_speed: f64, follow: f64, brake: f64, stop: f64) -> f64 {
    safe_distance(speed, follow, brake, stop) - stopped_equivalence(lead_speed)
}

pub fn extrapolate(distance: f64, speed: f64, acceleration: f64, tau: f64) -> [[f64; 2]; 13] {
    let mut velocity_integral = 0.;
    let mut position_integral = 0.;
    let mut previous_time = 0.;
    std::array::from_fn(|i| {
        let time = TIMES[i];
        let dt = time - previous_time;
        let acceleration = acceleration * (-tau * time.powi(2) / 2.).exp();
        velocity_integral += dt * acceleration;
        let velocity = clip(speed + velocity_integral, 0., 1e8);
        position_integral += dt * velocity;
        previous_time = time;
        [distance + position_integral, velocity]
    })
}

/// `radarState` selections (20 Hz) until the pull of a new lead is trusted in full, and the
/// least decay of that pull at the first one.
const TRUST_FRAMES: f64 = 60.;
const NEW_LEAD_TAU: f64 = 0.8;
/// The same for the mild braking of a new lead that is faster than us, with the decay that
/// radard gives a steady car.
const PASSING_FRAMES: f64 = 160.;
const PASSING_TAU: f64 = 1.5;
/// In full up to this braking (m/s2), off 1 m/s2 above it.
const PASSING_BRAKE: f64 = 0.8;
/// Faster than us by more than this (m/s), in full 1 m/s above it.
const PASSING_SPEED: f64 = 0.3;

/// A car that cuts in was often tracked beside us while its speed changed, so it becomes the lead
/// with `a_lead_tau` near zero: its acceleration would count for all ten seconds.
/// Closing on it, we would speed up while the gap still shrinks: its pull fades out sooner, in
/// full at 1 m/s. Behind a car that has just passed us and only settles into the lane, we would
/// brake for a stop that is not coming: so does its mild braking, while it is still faster.
/// Both end with the time as the lead. `frames` 0: no radar track.
fn acceleration_tau(lead: &Lead, ego_speed: f64, frames: u64) -> f64 {
    if frames == 0 {
        return lead.a_lead_tau;
    }
    let new = |trust: f64| clip(1. - frames as f64 / trust, 0., 1.);
    let faster = lead.v_lead - ego_speed;
    let least = if lead.a_lead_k > 0. {
        NEW_LEAD_TAU * new(TRUST_FRAMES) * clip(-faster, 0., 1.)
    } else {
        let mild = clip(PASSING_BRAKE + 1. + lead.a_lead_k, 0., 1.);
        PASSING_TAU * new(PASSING_FRAMES) * clip(faster - PASSING_SPEED, 0., 1.) * mild
    };
    lead.a_lead_tau.max(least)
}

/// `frames`: how many selections in a row this radar track has been the lead.
pub fn lead(lead: &Lead, ego_speed: f64, frames: u64) -> ([[f64; 2]; 13], f64) {
    let (distance, speed, acceleration, tau) = if lead.status {
        (
            lead.d_rel,
            lead.v_lead,
            lead.a_lead_k,
            acceleration_tau(lead, ego_speed, frames),
        )
    } else {
        (50., ego_speed + 10., 0., 1.5)
    };
    let minimum = ((ego_speed + speed) / 2.) * (ego_speed - speed) / (4. * 2.);
    let distance = clip(distance, minimum, 1e8);
    let speed = clip(speed, 0., 1e8);
    let acceleration = clip(acceleration, -10., 5.);
    (extrapolate(distance, speed, acceleration, tau), speed)
}

pub(super) fn numpy_min(values: &[f64]) -> f64 {
    numpy_min_iter(values.iter().copied())
}

pub(super) fn numpy_min_iter(values: impl Iterator<Item = f64>) -> f64 {
    values
        .reduce(|left, right| {
            if left.is_nan() || right.is_nan() {
                f64::NAN
            } else if left < right {
                left
            } else {
                right
            }
        })
        .unwrap_or(f64::INFINITY)
}

pub(super) fn numpy_max_zero(value: f64) -> f64 {
    if value.is_nan() {
        value
    } else {
        value.max(0.)
    }
}

pub(super) fn argmin(values: &[f64]) -> usize {
    let mut index = 0;
    for i in 1..values.len() {
        if values[index].is_nan() {
            break;
        }
        if values[i].is_nan() || values[i] < values[index] {
            index = i;
        }
    }
    index
}

#[cfg(test)]
mod tests {
    use super::Lead;

    // 12-08 08:13:23 (section 80): 62 km/h, a car cut in 12 m ahead, 3 m/s slower and speeding up.
    const EGO: f64 = 62.4 / 3.6;
    fn cut_in() -> Lead {
        Lead {
            status: true,
            radar: true,
            d_rel: 12.1,
            v_lead: EGO - 3.,
            a_lead_k: 1.61,
            a_lead_tau: 0.09,
            ..Lead::default()
        }
    }
    fn speed_in_four_seconds(lead: &Lead, frames: u64) -> f64 {
        super::lead(lead, EGO, frames).0[8][1]
    }

    #[test]
    fn the_pull_of_a_car_that_just_cut_in_is_not_carried_far_ahead() {
        let car = cut_in();
        assert!(speed_in_four_seconds(&car, 1) < EGO);
        assert!(speed_in_four_seconds(&car, 0) > EGO + 1.);
        // The trust comes back step by step, in full after three seconds.
        let speeds = [1, 20, 40, 60].map(|frames| speed_in_four_seconds(&car, frames));
        assert!(speeds.is_sorted() && speeds[0] < speeds[1]);
        assert_eq!(speeds[3], speed_in_four_seconds(&car, 0));
    }

    #[test]
    fn other_new_leads_are_taken_as_before() {
        let same = |car: Lead| assert_eq!(super::lead(&car, EGO, 1), super::lead(&car, EGO, 0));
        // pulls away
        same(Lead {
            v_lead: EGO + 0.1,
            ..cut_in()
        });
        // brakes
        same(Lead {
            a_lead_k: -1.61,
            ..cut_in()
        });
        // steady: fades faster on its own
        same(Lead {
            a_lead_tau: 1.5,
            ..cut_in()
        });
        // Closing by half as much holds back less.
        let slower = |gap| Lead {
            v_lead: EGO - gap,
            ..cut_in()
        };
        let held =
            |gap| speed_in_four_seconds(&slower(gap), 0) - speed_in_four_seconds(&slower(gap), 1);
        assert!(held(0.2) > 0. && held(0.2) < held(1.));
    }

    // Drive 7a segment 116: 118 km/h, a car that passed us moved in 18 m ahead, 1.8 s ago.
    const FAST: f64 = 118. / 3.6;
    fn passed() -> Lead {
        Lead {
            d_rel: 26.2,
            v_lead: FAST + 3.67,
            a_lead_k: -0.65,
            a_lead_tau: 0.02,
            ..cut_in()
        }
    }
    fn speed_in_ten_seconds(lead: &Lead, frames: u64) -> f64 {
        super::lead(lead, FAST, frames).0[12][1]
    }

    #[test]
    fn the_mild_braking_of_a_car_that_passed_us_is_not_carried_to_a_stop() {
        let car = passed();
        assert!(speed_in_ten_seconds(&car, 36) > FAST + 2.);
        assert!(speed_in_ten_seconds(&car, 0) < FAST);
        let speeds = [1, 60, 120, 160].map(|frames| speed_in_ten_seconds(&car, frames));
        assert!(speeds.is_sorted_by(|a, b| a > b));
        assert_eq!(speeds[3], speed_in_ten_seconds(&car, 0));
    }

    #[test]
    fn a_car_that_passed_us_and_brakes_in_earnest_counts_at_once() {
        let held = |braking: f64, faster: f64| {
            let car = Lead {
                a_lead_k: -braking,
                v_lead: FAST + faster,
                ..passed()
            };
            speed_in_ten_seconds(&car, 1) - speed_in_ten_seconds(&car, 0)
        };
        assert_eq!(held(1.9, 3.67), 0.);
        assert!(held(1.7, 3.67) > 0.);
        // Its speed has come down to ours.
        assert_eq!(held(0.65, 0.2), 0.);
        assert!(held(0.65, 0.8) > 0. && held(0.65, 0.8) < held(0.65, 1.3));
    }

    #[test]
    fn streamed_margins_keep_nan_and_signed_zero_semantics() {
        use super::numpy_min_iter;

        assert_eq!(numpy_min_iter(std::iter::empty()), f64::INFINITY);
        assert_eq!(numpy_min_iter([3., -2., 4.].into_iter()), -2.);
        assert!(numpy_min_iter([4., f64::NAN, 3.].into_iter()).is_nan());
        let zero = numpy_min_iter([0., -0.].into_iter());
        assert_eq!(zero.to_bits(), (-0.0_f64).to_bits());
    }

    #[test]
    fn scalar_following_distance_retains_numpy_power_rounding() {
        // Exact source comfort replay frame129: scalar **2 differs from the
        // array multiplication kernel by one ULP before distance cancellation.
        let value = super::scalar_desired_distance(
            20.0382695559549,
            30.0382695559549,
            1.3649999999999989,
            2.4,
            5.5,
        );
        assert_eq!(value.to_bits(), (-63.95473822329862_f64).to_bits());
    }
}
