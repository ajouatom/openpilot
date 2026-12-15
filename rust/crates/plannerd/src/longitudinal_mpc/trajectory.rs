use crate::lead::Lead;
use openpilot_control_policy::math::clip;

const fn times() -> [f64; 13] {
    let mut values = [0.; 13];
    let mut index = 0;
    while index <= 12 {
        let ratio = index as f64 / 12.;
        values[index] = 10. * (ratio * ratio);
        index += 1;
    }
    values
}
pub const TIMES: [f64; 13] = times();

pub fn stopped_equivalence(speed: f64) -> f64 {
    speed.powi(2) / (2. * 2.5)
}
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

pub fn lead(lead: &Lead, ego_speed: f64) -> ([[f64; 2]; 13], f64) {
    let (distance, speed, acceleration, tau) = if lead.status {
        (lead.d_rel, lead.v_lead, lead.a_lead_k, lead.a_lead_tau)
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
