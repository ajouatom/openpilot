use crate::{
    math::{clip, interp, maximum},
    Error,
};

pub const CONTROL_N: usize = 17;
pub const TIMES: [f64; 33] = [
    0.,
    0.009765625,
    0.0390625,
    0.087890625,
    0.15625,
    0.244140625,
    0.3515625,
    0.478515625,
    0.625,
    0.791015625,
    0.9765625,
    1.181640625,
    1.40625,
    1.650390625,
    1.9140625,
    2.197265625,
    2.5,
    2.822265625,
    3.1640625,
    3.525390625,
    3.90625,
    4.306640625,
    4.7265625,
    5.166015625,
    5.625,
    6.103515625,
    6.6015625,
    7.119140625,
    7.65625,
    8.212890625,
    8.7890625,
    9.384765625,
    10.,
];

pub fn steer_ratio(live: f64, rate: f64, custom: f64) -> f64 {
    let live = maximum(live, 0.1);
    let custom = custom * 0.1;
    if custom.is_finite() && custom > 1. {
        return custom;
    }
    let rate = if !rate.is_finite() || !(30. ..=200.).contains(&rate) {
        100.
    } else {
        rate
    };
    maximum(live * rate * 0.01, 0.1)
}

pub struct Plan<'a> {
    pub psis: &'a [f64],
    pub curvatures: &'a [f64],
    pub distances: &'a [f64],
}
pub fn lag_adjusted(speed: f64, delay: f64, plan: Plan<'_>) -> Result<f64, Error> {
    let zero = [0.; CONTROL_N];
    let plan = if plan.psis.len() != CONTROL_N {
        Plan {
            psis: &zero,
            curvatures: &zero,
            distances: &zero,
        }
    } else {
        plan
    };
    let speed = maximum(1., speed);
    let delay = maximum(0.01, delay);
    let first = *plan
        .curvatures
        .first()
        .ok_or(Error::Contract("empty lateral curvature"))?;
    interp(delay, &TIMES[..CONTROL_N], plan.curvatures)?;
    interp(1.2, &TIMES[..CONTROL_N], plan.curvatures)?;
    let psi = interp(delay, &TIMES[..CONTROL_N], plan.psis)?;
    let distance = maximum(interp(delay, &TIMES[..CONTROL_N], plan.distances)?, 0.001);
    let desired = 2. * (psi / distance) - first;
    let rate = 5. / speed.powi(2);
    Ok(clip(desired, first - rate * 0.05, first + rate * 0.05))
}
pub fn clip_curvature(
    speed: f64,
    previous: f64,
    new: f64,
    roll: f64,
) -> Result<(f64, bool), Error> {
    let speed = maximum(speed, 1.);
    let rate = 5. / speed.powi(2);
    let rate_limited = clip(new, previous - rate * 0.01, previous + rate * 0.01);
    let allowed = interp(speed, &[80. / 3.6, 120. / 3.6], &[4.5, 3.])?;
    let low = (-allowed + roll * 9.81) / speed.powi(2);
    let high = (allowed + roll * 9.81) / speed.powi(2);
    let accel = clip(rate_limited, low, high);
    let final_value = clip(accel, -0.2, 0.2);
    Ok((final_value, accel != rate_limited || final_value != accel))
}

/// carrot 4e9f9869 laneless curvature smoothing: the baseline 0.10 s above
/// 30 km/h and through real turns, plus gentle damping on straight or mild
/// curvature below 30 km/h where 1/v² turns model action noise into a visible
/// left-right wobble.
pub const LANELESS_CURVATURE_SMOOTH_TAU: f64 = 0.10;
const LANELESS_LOW_SPEED_SMOOTH_EXTRA_TAU: f64 = 0.16;
/// ~11..30 km/h
const LANELESS_LOW_SPEED_SMOOTH_BP: [f64; 2] = [3.0, 30.0 / 3.6];
/// 1/m (R ~ 167..67 m): full damping straight, none on turns.
const LANELESS_LOW_SPEED_CURVATURE_BP: [f64; 2] = [0.006, 0.015];

pub fn laneless_curvature_smooth_tau(speed: f64, target: f64, previous: f64) -> Result<f64, Error> {
    let speed_weight = interp(speed, &LANELESS_LOW_SPEED_SMOOTH_BP, &[1., 0.])?;
    if speed_weight <= 0. {
        return Ok(LANELESS_CURVATURE_SMOOTH_TAU);
    }
    let magnitude = target.abs().max(previous.abs());
    let straight_weight = interp(magnitude, &LANELESS_LOW_SPEED_CURVATURE_BP, &[1., 0.])?;
    Ok(LANELESS_CURVATURE_SMOOTH_TAU
        + LANELESS_LOW_SPEED_SMOOTH_EXTRA_TAU * speed_weight * straight_weight)
}

#[cfg(test)]
mod laneless_tau_tests {
    use super::laneless_curvature_smooth_tau as tau;

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    #[test]
    fn damps_low_speed_straight_wobble_only() {
        assert!(close(tau(30. / 3.6, 0.001, 0.001).unwrap(), 0.10));
        assert!(close(tau(25., 0.001, 0.001).unwrap(), 0.10));
        assert!(close(tau(3., 0.002, 0.001).unwrap(), 0.26));
        let mid = tau(20. / 3.6, 0.002, 0.002).unwrap();
        assert!(0.15 < mid && mid < 0.22);
        assert!(close(tau(3., 0.020, 0.005).unwrap(), 0.10));
        assert!(close(tau(3., 0.002, -0.020).unwrap(), 0.10));
    }
}
