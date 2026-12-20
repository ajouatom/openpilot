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

/// `ModelConstants.LEAD_T_IDXS`: times of the driving model's lead forecast (`leadsV3.a`).
pub const MODEL_LEAD_TIMES: [f64; 6] = [0., 2., 4., 6., 8., 10.];
const RADAR_RESIDUAL_DECAY: f64 = 2.;
const MODEL_LEAD_ACCEL_MAX: f64 = 2.;
/// Radar-required braking (m/s²) over which the fused trajectory gives way to the radar one.
const FALLBACK_ACCEL: [f64; 2] = [2.5, 3.5];
/// comma `ACCEL_MIN` magnitude used to judge how hard the radar lead makes us brake.
const FALLBACK_BRAKE: f64 = 3.5;

fn model_time_interp(time: f64, values: &[f64; 6]) -> f64 {
    if time <= MODEL_LEAD_TIMES[0] {
        return values[0];
    }
    for i in 1..MODEL_LEAD_TIMES.len() {
        if time <= MODEL_LEAD_TIMES[i] {
            let (t0, t1) = (MODEL_LEAD_TIMES[i - 1], MODEL_LEAD_TIMES[i]);
            return values[i - 1] + (values[i] - values[i - 1]) * (time - t0) / (t1 - t0);
        }
    }
    values[5]
}

fn integrate(distance: f64, speed: f64, acceleration: &[f64; 13]) -> [[f64; 2]; 13] {
    let mut velocity_integral = 0.;
    let mut position_integral = 0.;
    let mut previous_time = 0.;
    std::array::from_fn(|i| {
        let dt = TIMES[i] - previous_time;
        velocity_integral += dt * acceleration[i];
        let velocity = clip(speed + velocity_integral, 0., 1e8);
        position_integral += dt * velocity;
        previous_time = TIMES[i];
        [distance + position_integral, velocity]
    })
}

/// comma openpilot #39445 (2026-11-28, "long mpc: use model predicted lead traj").
/// Radar keeps the lead's distance and speed; the lead's future acceleration comes from the
/// model forecast, with the radar's present acceleration as a residual fading over 2 s.
/// When the radar lead alone would need 2.5–3.5 m/s² of braking, the trajectory blends back
/// to whichever of radar/fused is closer, so a model that expects the lead to pull away can
/// never soften a hard stop. Without a radar-confirmed lead (status, model_prob > 0.5) or a
/// usable forecast this is exactly `lead`.
pub fn fused_lead(
    lead_data: &Lead,
    forecast: Option<&[f64]>,
    ego_speed: f64,
    stop_distance: f64,
) -> ([[f64; 2]; 13], f64) {
    let (radar, speed) = lead(lead_data, ego_speed);
    let Some(forecast) = forecast.filter(|a| {
        lead_data.status
            && lead_data.model_prob > 0.5
            && a.len() == MODEL_LEAD_TIMES.len()
            && a.iter().all(|v| v.is_finite())
    }) else {
        return (radar, speed);
    };
    let minimum =
        ((ego_speed + lead_data.v_lead) / 2.) * (ego_speed - lead_data.v_lead) / (4. * 2.);
    let distance = clip(lead_data.d_rel, minimum, 1e8);
    let acceleration = clip(lead_data.a_lead_k, -10., 5.);
    let model: [f64; 6] = std::array::from_fn(|i| clip(forecast[i], -10., MODEL_LEAD_ACCEL_MAX));
    let model_now = model_time_interp(TIMES[0], &model);
    let fused_accel: [f64; 13] = std::array::from_fn(|i| {
        let time = TIMES[i];
        let radar_accel = acceleration * (-lead_data.a_lead_tau * time.powi(2) / 2.).exp();
        let residual = (acceleration - model_now) * (-time / RADAR_RESIDUAL_DECAY).exp();
        clip(
            model_time_interp(time, &model) + residual,
            -10.,
            radar_accel.max(MODEL_LEAD_ACCEL_MAX),
        )
    });
    let mut fused = integrate(distance, speed, &fused_accel);
    let radar_obstacle = numpy_min_iter(
        radar
            .iter()
            .map(|row| row[0] + row[1].powi(2) / (2. * FALLBACK_BRAKE)),
    );
    let required = ego_speed.powi(2) / (2. * (radar_obstacle - stop_distance).max(0.5));
    let weight = clip(
        (required - FALLBACK_ACCEL[0]) / (FALLBACK_ACCEL[1] - FALLBACK_ACCEL[0]),
        0.,
        1.,
    );
    if weight > 0. {
        for (row, radar_row) in fused.iter_mut().zip(radar.iter()) {
            let fused_comfort = row[0] + stopped_equivalence(row[1]);
            let radar_comfort = radar_row[0] + stopped_equivalence(radar_row[1]);
            let pessimistic = if radar_comfort < fused_comfort {
                *radar_row
            } else {
                *row
            };
            *row = [
                (1. - weight) * row[0] + weight * pessimistic[0],
                (1. - weight) * row[1] + weight * pessimistic[1],
            ];
        }
    }
    (fused, speed)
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

    fn radar_lead(distance: f64, speed: f64, acceleration: f64) -> crate::lead::Lead {
        crate::lead::Lead {
            d_rel: distance,
            v_lead: speed,
            a_lead_k: acceleration,
            a_lead_tau: 1.5,
            status: true,
            model_prob: 0.9,
            ..Default::default()
        }
    }

    #[test]
    fn without_a_confirmed_lead_or_forecast_the_radar_trajectory_is_kept() {
        use super::{fused_lead, lead};
        let speeding_up = [1.5; 6];
        let base = radar_lead(40., 15., 0.);
        let (radar, _) = lead(&base, 15.);
        assert_eq!(fused_lead(&base, None, 15., 6.).0, radar);
        assert_eq!(fused_lead(&base, Some(&[1.5; 5]), 15., 6.).0, radar);
        assert_eq!(fused_lead(&base, Some(&[f64::NAN; 6]), 15., 6.).0, radar);
        let unsure = crate::lead::Lead {
            model_prob: 0.4,
            ..base
        };
        assert_eq!(
            fused_lead(&unsure, Some(&speeding_up), 15., 6.).0,
            lead(&unsure, 15.).0
        );
        let absent = crate::lead::Lead {
            status: false,
            ..base
        };
        assert_eq!(
            fused_lead(&absent, Some(&speeding_up), 15., 6.).0,
            lead(&absent, 15.).0
        );
    }

    #[test]
    fn the_model_forecast_moves_the_lead_and_its_acceleration_is_capped() {
        use super::{fused_lead, lead, TIMES};
        // A lead at steady speed that the model expects to brake for a red light.
        let base = radar_lead(40., 15., 0.);
        let (radar, _) = lead(&base, 15.);
        let (braking, _) = fused_lead(&base, Some(&[0., -2., -2., -1., 0., 0.]), 15., 6.);
        assert_eq!(braking[0], radar[0]);
        assert!(braking[12][0] < radar[12][0] - 20.);
        assert!(braking[12][1] < radar[12][1] - 5.);
        // Pulling away is capped at 2 m/s² however large the forecast.
        let (wild, _) = fused_lead(&base, Some(&[0., 9., 9., 9., 9., 9.]), 15., 6.);
        let (capped, _) = fused_lead(&base, Some(&[0., 2., 2., 2., 2., 2.]), 15., 6.);
        assert_eq!(wild, capped);
        assert!((31.0..=35.5).contains(&capped[12][1]), "{}", capped[12][1]);
        assert_eq!(TIMES[12], 10.);
    }

    #[test]
    fn hard_radar_braking_falls_back_to_the_radar_trajectory() {
        use super::{fused_lead, lead};
        // 25 m/s behind a lead at 5 m/s, 30 m ahead: radar alone needs > 3.5 m/s².
        let base = radar_lead(30., 5., -1.);
        let (radar, _) = lead(&base, 25.);
        let (fused, _) = fused_lead(&base, Some(&[2., 2., 2., 2., 2., 2.]), 25., 6.);
        for (f, r) in fused.iter().zip(radar.iter()) {
            assert!(f[0] + f[1].powi(2) / 5. <= r[0] + r[1].powi(2) / 5. + 1e-9);
        }
        // Light radar demand: the forecast is used as is.
        let easy = radar_lead(80., 20., 0.);
        let (easy_fused, _) = fused_lead(&easy, Some(&[0., 1., 1., 1., 1., 1.]), 20., 6.);
        assert!(easy_fused[12][0] > lead(&easy, 20.).0[12][0] + 10.);
    }
}
