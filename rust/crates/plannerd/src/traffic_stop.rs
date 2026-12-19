use crate::{window::Window, Error};
use openpilot_control_policy::math::{interp, maximum};
use serde::Deserialize;

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ModelLeadInput {
    pub stop_active: bool,
    pub allow_confirmation: bool,
    pub active_lead: bool,
    pub stop_distance: f64,
    pub lead_probability: f64,
    pub lead_distance: f64,
    pub lead_velocity: f64,
    pub lead_x_std: f64,
    pub lead_y_std: f64,
    pub lead_v_std: f64,
}

#[derive(Debug, Default)]
pub struct TrafficStopModelLeadMatcher {
    distances: Window<5>,
    velocities: Window<5>,
    match_count: u8,
    confirmed: bool,
}

impl TrafficStopModelLeadMatcher {
    pub(crate) fn clear_pending(&mut self) {
        self.distances.clear();
        self.velocities.clear();
        self.match_count = 0;
    }

    pub fn reset(&mut self) {
        self.clear_pending();
        self.confirmed = false;
    }

    pub fn update(&mut self, input: &ModelLeadInput) -> Result<f64, Error> {
        self.update_frame(input, true)
    }

    pub(crate) fn update_frame(
        &mut self,
        input: &ModelLeadInput,
        model_updated: bool,
    ) -> Result<f64, Error> {
        if !input.stop_active || input.active_lead {
            self.reset();
            return Ok(0.);
        }
        if self.confirmed {
            return Ok(2.);
        }
        if !input.allow_confirmation
            || ![
                input.stop_distance,
                input.lead_probability,
                input.lead_distance,
                input.lead_velocity,
                input.lead_x_std,
                input.lead_y_std,
                input.lead_v_std,
            ]
            .iter()
            .all(|value| value.is_finite())
        {
            self.clear_pending();
            return Ok(0.);
        }
        if !model_updated {
            return Ok(0.);
        }
        self.distances.push(input.lead_distance);
        self.velocities.push(input.lead_velocity);
        let distance = self.distances.median()?;
        let velocity = self.velocities.median()?;
        let gap = distance - input.stop_distance;
        let valid = input.lead_probability >= 0.90
            && (4. ..=80.).contains(&distance)
            && (0. ..=3.).contains(&gap)
            && velocity.abs() <= 2.
            && (0. ..=5.).contains(&input.lead_x_std)
            && (0. ..=0.75).contains(&input.lead_y_std)
            && (0. ..=1.5).contains(&input.lead_v_std);
        if valid {
            self.match_count += 1;
            self.confirmed = self.match_count >= 5;
        } else {
            self.clear_pending();
        }
        Ok(if self.confirmed { 2. } else { 0. })
    }
}

pub fn entry_allowed(steering_angle: f64) -> bool {
    steering_angle.abs() < 50.
}

pub fn distance_adjust(configured: f64, speed: f64, model_lead_offset: f64) -> f64 {
    if model_lead_offset.is_finite() && model_lead_offset > 0. {
        model_lead_offset
    } else if speed > 0.1 {
        configured
    } else {
        -2.
    }
}

/// Blend in the signal's coordinate system. Keep the gap beside its
/// obstacle until the MPC selects a candidate for each prediction stage.
pub(crate) fn signal_obstacle(
    stop: f64,
    cruise: f64,
    adjustment: f64,
    lead_gap: f64,
    signal_gap: Option<f64>,
) -> Result<(f64, f64), Error> {
    let Some(gap) = signal_gap else {
        return Ok((obstacle_distance(stop, cruise, adjustment)?, lead_gap));
    };
    let reference = cruise - (lead_gap - gap);
    Ok((obstacle_distance(stop, reference, adjustment)?, gap))
}

pub fn obstacle_distance(stop: f64, cruise: f64, adjustment: f64) -> Result<f64, Error> {
    let signal = maximum(0., stop + adjustment);
    let cruise = maximum(0., cruise);
    if 50. < signal && signal < cruise {
        let release = interp(signal, &[50., cruise], &[1., 0.])?;
        Ok(cruise + release * (signal - cruise))
    } else {
        Ok(signal)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn independent_gap_blends_in_signal_coordinates_and_clamps_the_obstacle() -> Result<(), Error> {
        for stop in [1., 9.65, 51.49, 51.5, 51.51, 58., 100.] {
            let old = obstacle_distance(stop, 84., -1.5)?;
            for gap in [None, Some(4.)] {
                let (x, gap) = signal_obstacle(stop, 84., -1.5, 4., gap)?;
                assert_eq!(x.to_bits(), old.to_bits());
                assert_eq!(gap, 4.);
            }
            for gap in [3., 4.] {
                let expected = obstacle_distance(stop, 80. + gap, -1.5)?;
                for lead in [2., 4., 6.] {
                    assert_eq!(
                        signal_obstacle(stop, 80. + lead, -1.5, lead, Some(gap))?,
                        (expected, gap),
                    );
                }
            }
        }
        assert_eq!(signal_obstacle(1., 5., -1.5, 4., Some(6.))?, (0., 6.));
        Ok(())
    }

    #[test]
    fn a_match_needs_five_camera_observations_and_a_live_lead_cancels_it() -> Result<(), Error> {
        let mut matcher = TrafficStopModelLeadMatcher::default();
        let mut input = ModelLeadInput {
            stop_active: true,
            allow_confirmation: true,
            active_lead: false,
            stop_distance: 10.,
            lead_probability: 0.95,
            lead_distance: 11.,
            lead_velocity: 0.,
            lead_x_std: 0.5,
            lead_y_std: 0.1,
            lead_v_std: 0.1,
        };
        for _ in 0..4 {
            assert_eq!(matcher.update_frame(&input, true)?, 0.);
            assert_eq!(matcher.update_frame(&input, false)?, 0.);
        }
        assert_eq!(matcher.update_frame(&input, true)?, 2.);
        assert_eq!(matcher.update_frame(&input, false)?, 2.);
        input.active_lead = true;
        assert_eq!(matcher.update_frame(&input, false)?, 0.);
        input.active_lead = false;
        assert_eq!(matcher.update_frame(&input, true)?, 0.);
        Ok(())
    }
}
