//! Short-gap queue comfort preference (`controls/lib/queue_follow.py`, carrot `bb2e1232b`).
//! It never generates a launch or cancels a stop.
use crate::{car_state::CarState, lead::Lead};
use openpilot_control_policy::math::{maximum, minimum};

#[derive(Clone, Copy)]
pub struct Sample<'a> {
    pub car: &'a CarState,
    pub lead: &'a Lead,
    pub parking_brake: bool,
    pub can_valid: bool,
    /// radarState time, seconds.
    pub now: f64,
    pub stop_distance: f64,
    pub enabled: bool,
    pub stopping: bool,
}

#[derive(Debug, Default)]
pub struct QueueFollow {
    track: Option<i32>,
    last_time: Option<f64>,
    distance: f64,
    slow_time: f64,
    relief: f64,
}

impl QueueFollow {
    /// The rolling comfort distance adjustment in metres.
    pub fn update(&mut self, input: Sample<'_>) -> f64 {
        let Sample { car, lead, now, .. } = input;
        let stop = input.stop_distance;
        let usable = input.enabled
            && lead.status
            && lead.radar
            && lead.radar_track_id >= 0
            && [
                car.v_ego,
                car.a_ego,
                lead.v_lead,
                lead.v_rel,
                lead.a_lead_k,
                lead.d_rel,
                stop,
                now,
            ]
            .iter()
            .all(|value| value.is_finite())
            && now > 0.
            && !car.gas_pressed
            && !car.brake_pressed
            && car.soft_hold_active == 0
            && !car.brake_hold_active
            && !input.parking_brake
            && input.can_valid
            && (-0.1..2.3).contains(&car.v_ego)
            && lead.d_rel > 0.
            && lead.d_rel < 12.
            && stop > 0.;
        if !usable {
            *self = Self::default();
            return 0.;
        }
        let mut dt = self.last_time.map_or(0., |last| now - last);
        if self.track != Some(lead.radar_track_id)
            || dt <= 0.
            || dt > 0.15
            || (lead.d_rel - self.distance - lead.v_rel * dt).abs() > 0.45
        {
            *self = Self {
                track: Some(lead.radar_track_id),
                ..Self::default()
            };
            dt = 0.;
        }
        self.last_time = Some(now);
        self.distance = lead.d_rel;
        self.slow_time += dt;
        if input.stopping || car.standstill {
            self.relief = 0.;
            return 0.;
        }
        // Distinguish sustained crawling from the last metres of a faster approach.
        // Change only the lead cost. Do not spend this preference on a stopped
        // object, hard braking, a short gap, or when closing appreciably.
        let speed = car.v_ego;
        self.relief = if self.slow_time < 2.
            || speed <= 0.1
            || lead.v_lead <= 0.1
            || lead.v_lead > 2.5
            || car.a_ego < -0.6
            || lead.a_lead_k < -0.5
            || lead.v_rel < -0.45
        {
            0.
        } else {
            let weight = [
                (speed - 0.1) / 0.3,
                (2.3 - speed) / 1.3,
                (lead.v_lead - 0.1) / 0.3,
            ]
            .into_iter()
            .fold(1., minimum);
            let room = lead.d_rel - stop + minimum(0., lead.v_rel);
            let target = minimum(minimum(0.5 * weight, stop - 4.5), room);
            maximum(0., minimum(self.relief + 0.25 * dt, target))
        };
        self.relief
    }
}

/// The scenarios of `controls/tests/test_queue_follow.py`.
#[cfg(test)]
mod tests {
    use super::*;

    struct Scene {
        car: CarState,
        lead: Lead,
        parking_brake: bool,
        can_valid: bool,
        stop_distance: f64,
        enabled: bool,
        stopping: bool,
    }

    impl Scene {
        fn crawl() -> Self {
            Self {
                car: CarState {
                    v_ego: 0.7,
                    ..CarState::default()
                },
                lead: Lead {
                    status: true,
                    radar: true,
                    radar_track_id: 3,
                    d_rel: 6.,
                    v_lead: 0.7,
                    ..Lead::default()
                },
                parking_brake: false,
                can_valid: true,
                stop_distance: 5.3,
                enabled: true,
                stopping: false,
            }
        }

        fn step(&self, state: &mut QueueFollow, tick: u32) -> f64 {
            state.update(Sample {
                car: &self.car,
                lead: &self.lead,
                parking_brake: self.parking_brake,
                can_valid: self.can_valid,
                now: 1. + f64::from(tick) * 0.05,
                stop_distance: self.stop_distance,
                enabled: self.enabled,
                stopping: self.stopping,
            })
        }
    }

    #[test]
    fn crawl_withdrawal() {
        let changes: [fn(&mut Scene); 21] = [
            |s| s.enabled = false,
            |s| s.stopping = true,
            |s| s.car.standstill = true,
            |s| s.car.gas_pressed = true,
            |s| s.car.brake_pressed = true,
            |s| s.car.soft_hold_active = 1,
            |s| s.car.brake_hold_active = true,
            |s| s.parking_brake = true,
            |s| s.can_valid = false,
            |s| s.lead.status = false,
            |s| s.lead.radar = false,
            |s| s.lead.radar_track_id = 5,
            |s| s.lead.d_rel = 4.,
            |s| s.lead.v_rel = -0.5,
            |s| s.lead.a_lead_k = -0.6,
            |s| s.lead.v_lead = 0.,
            |s| s.car.v_ego = 5.,
            |s| s.car.a_ego = -1.,
            |s| s.stop_distance = 4.4,
            |s| s.lead.v_rel = f64::NAN,
            |s| s.lead.d_rel = f64::INFINITY,
        ];
        for (index, change) in changes.into_iter().enumerate() {
            let mut state = QueueFollow::default();
            let mut scene = Scene::crawl();
            let amount = (0..90).fold(0., |_, i| scene.step(&mut state, i));
            assert_eq!(amount, 0.5);
            change(&mut scene);
            assert_eq!(scene.step(&mut state, 90), 0., "change {index}");
        }
    }

    #[test]
    fn fast_approach_and_distinct_timestamps() {
        let mut state = QueueFollow::default();
        let mut scene = Scene::crawl();
        for i in 0..80 {
            scene.car.v_ego = if i < 42 { 5. } else { 0.7 };
            assert_eq!(scene.step(&mut state, i), 0.);
        }
        for i in 80..85 {
            scene.step(&mut state, i);
        }
        let amount = scene.step(&mut state, 85);
        assert!(amount > 0. && amount < 0.1, "{amount}");
        assert_eq!(scene.step(&mut state, 85), 0.);
        assert_eq!(scene.step(&mut state, 86), 0.);
    }

    #[test]
    fn opening_range_can_never_move_standstill_reference() {
        let mut state = QueueFollow::default();
        let mut scene = Scene::crawl();
        scene.car.standstill = true;
        scene.car.v_ego = 0.;
        scene.lead.v_lead = 0.6;
        scene.lead.v_rel = 0.6;
        scene.lead.a_lead_k = 0.4;
        for i in 0..80 {
            scene.stopping = i < 60;
            scene.lead.d_rel = 5.4 + 0.03 * f64::from(i);
            assert_eq!(scene.step(&mut state, i), 0.);
        }
    }
}
