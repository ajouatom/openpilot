//! carrot-wip `queue_follow.py`: while crawling in a queue on the shortest gap,
//! accept up to 0.5 m less of the comfort distance. It never generates a
//! launch, never cancels a stop, and never touches the danger constraint.
use crate::lead::Lead;

#[derive(Clone, Copy, Debug)]
pub struct Queue {
    pub enabled: bool,
    pub stopping: bool,
    /// No pedal, hold or parking brake, and CAN is valid.
    pub car_ready: bool,
    pub standstill: bool,
    pub ego_speed: f64,
    pub ego_accel: f64,
    /// radarState time, s.
    pub now: f64,
    pub stop_distance: f64,
}

#[derive(Debug, Default)]
pub struct QueueFollow {
    track: Option<i32>,
    last_time: f64,
    distance: f64,
    slow_time: f64,
    pub relief: f64,
}

impl QueueFollow {
    /// The rolling comfort distance adjustment in metres.
    pub fn update(&mut self, queue: &Queue, lead: &Lead) -> f64 {
        let v = queue.ego_speed;
        let finite = [
            v,
            queue.ego_accel,
            lead.v_lead,
            lead.v_rel,
            lead.a_lead_k,
            lead.d_rel,
            queue.stop_distance,
            queue.now,
        ]
        .into_iter()
        .all(f64::is_finite);
        if !(queue.enabled
            && queue.car_ready
            && lead.status
            && lead.radar
            && lead.radar_track_id >= 0
            && finite
            && queue.now > 0.
            && (-0.1..2.3).contains(&v)
            && lead.d_rel > 0.
            && lead.d_rel < 12.
            && queue.stop_distance > 0.)
        {
            *self = Self::default();
            return 0.;
        }
        let mut dt = if self.track.is_some() {
            queue.now - self.last_time
        } else {
            0.
        };
        if self.track != Some(lead.radar_track_id)
            || !(dt > 0. && dt <= 0.15)
            || (lead.d_rel - self.distance - lead.v_rel * dt).abs() > 0.45
        {
            *self = Self {
                track: Some(lead.radar_track_id),
                ..Self::default()
            };
            dt = 0.;
        }
        self.last_time = queue.now;
        self.distance = lead.d_rel;
        self.slow_time += dt;
        // Sustained crawling only: not the last metres of a faster approach, a
        // stopped object, hard braking, a short gap, or appreciable closing.
        self.relief = if queue.stopping
            || queue.standstill
            || self.slow_time < 2.
            || v <= 0.1
            || lead.v_lead <= 0.1
            || lead.v_lead > 2.5
            || queue.ego_accel < -0.6
            || lead.a_lead_k < -0.5
            || lead.v_rel < -0.45
        {
            0.
        } else {
            let weight = 1_f64
                .min((v - 0.1) / 0.3)
                .min((2.3 - v) / 1.3)
                .min((lead.v_lead - 0.1) / 0.3);
            let target = (0.5 * weight)
                .min(queue.stop_distance - 4.5)
                .min(lead.d_rel - queue.stop_distance + lead.v_rel.min(0.));
            (self.relief + 0.25 * dt).min(target).max(0.)
        };
        self.relief
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scene() -> (Queue, Lead) {
        (
            Queue {
                enabled: true,
                stopping: false,
                car_ready: true,
                standstill: false,
                ego_speed: 0.7,
                ego_accel: 0.,
                now: 0.,
                stop_distance: 5.3,
            },
            Lead {
                status: true,
                radar: true,
                radar_track_id: 3,
                d_rel: 6.,
                v_lead: 0.7,
                ..Lead::default()
            },
        )
    }
    fn run(state: &mut QueueFollow, tick: i32, change: impl Fn(&mut Queue, &mut Lead)) -> f64 {
        let (mut queue, mut lead) = scene();
        queue.now = 1. + f64::from(tick) * 0.05;
        change(&mut queue, &mut lead);
        state.update(&queue, &lead)
    }

    #[test]
    fn any_doubt_withdraws_the_relief() {
        type Change = fn(&mut Queue, &mut Lead);
        let changes: [Change; 17] = [
            |q, _| q.enabled = false,
            |q, _| q.stopping = true,
            |q, _| q.standstill = true,
            |q, _| q.car_ready = false,
            |_, l| l.status = false,
            |_, l| l.radar = false,
            |_, l| l.radar_track_id = 5,
            |_, l| l.d_rel = 4.,
            |_, l| l.v_rel = -0.5,
            |_, l| l.a_lead_k = -0.6,
            |_, l| l.v_lead = 0.,
            |q, _| q.ego_speed = 5.,
            |q, _| q.ego_accel = -1.,
            |q, _| q.stop_distance = 4.4,
            |_, l| l.v_rel = f64::NAN,
            |_, l| l.d_rel = f64::INFINITY,
            |q, _| q.now -= 0.05,
        ];
        for (i, change) in changes.into_iter().enumerate() {
            let mut state = QueueFollow::default();
            let mut relief = 0.;
            for tick in 0..90 {
                relief = run(&mut state, tick, |_, _| {});
            }
            assert_eq!(relief, 0.5);
            assert_eq!(run(&mut state, 90, change), 0., "change {i}");
        }
    }

    #[test]
    fn a_fast_approach_must_crawl_for_two_seconds_first() {
        let mut state = QueueFollow::default();
        for tick in 0..80 {
            let speed = if tick < 42 { 5. } else { 0.7 };
            assert_eq!(run(&mut state, tick, |q, _| q.ego_speed = speed), 0.);
        }
        for tick in 80..85 {
            run(&mut state, tick, |_, _| {});
        }
        let relief = run(&mut state, 85, |_, _| {});
        assert!(relief > 0. && relief < 0.1);
        assert_eq!(run(&mut state, 85, |_, _| {}), 0.);
    }
}
