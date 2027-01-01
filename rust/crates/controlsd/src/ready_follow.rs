//! carrot `controls/lib/ready_follow.py` (3e748d78d): in CarrotCruiseMode 3's gray
//! standby the Springbock NOO v8 model and Parallax both expect to slow, and the radar
//! sees the same moving lead slow. Only then a little braking is added to the plan's.
use crate::{inputs::Inputs, parameters::Parameters};
use openpilot_control_policy::{
    math::{maximum, minimum},
    parallax::predicts_braking,
};

/// carState.parallaxAutoState.
const READY: u8 = 6;

#[derive(Default)]
pub struct ReadyFollow {
    /// modelV2 frameId and timestampEof, and the radar track of leadOne.
    last: Option<(u32, u64, i32)>,
    agreed: bool,
    /// timestampEof since which every frame agreed on one lead.
    since: Option<u64>,
}

fn admitted(input: &Inputs) -> bool {
    let (cs, model, plan) = (&input.car, &input.model, &input.longitudinal);
    let lead = &input.entry.lead;
    let Some(ready) = &model.ready else {
        return false;
    };
    let car = cs.can_valid
        && cs.drive
        && (25. ..82.).contains(&(cs.speed * 3.6))
        && cs.activate_cruise >= 0
        && !(cs.standstill
            || cs.brake
            || cs.gas
            || cs.steering_pressed
            || cs.soft_hold
            || cs.brake_hold
            || cs.parking_brake
            || cs.cruise_cancel
            || cs.blinker);
    let forecast = model.parallax.mode == 0
        && (0. ..0.2).contains(&(input.now - ready.source_eof as f64 * 1e-9))
        && ready.source_frame.checked_add(1) == Some(ready.frame)
        && (1..100_000_000).contains(&model.timestamp_eof.saturating_sub(ready.source_eof))
        && (-3.5..0.).contains(&ready.accel)
        && (0. ..=80.).contains(&ready.speed3)
        && (0. ..=80.).contains(&ready.speed5);
    let road = !(model.lane_change
        || plan.fcw
        || plan.stop
        || plan.signal_assist_action != 0
        || plan.traffic_state == 1
        || matches!(plan.signal_observation_color, 1 | 3))
        && plan.acceleration.is_finite();
    let follows = plan.has_lead
        && lead.tracked
        && 4. < lead.distance
        && lead.distance <= 80.
        && lead.speed >= 2.
        && lead.relative_speed <= -0.5
        && (cs.speed + lead.relative_speed - lead.speed).abs() < 3.
        && lead.accel.is_finite()
        && lead.accel <= -0.3;
    input.parallax_services
        && input.parallax_radar
        && input.ready_follow_clear
        && car
        && forecast
        && road
        && follows
}

impl ReadyFollow {
    /// The braking to approach, m/s2. `enabled`: the longitudinal controller is on, without
    /// a Parallax action and without a pedal in the last second.
    pub fn update(
        &mut self,
        input: &Inputs,
        enabled: bool,
        params: &mut impl Parameters,
    ) -> Option<f64> {
        if !enabled
            || input.car.parallax_auto_state != READY
            || params.integer("CarrotCruiseMode").ok() != Some(3)
            || !admitted(input)
        {
            *self = Self::default();
            return None;
        }
        let ready = input.model.ready.as_ref()?;
        let eof = input.model.timestamp_eof;
        let track = input.entry.lead.track;
        if self.last.is_none_or(|(frame, ..)| frame != ready.frame) {
            let continuous = self.last.is_some_and(|(frame, before, same)| {
                frame.checked_add(1) == Some(ready.frame)
                    && (1..100_000_000).contains(&eof.saturating_sub(before))
                    && same == track
            });
            self.last = Some((ready.frame, eof, track));
            let speed = input.car.speed;
            self.agreed = speed - ready.speed3 >= 4. / 3.6
                && speed - ready.speed5 >= 8. / 3.6
                && predicts_braking(&ready.times, &ready.speeds, speed);
            if !self.agreed {
                self.since = None;
            } else if !continuous || self.since.is_none() {
                self.since = Some(eof);
            }
        }
        if self.last != Some((ready.frame, eof, track)) {
            *self = Self::default();
            return None;
        }
        (self.agreed
            && eof - self.since? >= 500_000_000
            && ready.accel < minimum(0., input.longitudinal.acceleration))
        .then_some(ready.accel)
    }
}

/// The stronger of the plan and the controller is the reference: no stacking on braking
/// that is there, no stop, no speed-up.
pub fn ready_trim(previous: f64, prediction: f64, output: f64, target: f64) -> f64 {
    if !output.is_finite() || !target.is_finite() {
        return 0.;
    }
    minimum(
        minimum(0.35, maximum(0., previous) + 0.5 * 0.01),
        maximum(0., minimum(output, target) - prediction),
    )
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::{inputs::ReadyForecast, Error};
    use openpilot_control_policy::lead_entry::Lead;

    pub(crate) struct Mode(pub i32);
    impl Parameters for Mode {
        fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
            Ok(if key == "CarrotCruiseMode" { self.0 } else { 0 })
        }
        fn float(&mut self, _: &'static str) -> Result<f64, Error> {
            Ok(0.)
        }
        fn boolean(&mut self, _: &'static str) -> Result<bool, Error> {
            Ok(false)
        }
        fn string(&mut self, _: &'static str) -> Result<Option<String>, Error> {
            Ok(None)
        }
        fn put_integer(&mut self, _: &'static str, _: i32) -> Result<(), Error> {
            Ok(())
        }
        fn put_boolean(&mut self, _: &'static str, _: bool) -> Result<(), Error> {
            Ok(())
        }
    }

    /// test_ready_follow.py `test_admission`, on its camera frame `frame`.
    pub(crate) fn sample(frame: u32) -> Inputs {
        let eof = 10_000_000_000 + u64::from(frame) * 50_000_000;
        let mut i = Inputs {
            now: eof as f64 * 1e-9 + 0.02,
            parallax_services: true,
            parallax_radar: true,
            ready_follow_clear: true,
            ..Inputs::default()
        };
        i.car.parallax_auto_state = READY;
        i.car.can_valid = true;
        i.car.drive = true;
        i.car.speed = 15.;
        i.model.timestamp_eof = eof;
        i.model.ready = Some(ReadyForecast {
            frame,
            source_frame: frame - 1,
            source_eof: eof - 50_000_000,
            accel: -0.6,
            speed3: 13.,
            speed5: 11.,
            times: vec![0., 3., 5.],
            speeds: vec![15., 13., 11.],
        });
        i.longitudinal.has_lead = true;
        i.longitudinal.acceleration = -0.1;
        i.longitudinal.speed = i.car.speed;
        i.entry.lead = Lead {
            tracked: true,
            track: 9,
            distance: 30.,
            relative_speed: -1.,
            speed: 14.,
            accel: -0.5,
            ..Lead::default()
        };
        i
    }

    #[test]
    fn it_takes_half_a_second_of_agreement_and_every_veto_costs_another() {
        type Veto = fn(&mut Inputs);
        let vetoes: &[Veto] = &[
            |i| {
                i.model.ready.as_mut().unwrap().frame += 1;
                i.model.ready.as_mut().unwrap().source_frame += 1;
            },
            |i| i.parallax_radar = false,
            |i| i.parallax_services = false,
            |i| i.ready_follow_clear = false,
            |i| i.model.ready = None,
            |i| i.model.ready.as_mut().unwrap().speed3 = 15.,
            |i| i.model.ready.as_mut().unwrap().speeds = vec![15.; 3],
            |i| i.model.ready.as_mut().unwrap().source_eof = 0,
            |i| i.model.ready.as_mut().unwrap().accel = f64::NAN,
            |i| i.model.parallax.mode = 3,
            |i| i.model.lane_change = true,
            |i| i.car.gas = true,
            |i| i.car.brake = true,
            |i| i.car.steering_pressed = true,
            |i| i.car.blinker = true,
            |i| i.car.parallax_auto_state = 2,
            |i| i.longitudinal.stop = true,
            |i| i.longitudinal.fcw = true,
            |i| i.longitudinal.signal_observation_color = 1,
            |i| i.longitudinal.signal_assist_action = 2,
            |i| i.entry.lead.track = 12,
            |i| i.entry.lead.tracked = false,
        ];
        for (index, veto) in vetoes.iter().enumerate() {
            let mut gate = ReadyFollow::default();
            for frame in 1..=12 {
                // The controller reads each camera frame about five times.
                for _ in 0..5 {
                    let ready = gate.update(&sample(frame), true, &mut Mode(3));
                    assert_eq!(ready, (frame >= 11).then_some(-0.6), "{frame}");
                }
            }
            let mut input = sample(13);
            veto(&mut input);
            assert_eq!(gate.update(&input, true, &mut Mode(3)), None, "{index}");
            assert_eq!(
                gate.update(&sample(14), true, &mut Mode(3)),
                None,
                "{index}"
            );
        }
        for (enabled, mode) in [(false, 3), (true, 1)] {
            let mut gate = ReadyFollow::default();
            for frame in 1..=20 {
                assert_eq!(gate.update(&sample(frame), enabled, &mut Mode(mode)), None);
            }
        }
        // The plan already brakes harder.
        let mut gate = ReadyFollow::default();
        for frame in 1..=20 {
            let mut input = sample(frame);
            input.longitudinal.acceleration = -2.;
            assert_eq!(gate.update(&input, true, &mut Mode(3)), None);
        }
    }

    // test_ready_follow.py test_limit
    #[test]
    fn only_the_braking_that_is_missing_is_added() {
        assert_eq!(ready_trim(0., -1., 0.4, 0.2), 0.005);
        assert_eq!(ready_trim(0.35, -1., 0.4, 0.2), 0.35);
        assert_eq!(ready_trim(0.35, -1., -2., -0.1), 0.);
        assert_eq!(ready_trim(0.35, -1., -0.1, -2.), 0.);
        assert_eq!(ready_trim(0.35, -1., f64::NAN, -0.1), 0.);
    }
}
