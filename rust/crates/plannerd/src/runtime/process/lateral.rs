use super::super::inputs::Decoded;
use super::super::{views::Views, Output, Planner};
use crate::{lane_departure::Warning, lateral_planner, publication};
use crate::{parameters::Parameters, platform::Clock, Error};

// Missing optional lane geometry invalidates this warning, not the planner
// process or the trajectory it has just published.
fn departure_result(result: Result<Warning, Error>) -> Result<(Warning, bool), Error> {
    match result {
        Ok(warning) => Ok((warning, true)),
        Err(Error::Contract(_)) => Ok((Warning::default(), false)),
        Err(error) => Err(error),
    }
}

impl Planner {
    pub(super) fn lateral_step(
        &mut self,
        views: &Views<'_>,
        decoded: &Decoded,
        started: f64,
        parameters: &mut impl Parameters,
        clock: &impl Clock,
        output: &mut impl Output,
    ) -> Result<[f64; 2], Error> {
        let state = views.0;
        let model_topic = state.topic("modelV2")?;
        let model_age =
            (started - crate::number::timestamp_seconds(model_topic.log_mono_time)?) * 1000.;
        self.model_frame += 1;
        let current = state.topic("carrotMan")?.fresh(started, 1.);
        let warning = self.lateral.update(
            lateral_planner::Input {
                car: &decoded.car,
                model: &decoded.model,
                curvature: f64::from(views.controls()?.get_curvature()),
                curve_speed: if current { decoded.curve_speed } else { 0. },
                atc_active: current && self.carrot.atc_active,
                center_to_front_ratio: match state.topic("liveParameters")?.event()?.which() {
                    Ok(openpilot_cereal::log_capnp::event::LiveParameters(Ok(live))) => {
                        f64::from(live.get_center_to_front_ratio())
                    }
                    _ => 0.,
                },
            },
            parameters,
            &mut || clock.monotonic(),
        )?;
        if warning {
            output.warning("Lateral MPC reset after an invalid solution".into())?;
        }
        let bytes = publication::lateral(
            &self.lateral,
            &decoded.model.meta,
            clock.message_time()?,
            model_topic.log_mono_time,
            state.all_checks(&["carState", "controlsState", "modelV2"])?,
            false,
        )?;
        output.send("lateralPlan", &bytes)?;
        let (warning, available) = departure_result(self.departure.update_model(
            self.model_frame,
            &decoded.model,
            &decoded.car,
            views.control()?.get_lat_active(),
        ))?;
        output.send(
            "driverAssistance",
            &publication::assistance(
                warning,
                clock.message_time()?,
                available
                    && state.all_checks(&[
                        "carState",
                        "carControl",
                        "modelV2",
                        "liveParameters",
                    ])?,
            ),
        )?;
        Ok([model_age, (clock.monotonic() - started) * 1000.])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{car_state::CarState, lane_departure::LaneDeparture, model::Model};

    #[test]
    fn missing_visible_lane_invalidates_only_this_warning() -> Result<(), Error> {
        let mut detector = LaneDeparture::default();
        let car = CarState {
            v_ego: 20.,
            ..CarState::default()
        };
        let mut model = Model::default();
        model.meta.desire_prediction = vec![0., 0., 0., 0.9, 0.];
        model.lane_line_probs = vec![0., 1., 0., 0.];
        let missing = detector.update_model(500, &model, &car, false);
        let (warning, valid) = departure_result(missing)?;
        assert!(!valid && !warning.left && !warning.right);
        model.lane_lines.resize_with(2, Default::default);
        model.lane_lines[1].y.push(-0.8);
        let next = detector.update_model(501, &model, &car, false);
        let (warning, valid) = departure_result(next)?;
        assert!(valid && warning.left && !warning.right);
        Ok(())
    }
}
