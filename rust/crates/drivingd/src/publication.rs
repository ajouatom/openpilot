use crate::{
    bus::rotation,
    camera::Image,
    centre_line::{self, Car, CentreLine, Step, View},
    recovery_task::background_scheduling,
    state::State,
    wire, Error,
};
use openpilot_cereal::{
    car_capnp::{
        car_state,
        radar_data::{self, radar_point::RadarSource},
    },
    custom_capnp::carrot_man,
    log_capnp::{event, radar_state},
};
use openpilot_desire::{
    helper::DesireHelper,
    types::{Config, Indicator},
};
use openpilot_modeld::{
    action::{self, ActionInputs, PlanActionInput},
    derived_wire::{self, PoseTiming},
    geometry::DISTANCE,
    model_wire::{self, ModelFrame, ModelTiming},
    prediction::DrivingPrediction,
    publication::PublishState,
};
use std::time::Instant;

#[derive(Default)]
pub struct Publication {
    pub desire: DesireHelper,
    pub centre_line: CentreLine,
    publish: PublishState,
}

impl Publication {
    pub fn new(desire: DesireHelper) -> Self {
        Self {
            desire,
            ..Default::default()
        }
    }
}

pub struct Sources<'a> {
    pub car: car_state::Reader<'a>,
    pub navigation: carrot_man::Reader<'a>,
    pub radar: radar_state::Reader<'a>,
    pub radar_fresh: bool,
    /// None = nothing new since the last frame.
    pub tracks: Option<radar_data::Reader<'a>>,
    /// NOO aux head: solid or yellow line on the left, right (NooLaneLineGuard).
    pub noo_line_block: [bool; 2],
    pub lateral_active: bool,
    /// rad/s, right positive; None = no centre line limit.
    pub yaw_rate: Option<f64>,
    pub live_lateral_delay: f64,
    /// Freshness-only observer inputs; `valid` is joined with modelV2 here.
    pub indicator: Indicator,
    /// Only on a Springbock NOO v8 frame with an external route.
    pub turn_navigation: Option<openpilot_desire::types::TurnNavigation>,
}

pub struct Output<'a> {
    pub prediction: &'a DrivingPrediction,
    pub timing: ModelTiming,
    pub simulation: bool,
    pub dropped: u32,
    pub raw_predictions: Option<&'a [u8]>,
    /// Only while a Jetson Parallax graph is connected.
    pub parallax: Option<&'a crate::parallax::Overlay>,
}

pub struct Messages {
    pub model: capnp::message::Builder<capnp::message::HeapAllocator>,
    pub driving: capnp::message::Builder<capnp::message::HeapAllocator>,
    pub pose: capnp::message::Builder<capnp::message::HeapAllocator>,
}

impl Publication {
    /// Search the picture of the frame just published for the centre line.
    pub fn look(
        &mut self,
        image: &Image,
        (camera, rpy): ([f64; 3], [f32; 3]),
        height: Option<f32>,
    ) {
        let start = Instant::now();
        let layout = &image.layout;
        let view = View {
            pixels: image.bytes_up_to(layout.len),
            stride: layout.stride,
            uv_offset: layout.uv_offset,
            camera,
            device: rotation(rpy.map(f64::from)),
            height: height
                .map(f64::from)
                .filter(|h| (0.8..1.8).contains(h))
                .unwrap_or(1.23),
        };
        self.centre_line.look(&view, start, background_scheduling);
    }

    pub fn build(
        &mut self,
        state: &mut State,
        output: Output<'_>,
        sources: Sources<'_>,
        config: impl FnMut() -> Config,
        command: impl FnMut(bool) -> Option<String>,
    ) -> Result<Messages, Error> {
        let (lat_action_t, long_action_t) = state.action_times();
        let velocity = f64::from(sources.car.get_v_ego());
        let mut action = action::from_plan(
            PlanActionInput {
                plan: &output.prediction.plan,
                direct_action: output.prediction.direct_action,
                direct_curvature: output.prediction.direct_curvature,
            },
            state.previous_action,
            ActionInputs {
                lat_action_t,
                long_action_t,
                v_ego: if velocity < 0.0 { 0.0 } else { velocity },
                lat_smooth_seconds: action::dynamic_lat_smooth_seconds(
                    state.settings.lateral_smooth,
                ),
                v_ego_stopping: state.settings.v_ego_stopping,
            },
        );
        let stock_curvature = action.desired_curvature as f32;
        if let Some(base) = output.parallax.and_then(|overlay| overlay.base) {
            action.desired_curvature = base;
        }
        let action_valid = state.complete_action(action, sources.live_lateral_delay);
        // After the smoothing, which goes on with what the model asked for.
        let hand_left =
            sources.car.get_steering_pressed() && sources.car.get_steering_torque() > 0.;
        let edges = &output.prediction.edges;
        let mut cars = Vec::new();
        if let Some(tracks) = sources.tracks {
            for point in tracks.get_points()? {
                if point.get_radar_source() == Ok(RadarSource::Corner235) {
                    cars.push(Car {
                        id: point.get_track_id(),
                        x: point.get_d_rel().into(),
                        y: point.get_y_rel().into(),
                        vx: point.get_v_rel().into(),
                        vy: point.get_yv_rel().into(),
                        heading: point.get_heading().into(),
                    });
                }
            }
        }
        let cut = self.centre_line.step(&Step {
            t: output.timing.timestamp_eof as f64 * 1e-9,
            speed: velocity,
            yaw_rate: -sources.yaw_rate.unwrap_or_default(),
            curvature: -action.desired_curvature,
            path: &output
                .prediction
                .plan
                .map(|p| [f64::from(p[0]), -f64::from(p[1])]),
            // The second edge is the right one, 33 points of y and z.
            edge: &std::array::from_fn::<_, 33, _>(|i| {
                [DISTANCE[i], -f64::from(edges.mean[66 + 2 * i])]
            }),
            spread: edges.std[66].into(),
            cars: &cars,
            hand_left,
            active: sources.lateral_active && sources.yaw_rate.is_some(),
        });
        action.desired_curvature =
            centre_line::steered(action.desired_curvature, cut, centre_line::STEER);
        let mut model = model_wire::build(
            ModelFrame {
                prediction: output.prediction,
                timing: ModelTiming {
                    valid: output.timing.valid && action_valid,
                    ..output.timing
                },
                action,
                raw_predictions: output.raw_predictions,
            },
            &mut self.publish,
        )?;
        if let Some(overlay) = output.parallax {
            let event::ModelV2(data) = model.get_root::<event::Builder>()?.which()? else {
                return Err(Error::Contract("model output event"));
            };
            overlay.write(data?, stock_curvature)?;
        }
        let event = model.get_root_as_reader::<event::Reader>()?;
        let event::ModelV2(data) = event.which()? else {
            return Err(Error::Contract("model output event"));
        };
        let mut indicator = sources.indicator;
        let model_valid = event.get_valid();
        indicator.valid &= model_valid;
        indicator.assistant_valid &= model_valid;
        indicator.atc_valid &= model_valid;
        let mut input = wire::desire_input(
            sources.car,
            data?,
            sources.navigation,
            sources.radar,
            sources.lateral_active,
            indicator,
        )?;
        input.navigation.noo_line_block = sources.noo_line_block;
        input.turn_navigation = sources.turn_navigation;
        self.desire.update(&input, config, command)?;
        let event::ModelV2(data) = model.get_root::<event::Builder>()?.which()? else {
            return Err(Error::Contract("model output event"));
        };
        wire::apply_desire(data?, &self.desire, sources.radar_fresh)?;
        let driving = derived_wire::driving(
            model.get_root_as_reader::<event::Reader>()?,
            output.timing.log_mono_time,
        )?;
        let pose = derived_wire::pose(
            output.prediction,
            PoseTiming {
                log_mono_time: output.timing.log_mono_time,
                frame_id: output.timing.frame_id,
                dropped_frames: output.dropped,
                timestamp_eof: if output.simulation {
                    crate::clock::timestamp()?
                } else {
                    output.timing.timestamp_eof
                },
                live_calibration_seen: output.timing.valid,
            },
        )?;
        Ok(Messages {
            model,
            driving,
            pose,
        })
    }
}
