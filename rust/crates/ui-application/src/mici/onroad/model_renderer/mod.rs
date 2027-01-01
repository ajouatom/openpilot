mod blindspot;
mod lanes;
mod lead;
mod line;
mod mesh;
mod motion;
mod path;
mod radar;
mod signs;
use crate::{
    context::Context,
    mici::onroad::layout::{ENGINE_FREE, HEADER, SPEED},
    onroad::model_renderer::{common::Common, input::Input},
    state::Status,
    Error,
};
pub(crate) use blindspot::{draw_edge, sources, Side};
use line::{within, Line, View};
pub(crate) use mesh::Painter;
use motion::{Linger, Phase, Reach, Shown};
use openpilot_cereal::log_capnp::LaneChangeState;
use openpilot_ui_framework::{
    assets::Texture,
    canvas::Canvas,
    draw::Draw,
    geometry::{Point, Rect},
    widget::{Frame, RenderResult, Widget, WidgetState},
};

/// What the drawings on the road share for one frame.
pub(super) struct Scene<'a> {
    view: View<'a>,
    time: f64,
    drive: Status,
    /// Orange comes into the path while openpilot drives.
    driving: Shown,
    /// Lanes are being changed: what leans on the lane lines steps back.
    leaving: f32,
    lane_mode: bool,
    braking: bool,
    /// Camera height over the road, m.
    lift: f32,
    path: Line,
    lanes: [Line; 4],
    probabilities: [f32; 4],
    kinds: [i16; 2],
    edges: [Line; 2],
    deviations: [f32; 2],
    surface: Option<path::Surface>,
}

/// What the drawings remember from frame to frame.
#[derive(Default)]
struct Parts {
    driving: Phase,
    leaving: Linger,
    reach: Reach,
    lanes: lanes::Lanes,
    blindspot: blindspot::Blindspot,
    lead: lead::LeadBox,
}
pub struct ModelRenderer {
    overlay: openpilot_ui_framework::overlay::PaintLayer<Option<crate::overlay_state::Key>>,
    overlay_state: Option<crate::overlay_state::Shared>,
    widget: WidgetState,
    context: Context,
    pub common: Common,
    digits: Texture,
    parts: Parts,
    /// Where an alert covers the screen; numbers keep clear of it.
    pub card: Option<Rect>,
    /// Off on the engine screen, whose numbers fill the picture.
    pub signs: bool,
    /// Where the next turn is written on the screen.
    pub turn: Option<Rect>,
}
impl ModelRenderer {
    pub fn new(context: Context, canvas: &mut Canvas) -> Result<Self, Error> {
        Ok(Self {
            overlay: openpilot_ui_framework::overlay::PaintLayer::new(0),
            overlay_state: None,
            widget: WidgetState::default(),
            common: Common::new(&context)?,
            context,
            digits: canvas.texture("icons_mici/onroad/road_digits.png", Default::default())?,
            parts: Parts::default(),
            card: None,
            signs: true,
            turn: None,
        })
    }
    pub fn set_overlay_state(&mut self, state: crate::overlay_state::Shared) {
        self.overlay_state = Some(state);
    }
    pub fn set_transform(&mut self, transform: [[f64; 3]; 3]) {
        self.common.projection.set_transform(transform);
    }
    fn render_model(&mut self, draw: &mut dyn Draw) -> Result<(), Error> {
        self.turn = None;
        let context = self.context.clone();
        let messages = context.messages.borrow();
        let input = Input::new(&messages.state)?;
        let started_frame = context.ui.borrow().started_frame;
        if !input.current(started_frame)? {
            return Ok(());
        }
        let time = (context.now_monotonic)();
        let rect = self.widget.rect;
        self.common.header(&input, rect)?;
        let model_frame = input.messages.topic("modelV2")?.receive_frame;
        if model_frame != self.common.model_frame {
            self.common.model_frame = model_frame;
            self.common.raw(input.model)?;
        }
        if self.common.path.raw.is_empty() {
            return Ok(());
        }
        let lead = lead_of(&input, self.common.longitudinal)?;
        let drawn = drawn_lead(&input, lead);
        let drive = context.ui.borrow().status;
        let scene = scene(
            &self.common,
            &mut self.parts,
            &input,
            (rect, time, drive),
            drawn,
        )?;
        let mut p = Painter {
            draw,
            origin: Point {
                x: rect.x,
                y: rect.y,
            },
            alpha: 1.,
        };
        self.parts.lanes.draw_edges(&mut p, &scene);
        self.parts.lanes.draw(&mut p, &scene);
        path::draw(&mut p, &scene);
        self.parts.blindspot.draw(
            &mut p,
            &scene,
            blindspots(&input, time)?,
            corner_blocked(&input)?,
        );
        if crate::onroad::stop_object::visible(input.messages, time, started_frame)? {
            crate::onroad::stop_object::draw(p.draw, &self.common, rect)?;
        }
        let digits = self.digits.id;
        let card = self.card.map(|card| Rect {
            x: card.x - rect.x,
            y: card.y - rect.y,
            ..card
        });
        let ui = context.ui.borrow();
        let metric = ui.realtime.value.is_metric;
        let (limit, turn) = guidance(&input, time, started_frame, metric, rect)?;
        let shown = |area: &Rect| self.signs && signs::free(area, card);
        let limit = limit.filter(|_| shown(&signs::SIGN));
        let turn = turn.filter(|turn| shown(&turn.area));
        let keep = turn.as_ref().map(|turn| turn.area);
        // On the engine screen the gear and the word of the range stay free.
        let (beside, foot) = if self.signs {
            (keep, rect.height - 18.)
        } else {
            let [x, y] = ENGINE_FREE;
            let gear = Rect {
                x: x - SPEED,
                ..Rect::default()
            };
            (Some(gear), y - HEADER)
        };
        let mut taken: Vec<_> = self
            .parts
            .lead
            .draw(&mut p, digits, &scene, drawn, beside, foot)?
            .into_iter()
            .chain(card)
            .chain(keep)
            .collect();
        if input.valid("radarState")? {
            let scale = if metric { 3.6 } else { 2.2369363 };
            let mut around = targets(&input, lead)?;
            let speeds = [input.car.get_v_ego(), scale];
            radar::draw(
                &mut p,
                digits,
                &scene,
                &mut around,
                speeds,
                card,
                &mut taken,
            )?;
        }
        if let Some(limit) = limit {
            signs::draw_limit(&mut p, digits, limit)?;
        }
        if let Some(turn) = turn {
            let ko = context.translations.update(|t| t.language() == "ko");
            turn.draw(&mut p, digits, ko)?;
            self.turn = Some(Rect {
                x: rect.x + turn.area.x,
                y: rect.y + turn.area.y,
                ..turn.area
            });
        }
        Ok(())
    }
}

/// Longest silence of carrotMan (20 Hz) that keeps its guidance, s.
pub(crate) const GUIDANCE_AGE: f64 = 0.5;

/// Speed limit and next turn of the navigation. Old news could send the driver
/// the wrong way, so they go soon after it stops. The age tells: carrotMan has
/// no set rate, so its topic stays `alive` for ever.
fn guidance(
    input: &Input<'_>,
    now: f64,
    started_frame: i64,
    metric: bool,
    rect: Rect,
) -> Result<(Option<i32>, Option<signs::Turn>), Error> {
    let topic = input.messages.topic("carrotMan")?;
    if !topic.fresh(now, GUIDANCE_AGE) || topic.receive_frame < started_frame {
        return Ok((None, None));
    }
    let man = crate::state::messages::carrot_man(input.messages)?;
    let fresh = input.valid("carState")? && input.alive("carState")?;
    let car = input.car.get_speed_limit();
    let road = signs::road(
        man.get_external_navigation_connected(),
        man.get_n_road_limit_speed(),
        if fresh { car } else { 0. },
    );
    let limit = signs::limit(man.get_x_spd_limit(), man.get_x_spd_type(), road, metric);
    let turn = signs::Turn::new(
        man.get_x_turn_info(),
        man.get_x_dist_to_turn(),
        man.get_atc_type()?.to_str()?,
        metric,
        [rect.width, rect.height],
    );
    Ok((limit, turn))
}

/// The road of this frame.
fn scene<'a>(
    common: &'a Common,
    parts: &mut Parts,
    input: &Input<'_>,
    (rect, time, drive): (Rect, f64, Status),
    lead: Option<lead::Lead>,
) -> Result<Scene<'a>, Error> {
    let car = input.car;
    let fresh = input.valid("carState")? && input.alive("carState")?;
    let changing = u16::from(
        input
            .model
            .get_meta()?
            .get_lane_change_state()
            .unwrap_or(LaneChangeState::Off),
    ) != 0;
    let leaving = changing || car.get_left_blinker() != car.get_right_blinker();
    let line = |raw| within(raw, 0., f32::INFINITY);
    let mut scene = Scene {
        view: View {
            projection: &common.projection,
            rect,
        },
        time,
        drive,
        driving: parts.driving.follow(time, drive != Status::Disengaged),
        leaving: parts.leaving.follow(time, leaving, 1., 0.35),
        lane_mode: drive != Status::Disengaged && input.controls.get_active_lane_line(),
        braking: car.get_brake_lights(),
        lift: common.path_height as f32,
        path: line(&common.path.raw),
        lanes: std::array::from_fn(|i| line(&common.lanes[i].raw)),
        probabilities: std::array::from_fn(|i| common.probability(i).unwrap_or(0.)),
        kinds: if fresh {
            [car.get_left_lane_line(), car.get_right_lane_line()]
        } else {
            [-1; 2]
        },
        edges: std::array::from_fn(|i| line(&common.roads[i].raw)),
        deviations: std::array::from_fn(|i| common.deviation(i).unwrap_or(f32::INFINITY)),
        surface: None,
    };
    let reach = parts.reach.follow(time, lead.map(|lead| lead.distance));
    scene.surface = path::Surface::new(&scene, reach);
    Ok(scene)
}

/// The car ahead that the cruise control follows.
fn lead_of(input: &Input<'_>, longitudinal: bool) -> Result<Option<lead::Lead>, Error> {
    if !longitudinal || !input.valid("radarState")? {
        return Ok(None);
    }
    let lead = input.radar.get_lead_one()?;
    Ok(
        (lead.get_status() && lead.get_d_rel().is_finite()).then(|| lead::Lead {
            distance: lead.get_d_rel(),
            lateral: lead.get_y_rel(),
            closing: lead.get_v_rel(),
            source: match lead.get_radar_track_id() {
                _ if !lead.get_radar() => lead::Source::Vision,
                0 | 1 => lead::Source::Scc,
                _ => lead::Source::Track,
            },
        }),
    )
}

/// Parked, the radar takes now this wall and now that car for the lead: the box and its
/// distance would only jump about.
fn drawn_lead(input: &Input<'_>, lead: Option<lead::Lead>) -> Option<lead::Lead> {
    lead.filter(|_| !openpilot_messaging::parked(input.messages))
}

fn targets(input: &Input<'_>, lead: Option<lead::Lead>) -> Result<Vec<radar::Target>, Error> {
    let mut out = Vec::new();
    for cars in [
        input.radar.get_leads_left()?,
        input.radar.get_leads_right()?,
        input.radar.get_leads_center()?,
    ] {
        out.extend(
            cars.iter()
                .map(|car| radar::Target {
                    distance: car.get_d_rel(),
                    lateral: car.get_y_rel(),
                    speed: car.get_v_lead_k(),
                    sideways: car.get_v_lat(),
                })
                .filter(|car| car.distance > 2.5 && car.distance <= 110.)
                // The frame already holds this one.
                .filter(|car| {
                    !lead.is_some_and(|lead| {
                        (lead.distance - car.distance).abs() < 4.5
                            && (lead.lateral - car.lateral).abs() < 1.5
                    })
                }),
        );
    }
    Ok(out)
}

fn blindspots(input: &Input<'_>, time: f64) -> Result<[blindspot::Sources; 2], Error> {
    use crate::vision_status::blindspot as status;
    use num_traits::ToPrimitive;
    for name in ["carState", "modelV2"] {
        if !input.valid(name)? || !input.alive(name)? {
            return Ok([(false, false); 2]);
        }
    }
    let now = (time * 1e9)
        .to_i128()
        .ok_or(Error::Contract("blindspot clock overflow"))?;
    let packet = status::packet(input.messages, now);
    let [left, right] = status::sides(input.car, packet.as_ref());
    Ok([
        sources(input.car.get_left_blindspot(), left),
        sources(input.car.get_right_blindspot(), right),
    ])
}
/// The sides the corner radar keeps a lane change from.
fn corner_blocked(input: &Input<'_>) -> Result<[bool; 2], Error> {
    if !input.valid("modelV2")? || !input.alive("modelV2")? {
        return Ok([false; 2]);
    }
    let meta = input.model.get_meta()?;
    Ok([
        meta.get_corner_blocked_left(),
        meta.get_corner_blocked_right(),
    ])
}
impl Widget for ModelRenderer {
    fn state(&self) -> &WidgetState {
        &self.widget
    }
    fn state_mut(&mut self) -> &mut WidgetState {
        &mut self.widget
    }
    fn paint(
        &mut self,
        frame: &Frame<'_>,
        draw: &mut dyn Draw,
    ) -> Result<RenderResult, openpilot_ui_framework::Error> {
        let state = self
            .overlay_state
            .as_ref()
            .map(|s| s.borrow().clone())
            .unwrap_or_default();
        let mut overlay = std::mem::replace(
            &mut self.overlay,
            openpilot_ui_framework::overlay::PaintLayer::new(0),
        );
        let clock = self.context.now_monotonic.clone();
        let result = overlay.paint(
            draw,
            self.widget.rect,
            state.key.clone(),
            state.control(frame.index),
            || clock(),
            |draw| Ok(self.render_model(draw)?),
        );
        self.overlay = overlay;
        result?;
        Ok(RenderResult::None)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::log_capnp::event;
    use openpilot_messaging::state::{Options, State};

    fn message(fill: impl FnOnce(event::Builder<'_>)) -> Vec<u8> {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(true);
        fill(event);
        capnp::serialize::write_message_to_words(&message)
    }

    /// A camera of 60 and a right turn in 320 m, told by an app.
    fn navigation() -> Vec<u8> {
        message(|event| {
            let mut man = event.init_carrot_man();
            man.set_external_navigation_connected(true);
            man.set_x_spd_limit(60);
            man.set_x_spd_type(1);
            man.set_x_turn_info(2);
            man.set_x_dist_to_turn(320);
        })
    }

    #[test]
    fn the_lead_is_drawn_at_once_when_the_gear_leaves_park() -> Result<(), Error> {
        use openpilot_cereal::car_capnp::car_state::GearShifter;
        let names = [
            "modelV2",
            "radarState",
            "carState",
            "carParams",
            "liveCalibration",
            "longitudinalPlan",
            "lateralPlan",
            "controlsState",
            "selfdriveState",
            "carOutput",
            "carrotMan",
        ];
        let mut sm = State::new(&names, Options::default())?;
        let car = |gear| {
            message(|event| {
                let mut car = event.init_car_state();
                car.set_gear_shifter(gear);
                car.set_standstill(true);
                car.set_can_valid(true);
            })
        };
        sm.update(
            10.,
            &[
                message(|event| {
                    let mut lead = event.init_radar_state().init_lead_one();
                    lead.set_status(true);
                    lead.set_d_rel(5.);
                }),
                message(|event| _ = event.init_selfdrive_state()),
                car(GearShifter::Park),
            ],
        )?;
        let shown = |sm: &State| -> Result<_, Error> {
            let input = Input::new(sm)?;
            let lead = lead_of(&input, true)?;
            assert!(lead.is_some(), "the lead itself stays");
            Ok(drawn_lead(&input, lead).map(|lead| lead.distance))
        };
        assert_eq!(shown(&sm)?, None);
        for gear in [
            GearShifter::Drive,
            GearShifter::Reverse,
            GearShifter::Unknown,
        ] {
            sm.update(10.01, &[car(gear)])?;
            assert_eq!(shown(&sm)?, Some(5.));
        }
        Ok(())
    }

    #[test]
    fn guidance_goes_when_carrot_man_stops_and_comes_back_with_it() -> Result<(), Error> {
        let names = [
            "modelV2",
            "radarState",
            "carState",
            "carParams",
            "liveCalibration",
            "longitudinalPlan",
            "lateralPlan",
            "controlsState",
            "selfdriveState",
            "carOutput",
            "carrotMan",
        ];
        let mut sm = State::new(&names, Options::default())?;
        sm.update(
            10.,
            &[
                message(|event| _ = event.init_model_v2()),
                message(|event| _ = event.init_radar_state()),
                message(|event| _ = event.init_car_state()),
                message(|event| _ = event.init_car_params()),
                message(|event| _ = event.init_live_calibration()),
                message(|event| _ = event.init_longitudinal_plan()),
                message(|event| _ = event.init_lateral_plan()),
                message(|event| _ = event.init_controls_state()),
                message(|event| _ = event.init_selfdrive_state()),
                message(|event| _ = event.init_car_output()),
                navigation(),
            ],
        )?;
        let shown = |sm: &State, now, started_frame| -> Result<_, Error> {
            let rect = Rect {
                width: 362.,
                height: 194.,
                ..Rect::default()
            };
            let (limit, turn) = guidance(&Input::new(sm)?, now, started_frame, true, rect)?;
            Ok((limit, turn.is_some()))
        };
        assert_eq!(shown(&sm, 10.4, 0)?, (Some(60), true));
        let next_drive = sm.frame() + 1;
        assert_eq!(shown(&sm, 10.4, next_drive)?, (None, false));
        // Only the car goes on talking.
        sm.update(10.6, &[message(|event| _ = event.init_car_state())])?;
        assert!(sm.topic("carrotMan")?.alive);
        assert_eq!(shown(&sm, 10.6, 0)?, (None, false));
        sm.update(70., &[navigation()])?;
        assert_eq!(shown(&sm, 70., 0)?, (Some(60), true));
        Ok(())
    }
}
