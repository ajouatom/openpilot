//! Local radar selector and CAN drawings for the CCNC precision and position modes.

use crate::{
    input::{
        live_tracks::{self, RawPoint, EVENT_LIVE_TRACKS},
        map_events::{CarState, Event},
    },
    pipeline::STALE_NS,
    radar::{
        associate::RadarPoint,
        consts::Consts,
        lanes::{Curve, GeometryInput},
        state::{Observation, UpdateIn},
        Frame, MapState, Range, Result,
    },
    rear::{self, Number, RadarInput, RearState, Slot},
};

mod correction;
mod position;
use correction::PositionCorrection;
pub use position::{Motion, PositionMode};

const RADAR: Consts = Consts::mode0();
pub const TRACKS_FRESH_NS: u64 = 150_000_000;

pub struct Model {
    pub stamp: u64,
    pub geometry: GeometryInput,
    pub path: Curve,
    pub path_std: Vec<f64>,
    pub road_edge_stds: Vec<f64>,
    pub first_lead: Option<(f64, f64)>,
    pub yaw: f64,
    pub lane_change_direction: Option<usize>,
    pub lane_change_active: bool,
    pub lane_change_pending: bool,
    pub leads: Vec<(f64, f64, Option<f64>, f64)>,
}

#[derive(Clone, Copy)]
pub struct Input<'a> {
    pub now: u64,
    pub car: CarState,
    pub tracks: Option<&'a [u8]>,
    pub motion: Motion,
}

pub struct LocalDisplay {
    map: MapState,
    model_applied: Option<u64>,
    radar_stamp: Option<u64>,
    stopped: bool,
    holding: bool,
    detect: [u8; 3],
    centers: [f64; 2],
    center_history: [[f64; 3]; 2],
    correction: PositionCorrection,
    position: Option<position::Position>,
    rear: RearState,
    rear_constants: rear::Consts,
    rear_distance: [f64; 2],
    rear_radar: Option<u64>,
}

impl Default for LocalDisplay {
    fn default() -> Self {
        Self {
            map: MapState::new(),
            model_applied: None,
            radar_stamp: None,
            stopped: false,
            holding: false,
            detect: [1; 3],
            centers: [3.; 2],
            center_history: [[3.; 3]; 2],
            correction: PositionCorrection::default(),
            position: None,
            rear: RearState::default(),
            rear_constants: rear::Consts::default(),
            rear_distance: [15.; 2],
            rear_radar: None,
        }
    }
}

fn seconds(stamp: u64) -> f64 {
    stamp as f64 * 1e-9
}

fn fresh(now: u64, stamp: u64, limit: u64) -> bool {
    stamp != 0 && now.checked_sub(stamp).is_some_and(|age| age <= limit)
}

fn deadband(value: f64, center: f64, radius: f64, degree: i32) -> f64 {
    let absolute = value.abs();
    let diff = absolute - center;
    if diff.abs() >= radius {
        return value;
    }
    let weight = (diff.abs() / radius).powi(degree);
    ((1. - weight) * center + weight * absolute).copysign(value)
}

fn finite_front(p: &RawPoint) -> bool {
    p.source == 0
        && [p.d_rel, p.y_rel, p.v_lead, p.v_rel]
            .iter()
            .all(|v| v.is_finite())
}

fn radar_moving(point: &RawPoint, ego_speed: f64) -> bool {
    if point.motion_state != 0 {
        return point.motion_state == 2;
    }
    // Older RadarPoint publishers omit motionState. Compensate ego motion
    // along the radar ray so a stationary roadside return stays stationary.
    let x = f64::from(point.d_rel);
    let y = f64::from(point.y_rel);
    let relative_speed = f64::from(point.v_rel);
    point.measured
        && x > 0.
        && relative_speed + ego_speed > 1.8
        && relative_speed + ego_speed * x / x.hypot(y).max(0.5) > 1.8
}

impl LocalDisplay {
    fn reset_map(&mut self) {
        self.map = MapState::new();
        self.model_applied = None;
        self.radar_stamp = None;
        self.stopped = false;
        self.holding = false;
        self.correction = PositionCorrection::default();
        self.position = None;
        // The panel's detect, lane-center and BSD filters survive a map generation.
        self.rear = RearState::default();
        self.rear_radar = None;
    }

    fn update_map(
        &mut self,
        now: f64,
        input: &Input<'_>,
        radar: Option<(u64, &[RawPoint])>,
        model: Option<&Model>,
    ) -> Result<bool> {
        let car = input.car;
        let yaw = input
            .motion
            .yaw
            .filter(|yaw| yaw.is_finite() && yaw.abs() <= 1.)
            .unwrap_or_else(|| model.map_or(f64::NAN, |model| model.yaw));
        if car.reverse
            || !car.speed.is_finite()
            || car.speed < -0.5
            || !yaw.is_finite()
            || yaw.abs() > 1.
            || self
                .map
                .now
                .is_some_and(|last| !(0. ..=0.25 + 1e-9).contains(&(now - last)))
        {
            self.reset_map();
            return Ok(false);
        }
        let speed = car.speed.max(0.);
        let stopped = speed <= 0.3 / 3.6;
        let holding = stopped
            || (!self.stopped
                && speed <= 10. / 3.6
                && car.accel.is_finite()
                && car.accel < -0.1 / 3.6);
        self.stopped = stopped;
        self.holding = holding;
        let ego_change =
            car.blinker || model.is_some_and(|model| model.lane_change_direction.is_some());
        let first_tick = self.map.now.is_none();
        self.map.advance(
            now,
            speed,
            yaw,
            holding,
            self.map.bridge.map(|bridge| bridge.key),
            Range {
                min_x: RADAR.min_x,
                keep_x: RADAR.keep_x,
                max_y: RADAR.max_y,
                far_x: RADAR.far_x,
                far_y: RADAR.far_y,
            },
        );
        let frame = self.map.frame();
        let previous = self.map.lane_cache.place(frame);
        let fresh_model = model;
        if let Some(model) = fresh_model.filter(|model| self.model_applied != Some(model.stamp)) {
            // The first display tick has no earlier pose for an already-received model.
            let origin = if first_tick {
                Some(frame)
            } else {
                self.map
                    .pose_at(seconds(model.stamp))
                    .map(|(px, py, angle)| {
                        let (s, c) = angle.sin_cos();
                        Frame { px, py, c, s }
                    })
            };
            if let Some(origin) = origin {
                self.map.lane_cache.refresh(
                    &model.geometry,
                    origin,
                    frame,
                    &previous,
                    (RADAR.min_x, RADAR.far_x),
                    ego_change,
                );
                self.model_applied = Some(model.stamp);
            }
        }
        let mut nearby = Vec::new();
        let mut confident = Vec::new();
        let mut vision = Vec::new();
        if let Some(model) = fresh_model {
            for &(x, y, speed, probability) in &model.leads {
                if probability >= 0.8 {
                    nearby.push((x, y));
                    vision.push((x, y, speed));
                }
                if probability >= 0.5 {
                    confident.push((x, y, speed));
                }
            }
        }
        let mut measured = Vec::new();
        let evidence = Default::default();
        let observation =
            radar
                .filter(|(stamp, _)| self.radar_stamp.is_none_or(|last| *stamp > last))
                .map(|(stamp, points)| {
                    self.radar_stamp = Some(stamp);
                    // Some RadarPoint producers leave the native state unavailable
                    // for the entire frame. Only measured returns get the fallback.
                    let legacy_track_states = points.iter().all(|point| point.track_state == 0);
                    measured.extend(points.iter().filter(|p| p.measured && finite_front(p)).map(
                        |p| RadarPoint {
                            track: i128::from(p.track_id),
                            x: f64::from(p.d_rel),
                            y: f64::from(p.y_rel),
                            speed: f64::from(p.v_lead),
                            moving: radar_moving(p, speed),
                            tracked: p.track_state == 2 || legacy_track_states,
                        },
                    ));
                    let stamp = seconds(stamp);
                    let pose = self.map.pose_at(stamp).map(|(x, y, heading)| {
                        let (sin, cos) = heading.sin_cos();
                        (x, y, cos, sin)
                    });
                    (stamp, pose)
                });
        let usable = radar.is_some();
        let model_changing = model
            .is_some_and(|model| model.lane_change_direction.is_some() || model.lane_change_active);
        self.map.update(
            &RADAR,
            UpdateIn {
                radar: observation.map(|(stamp, pose)| Observation {
                    points: &measured,
                    stamp,
                    pose,
                    evidence: &evidence,
                }),
                radar_stamp: self.radar_stamp.map(seconds),
                a_ego: if car.accel.is_finite() { car.accel } else { 0. },
                yaw_rate: yaw,
                holding,
                ego_change,
                model_stamp: self.model_applied.map(seconds),
                model_changing,
                lane_change: ego_change,
                blindspot: car.blind,
                leads: &nearby,
                vision_leads: &confident,
                vision: &vision,
                select: true,
                usable,
            },
        )?;
        Ok(usable)
    }

    fn front(
        &mut self,
        usable: bool,
        model: Option<&Model>,
        selected: [Option<i64>; 3],
        slots: &mut [Slot; 5],
    ) {
        if let Some(model) = model {
            for side in 0..2 {
                if let Some(center) = model.geometry.side_center(side, 0.6) {
                    let history = &mut self.center_history[side];
                    history.rotate_left(1);
                    history[2] = center;
                    let mut values = *history;
                    values.sort_by(f64::total_cmp);
                    self.centers[side] = 0.03 * values[1] + 0.97 * self.centers[side];
                }
            }
        }
        let frame = self.map.frame();
        for (index, slot) in slots[..3].iter_mut().enumerate() {
            slot.detect = Some(Number::Integer(0));
            let Some(key) = selected[index].filter(|_| usable) else {
                continue;
            };
            let Some((object, &(x, y))) = self.map.objects.get(&key).zip(self.map.local.get(&key))
            else {
                continue;
            };
            let speed = self
                .map
                .bridge
                .filter(|bridge| index == 0 && bridge.key == key)
                .map_or(frame.c * object.vx + frame.s * object.vy, |bridge| {
                    bridge.speed
                });
            let lateral = match index {
                0 => deadband(-y, 0., 0.7, 1),
                1 => deadband(y, self.centers[0], 0.9, 2).clamp(0., 12.7),
                _ => deadband(-y, self.centers[1], 0.9, 2).clamp(0., 12.7),
            };
            let relative = speed - self.map.speed;
            let code = if index == 0 && speed < 3. {
                2
            } else {
                if relative > 2. {
                    self.detect[index] = 1;
                } else if relative < -1. {
                    self.detect[index] = 2;
                }
                self.detect[index]
            };
            *slot = Slot {
                distance: Some(Number::Float((x * 0.8).clamp(0., 204.7))),
                lateral: Some(Number::Float(lateral)),
                detect: Some(Number::Integer(i64::from(code))),
            };
        }
    }

    pub fn draw(
        &mut self,
        input: Input<'_>,
        mode: PositionMode,
        model: Option<&Model>,
        lane_positions: [f64; 2],
        mut slots: [Slot; 5],
    ) -> [Slot; 5] {
        let model = model.filter(|model| fresh(input.now, model.stamp, STALE_NS));
        let now = seconds(input.now);
        let packet = input.tracks.and_then(|bytes| {
            let event = Event::read(bytes)?;
            (event.valid
                && event.which == EVENT_LIVE_TRACKS
                && fresh(input.now, event.stamp, TRACKS_FRESH_NS)
                && self.radar_stamp.is_none_or(|last| event.stamp >= last))
            .then_some((event.stamp, bytes))
        });
        let points =
            packet.and_then(|(stamp, bytes)| live_tracks::parse(bytes).map(|pts| (stamp, pts)));
        let radar = points.as_ref().map(|(stamp, pts)| (*stamp, pts.as_slice()));
        let usable = self
            .update_map(now, &input, radar, model)
            .unwrap_or_else(|_| {
                self.reset_map();
                false
            });
        let (selected, drawn) = if mode == PositionMode::Precise {
            (self.map.selected, [None; 3])
        } else {
            position::Position::draw(&mut self.position, mode, &self.map, usable, input.motion)
        };
        self.front(usable, model, selected, &mut slots);
        let car = input.car;
        if mode == PositionMode::Precise {
            if self.map.now.is_some() {
                self.correction.draw(
                    &self.map,
                    model,
                    self.radar_stamp,
                    input.now,
                    car,
                    self.holding,
                    &mut slots,
                );
            }
        } else {
            for (index, (slot, lateral)) in slots.iter_mut().zip(drawn).enumerate() {
                if let Some(y) =
                    lateral.filter(|_| slot.detect.is_some_and(|code| code.value() != 0.))
                {
                    let y = match index {
                        0 => -y,
                        1 => y.clamp(0., 12.7),
                        _ => (-y).clamp(0., 12.7),
                    };
                    slot.lateral = Some(Number::Float(y));
                }
            }
        }
        // The rear handover uses the selector's identities, as in the reference,
        // even when the position display reassigns one of the front drawings.
        let rear_lateral = rear::bsd_laterals(lane_positions[0], lane_positions[1]);
        let mut sides: rear::RearSlots = Default::default();
        for (side, output) in sides.iter_mut().enumerate() {
            output.front = slots[side + 1];
            output.rear = slots[side + 3];
            let distance = &mut self.rear_distance[side];
            if let Some(target) = rear::bsd_target(car.blind[side], *distance) {
                *distance = 0.05 * target as f64 + 0.95 * *distance;
                output.rear = Slot {
                    distance: Some(Number::Float(*distance)),
                    lateral: Some(Number::Float(rear_lateral[side])),
                    detect: Some(Number::Integer(2)),
                };
            }
        }
        let stamp = radar.map(|(stamp, _)| stamp);
        let mut samples = Vec::new();
        let rear_input = if stamp == self.rear_radar {
            RadarInput::Unchanged
        } else if let Some((_, points)) = radar {
            samples.extend(points.iter().map(|p| {
                (
                    i128::from(p.track_id),
                    finite_front(p).then_some(rear::Sample {
                        x: f64::from(p.d_rel),
                        y: f64::from(p.y_rel),
                        vrel: f64::from(p.v_rel),
                        vlead: f64::from(p.v_lead),
                        vehicle: radar_moving(p, car.speed),
                    }),
                )
            }));
            RadarInput::Points(&samples)
        } else {
            RadarInput::Missing
        };
        self.rear_radar = stamp;
        let probabilities = model
            .filter(|_| car.can_valid)
            .map_or(&[][..], |model| model.geometry.probs.as_slice());
        let rear_context = rear::Input {
            now,
            context_changed: self.map.now.is_none() || self.rear.last.is_none(),
            map_context: true,
            changing: car.blinker
                || model
                    .is_some_and(|m| m.lane_change_direction.is_some() || m.lane_change_pending),
            reverse: car.reverse,
            can_valid: car.can_valid,
            ego: car.speed,
            blind: car.blind,
            lost: [1, 2].map(|i| {
                probabilities
                    .get(i)
                    .is_none_or(|p| !p.is_finite() || *p < 0.1)
            }),
            rear_lateral,
            radar: rear_input,
        };
        let before_handover = sides;
        if rear::finish_map(
            &self.map,
            &mut self.rear,
            &self.rear_constants,
            rear_context,
            &mut sides,
            RADAR.crossing_travel,
        )
        .is_err()
        {
            self.rear = RearState::default();
            self.rear_radar = None;
            sides = before_handover;
        }
        for (side, output) in sides.into_iter().enumerate() {
            slots[side + 1] = output.front;
            slots[side + 3] = output.rear;
            if let Some(distance) = output.reset_distance {
                self.rear_distance[side] = distance;
            }
        }
        for slot in &mut slots {
            if let Some(detect) = slot.detect.filter(|n| matches!(n.value(), 1. | 2.)) {
                slot.detect = Some(Number::Float(detect.value() + 2.));
            }
        }
        slots
    }
}

#[cfg(test)]
mod compatibility_tests {
    use super::*;

    #[test]
    fn legacy_radar_motion_compensates_stationary_off_axis_returns() {
        let mut point = RawPoint {
            track_id: 8,
            d_rel: 4.,
            y_rel: 3.,
            v_rel: -8.,
            a_rel: 0.,
            yv_rel: 0.,
            measured: true,
            v_lead: 2.,
            a_lead: 0.,
            j_lead: 0.,
            source: 0,
            track_state: 0,
            motion_state: 0,
        };
        assert!(!radar_moving(&point, 10.));
        point.v_rel = -5.;
        assert!(radar_moving(&point, 10.));
        point.measured = false;
        assert!(!radar_moving(&point, 10.));
        point.motion_state = 2;
        assert!(radar_moving(&point, 10.));
    }
}
