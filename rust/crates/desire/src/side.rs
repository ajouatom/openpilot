use crate::{
    rear_release::RearRelease,
    types::{maximum, minimum, Lead},
};
use serde::Serialize;
use std::collections::VecDeque;

/// A car at our bumper that falls back faster than this (m/s) is behind us
/// before the wheel reaches the lane line, about 2 s after the start.
const FALLS_BACK_MPS: f64 = 3.5;

#[derive(Default, Serialize)]
pub struct ExistCounter {
    pub counter: i64,
    pub true_count: u64,
    pub false_count: u64,
}

impl ExistCounter {
    pub fn update(&mut self, exists: bool) {
        if exists {
            self.true_count = self.true_count.saturating_add(1);
            self.false_count = 0;
            if self.true_count >= 4 {
                self.counter = self.counter.saturating_add(1).max(1);
            }
        } else {
            self.false_count = self.false_count.saturating_add(1);
            self.true_count = 0;
            if self.false_count >= 4 {
                self.counter = self.counter.saturating_sub(1).min(-1);
            }
        }
    }
}

#[derive(Serialize)]
pub struct SideState {
    pub name: String,
    pub lane_width: f64,
    pub lane_width_diff: f64,
    pub dist_to_edge: f64,
    pub dist_to_edge_far: f64,
    pub cur_prob: f64,
    pub current_lane_missing: bool,
    pub lane_exist_count: ExistCounter,
    pub lane_width_count: ExistCounter,
    pub edge_count: ExistCounter,
    pub lane_available: bool,
    pub edge_available: bool,
    pub lane_width_queue: VecDeque<f64>,
    pub lane_line_info_raw: i32,
    pub lane_line_info_mod: i32,
    pub last_lane_line_mod: i32,
    pub lane_line_info_edge_detect: bool,
    pub lane_available_last: bool,
    pub edge_available_last: bool,
    pub lane_available_trigger: bool,
    pub lane_appeared: bool,
    pub object_detected_count: i64,
    pub side_object_detected: bool,
    /// A corner track contributed to `side_object_detected`. Display only.
    #[serde(skip)]
    pub corner_blocked: bool,
    pub bsd_hold_counter: u32,
    pub bsd_detected_now: bool,
    pub bsd_receding_track_id: i64,
    pub bsd_receding_frames: u64,
    pub bsd_receding_start_d_rel: f64,
    pub bsd_receding_last_d_rel: f64,
    /// joongyu01/carrot-wip-dev: the car the indicator shows is falling back
    /// behind us (`rear_release`), so the blind-spot hold lets go.
    #[serde(skip)]
    pub bsd_rear_receding: bool,
    #[serde(skip)]
    rear_release: RearRelease,
    pub lane_change_available_geom: bool,
    pub lane_change_available: bool,
    pub lane_change_available_last: bool,
    pub lane_change_available_released: bool,
    pub lane_width_sum: f64,
}

impl SideState {
    pub fn new(name: &str) -> Self {
        Self {
            name: name.to_owned(),
            lane_width: 0.0,
            lane_width_diff: 0.0,
            dist_to_edge: 0.0,
            dist_to_edge_far: 0.0,
            cur_prob: 1.0,
            current_lane_missing: false,
            lane_exist_count: ExistCounter::default(),
            lane_width_count: ExistCounter::default(),
            edge_count: ExistCounter::default(),
            lane_available: false,
            edge_available: false,
            lane_width_queue: VecDeque::with_capacity(20),
            lane_line_info_raw: 0,
            lane_line_info_mod: 0,
            last_lane_line_mod: 0,
            lane_line_info_edge_detect: false,
            lane_available_last: false,
            edge_available_last: false,
            lane_available_trigger: false,
            lane_appeared: false,
            object_detected_count: 0,
            side_object_detected: false,
            corner_blocked: false,
            bsd_hold_counter: 0,
            bsd_detected_now: false,
            bsd_receding_track_id: -1,
            bsd_receding_frames: 0,
            bsd_receding_start_d_rel: 0.0,
            bsd_receding_last_d_rel: 0.0,
            bsd_rear_receding: false,
            rear_release: RearRelease::default(),
            lane_change_available_geom: false,
            lane_change_available: false,
            lane_change_available_last: false,
            lane_change_available_released: false,
            lane_width_sum: 0.0,
        }
    }

    pub(crate) fn update_geometry(
        &mut self,
        outer: &[f64],
        outer_probability: f64,
        current: &[f64],
        edge: &[f64],
        current_probability: f64,
    ) {
        let current_y = interpolate(1.0, current);
        let width = (current_y - interpolate(1.0, outer)).abs();
        let distance = (current_y - interpolate(1.0, edge)).abs();
        let far = (current_y - interpolate(2.0, edge)).abs();
        let width = minimum(width, distance);
        self.lane_exist_count.update(outer_probability > 0.5);
        if self.lane_width_queue.len() == 20 {
            self.lane_width_sum -= self.lane_width_queue.pop_front().unwrap();
        }
        self.lane_width_queue.push_back(width);
        self.lane_width_sum += width;
        self.lane_width = self.lane_width_sum / self.lane_width_queue.len() as f64;
        self.lane_width_diff = if self.lane_width_queue.len() >= 2 {
            self.lane_width_queue.back().unwrap() - self.lane_width_queue.front().unwrap()
        } else {
            0.0
        };
        self.dist_to_edge = distance;
        self.dist_to_edge_far = far;
        self.lane_width_count.update(self.lane_width > 2.5);
        self.edge_count.update(distance > 2.5);
        self.lane_available = self.lane_width_count.counter > 4;
        self.edge_available = self.edge_count.counter > 4 && far > 2.5;
        self.cur_prob = current_probability;
        self.current_lane_missing = current_probability < 0.3;
    }

    pub fn update_line(&mut self, value: i32) {
        self.lane_line_info_raw = value;
        let kind = value.rem_euclid(10);
        self.lane_line_info_edge_detect =
            matches!(kind, 0 | 5) && !matches!(self.last_lane_line_mod, 0 | 5);
        self.last_lane_line_mod = kind;
        self.lane_line_info_mod = kind;
    }

    pub fn unsafe_lead(v_ego: f64, lead: &Lead) -> bool {
        if !(lead.status && lead.d_rel > 0.1 && lead.d_rel < 160.0) {
            return false;
        }
        let v_rel = lead.v_relative(v_ego);
        let v_ego = maximum(0.0, v_ego);
        if lead.d_rel <= 5.0 {
            return true;
        }
        let min_gap = (v_ego * 0.3).clamp(6.0, 12.0);
        let closing = maximum(0.0, -v_rel);
        if closing > 0.5 {
            let limit = if v_ego <= 15.0 {
                (1.0 / 15.0) * v_ego + 2.0
            } else if v_ego < 30.0 {
                (0.5 / 15.0) * (v_ego - 15.0) + 3.0
            } else {
                3.5
            };
            if lead.d_rel < maximum(min_gap + 6.0, v_ego * 1.2) && lead.d_rel / closing < limit {
                return true;
            }
            if lead.d_rel + v_rel * 1.5 < min_gap {
                return true;
            }
        }
        lead.d_rel < min_gap && v_rel < 1.0
    }

    /// A car in the next lane, level with our front bumper, that `unsafe_lead`
    /// misses: the corner radar clips it to 0 m, and once that radar has lost
    /// it only the front radar still lists it, 2 to 5 m ahead. Further out than
    /// 3.5 m (radard's `pick_side`) is the lane after next.
    fn beside(v_ego: f64, object: &Lead) -> bool {
        let level = if object.corner() {
            object.d_rel <= 0.1
        } else {
            object.status && object.d_rel <= 5.0 && object.d_path.abs() < 3.5
        };
        level && object.v_relative(v_ego) > -FALLS_BACK_MPS
    }

    pub fn update_obstacles(
        &mut self,
        v_ego: f64,
        primary: &Lead,
        blindspot: bool,
        ignore_bsd: bool,
        objects: &[Lead],
        // carState.left/rightRearLongDist through `rear_release_distance`
        // (0 = nothing reported)
        rear_dist: f64,
    ) {
        let primary_unsafe = Self::unsafe_lead(v_ego, primary);
        let corner_unsafe = primary_unsafe && primary.corner()
            || objects.iter().any(|object| {
                object.corner() && (Self::unsafe_lead(v_ego, object) || Self::beside(v_ego, object))
            });
        let object_unsafe = primary_unsafe
            || corner_unsafe
            || objects.iter().any(|object| Self::beside(v_ego, object));
        self.object_detected_count = if object_unsafe {
            self.object_detected_count.saturating_add(1).max(1)
        } else {
            self.object_detected_count.saturating_sub(1).min(-1)
        };
        // Python int(-0.3 / 0.05) is -5 because the quotient rounds above -6.
        self.side_object_detected = self.object_detected_count > -5;
        self.bsd_detected_now = blindspot;
        self.bsd_rear_receding = self.rear_release.update(rear_dist);
        if self.bsd_rear_receding && !ignore_bsd {
            // The indicator is showing the car we just passed: no hold while
            // it keeps falling back.
            self.bsd_hold_counter = 0;
        } else if blindspot && !ignore_bsd {
            self.bsd_hold_counter = 40;
            self.reset_receding();
        } else if !ignore_bsd {
            self.bsd_hold_counter = self.bsd_hold_counter.saturating_sub(1);
            if self.bsd_hold_counter > 0 && self.receding_ready(v_ego, objects) {
                self.bsd_hold_counter = 0;
                if !object_unsafe {
                    self.object_detected_count = -5;
                    self.side_object_detected = false;
                }
            }
        } else {
            self.bsd_hold_counter = 0;
            self.reset_receding();
        }
        // Follows the object hold and its early release, also when the source changes.
        self.corner_blocked = self.side_object_detected
            && if object_unsafe {
                corner_unsafe
            } else {
                self.corner_blocked
            };
    }

    fn reset_receding(&mut self) {
        self.bsd_receding_track_id = -1;
        self.bsd_receding_frames = 0;
        self.bsd_receding_start_d_rel = 0.0;
        self.bsd_receding_last_d_rel = 0.0;
    }

    fn receding_ready(&mut self, v_ego: f64, objects: &[Lead]) -> bool {
        let selected = objects
            .iter()
            .filter(|object| {
                object.corner()
                    && object.radar_track_id >= 0
                    && object.v_relative(v_ego) >= 3.0
                    && object.d_rel > 0.1
                    && object.d_rel < 160.0
                    && (object.radar_track_id == self.bsd_receding_track_id || object.d_rel <= 6.0)
            })
            .min_by(|a, b| {
                (a.radar_track_id != self.bsd_receding_track_id)
                    .cmp(&(b.radar_track_id != self.bsd_receding_track_id))
                    .then_with(|| a.d_rel.partial_cmp(&b.d_rel).unwrap())
                    .then_with(|| a.radar_track_id.cmp(&b.radar_track_id))
            });
        let Some(selected) = selected else {
            self.reset_receding();
            return false;
        };
        let unsafe_other = objects
            .iter()
            .filter(|object| object.corner())
            .any(|object| {
                object.radar_track_id != selected.radar_track_id && Self::unsafe_lead(v_ego, object)
            });
        let continuous = selected.radar_track_id == self.bsd_receding_track_id
            && selected.d_rel >= self.bsd_receding_last_d_rel - 0.25;
        if unsafe_other || !continuous {
            self.bsd_receding_track_id = selected.radar_track_id;
            self.bsd_receding_frames = 1;
            self.bsd_receding_start_d_rel = selected.d_rel;
        } else {
            self.bsd_receding_frames = self.bsd_receding_frames.saturating_add(1);
        }
        self.bsd_receding_last_d_rel = selected.d_rel;
        !unsafe_other
            && !Self::unsafe_lead(v_ego, selected)
            && self.bsd_receding_frames >= 6
            && selected.d_rel >= 5.0
            && selected.d_rel - self.bsd_receding_start_d_rel >= 1.0
    }

    pub fn compute_available(&mut self, line_allowed: bool, ignore_bsd: bool) {
        self.lane_change_available_geom =
            (self.lane_available || self.edge_available) && line_allowed;
        let blindspot = self.bsd_hold_counter > 0 && !ignore_bsd;
        self.lane_change_available =
            self.lane_change_available_geom && !self.side_object_detected && !blindspot;
        self.lane_change_available_released =
            self.lane_change_available && !self.lane_change_available_last;
    }

    /// What but a car keeps a lane change from this side: no "lane" there, or its "line".
    pub fn denied(&self) -> &'static str {
        if self.bsd_hold_counter > 0 {
            ""
        } else if !(self.lane_available || self.edge_available) {
            "lane"
        } else if !self.lane_change_available_geom && !self.side_object_detected {
            "line"
        } else {
            ""
        }
    }

    pub fn update_triggers(&mut self) {
        self.lane_available_trigger =
            self.lane_width_diff > 0.8 && self.lane_width < self.dist_to_edge;
        self.lane_appeared =
            (self.lane_appeared || self.lane_exist_count.counter >= 4) && self.dist_to_edge < 4.0;
    }

    pub fn commit_last(&mut self) {
        self.lane_available_last = self.lane_available;
        self.edge_available_last = self.edge_available;
        self.lane_change_available_last = self.lane_change_available;
    }
}

fn interpolate(time: f64, values: &[f64]) -> f64 {
    let index = (1..33)
        .find(|&index| 10.0 * (f64::from(index) / 32.0).powi(2) >= time)
        .unwrap();
    let left = 10.0 * (f64::from(index - 1) / 32.0).powi(2);
    let right = 10.0 * (f64::from(index) / 32.0).powi(2);
    let index = index as usize;
    if time == right {
        return values[index];
    }
    let slope = (values[index] - values[index - 1]) / (right - left);
    let mut value = slope * (time - left) + values[index - 1];
    if value.is_nan() {
        value = slope * (time - right) + values[index];
        if value.is_nan() && values[index - 1] == values[index] {
            value = values[index - 1];
        }
    }
    value
}

#[cfg(test)]
mod tests {
    use super::SideState;
    use crate::{
        helper::DesireHelper,
        ported_tests::{step, three_lanes},
        types::{Lead, State},
    };

    fn car(radar_track_id: i64, d_rel: f64, v_rel: f64, d_path: f64) -> Lead {
        Lead {
            status: true,
            d_rel,
            v_rel: Some(v_rel),
            v_lead: None,
            radar_track_id,
            d_path,
        }
    }

    /// `corner_blocked` of carrot-wip's `side_state.py` (287004ab7).
    #[test]
    fn the_veto_names_the_corner_radar_while_it_holds() {
        let mut side = SideState::new("left");
        let mut see = |side: &mut SideState, primary: Lead, objects: &[Lead]| {
            side.update_obstacles(20.0, &primary, false, false, objects, 0.0);
            (side.side_object_detected, side.corner_blocked)
        };
        let none = Lead::default;
        // the front radar alone blocks without the corner's name
        assert_eq!(see(&mut side, car(35, 3.0, 0.0, 2.0), &[]), (true, false));
        let corner = car(1001, 3.0, 0.0, 2.0);
        assert_eq!(see(&mut side, none(), &[corner.clone()]), (true, true));
        // held with the veto, and gone with it
        assert_eq!(see(&mut side, none(), &[]), (true, true));
        let held = (0..10).map(|_| see(&mut side, none(), &[])).last();
        assert_eq!(held, Some((false, false)));
        // a corner track as the primary lead, then the front radar takes over
        assert_eq!(see(&mut side, corner, &[]), (true, true));
        assert_eq!(see(&mut side, car(35, 3.0, 0.0, 2.0), &[]), (true, false));
    }

    #[test]
    fn a_change_waits_for_a_car_level_with_the_bumper() {
        for (why, beside, starts) in [
            // route 00000043 seg 1, a motorcycle
            (
                "clipped by the corner radar",
                car(1354, -0.1, -3.0, -3.4),
                false,
            ),
            ("clipped, falls back", car(1354, -0.1, -4.0, -3.4), true),
            // route 00000059 seg 42: only the front radar still listed the car
            ("front radar", car(35, 2.7, -0.9, -2.1), false),
            ("front radar, falls back", car(35, 2.7, -4.0, -2.1), true),
            ("the lane after next", car(35, 2.7, -0.9, -4.1), true),
            ("ahead of us", car(35, 5.1, -0.9, -2.1), true),
        ] {
            let mut road = three_lanes();
            road.objects[1] = vec![beside];
            let mut helper = DesireHelper::new(false, None);
            for _ in 0..20 {
                step(&mut helper, &road);
            }
            road.car.right_blinker = true;
            let started = (0..20).any(|_| step(&mut helper, &road) == State::Starting);
            assert_eq!(started, starts, "{why}");
        }
    }

    #[test]
    fn a_car_pulling_ahead_does_not_clear_another_beside_us() {
        for other in [None, Some(car(35, 2.7, -0.9, 2.1))] {
            let mut side = SideState::new("left");
            side.update_obstacles(20.0, &Lead::default(), true, false, &[], 0.0);
            for i in 0..20 {
                // out of the blind spot at 4 m/s
                let ahead = car(1001, 3.0 + 0.2 * f64::from(i), 4.0, 3.2);
                let objects: Vec<_> = other.iter().cloned().chain([ahead]).collect();
                side.update_obstacles(20.0, &Lead::default(), false, false, &objects, 0.0);
                if side.bsd_hold_counter == 0 {
                    break;
                }
            }
            assert_eq!(side.bsd_hold_counter, 0, "the car ahead ends the hold");
            assert_eq!(side.side_object_detected, other.is_some());
        }
    }
}
