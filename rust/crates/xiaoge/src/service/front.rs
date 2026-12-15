//! Road and obstacle inference have independent switches, results and clocks.
//! CCNC is a display source only. It must never echo into xiaogeVision.lane.
use super::State;
use crate::{
    lane::{Recognition, ResultData},
    vision::fresh,
};
use openpilot_carrot_state::lane_marking::{DisplayOptions, Marking, MAX_AGE_NS};

pub const ROAD_AGE: u64 = 1_500_000_000;
pub const OBSTACLE_AGE: u64 = 3_000_000_000;

#[derive(Default, Clone, Copy, PartialEq, Eq, Debug)]
pub struct Front {
    pub road: bool,
    pub obstacles: bool,
    pub display: DisplayOptions,
    pub block: bool,
}
impl Front {
    pub fn read(mut enabled: impl FnMut(&str) -> bool) -> Self {
        Self {
            road: enabled("OnnxRoadEnabled"),
            obstacles: enabled("OnnxObstacleEnabled"),
            display: DisplayOptions {
                ordinary: enabled("CcncLaneMarkingDisplay"),
                blue: false, // Same display options as ccnc-lane-type.
            },
            block: enabled("CcncAutoLaneChangeBlock"),
        }
    }
    pub fn uses_ccnc(self) -> bool {
        self.display.any() || self.block
    }
}
pub type Markings = [Option<(Marking, u64)>; 2];

impl State {
    pub fn set_front(&mut self, front: Front) {
        if self.front == front {
            return;
        }
        self.front = front;
        self.compute_generation += 1;
        self.ccnc = [None; 2];
        self.front_loaded = [false; 2];
        self.models[1].loaded = false;
        self.models[1].error.clear();
        self.reset_front();
    }
    pub fn front_models(&mut self, loaded: [bool; 2]) {
        self.front_loaded = loaded;
        let missing = [
            self.front.road && !loaded[0],
            self.front.obstacles && !loaded[1],
        ];
        self.models[1].loaded = loaded.iter().any(|v| *v) && missing == [false; 2];
        self.models[1].error = match missing {
            [true, true] => "Carrot road and obstacle models missing",
            [false, true] => "Carrot obstacle model missing",
            [true, false] => "Carrot road model missing",
            _ => "",
        }
        .into();
    }
    pub(super) fn reset_front(&mut self) {
        self.lane = ResultData::failed(String::new());
        self.lane_updated = 0;
        self.recognition = Recognition::default();
        self.recognition_updated = 0;
        self.obstacle_updated = 0;
        self.recognition_status = serde_json::Value::Null;
    }
    pub fn observe_front(
        &mut self,
        lane: Option<ResultData>,
        recognition: Recognition,
        stamp: u64,
        now: u64,
    ) -> bool {
        if let Some(lane) = lane {
            if !self.front.road || stamp <= self.recognition_updated || !fresh(stamp, now, ROAD_AGE)
            {
                return false;
            }
            if !self.front.uses_ccnc() {
                self.lane = lane;
                self.lane_updated = stamp;
            }
            let previous = std::mem::replace(&mut self.recognition, recognition);
            self.recognition.vehicles = previous.vehicles;
            self.recognition.obstacles = previous.obstacles;
            self.recognition.obstacle_ms = previous.obstacle_ms;
            self.recognition_updated = stamp;
        } else {
            if !self.front.obstacles
                || stamp <= self.obstacle_updated
                || !fresh(stamp, now, OBSTACLE_AGE)
            {
                return false;
            }
            self.recognition.vehicles = recognition.vehicles;
            self.recognition.obstacles = recognition.obstacles;
            self.recognition.obstacle_ms = recognition.obstacle_ms;
            self.obstacle_updated = stamp;
        }
        true
    }
    pub(super) fn displayed_lane(&self, now: f64, nanos: u64) -> (ResultData, u64) {
        let mut result = ResultData::failed(String::new());
        if !self.front.uses_ccnc() {
            return if self.lane_fresh(now, nanos) {
                (self.lane.clone(), self.lane_updated)
            } else {
                (result, 0)
            };
        }
        let mut stamp = u64::MAX;
        for (index, item) in self.ccnc.iter().enumerate() {
            if let Some((mark, at)) = item.filter(|(m, t)| {
                fresh(*t, nanos, MAX_AGE_NS) && self.front.display.allows(index == 0, *m)
            }) {
                let code = mark.camera_code();
                let (line, color) = ((code % 10) as i8, (code / 10) as i8);
                if index == 0 {
                    result.left_line = line;
                    result.left_color = color;
                } else {
                    result.right_line = line;
                    result.right_color = color;
                }
                result.valid = true;
                stamp = stamp.min(at);
            }
        }
        let stamp = if result.valid { stamp } else { 0 };
        (result, stamp)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::service::Model;
    fn state(front: Front) -> State {
        let mut state = State::new(
            Default::default(),
            ["bsd", "road"].map(|s| Model {
                path: s.to_string(),
                loaded: false,
                error: String::new(),
            }),
            1.,
        );
        state.set_front(front);
        state.front_models([front.road, front.obstacles]);
        state.cameras[1].last_frame = 1.;
        state.cameras[1].error.clear();
        state
    }
    fn packet(s: &State, ns: u64) -> serde_json::Value {
        serde_json::from_slice(&crate::wire::compact(&s.publication(1., ns).unwrap()).unwrap())
            .unwrap()
    }
    #[test]
    fn bsd_only_does_not_request_either_road_model() {
        let opts =
            Front::read(|k| matches!(k, "ShareData" | "OnnxBsdEnabled" | "OnnxBsdComputeMode"));
        assert_eq!(opts, Front::default());
        let mut s = state(opts);
        assert!(!s.observe_front(None, Recognition::default(), 1, 2));
        assert!(!s.observe_front(
            Some(ResultData::failed(String::new())),
            Recognition::default(),
            1,
            2
        ));
        for key in ["CcncLaneMarkingDisplay", "CcncAutoLaneChangeBlock"] {
            assert!(Front::read(|k| k == key).uses_ccnc());
        }
    }
    #[test]
    fn missing_obstacles_do_not_block_the_road_model() {
        let mut s = state(Front::read(|k| {
            matches!(k, "OnnxRoadEnabled" | "OnnxObstacleEnabled")
        }));
        s.front_models([true, false]);
        assert!(!s.models[1].loaded);
        let mut lane = ResultData::failed(String::new());
        lane.valid = true;
        lane.left_line = 1;
        assert!(s.observe_front(Some(lane), Recognition::default(), 10, 11));
        assert!(s.lane_fresh(1., 500_000_010));
        assert!(!s.lane_fresh(1., 500_000_011));
        assert_eq!(packet(&s, 11)["lane"]["leftLine"], 1);
        assert_eq!(packet(&s, 500_000_011)["lane"]["leftLine"], -1);
        s.front_models([false, true]);
        assert!(!s.lane_fresh(1., 11));
    }
    #[test]
    fn retired_blue_option_cannot_mask_the_enabled_front_classifier() {
        let f = Front::read(|k| matches!(k, "CcncBlueLaneDisplay" | "OnnxRoadEnabled"));
        assert!(f.road && !f.uses_ccnc());
    }
    #[test]
    fn confirmed_sides_expire_independently_and_never_echo_to_car_state() {
        let mut s = state(Front::read(|k| {
            k == "CcncLaneMarkingDisplay" || k == "OnnxRoadEnabled"
        }));
        let m = Marking::from_labels("solid", "white").unwrap();
        s.ccnc = [Some((m, 500_000_000)), Some((m, 750_000_000))];
        let (a, _) = s.displayed_lane(1., 1_000_000_001);
        assert_eq!((a.left_line, a.right_line), (-1, 1));
        assert!(!s.displayed_lane(1., 1_250_000_001).0.valid);
        assert_eq!(packet(&s, 1_000_000_000)["lane"]["valid"], false);
        let status: serde_json::Value = serde_json::from_slice(
            &crate::wire::compact(&s.status(1., 1_000_000_001).unwrap()).unwrap(),
        )
        .unwrap();
        assert_eq!(status["ccncLane"], true);
        assert_eq!(status["lane"]["result"]["rightLine"], 1);
        assert_eq!(status["roadEnabled"], true);
        assert_eq!(status["obstacleEnabled"], false);
    }
    #[test]
    fn obstacle_only_does_not_refresh_stop_or_expired_lane() {
        let mut s = state(Front::read(|_| true));
        let road = Recognition {
            stop_line: true,
            ..Recognition::default()
        };
        let object = Recognition {
            vehicles: vec![crate::lane::Obstacle {
                class: 11,
                score: 0.9,
                bbox: [0.; 4],
            }],
            ..Recognition::default()
        };
        assert!(s.observe_front(Some(ResultData::failed(String::new())), road, 1, 2));
        assert!(s.observe_front(None, object, 2_000_000_000, 2_000_000_001));
        let v = packet(&s, 2_000_000_002);
        assert_eq!(v["recog"]["obstaclesValid"], true);
        assert_eq!(v["recog"]["vehicles"][0]["class"], 11);
        assert_eq!(v["recog"]["stopLine"], false);
        assert_eq!(v["recog"]["valid"], false);
        assert_eq!(
            packet(&s, 5_000_000_001)["recog"]["vehicles"],
            serde_json::json!([])
        );
        assert!(!s.observe_front(None, Recognition::default(), 3, 4));
        let old = s.compute_generation;
        s.set_front(Front::default());
        assert_ne!(old, s.compute_generation);
        assert_eq!((s.obstacle_updated, s.recognition_updated), (0, 0));
        assert!(s.recognition.vehicles.is_empty());
    }
}
