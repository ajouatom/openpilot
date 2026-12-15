use super::{rounded, State};
use crate::{
    vision::Side,
    wire::{fields, object},
};
use openpilot_logging::{Fields, Value};

fn age(now: f64, received: f64) -> Value {
    if received == 0.0 {
        Value::Null
    } else {
        Value::Float(now - received)
    }
}

impl State {
    pub fn status(&self, now: f64, nanos: u64) -> Result<Fields, std::num::ParseFloatError> {
        let model = &self.models[0];
        let camera = &self.cameras[0];
        let road = &self.cameras[1];
        let configured: Vec<_> = [
            (&self.config.poly_left, "left"),
            (&self.config.poly_right, "right"),
        ]
        .into_iter()
        .filter(|(points, _)| points.len() >= 3)
        .map(|(_, name)| Value::Text(name.to_owned()))
        .collect();
        let sides = object([
            ("left", self.side_status(Side::Left, now, nanos)),
            ("right", self.side_status(Side::Right, now, nanos)),
        ]);
        let mut inference = self.inference_status(0, now)?;
        inference.insert(
            "updatedMonoTimeNanos".to_owned(),
            Value::Integer(i128::from(self.blindspot_updated)),
        );
        let disabled_gate = crate::vision::Gate {
            active: false,
            side: None,
            reason: if self.bsd_mode == crate::compute::BsdMode::Off {
                "visual BSD is disabled"
            } else {
                "waiting for Jetson auxiliary inference"
            },
            lane_width: 0.0,
            eligible_sides: Vec::new(),
            lane_widths: [0.0; 2],
        };
        let gate = if self.bsd_target().is_some() {
            &self.gate
        } else {
            &disabled_gate
        };
        let (lane, stamp) = self.displayed_lane(now, nanos);
        let mut status = fields([
            ("roadEnabled", Value::Bool(self.front.road)),
            ("roadModelLoaded", Value::Bool(self.front_loaded[0])),
            ("obstacleModelLoaded", Value::Bool(self.front_loaded[1])),
            ("obstacleEnabled", Value::Bool(self.front.obstacles)),
            ("ccncLane", Value::Bool(self.front.uses_ccnc())),
            (
                "bsdEnabled",
                Value::Bool(self.bsd_mode != crate::compute::BsdMode::Off),
            ),
            (
                "bsdComputeMode",
                Value::Integer(match self.bsd_mode {
                    crate::compute::BsdMode::Off => 0,
                    crate::compute::BsdMode::Jetson { .. } => 1,
                    crate::compute::BsdMode::Cpu => 2,
                }),
            ),
            (
                "bsdCpuFallback",
                Value::Bool(matches!(
                    self.bsd_mode,
                    crate::compute::BsdMode::Jetson { cpu_on_busy: true }
                )),
            ),
            ("bsdJetsonConnected", Value::Bool(self.bsd_epoch.is_some())),
            ("standalone", Value::Bool(false)),
            ("integrated", Value::Bool(true)),
            (
                "model",
                object([
                    ("path", Value::Text(model.path.clone())),
                    ("loaded", Value::Bool(model.loaded)),
                    ("error", Value::Text(model.error.clone())),
                ]),
            ),
            ("configured", Value::Bool(true)),
            ("configuredSides", Value::Array(configured)),
            (
                "gate",
                object([
                    ("active", Value::Bool(gate.active)),
                    (
                        "side",
                        Value::Text(gate.side.map_or("", Side::name).to_owned()),
                    ),
                    ("reason", Value::Text(gate.reason.to_owned())),
                    ("laneWidth", Value::Float(gate.lane_width)),
                    (
                        "eligibleSides",
                        Value::Array(
                            gate.eligible_sides
                                .iter()
                                .map(|side| Value::Text(side.name().to_owned()))
                                .collect(),
                        ),
                    ),
                    (
                        "laneWidths",
                        object([
                            ("left", Value::Float(gate.lane_widths[0])),
                            ("right", Value::Float(gate.lane_widths[1])),
                        ]),
                    ),
                ]),
            ),
            ("threshold", Value::Float(self.settings.threshold)),
            (
                "smoothingSeconds",
                Value::Float(self.settings.smoothing_seconds),
            ),
            (
                "baseIntervalSeconds",
                Value::Float(self.settings.base_interval_seconds),
            ),
            (
                "camera",
                object([
                    ("available", Value::Bool(camera.available(now))),
                    ("error", Value::Text(camera.error.clone())),
                    ("lastFrameAgeSeconds", age(now, camera.last_frame)),
                ]),
            ),
            ("imageSide", sides.clone()),
            ("vehicleSide", sides),
            ("inference", Value::Object(inference)),
            (
                "lastInferenceAgeSeconds",
                age(now, self.metrics[0].last_inference),
            ),
            (
                "lane",
                object([
                    (
                        "enabled",
                        Value::Bool(self.front.road || self.front.uses_ccnc()),
                    ),
                    ("loaded", Value::Bool(self.models[1].loaded)),
                    ("error", Value::Text(self.models[1].error.clone())),
                    ("threshold", Value::Float(self.settings.lane_threshold)),
                    (
                        "intervalSeconds",
                        Value::Float(self.settings.lane_interval_seconds),
                    ),
                    ("cameraAvailable", Value::Bool(road.available(now))),
                    ("cameraError", Value::Text(road.error.clone())),
                    ("lastFrameAgeSeconds", age(now, road.last_frame)),
                    ("resultFresh", Value::Bool(lane.valid)),
                    ("result", Self::lane_status(&lane, stamp)),
                    ("inference", Value::Object(self.inference_status(1, now)?)),
                ]),
            ),
        ]);
        if !self.recognition_status.is_null() {
            let mut recognizer =
                Value::from_json(self.recognition_status.clone()).unwrap_or(Value::Null);
            if let Value::Object(fields) = &mut recognizer {
                fields.insert("lastResult".into(), self.recognition_value(nanos));
            }
            status.insert("recognizer".into(), recognizer);
        }
        // Preserve the original default CPU status shape. GPU status is additive.
        if self.compute_mode != crate::compute::ComputeMode::Cpu {
            status.insert(
                "computeMode".into(),
                Value::Integer(i128::from(self.compute_mode.value())),
            );
            status.insert(
                "compute".into(),
                object([
                    (
                        "road",
                        self.compute_status[1]
                            .clone()
                            .map_or(Value::Null, Value::Object),
                    ),
                    (
                        "wide",
                        self.compute_status[0]
                            .clone()
                            .map_or(Value::Null, Value::Object),
                    ),
                ]),
            );
        }
        Ok(status)
    }

    fn side_status(&self, side: Side, now: f64, nanos: u64) -> Value {
        let valid = self.side_valid(side, now, nanos);
        object([
            ("valid", Value::Bool(valid)),
            (
                "updatedMonoTimeNanos",
                Value::Integer(i128::from(self.blindspot_side_updated[side.index()])),
            ),
            (
                "active",
                Value::Bool(valid && self.blindspot_active[side.index()]),
            ),
            (
                "confidence",
                Value::Float(if valid {
                    self.sides[side.index()].confidence
                } else {
                    0.0
                }),
            ),
        ])
    }

    fn inference_status(
        &self,
        stream: usize,
        now: f64,
    ) -> Result<Fields, std::num::ParseFloatError> {
        let metrics = &self.metrics[stream];
        let age = if metrics.last_inference == 0.0 {
            Value::Null
        } else {
            Value::Float(rounded(now - metrics.last_inference, 2)?)
        };
        Ok(fields([
            ("latencyMs", Value::Float(rounded(metrics.latency_ms, 1)?)),
            (
                "threadCpuMs",
                Value::Float(rounded(metrics.thread_cpu_ms, 1)?),
            ),
            ("fps", Value::Float(metrics.fps)),
            ("count", Value::Integer(i128::from(metrics.count))),
            ("lastAgeSeconds", age),
        ]))
    }

    fn lane_status(lane: &crate::lane::ResultData, stamp: u64) -> Value {
        object([
            ("leftLine", Value::Integer(i128::from(lane.left_line))),
            ("rightLine", Value::Integer(i128::from(lane.right_line))),
            ("leftColor", Value::Integer(i128::from(lane.left_color))),
            ("rightColor", Value::Integer(i128::from(lane.right_color))),
            ("leftConf", Value::Float(lane.left_conf)),
            ("rightConf", Value::Float(lane.right_conf)),
            (
                "candidatesCount",
                Value::Integer(i128::from(lane.candidates_count)),
            ),
            ("valid", Value::Bool(lane.valid)),
            ("error", Value::Text(lane.error.clone())),
            ("updatedMonoTimeNanos", Value::Integer(i128::from(stamp))),
        ])
    }

    pub fn publication(&self, now: f64, nanos: u64) -> Result<Fields, std::num::ParseFloatError> {
        let valid_sides: Vec<_> = [Side::Left, Side::Right]
            .into_iter()
            .filter(|&side| self.side_valid(side, now, nanos))
            .collect();
        let side = self
            .gate
            .side
            .filter(|side| valid_sides.contains(side))
            .or_else(|| valid_sides.first().copied());
        // Never copy shared display data into the lane control channel.
        let lane = if self.lane_fresh(now, nanos) {
            self.lane.clone()
        } else {
            crate::lane::ResultData::failed(String::new())
        };
        let recognition = self.recognition_value(nanos);
        Ok(fields([
            ("type", Value::Text("xiaogeVision".to_owned())),
            ("version", Value::Integer(1)),
            (
                "lane",
                object([
                    ("leftLine", Value::Integer(i128::from(lane.left_line))),
                    ("rightLine", Value::Integer(i128::from(lane.right_line))),
                    // 0 unknown, 1 white, 2 yellow, 3 blue (recognizer only).
                    ("leftColor", Value::Integer(i128::from(lane.left_color))),
                    ("rightColor", Value::Integer(i128::from(lane.right_color))),
                    ("valid", Value::Bool(lane.valid)),
                    (
                        "latencyMs",
                        Value::Float(rounded(self.metrics[1].latency_ms, 1)?),
                    ),
                    (
                        "receivedMonoTimeNanos",
                        Value::Integer(i128::from(if self.lane_updated == 0 {
                            nanos
                        } else {
                            self.lane_updated
                        })),
                    ),
                ]),
            ),
            (
                "blindspot",
                object([
                    (
                        "left",
                        Value::Bool(
                            self.side_valid(Side::Left, now, nanos) && self.blindspot_active[0],
                        ),
                    ),
                    (
                        "right",
                        Value::Bool(
                            self.side_valid(Side::Right, now, nanos) && self.blindspot_active[1],
                        ),
                    ),
                    ("valid", Value::Bool(side.is_some())),
                    (
                        "validSides",
                        Value::Array(
                            valid_sides
                                .iter()
                                .map(|side| Value::Text(side.name().to_owned()))
                                .collect(),
                        ),
                    ),
                    (
                        "receivedMonoTimeNanosBySide",
                        object([
                            (
                                "left",
                                Value::Integer(i128::from(self.blindspot_side_updated[0])),
                            ),
                            (
                                "right",
                                Value::Integer(i128::from(self.blindspot_side_updated[1])),
                            ),
                        ]),
                    ),
                    ("side", Value::Text(side.map_or("", Side::name).to_owned())),
                    (
                        "receivedMonoTimeNanos",
                        Value::Integer(i128::from(if self.blindspot_updated == 0 {
                            nanos
                        } else {
                            self.blindspot_updated
                        })),
                    ),
                ]),
            ),
            ("recog", recognition),
        ]))
    }

    /// The carrot recognizer's last result: stop line, crosswalk, obstacles
    /// (report only), valid while under 1.5 s old.
    fn recognition_value(&self, nanos: u64) -> Value {
        // Only a road observation can renew the stop line and crosswalk.
        let fresh = self.front.road
            && crate::vision::fresh(self.recognition_updated, nanos, super::front::ROAD_AGE);
        let objects = self.front.obstacles
            && crate::vision::fresh(self.obstacle_updated, nanos, super::front::OBSTACLE_AGE);
        let mut result = if fresh {
            self.recognition.clone()
        } else {
            crate::lane::Recognition::default()
        };
        if objects && !fresh {
            result.obstacles = self.recognition.obstacles.clone();
            result.vehicles = self.recognition.vehicles.clone();
            result.obstacle_ms = self.recognition.obstacle_ms;
        } else if !objects {
            result.vehicles.clear();
            result.obstacles.clear();
            result.obstacle_ms = 0.;
        }
        let mut value = serde_json::to_value(&result)
            .ok()
            .and_then(|value| Value::from_json(value).ok())
            .unwrap_or(Value::Null);
        if let Value::Object(fields) = &mut value {
            fields.insert("valid".into(), Value::Bool(fresh));
            fields.insert("obstaclesValid".into(), Value::Bool(objects));
            fields.insert(
                "obstacleMonoTimeNanos".into(),
                Value::Integer(self.obstacle_updated.into()),
            );
            fields.insert(
                "receivedMonoTimeNanos".into(),
                Value::Integer(i128::from(self.recognition_updated)),
            );
        }
        value
    }
}
