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
            reason: "visual BSD is disabled",
            lane_width: 0.0,
            eligible_sides: Vec::new(),
            lane_widths: [0.0; 2],
        };
        let gate = if self.bsd_enabled {
            &self.gate
        } else {
            &disabled_gate
        };
        let mut status = fields([
            ("bsdEnabled", Value::Bool(self.bsd_enabled)),
            ("recognizerEnabled", Value::Bool(self.recognizer_enabled)),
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
                    ("enabled", Value::Bool(true)),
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
                    ("resultFresh", Value::Bool(self.lane_fresh(now, nanos))),
                    ("result", self.lane_status()),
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
        if !self.light_status.is_null() {
            let mut light = Value::from_json(self.light_status.clone()).unwrap_or(Value::Null);
            if let Value::Object(fields) = &mut light {
                fields.insert("lastResult".into(), self.light_value(nanos));
            }
            status.insert("trafficLight".into(), light);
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

    fn lane_status(&self) -> Value {
        object([
            ("leftLine", Value::Integer(i128::from(self.lane.left_line))),
            (
                "rightLine",
                Value::Integer(i128::from(self.lane.right_line)),
            ),
            (
                "leftColor",
                Value::Integer(i128::from(self.lane.left_color)),
            ),
            (
                "rightColor",
                Value::Integer(i128::from(self.lane.right_color)),
            ),
            ("leftConf", Value::Float(self.lane.left_conf)),
            ("rightConf", Value::Float(self.lane.right_conf)),
            (
                "candidatesCount",
                Value::Integer(i128::from(self.lane.candidates_count)),
            ),
            ("valid", Value::Bool(self.lane.valid)),
            ("error", Value::Text(self.lane.error.clone())),
            (
                "updatedMonoTimeNanos",
                Value::Integer(i128::from(self.lane_updated)),
            ),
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
        let recognition = self.recognition_value(nanos);
        Ok(fields([
            ("type", Value::Text("xiaogeVision".to_owned())),
            ("version", Value::Integer(1)),
            (
                "lane",
                object([
                    ("leftLine", Value::Integer(i128::from(self.lane.left_line))),
                    (
                        "rightLine",
                        Value::Integer(i128::from(self.lane.right_line)),
                    ),
                    // 0 unknown, 1 white, 2 yellow, 3 blue (recognizer only).
                    (
                        "leftColor",
                        Value::Integer(i128::from(self.lane.left_color)),
                    ),
                    (
                        "rightColor",
                        Value::Integer(i128::from(self.lane.right_color)),
                    ),
                    ("valid", Value::Bool(self.lane_fresh(now, nanos))),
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
            ("light", self.light_value(nanos)),
        ]))
    }

    /// The NOO traffic light recognizer's last result, valid while under 1.5 s
    /// old; `receivedMonoTimeNanos` is when its frames were taken.
    fn light_value(&self, nanos: u64) -> Value {
        let fresh = self.light_updated != 0
            && crate::vision::fresh(self.light_updated, nanos, LIGHT_TIMEOUT_NS);
        let mut value = serde_json::to_value(&self.light)
            .ok()
            .and_then(|value| Value::from_json(value).ok())
            .unwrap_or(Value::Null);
        if let Value::Object(fields) = &mut value {
            fields.insert("valid".into(), Value::Bool(fresh));
            fields.insert(
                "receivedMonoTimeNanos".into(),
                Value::Integer(i128::from(self.light_updated)),
            );
        }
        value
    }

    /// The carrot recognizer's last result: stop line, crosswalk, obstacles
    /// (report only), valid while under 1.5 s old.
    fn recognition_value(&self, nanos: u64) -> Value {
        let fresh = crate::vision::fresh(self.recognition_updated, nanos, RECOGNITION_TIMEOUT_NS);
        let mut value = serde_json::to_value(&self.recognition)
            .ok()
            .and_then(|value| Value::from_json(value).ok())
            .unwrap_or(Value::Null);
        if let Value::Object(fields) = &mut value {
            fields.insert("valid".into(), Value::Bool(fresh));
            fields.insert(
                "receivedMonoTimeNanos".into(),
                Value::Integer(i128::from(self.recognition_updated)),
            );
        }
        value
    }
}

const RECOGNITION_TIMEOUT_NS: u64 = 1_500_000_000;
const LIGHT_TIMEOUT_NS: u64 = 1_500_000_000;
