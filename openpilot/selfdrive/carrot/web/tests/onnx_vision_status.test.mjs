import assert from "node:assert/strict";
import test from "node:test";
import { readFileSync } from "node:fs";
import { BSD_SETTING_NAMES, LANE_SETTING_NAMES, diagnosticsRows } from "../src/features/settings/extensions/onnx_vision/panel.js";

import {
  ONNX_VISION_STATE,
  normalizeOnnxVisionStatus,
} from "../src/features/settings/extensions/onnx_vision/model.js";

test("advanced BSD rows follow the catalogue and exclude the legacy compute selector", () => {
  const catalogue = JSON.parse(readFileSync(new URL("../../../carrot_settings.json", import.meta.url), "utf8"));
  const names = catalogue.params.filter((item) => item.detail_parent === "ShareData" && item.detail_section === "bsd")
    .map((item) => item.name);
  assert.deepEqual(BSD_SETTING_NAMES, names);
  assert.deepEqual(names.slice(0, 3), ["OnnxBsdEnabled", "OnnxBsdComputeMode", "OnnxBsdCpuFallback"]);
  assert.ok(!names.includes("OnnxComputeMode"));
});

test("ONNX status stays quiet while the existing ShareData toggle is off", () => {
  const status = normalizeOnnxVisionStatus({ model: { loaded: true } }, { enabled: false });
  assert.equal(status.state, ONNX_VISION_STATE.DISABLED);
  assert.equal(status.service, null);
});

test("ONNX status presents ready models, lanes, BSD gate, and performance", () => {
  const status = normalizeOnnxVisionStatus({
    model: { loaded: true },
    camera: { available: true },
    configuredSides: ["left", "right"],
    gate: { active: true, side: "left" },
    inference: { fps: 3.4, latencyMs: 31.2 },
    lane: {
      loaded: true,
      cameraAvailable: true,
      resultFresh: true,
      result: { leftLine: 1, rightLine: 0 },
      inference: { fps: 2.5, latencyMs: 42.8 },
    },
  }, { enabled: true });

  assert.equal(status.state, ONNX_VISION_STATE.READY);
  assert.equal(status.lane.left.line, "solid");
  assert.equal(status.lane.right.line, "dashed");
  assert.equal(status.lane.fps, 2.5);
  assert.equal(status.bsd.active, true);
  assert.equal(status.bsd.side, "left");
  assert.equal(status.bsd.configured, true);
});

test("ONNX status distinguishes startup, unavailable service, and a camera wait", () => {
  const starting = normalizeOnnxVisionStatus({}, { enabled: true, loading: true });
  const unavailable = normalizeOnnxVisionStatus({}, { enabled: true, error: new Error("unavailable") });
  const waiting = normalizeOnnxVisionStatus({
    model: { loaded: true },
    camera: { available: false },
    lane: { loaded: true, cameraAvailable: false },
  }, { enabled: true });

  assert.equal(starting.state, ONNX_VISION_STATE.STARTING);
  assert.equal(unavailable.state, ONNX_VISION_STATE.UNAVAILABLE);
  assert.equal(waiting.state, ONNX_VISION_STATE.WAITING);
});

test("ONNX status preserves confidence, gate, camera, and diagnostic values", () => {
  const status = normalizeOnnxVisionStatus({
    model: { loaded: true, path: "/model.onnx" },
    camera: { available: true, lastFrameAgeSeconds: 0.2 },
    configuredSides: ["right"],
    gate: { active: false, side: "right", reason: "target lane width below 3.0 m", laneWidth: 2.8 },
    vehicleSide: { right: { valid: true, active: true, confidence: 0.91 } },
    inference: { fps: 4, latencyMs: 21, threadCpuMs: 18, count: 12 },
    lane: {
      loaded: true,
      cameraAvailable: true,
      resultFresh: true,
      result: { leftLine: 0, rightLine: 1, leftConf: 0.77, rightConf: 0.83, candidatesCount: 4 },
      inference: { fps: 2.5, latencyMs: 43, threadCpuMs: 39, count: 8 },
    },
  }, { enabled: true });

  assert.equal(status.lane.left.confidence, 0.77);
  assert.equal(status.lane.candidates, 4);
  assert.equal(status.bsd.right.confidence, 0.91);
  assert.equal(status.bsd.gateReason, "target lane width below 3.0 m");
  assert.equal(status.service.bsdModelPath, "/model.onnx");
});


test("lane-only operation ignores disabled BSD model and camera but preserves lane failures", () => {
  const payload = {
    bsdEnabled: false,
    model: { loaded: false, error: "disabled by OnnxBsdEnabled" },
    camera: { available: false },
    gate: { active: true },
    vehicleSide: { left: { valid: true, active: true, confidence: 0.9 } },
    lane: { loaded: true, cameraAvailable: true },
  };
  const status = normalizeOnnxVisionStatus(payload, { enabled: true });
  assert.equal(status.state, ONNX_VISION_STATE.READY);
  assert.equal(status.service.modelsReady, true);
  assert.equal(status.service.bsdModelReady, false);
  assert.equal(status.bsd.enabled, false);
  assert.equal(status.bsd.active, false);
  assert.equal(status.bsd.left.valid, false);
  assert.equal(status.bsd.left.active, false);
  assert.equal(status.bsd.left.confidence, 0);
  payload.lane.cameraAvailable = false;
  assert.equal(normalizeOnnxVisionStatus(payload, { enabled: true }).state, ONNX_VISION_STATE.WAITING);
  payload.lane.loaded = false;
  assert.equal(normalizeOnnxVisionStatus(payload, { enabled: true }).state, ONNX_VISION_STATE.ATTENTION);
  payload.lane = { loaded: true, cameraAvailable: true };
  payload.bsdEnabled = true;
  assert.equal(normalizeOnnxVisionStatus(payload, { enabled: true }).state, ONNX_VISION_STATE.ATTENTION);
});


test("front toggles are opt-in and listed in the advanced panel", () => {
  const catalogue = JSON.parse(readFileSync(new URL("../../../carrot_settings.json", import.meta.url), "utf8"));
  const rows = catalogue.params.filter((item) => item.detail_parent === "ShareData" &&
    item.detail_section === "lane" && item.name !== "OnnxComputeMode");
  assert.deepEqual(LANE_SETTING_NAMES, rows.map((item) => item.name));
  assert.deepEqual(LANE_SETTING_NAMES.slice(0, 2), ["OnnxRoadEnabled", "OnnxObstacleEnabled"]);
  for (const row of rows.slice(0, 2)) {
    assert.deepEqual([row.control, row.min, row.max, row.default], ["toggle", 0, 1, 0]);
  }
});

test("CCNC, BSD and idle service do not require the disabled front recognizer", () => {
  for (const ccncLane of [true, false]) {
    for (const bsdEnabled of [true, false]) {
      const payload = {
        roadEnabled: false, obstacleEnabled: false, ccncLane, bsdEnabled,
        model: { loaded: bsdEnabled }, camera: { available: bsdEnabled },
        lane: { loaded: false, cameraAvailable: false, error: "inactive", cameraError: "inactive",
          resultFresh: true, result: { leftLine: 1, leftConf: 0.85 } },
      };
      const status = normalizeOnnxVisionStatus(payload, { enabled: true });
      assert.equal(status.state, ONNX_VISION_STATE.READY);
      assert.equal(status.lane.left.line, ccncLane ? "solid" : "unknown");
      assert.equal(status.lane.left.confidence, ccncLane ? 0.85 : 0);
      const rows = Object.fromEntries(diagnosticsRows(status));
      assert.equal(rows["Front model"], "Off");
      assert.equal(rows["Road camera"], "Off");
      assert.equal(rows["BSD model"], bsdEnabled ? "Ready" : "Off");
      assert.equal(rows["Wide camera"], bsdEnabled ? "Ready" : "Off");
      if (bsdEnabled) {
        payload.camera.available = false;
        assert.equal(normalizeOnnxVisionStatus(payload, { enabled: true }).state, ONNX_VISION_STATE.WAITING);
        payload.model.loaded = false;
        assert.equal(normalizeOnnxVisionStatus(payload, { enabled: true }).state, ONNX_VISION_STATE.ATTENTION);
      }
    }
  }
});

test("each selected front feature requires front readiness even when CCNC provides lanes", () => {
  for (const [roadEnabled, obstacleEnabled] of [[true, false], [false, true], [true, true]]) {
    for (const ccncLane of [true, false]) {
      const payload = { roadEnabled, obstacleEnabled, ccncLane, bsdEnabled: false, lane: {} };
      const read = () => normalizeOnnxVisionStatus(payload, { enabled: true });
      assert.equal(read().state, ONNX_VISION_STATE.ATTENTION);
      payload.lane.loaded = true;
      assert.equal(read().state, ONNX_VISION_STATE.WAITING);
      payload.lane.cameraAvailable = true;
      assert.equal(read().state, ONNX_VISION_STATE.READY);
      assert.equal(read().lane.enabled, ccncLane || roadEnabled);
      assert.equal(read().lane.fresh, false);
    }
  }
});
