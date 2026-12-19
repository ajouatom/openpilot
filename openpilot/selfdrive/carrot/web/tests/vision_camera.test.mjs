import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";
import vm from "node:vm";

import { createVisionArActivationGate } from "../src/features/drive/contents/vision/ar/activation_gate.js";
import {
  VISION_CONNECTION_ABORT_CODE,
  VisionConnectionAbortError,
  createVisionConnectionTransactionManager,
} from "../src/features/drive/contents/vision/index.js";

const [stateSource, rtcSource] = await Promise.all(
  ["vision_state.js", "vision_rtc.js"].map((file) =>
    readFile(new URL(`../js/realtime/${file}`, import.meta.url), "utf8")),
);

function cameraHarness(storage = new Map(), answerCamera) {
  const window = Object.assign(new EventTarget(), {
    localStorage: {
      getItem: (key) => storage.get(key),
      setItem: (key, value) => storage.set(key, value),
      removeItem: (key) => storage.delete(key),
    },
    getWebSettingByKey: () => true,
    DriveVisionConnectionTransactions: {
      create: createVisionConnectionTransactionManager,
      abortCode: VISION_CONNECTION_ABORT_CODE,
      AbortError: VisionConnectionAbortError,
    },
  });
  const peers = [];
  const requests = [];
  class Peer {
    iceGatheringState = "complete";
    constructor() { peers.push(this); }
    createDataChannel() { return { close() {} }; }
    addTransceiver() {}
    async createOffer() { return { type: "offer", sdp: "offer" }; }
    async setLocalDescription(offer) { this.localDescription = offer; }
    async setRemoteDescription(answer) { this.remoteDescription = answer; }
    close() { this.closed = true; }
  }

  const timers = new Map();
  const video = { play: async () => {}, readyState: 0, videoWidth: 0, videoHeight: 0 };
  const context = vm.createContext({
    window,
    document: { getElementById: (id) => id === "carrotRoadVideo" ? video : null },
    CustomEvent,
    getUIText: (_key, fallback) => fallback,
    shouldRunCarrotVisionRealtime: () => true,
    isCarrotPageVisible: () => true,
    requestCarrotVisionRender() {},
    RTCPeerConnection: Peer,
    setTimeout: (callback, delay) => { timers.set(callback, delay); return callback; },
    clearTimeout: (callback) => timers.delete(callback),
    AbortController,
    fetch: async (url, options) => {
      assert.equal(url, "/stream");
      requests.push(JSON.parse(options.body));
      return { ok: true, text: async () => JSON.stringify({ sdp: "answer", camera: answerCamera }) };
    },
  });
  vm.runInContext(stateSource, context);
  vm.runInContext(rtcSource, context);
  return { window, camera: window.CarrotVisionCamera, peers, requests, timers, video };
}

test("a browser override is restored and can follow the device default again", () => {
  const storage = new Map();
  const { camera } = cameraHarness(storage);
  assert.equal(camera.selected(), "road");

  camera.setDefault("1");
  assert.equal(camera.selected(), "wideRoad");
  camera.select("road");
  assert.equal(cameraHarness(storage).camera.override(), "road");
  assert.equal(camera.selected(), "road");

  camera.select("wideRoad");
  assert.equal(cameraHarness(storage).camera.override(), "wideRoad");
  assert.equal(camera.selected(), "wideRoad");

  camera.select("");
  assert.equal(camera.selected(), "wideRoad");
  assert.equal(cameraHarness(storage).camera.override(), null);
});

test("the driver camera is not offered, also not from an old saved choice or default 2", () => {
  const storage = new Map([["carrot_vision_camera", "driver"]]);
  const { camera } = cameraHarness(storage);
  assert.equal(camera.override(), null);
  assert.equal(camera.selected(), "road");
  camera.setDefault("2");
  assert.equal(camera.selected(), "road");
  camera.select("driver");
  assert.equal(camera.override(), null);
  assert.equal(camera.selected(), "road");
});

test("road and wide selection replace the peer and send one camera with a stable owner ID", async () => {
  const { window, camera, peers, requests } = cameraHarness();
  await window.CarrotVisionRtc.connectOnce();
  camera.select("wideRoad");
  await window.CarrotVisionRtc.connectOnce({ force: true });
  camera.select("road");
  await window.CarrotVisionRtc.connectOnce({ force: true });
  camera.select("wideRoad");
  await window.CarrotVisionRtc.connectOnce({ force: true });

  assert.deepEqual(requests.map(({ cameras }) => cameras), [["road"], ["wideRoad"], ["road"], ["wideRoad"]]);
  assert.equal(new Set(requests.map(({ device_id }) => device_id)).size, 1);
  assert.equal(new Set(requests.map(({ attempt_id }) => attempt_id)).size, 4);
  assert.deepEqual(peers.map((peer) => Boolean(peer.closed)), [true, true, true, false]);
  assert.equal(peers[3].remoteDescription.sdp, "answer");
});

test("road projection and AR return only after the selected road frame is presented", () => {
  const { window, camera } = cameraHarness();
  let created = 0;
  let destroyed = 0;
  const gate = createVisionArActivationGate({
    target: window,
    createRuntime: () => {
      created += 1;
      return { destroy: () => { destroyed += 1; } };
    },
  });
  assert.equal(gate.activateVision(), true);

  camera.select("wideRoad");
  assert.equal(camera.canProjectRoad(), false);
  assert.equal(destroyed, 1);
  camera.notePresented("wideRoad");
  assert.equal(camera.canProjectRoad(), false);
  assert.equal(camera.canProjectRoad(true), true);

  camera.select("road");
  camera.notePresented("wideRoad");
  assert.equal(camera.canProjectRoad(), false);
  assert.equal(created, 1);
  camera.notePresented("road");
  assert.equal(camera.canProjectRoad(), true);
  assert.equal(created, 2);
  gate.destroy();
});

test("rapid road to wide to road replacement waits for a fresh road frame", () => {
  const { camera } = cameraHarness();
  camera.select("wideRoad");
  camera.select("road");
  camera.notePresented("wideRoad");
  assert.equal(camera.canProjectRoad(), false);
  camera.notePresented("road");
  assert.equal(camera.canProjectRoad(), true);
});

test("a missing wide source negotiates road once without changing the saved camera", async () => {
  const storage = new Map();
  const { window, camera, requests, peers } = cameraHarness(storage, "road");
  camera.select("wideRoad");
  await window.CarrotVisionRtc.connectOnce();
  assert.equal(requests.length, 1);
  assert.equal(peers[0].__carrotCamera, "road");
  assert.equal(camera.selected(), "road");
  assert.equal(camera.override(), "road");
  assert.equal(cameraHarness(storage).camera.selected(), "wideRoad");
  camera.notePresented("wideRoad");
  assert.equal(camera.canProjectRoad(), false);
  camera.notePresented("road");
  assert.equal(camera.canProjectRoad(), true);
  camera.select("wideRoad");
  assert.equal(camera.selected(), "wideRoad");
});

test("a connected wide track without video retries the road camera", async () => {
  const { window, camera, peers, timers, video, requests } = cameraHarness();
  camera.setDefault("1");
  await window.CarrotVisionRtc.connectOnce();
  const peer = peers[0];
  peer.connectionState = "connected";
  const track = Object.assign(new EventTarget(), { kind: "video", readyState: "live" });
  await peer.ontrack({ track, streams: [{ getVideoTracks: () => [track] }] });
  const timeout = [...timers].find(([, delay]) => delay === 6000);
  assert.ok(timeout);
  timeout[0]();
  assert.equal(camera.selected(), "road");
  assert.equal(camera.canProjectRoad(), false);
  await window.CarrotVisionRtc.connectOnce({ force: true });
  assert.deepEqual(requests.map((request) => request.cameras), [["wideRoad"], ["road"]]);
  assert.equal(video.srcObject, null);
  camera.select("");
  assert.equal(camera.selected(), "wideRoad");
  camera.setDefault("invalid");
  assert.equal(camera.selected(), "road");
});

test("device camera setting matches the persistent Params registry", async () => {
  const [source, registry] = await Promise.all([
    readFile(new URL("../../../carrot_settings.json", import.meta.url), "utf8"),
    readFile(new URL("../../../../common/params_keys.h", import.meta.url), "utf8"),
  ]);
  const { params, menu } = JSON.parse(source);
  const camera = params.find(({ name }) => name === "CarrotVisionCamera");
  assert.equal(camera.control, "select");
  assert.deepEqual([camera.min, camera.max, camera.default, camera.unit], [0, 1, 0, 1]);
  assert.deepEqual(Object.values(camera.options).map((labels) => labels.length), [2, 2, 2]);
  assert.match(JSON.stringify(menu), /"CarrotVisionCamera"/);
  assert.match(registry, /\{"CarrotVisionCamera", \{PERSISTENT, INT, "0"\}\}/);
  assert.match(registry, /\{"CarrotVisionStreamCamera", \{CLEAR_ON_MANAGER_START \| CLEAR_ON_OFFROAD_TRANSITION, STRING\}\}/);
});
