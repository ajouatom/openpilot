import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

import {
  CarrotHudDataBridge,
  createCruiseOverrideHold,
  deriveVehicleHudPayload,
  deriveCruiseOverride,
  isCruiseDisplayVisible,
  resolveLaneModeState,
  resolveCruiseKph,
  resolveTrafficState,
  vehicleHudSignature,
  withVehicleHudFields,
} from "../src/features/drive/contents/vision/hud/data_bridge.js";

const rawSource = readFileSync(new URL("../js/realtime/vision_raw.js", import.meta.url), "utf8");

test("navigation owner stays distinct from HDA deceleration across transport loss", () => {
  const state = { carState: { vCruise: 80 }, carrotMan: {
    naviOwner: "naver_v1", naviLifecycle: "guiding", remote: "",
    desiredSource: "hda", desiredSpeed: 40, decelProvider: "hda",
  }};
  const payload = deriveVehicleHudPayload(state);
  assert.equal(payload.navigationLabel, "NAVER");
  assert.equal(payload.cruiseOverride.label, "HDA cam");
  assert.equal(withVehicleHudFields({}, payload).navigationLabel, "NAVER");
  assert.notEqual(vehicleHudSignature(payload), vehicleHudSignature({ ...payload, navigationLabel: "TMAP" }));
  state.carrotMan.naviLifecycle = "idle";
  state.carrotMan.remote = "192.0.2.1";
  assert.equal(deriveVehicleHudPayload(state).navigationLabel, "");
});

// Cluster parity: carState.evModeValid & evModeActive drive the green EV telltale.
test("EV telltale requires both valid and active", () => {
  assert.equal(deriveVehicleHudPayload({ carState: { evModeValid: true, evModeActive: true } }).evActive, true);
  assert.equal(deriveVehicleHudPayload({ carState: { evModeValid: false, evModeActive: true } }).evActive, false);
  assert.equal(deriveVehicleHudPayload({ carState: { evModeValid: true, evModeActive: false } }).evActive, false);
  assert.equal(deriveVehicleHudPayload({}).evActive, false);
});

test("lane mode separates user request, planner result and final control", () => {
  assert.deepEqual(resolveLaneModeState({
    carState: { useLaneLineSpeed: 50 },
    lateralPlan: { useLaneLines: false },
    controlsState: { activeLaneLine: false },
  }), {
    requested: true,
    planned: false,
    controlled: false,
    pathActive: false,
    presentation: "armed",
  });
  assert.deepEqual(resolveLaneModeState({
    carState: { useLaneLineSpeed: 50 },
    lateralPlan: { useLaneLines: true },
    controlsState: { activeLaneLine: true },
  }), {
    requested: true,
    planned: true,
    controlled: true,
    pathActive: true,
    presentation: "active",
  });
  assert.equal(deriveVehicleHudPayload({}).activeLaneLine, null);
});

test("manual laneless request wins presentation while stale services settle", () => {
  const laneMode = resolveLaneModeState({
    carState: { useLaneLineSpeed: 0 },
    lateralPlan: { useLaneLines: true },
    controlsState: { activeLaneLine: true },
  });
  assert.equal(laneMode.presentation, "laneless");
  assert.equal(laneMode.pathActive, true, "road geometry keeps following the current planner sample");
});

test("traffic light keeps an active planner state when carrotMan carries zero", () => {
  assert.equal(resolveTrafficState({
    longitudinalPlan: { trafficState: 1 },
    carrotMan: { trafficState: 0 },
  }), 1);
  assert.equal(resolveTrafficState({
    longitudinalPlan: { trafficState: 2 },
    carrotMan: { trafficState: 0 },
  }), 2);
});

test("traffic light falls back to carrotMan and rejects unknown states", () => {
  assert.equal(resolveTrafficState({
    longitudinalPlan: { trafficState: 0 },
    carrotMan: { trafficState: 1 },
  }), 1);
  assert.equal(resolveTrafficState({ carrotMan: { trafficState: 2 } }), 2);
  assert.equal(resolveTrafficState({ longitudinalPlan: { trafficState: 9 } }), 0);
  assert.equal(deriveVehicleHudPayload({
    longitudinalPlan: { trafficState: 2 },
    carrotMan: { trafficState: 0 },
  }).trafficState, 2);
});

test("LFA activity follows carControl lateral actuation before engagement fallbacks", () => {
  assert.equal(deriveVehicleHudPayload({
    carControl: { latActive: false },
    selfdriveState: { enabled: true },
  }).lfaActive, false);
  assert.equal(deriveVehicleHudPayload({
    carControl: { latActive: true },
    selfdriveState: { enabled: false },
  }).lfaActive, true);
  assert.equal(deriveVehicleHudPayload({ selfdriveState: { enabled: true } }).lfaActive, true);
});

test("set speed skips zero and sentinel values before using cluster fallbacks", () => {
  assert.equal(resolveCruiseKph({
    carState: { vCruiseCluster: 0 },
    controlsState: { vCruiseCluster: 88 },
  }), 88);
  assert.equal(resolveCruiseKph({
    carState: { vCruiseCluster: 255, vCruise: 77 },
  }), 77);
  assert.equal(resolveCruiseKph({
    carState: { cruiseState: { available: true, speedCluster: 20 } },
  }), 72);
  assert.equal(resolveCruiseKph({
    carState: { cruiseState: { available: false, speedCluster: 20 } },
  }), null);
  assert.equal(resolveCruiseKph({
    carState: { vCruiseCluster: 88, cruiseState: { available: false } },
  }), null);
});

test("cruise display gate mirrors cluster enabled and paused states", () => {
  assert.equal(isCruiseDisplayVisible({
    carState: { vCruiseCluster: 88 },
    selfdriveState: { enabled: false },
  }), false);
  assert.equal(isCruiseDisplayVisible({
    carState: { vCruiseCluster: 88 },
    selfdriveState: { enabled: true },
  }), true);
  assert.equal(isCruiseDisplayVisible({ carState: { vCruiseCluster: 88 } }), true);
});

test("cruise override is null when cruise is off or sentinel", () => {
  assert.equal(deriveCruiseOverride({ carState: { vCruiseCluster: 0 }, carrotMan: { desiredSpeed: 40 } }), null);
  assert.equal(deriveCruiseOverride({ carState: { vCruiseCluster: 255 }, carrotMan: { desiredSpeed: 40 } }), null);
  assert.equal(deriveCruiseOverride({ carrotMan: { desiredSpeed: 40 } }), null);
});

test("external navigation override shows the actual orange reason", () => {
  const out = deriveCruiseOverride({
    carState: { vCruiseCluster: 88 },
    carrotMan: { desiredSpeed: 77, desiredSource: "cam" },
  });
  assert.deepEqual(out, { kph: 77, label: "cam", mode: 4 });
});

test("vehicle CAN navigation override shows the actual lavender reason", () => {
  const cases = { hda: "cam", hda_section: "section", hda_bump: "bump", school: "school" };
  for (const [desiredSource, label] of Object.entries(cases)) {
    const out = deriveCruiseOverride({
      carState: { vCruiseCluster: 88 },
      carrotMan: { desiredSpeed: 77, desiredSource },
    });
    assert.deepEqual(out, { kph: 77, label, mode: 3 });
  }
});

test("0x4BE vehicle navigation availability does not force an auxiliary speed", () => {
  const carrotMan = { vehicleNaviActive: true, vehicleNaviSpeed: 105 };
  assert.equal(deriveCruiseOverride({
    carState: { vCruiseCluster: 105 },
    selfdriveState: { enabled: false },
    carrotMan,
  }), null);
  assert.equal(deriveCruiseOverride({ carrotMan }), null);
  assert.equal(deriveCruiseOverride({ carrotMan: { ...carrotMan, vehicleNaviActive: false } }), null);
});

test("decel override falls back to 'apply' and truncates unknown sources", () => {
  assert.equal(deriveCruiseOverride({ carState: { vCruiseCluster: 88 }, carrotMan: { desiredSpeed: 70 } }).label, "apply");
  assert.equal(
    deriveCruiseOverride({ carState: { vCruiseCluster: 88 }, carrotMan: { desiredSpeed: 70, desiredSource: "unknownsource" } }).label,
    "unknowns", // cluster: normalized[:8]
  );
  // Already-suffixed sources are normalized to the actual reason.
  assert.equal(
    deriveCruiseOverride({ carState: { vCruiseCluster: 88 }, carrotMan: { desiredSpeed: 70, desiredSource: "route:v" } }).label,
    "ROUTE",
  );
});

test("eco override (green, mode 1) wins when cruiseTarget exceeds the set speed", () => {
  const out = deriveCruiseOverride({
    carState: { vCruiseCluster: 60 },
    longitudinalPlan: { cruiseTarget: 72 },
    carrotMan: { desiredSpeed: 50 },
  });
  assert.deepEqual(out, { kph: 72, label: "eco", mode: 1 });
});

test("no override when desiredSpeed is not below the set speed", () => {
  assert.equal(deriveCruiseOverride({ carState: { vCruiseCluster: 88 }, carrotMan: { desiredSpeed: 88 } }), null);
  assert.equal(deriveCruiseOverride({ carState: { vCruiseCluster: 88 }, carrotMan: { desiredSpeed: 95 } }), null);
});

test("orange external navigation reason survives a short live or replay sample gap", () => {
  const hold = createCruiseOverrideHold();
  const orange = { kph: 70, label: "cam", mode: 4 };
  assert.deepEqual(hold.update(orange, { clockMs: 1000, clockKey: "replay:a", active: true }), orange);
  assert.deepEqual(hold.update(null, { clockMs: 3499, clockKey: "replay:a", active: true }), orange);
  assert.equal(hold.update(null, { clockMs: 3501, clockKey: "replay:a", active: true }), null);
});

test("lavender vehicle navigation reason survives a short sample gap", () => {
  const hold = createCruiseOverrideHold();
  const lavender = { kph: 70, label: "bump", mode: 3 };
  assert.deepEqual(hold.update(lavender, { clockMs: 1000, clockKey: "live", active: true }), lavender);
  assert.deepEqual(hold.update(null, { clockMs: 3499, clockKey: "live", active: true }), lavender);
  assert.equal(hold.update(null, { clockMs: 3501, clockKey: "live", active: true }), null);
});

test("orange override hold resets on seek, source clock change, or cruise off", () => {
  const orange = { kph: 70, label: "gas", mode: 2 };

  const seek = createCruiseOverrideHold();
  seek.update(orange, { clockMs: 5000, clockKey: "replay:a", active: true });
  assert.equal(seek.update(null, { clockMs: 1000, clockKey: "replay:a", active: true }), null);

  const segment = createCruiseOverrideHold();
  segment.update(orange, { clockMs: 1000, clockKey: "replay:a", active: true });
  assert.equal(segment.update(null, { clockMs: 1100, clockKey: "replay:b", active: true }), null);

  const cruise = createCruiseOverrideHold();
  cruise.update(orange, { clockMs: 1000, clockKey: "live", active: true });
  assert.equal(cruise.update(null, { clockMs: 1100, clockKey: "live", active: false }), null);
});

test("eco override replaces orange immediately and is never held", () => {
  const hold = createCruiseOverrideHold();
  const orange = { kph: 70, label: "gas", mode: 2 };
  const eco = { kph: 95, label: "eco", mode: 1 };
  hold.update(orange, { clockMs: 1000, clockKey: "live", active: true });
  assert.deepEqual(hold.update(eco, { clockMs: 1100, clockKey: "live", active: true }), eco);
  assert.equal(hold.update(null, { clockMs: 1200, clockKey: "live", active: true }), null);
});

test("navigation deceleration sources distinguish external and vehicle CAN presentation", () => {
  const cases = {
    cam: ["cam", 4],
    section: ["section", 4],
    bump: ["bump", 4],
    police: ["police", 4],
    waze: ["waze", 4],
    road: ["road", 4],
    hda: ["cam", 3],
    hda_bump: ["bump", 3],
    school: ["school", 3],
    gas: ["gas", 2],
  };
  for (const [source, [label, mode]] of Object.entries(cases)) {
    assert.deepEqual(deriveCruiseOverride({
      carState: { vCruiseCluster: 88 },
      carrotMan: { desiredSpeed: 70, desiredSource: source },
    }), { kph: 70, label, mode }, source);
  }
});

function reason(desiredSource, fields = {}) {
  return deriveCruiseOverride({
    carState: { vCruiseCluster: 80 },
    carrotMan: { desiredSpeed: 45, desiredSource, ...fields },
  });
}

test("the limiting source distinguishes vision, map curvature, stock turns and ramps", () => {
  for (const [source, provider, label, mode] of [
    ["vturn", "vision", "VTURN", 2],
    [" VTURN:c ", "vision", "VTURN", 2],
    ["model", "none", "MODEL", 2],
    ["stock_turn", "stock_mapbox", "TURN", 3],
    ["turn:v", "hda", "TURN", 3],
    ["turn", "none", "TURN", 2],
    ["stock_ramp", "stock_mapbox", "RAMP", 3],
    ["hda_curve", "hda", "CURVE", 3],
    ["hda_ramp", "hda", "RAMP", 3],
    ["curve:v", "hda", "CURVE", 3],
    ["ramp:v", "hda", "RAMP", 3],
    ["route", "tmap_legacy", "ROUTE", 4],
    ["route:n", "naver_v1", "ROUTE", 4],
  ]) {
    const actual = reason(source, { decelProvider: provider, xTurnInfo: 1, atcType: "turn left" });
    assert.deepEqual(actual, { kph: 45, label, mode, currentOnly: true }, source);
  }
});

test("ATC only calls left and right turns TURN and never borrows the current turn for atc2", () => {
  for (const [xTurnInfo, label] of [[1, "TURN"], [2, "TURN"], [3, "FORK"], [4, "FORK"],
    [5, "ATC"], [6, "ATC"], [7, "UTURN"], [8, "ATC"], [-1, "ATC"]]) {
    assert.deepEqual(reason("atc", { xTurnInfo, atcType: "none", decelProvider: "naver_v1" }),
      { kph: 45, label, mode: 4, currentOnly: true });
  }
  assert.deepEqual(reason("hda_atc", { xTurnInfo: 3 }), { kph: 45, label: "FORK", mode: 3, currentOnly: true });
  assert.equal(reason("atc:n", { atcType: "turn left prepare" }).label, "TURN");
  assert.equal(reason("atc", { atcType: "atc right" }).label, "TURN");
  assert.equal(reason("atc", { atcType: "fork left canceled" }).label, "FORK");
  assert.equal(reason("atc", { atcType: "uturn prepare" }).label, "UTURN");
  assert.equal(reason("atc", { atcType: "merge left" }).label, "ATC");
  assert.equal(reason("atc", { xTurnInfo: 3, atcType: "turn left" }).label, "FORK");
  assert.equal(reason("atc2", { xTurnInfo: 1, atcType: "turn left" }).label, "ATC2");
});

test("live and replay replace same-speed maneuvers immediately and clear them on route loss", () => {
  for (const clockKey of ["live", "replay:1"]) {
    const hold = createCruiseOverrideHold();
    let clockMs = 0;
    let previous;
    for (const source of ["cam", "stock_turn", "vturn", "hda_curve", "hda_ramp"]) {
      const payload = withVehicleHudFields({}, { cruiseOverride: reason(source) });
      const signature = vehicleHudSignature(payload);
      assert.notEqual(signature, previous);
      previous = signature;
      assert.deepEqual(hold.update(payload.cruiseOverride, { clockMs: ++clockMs, clockKey }), reason(source));
    }
    assert.equal(hold.update(null, { clockMs: ++clockMs, clockKey }), null);
  }
});

test("cruise override is hidden while cluster cruise display is off", () => {
  assert.equal(deriveCruiseOverride({
    carState: { vCruiseCluster: 88 },
    selfdriveState: { enabled: false },
    carrotMan: { desiredSpeed: 70, desiredSource: "cam" },
  }), null);
});

test("final presentation payload retains cluster-only fields", () => {
  const payload = withVehicleHudFields(
    { vEgoKph: 52, gear: "D" },
    {
      evActive: true,
      activeLaneLine: false,
      laneModeRequested: true,
      laneModePlanned: false,
      cruiseOverride: { kph: 77, label: "cam:n", mode: 2 },
    },
  );
  assert.deepEqual(payload, {
    vEgoKph: 52,
    gear: "D",
    navigationLabel: "",
    navigationGuided: false,
    evActive: true,
    activeLaneLine: false,
    laneModeRequested: true,
    laneModePlanned: false,
    laneModePresentation: "armed",
    cruiseOverride: { kph: 77, label: "cam:n", mode: 2 },
    trafficState: 0,
    drivingMode: null,
  });
});

test("cluster-only changes produce distinct presentation signatures", () => {
  const base = { evActive: false, activeLaneLine: null, cruiseOverride: null };
  assert.notEqual(vehicleHudSignature(base), vehicleHudSignature({ ...base, evActive: true }));
  assert.notEqual(vehicleHudSignature(base), vehicleHudSignature({ ...base, activeLaneLine: false }));
  assert.notEqual(vehicleHudSignature(base), vehicleHudSignature({ ...base, laneModeRequested: true }));
  assert.notEqual(vehicleHudSignature(base), vehicleHudSignature({ ...base, laneModePlanned: true }));
  assert.notEqual(
    vehicleHudSignature(base),
    vehicleHudSignature({ ...base, cruiseOverride: { kph: 77, label: "cam:n", mode: 2 } }),
  );
  assert.notEqual(
    vehicleHudSignature(base),
    vehicleHudSignature({ ...base, drivingMode: 2 }),
  );
});

test("compact HUD expires only stale maneuvers on the live clock or the recorded sample clock", () => {
  let live = 1000;
  let replay = null;
  let hud, mini;
  const window = {
    CarrotHudDataBridge,
    CarrotVisionSetState() {},
    CarrotVisionCompact: { HUD_SERVICES: ["carState", "carrotMan"], AR_SERVICES: ["carrotNavi"] },
    CarrotVisionReplay: { status: () => replay },
    performance: { now: () => live },
    DriveVisionHudContent: { update(payload) { hud = payload; } },
    CarrotMiniHud: { update(model) { mini = model; } },
  };
  const context = vm.createContext({ window });
  vm.runInContext(readFileSync(new URL("../js/realtime/mini_hud_model.js", import.meta.url), "utf8"), context);
  vm.runInContext(rawSource, context);
  function tick(source, carrotManTimeMs) {
    const frames = [{ service: "carState", decoded: { vCruiseCluster: 80 } }];
    if (source) frames.push({ service: "carrotMan", decoded: {
      desiredSpeed: 45, desiredSource: source, nRoadLimitSpeed: 50, activeCarrot: 3,
    } });
    window.CarrotVisionRaw.applyCompactFrames(frames, { flushHud: true, render: false, carrotManTimeMs });
    assert.equal(hud.speedLimitKph, 50);
    assert.equal(mini.roadLimit, "50");
  }
  tick("vturn");
  assert.equal(hud.cruiseOverride.label, "VTURN");
  assert.equal(mini.temp.label, "VTURN");
  live += 999;
  tick();
  assert.equal(hud.cruiseOverride.label, "VTURN");
  live += 1;
  tick();
  assert.equal(hud.cruiseOverride, null);
  assert.equal(mini.temp.visible, false);
  tick("stock_turn");
  assert.equal(hud.cruiseOverride.label, "TURN");
  replay = { active: true, route: "a", segment: "1", currentTime: 1.001 };
  tick("vturn", 1001);
  assert.equal(mini.temp.label, "VTURN");
  assert.equal(hud.cruiseOverride.label, "VTURN");
  replay.currentTime = 8;
  tick("stock_turn", 6000);
  assert.equal(hud.cruiseOverride, null);
  tick("hda_curve", 7900);
  live += 30000;
  tick();
  assert.equal(hud.cruiseOverride.label, "CURVE");
  replay.currentTime = 9;
  tick();
  assert.equal(hud.cruiseOverride, null);
  tick("hda", 5000);
  assert.equal(hud.cruiseOverride.label, "cam");
  assert.equal(mini.temp.visible, true);

  tick("stock_turn", 9000);
  assert.equal(hud.cruiseOverride.label, "TURN");
  replay.currentTime = 0;
  window.CarrotVisionRaw.clearState({ render: false });
  window.CarrotVisionRaw.applyCompactFrames([], { render: false, flushHud: true, resetHud: true });
  assert.equal(hud.cruiseOverride, null);
  assert.equal(mini.temp.visible, false);
});

test("classic live and replay glue uses the shared fields and one lifecycle sink", () => {
  assert.match(rawSource, /CarrotHudDataBridge\?\.withVehicleHudFields\?\.\(basePayload,\s*j\)/);
  assert.match(rawSource, /CarrotHudDataBridge\?\.vehicleHudSignature\?\.\(payload\)/);
  assert.match(rawSource, /createCruiseOverrideHold\?\.\(\)/);
  assert.match(rawSource, /const trafficState = Number\(vehiclePayload\.trafficState\)/);
  assert.match(rawSource, /payload\.cruiseOverride = stabilizedHudCruiseOverride\(payload\.cruiseOverride,\s*payload,\s*clock\)/);
  assert.match(
    rawSource,
    /if \(window\.DriveVisionHudContent\?\.update\) window\.DriveVisionHudContent\.update\(payload\);[\s\S]*else window\.CarrotHudOverlay\?\.update\?\.\(payload\);/,
  );
});

test("maneuvers expire through live silence and replay gaps without another HUD sample", () => {
  let live = 0;
  let replay = null;
  let timer, hud, mini;
  const window = {
    CarrotHudDataBridge,
    CarrotVisionSetState() {},
    CarrotVisionCompact: { HUD_SERVICES: ["carState", "carrotMan"] },
    CarrotVisionReplay: { status: () => replay },
    performance: { now: () => live },
    setTimeout(fn, ms) { timer = { fn, ms }; return timer; },
    clearTimeout(id) { if (timer === id) timer = null; },
    DriveVisionHudContent: { update(payload) { hud = payload; } },
    CarrotMiniHud: { update(model) { mini = model; } },
    CarrotLiveRuntimeState: { services: { carrotMan: { desiredSource: "cam", desiredSpeed: 64 } } },
  };
  const context = vm.createContext({ window });
  vm.runInContext(readFileSync(new URL("../js/realtime/mini_hud_model.js", import.meta.url), "utf8"), context);
  vm.runInContext(rawSource, context);
  const raw = window.CarrotVisionRaw;
  const frames = [
    { service: "carState", decoded: { vCruiseCluster: 80 } },
    { service: "carrotMan", decoded: { desiredSpeed: 40, desiredSource: "vturn" } },
  ];
  raw.applyCompactFrames(frames, { flushHud: true, render: false });
  assert.equal(hud.cruiseOverride.label, "VTURN");
  assert.equal(timer?.ms, 1000);
  live = timer.ms;
  timer.fn();
  assert.equal(hud.cruiseOverride, null);
  assert.equal(mini.temp.visible, false);

  replay = { active: true, route: "a", segment: "1", currentTime: 5 };
  raw.clearState({ render: false });
  raw.applyCompactFrames(frames, { flushHud: true, render: false, carrotManTimeMs: 5000 });
  live += 10000;
  assert.equal(raw.expireReplayManeuver(5999), false);
  assert.equal(hud.cruiseOverride.label, "VTURN");
  assert.equal(raw.expireReplayManeuver(6000), true);
  assert.equal(hud.cruiseOverride, null);
  assert.equal(mini.temp.visible, false);
  assert.equal(raw.expireReplayManeuver(7000), false);

  raw.clearState({ render: false });
  raw.applyCompactFrames([], { resetHud: true, flushHud: true, render: false });
  assert.equal(mini.temp.visible, false, "an empty replay must not display a live camera limit");
});
