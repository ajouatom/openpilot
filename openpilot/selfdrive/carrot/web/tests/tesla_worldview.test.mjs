import test from "node:test";
import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

import {
  decodeLaneTurnBits,
  extractTeslaHudModel,
  createDemoTeslaHudModel,
} from "../src/features/drive/contents/tesla_worldview/renderer.js";
import {
  TESLA_WORLDVIEW_CONTENT_ID,
} from "../src/features/drive/contents/tesla_worldview/content.js";
import {
  DRIVE_CONTENT_FACTORY_IDS,
} from "../src/features/drive/factory_catalog.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const catalogPath = path.join(here, "../src/features/drive/core/content_catalog.json");

test("tesla_worldview is registered in content catalog and factory catalog without altering defaults", () => {
  const catalog = JSON.parse(fs.readFileSync(catalogPath, "utf8"));
  assert.equal(catalog.defaults.primary, "vision");
  assert.equal(catalog.defaults.secondary, "navigation");
  const ids = catalog.contents.map((c) => c.id);
  assert.ok(ids.includes("vision"));
  assert.ok(ids.includes("navigation"));
  assert.ok(ids.includes("drive_insights"));
  assert.ok(ids.includes(TESLA_WORLDVIEW_CONTENT_ID));
  assert.ok(DRIVE_CONTENT_FACTORY_IDS.includes(TESLA_WORLDVIEW_CONTENT_ID));
});

test("decodeLaneTurnBits decodes Korean TMAP lane turn bitmasks", () => {
  assert.deepEqual(decodeLaneTurnBits(1), { left: true, straight: false, right: false });
  assert.deepEqual(decodeLaneTurnBits(2), { left: false, straight: true, right: false });
  assert.deepEqual(decodeLaneTurnBits(3), { left: true, straight: true, right: false });
  assert.deepEqual(decodeLaneTurnBits(4), { left: false, straight: false, right: true });
});

test("extractTeslaHudModel normalizes live CarrotDriveLiveStateProvider snapshot", () => {
  const model = extractTeslaHudModel({
    hudState: {
      carState: {
        vEgo: 20,
        vEgoCluster: 72,
        vCruiseCluster: 80,
        steeringAngleDeg: -12,
        fuelGauge: 45,
        brakeLights: false,
      },
      controlsState: { enabled: true, curvature: 0.002 },
      longitudinalPlan: { trafficState: 1, xStop: 18.5, tFollow: 1.5 },
      carrotMan: { xSpdLimit: 60, xSpdDist: 280 },
    },
    overlayState: {
      carrotNavi: {
        lane: { present: true, count: 4, available: [1, 3, 0, 0] },
        speed: { sdiPresent: true, sdiType: 0, sdiDistanceM: 280, sdiSpeedLimitKph: 60 },
        guidanceFirst: { present: true, distanceM: 350, turnType: 12, roadName: "강변북로" },
        route: { present: true, remainingDistanceM: 19900, remainingTimeSec: 1800 },
      },
      radarState: {
        leadOne: { status: true, dRel: 26, yRel: 0.1, vLead: 18 },
      },
    },
  }, { isMetric: true, lang: "ko" });

  assert.equal(model.hasLiveData, true);
  assert.equal(Math.round(model.speedDisp), 72);
  assert.equal(model.cruiseDisp, 80);
  assert.equal(model.engaged, true);
  assert.equal(model.light.red, true);
  assert.equal(model.roadLimitKph, 60);
  assert.equal(model.sdiDistM, 280);
  assert.equal(model.lanesBar.count, 4);
  assert.equal(model.tbt.distanceM, 350);
  assert.equal(model.eta.remainingDistanceM, 19900);
  assert.equal(model.vehicles.length, 1);
  assert.equal(model.vehicles[0].primary, true);
});

test("createDemoTeslaHudModel provides complete reference preview state", () => {
  const demo = createDemoTeslaHudModel({ clockOverride: "7:48" });
  assert.equal(demo.speedDisp, 0);
  assert.equal(demo.cruiseDisp, 80);
  assert.equal(demo.roadLimitKph, 60);
  assert.equal(demo.vehicles.length, 5);
});
