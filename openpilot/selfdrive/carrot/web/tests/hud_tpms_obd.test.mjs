// Drive HUD tire badge: the OBD dongle's 4 tires (psi .1 + degC) and EV battery lines, CAN TPMS otherwise (unchanged).
// joongyu01 12-12: every HUD zone stays visible on small screens (the whole HUD scales down; the clock is off).
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";

import { deriveVehicleHudPayload } from "../src/features/drive/contents/vision/hud/data_bridge.js";
import { createTpmsBadge } from "../src/features/drive/contents/vision/hud/widgets/tpms_badge.js";

const read = (path) => readFileSync(new URL(path, import.meta.url), "utf8").replace(/\r\n/g, "\n");

class FakeNode {
  constructor(name) { this.nodeName = name; this.attrs = {}; this.children = []; this.textContent = ""; this.style = {}; }
  setAttribute(k, v) { this.attrs[k] = String(v); }
  getAttribute(k) { return k in this.attrs ? this.attrs[k] : null; }
  append(...cs) { this.children.push(...cs); }
  appendChild(c) { this.children.push(c); return c; }
}
const doc = { createElementNS: (_ns, name) => new FakeNode(name), createElement: (name) => new FakeNode(name) };

const tires = (...pairs) => pairs.map(([pressurePsi, temperatureC]) => ({ pressurePsi, temperatureC }));
const OBD = { connected: true, tires: tires([40.6, 16], [40.2, 15], [40.6, 17], [39.8, 16]), battTempMax: "10.0",
  packVoltage: "742.4", packPower: "12.6", availDischargePower: "277.0", availChargePower: "147.0" };
const CAN = { tpms: { fl: 41, fr: 40, rl: 41, rr: 40 } };

test("OBD tires win over CAN TPMS, with decimals and temperatures", () => {
  const { tpms } = deriveVehicleHudPayload({ carState: CAN, obdData: OBD });
  assert.deepEqual(tpms, { fl: 40.6, fr: 40.2, rl: 40.6, rr: 39.8, temp: [16, 15, 17, 16], batt: 10, volt: 742.4, power: 12.6,
    limitOut: 277, limitIn: 147, obd: true });
});

test("pack voltage and power: text keeps unknowns out, 0 kW and regen stay, tires not required", () => {
  const tp = (extra) => deriveVehicleHudPayload({ carState: CAN, obdData: { ...OBD, ...extra } }).tpms;
  assert.equal(tp({ packVoltage: "nan" }).volt, null);
  assert.equal(tp({ packVoltage: "0.0" }).volt, null);  // 0 V is no reading
  assert.equal(tp({ packPower: "0.0" }).power, 0);
  assert.equal(tp({ packPower: "-5.4" }).power, -5.4);
  const noTires = tp({ tires: [], battTempMax: "nan" });
  assert.deepEqual([noTires.fl, noTires.volt, noTires.power, noTires.obd], [null, 742.4, 12.6, true]);
});

test("battery temperature only when the text carries a number (\"nan\" = not an EV / not read)", () => {
  const batt = (battTempMax) => deriveVehicleHudPayload({ carState: CAN, obdData: { ...OBD, battTempMax } }).tpms.batt;
  assert.equal(batt("nan"), null);
  assert.equal(batt(""), null);
  assert.equal(batt("0.0"), 0);  // a real 0 degC stays visible
  assert.equal(batt("-3.0"), -3);
});

test("no usable OBD read falls back to the car's TPMS", () => {
  for (const obdData of [null, { ...OBD, connected: false }, { connected: true, tires: [] },
    { connected: true, tires: tires([0, 0], [0, 0], [0, 0], [0, 0]) }]) {  // NaN is encoded as 0 on the wire
    assert.deepEqual(deriveVehicleHudPayload({ carState: CAN, obdData }).tpms, { fl: 41, fr: 40, rl: 41, rr: 40 });
  }
});

test("badge: OBD 2x2 grid psi + degC, CAN layout integers without temperatures", () => {
  const badge = createTpmsBadge(doc);
  const [car, fl, fr, rl, rr, tfl, tfr, trl, trr, batt, volt, power, limitOut, limitIn] = badge.el.children;
  badge.update({ tpms: { fl: 40.6, fr: 40.2, rl: 30.4, rr: 39.8, temp: [16, 15, 17, 16], batt: 10, volt: 742.4, power: -5.4,
    limitOut: 277, limitIn: 147, obd: true } });
  assert.equal(batt.textContent, "BAT 10°");
  assert.deepEqual([volt.textContent, power.textContent], ["742V", "-5kW"]);
  assert.deepEqual([limitOut.textContent, limitIn.textContent], ["277kW", "-147kW"]);  // owner 12-12: both on mobile
  assert.deepEqual([limitOut, limitIn, power].map((n) => n.getAttribute("fill")), ["#00dc5a", "#ffa03c", "#ffa03c"]);
  assert.equal(badge.el.getAttribute("viewBox"), "0 -54 80 122");  // V/kW, limits, BAT, then the grid
  assert.deepEqual([volt, power, limitOut, limitIn, batt].map((n) => n.getAttribute("y")), ["-45", "-45", "-27", "-27", "-9"]);
  badge.update({ tpms: { fl: 40.6, fr: 40.2, rl: 30.4, rr: 39.8, temp: [16, 15, 17, 16], batt: 10, volt: 742.4, power: -5.4,
    obd: true } });
  assert.deepEqual([limitOut.textContent, limitIn.textContent], ["", ""]);  // no limits read: the line goes away
  assert.equal(badge.el.getAttribute("viewBox"), "0 -36 80 104");
  assert.deepEqual([volt.getAttribute("y"), batt.getAttribute("y")], ["-27", "-9"]);
  assert.equal(tfl.getAttribute("fill"), "#ffffff");  // tire group white
  assert.equal(car.style.display, "none");
  assert.deepEqual([fl, fr, rl, rr].map((n) => n.textContent), ["40.6", "40.2", "30.4", "39.8"]);
  assert.deepEqual([tfl, tfr, trl, trr].map((n) => n.textContent), ["16°", "15°", "17°", "16°"]);
  assert.equal(rl.getAttribute("fill"), "#de4840");  // below 31 psi
  assert.equal(fl.getAttribute("x"), "20");
  badge.update({ tpms: { fl: 41, fr: 40, rl: 41, rr: 40 } });
  assert.equal(car.style.display, "");
  assert.deepEqual([fl, fr, rl, rr].map((n) => n.textContent), ["41", "40", "41", "40"]);
  assert.equal(tfl.style.display, "none");
  assert.equal(batt.style.display, "none");
  assert.deepEqual([volt.textContent, power.textContent], ["", ""]);
  assert.equal(badge.el.getAttribute("viewBox"), "0 0 80 68");
  assert.equal(fl.getAttribute("x"), "10");
});

test("OBD: missing values are not drawn and nothing at all hides the badge; CAN keeps --", () => {
  const badge = createTpmsBadge(doc);
  const [, fl, fr, rl, rr, tfl, tfr] = badge.el.children;
  badge.update({ tpms: { fl: 40.6, fr: null, rl: 40.6, rr: 39.8, temp: [16, null, 17, 16], obd: true } });
  assert.equal(fr.textContent, "");
  assert.equal(tfr.textContent, "");  // no "--", and a null temp is not 0°
  assert.equal(tfl.textContent, "16°");
  assert.equal(badge.el.style.display, "");
  badge.update({ tpms: { obd: true } });
  assert.equal(badge.el.style.display, "none");
  assert.deepEqual([fl, fr, rl, rr].map((n) => n.textContent), ["", "", "", ""]);
  badge.update({ tpms: null });  // CAN TPMS path as before
  assert.equal(badge.el.style.display, "");
  assert.deepEqual([fl, fr, rl, rr].map((n) => n.textContent), ["--", "--", "--", "--"]);
  assert.equal(fl.getAttribute("fill"), "#96a0ac");  // COLORS.muted
});

test("small screens scale the whole HUD instead of hiding zones; no clock", async () => {
  const { HUD_FIT_SIZE, hudScale, applyHudScale } = await import("../src/features/drive/contents/vision/hud/layout.js");
  assert.deepEqual({ ...HUD_FIT_SIZE }, { width: 480, height: 270 });  // smallest size where every zone fits (12-12)
  assert.equal(hudScale(350, 197), 350 / 480);  // the tighter side wins
  assert.equal(hudScale(960, 540), 1);
  const root = { style: {}, parentElement: { clientWidth: 350, clientHeight: 197 } };
  const vars = { "--carrot-viewport-width": "300px", "--carrot-viewport-height": "169px" };
  const target = { getComputedStyle: () => ({ getPropertyValue: (name) => vars[name] || "" }) };
  assert.equal(applyHudScale(root, target), 0.625);
  assert.deepEqual(root.style, { width: "480px", height: "270.4px", transformOrigin: "0 0", transform: "scale(0.625)" });
  vars["--carrot-viewport-width"] = "960px"; vars["--carrot-viewport-height"] = "540px";
  assert.equal(applyHudScale(root, target), 1);
  assert.deepEqual(root.style, { width: "", height: "", transformOrigin: "", transform: "" });
  const css = read("../src/features/drive/contents/vision/hud/style.js");
  assert.doesNotMatch(css, /data-shed|@container chud/);
  assert.match(css, /\.chud-clock\{display:none\}/);
  assert.doesNotMatch(read("../src/features/drive/contents/vision/hud/layout.js"), /applyHudDegradation|apply\("p\d"\)/);
});

test("no fuel gauge; accel/steer top-right, the tire badge alone at the bottom-right edge", () => {
  const index = read("../src/features/drive/contents/vision/hud/index.js");
  assert.match(index, /const zoneTR = el\(doc, "div", \{ class: "chud-zone chud-zone--tr" \}, \[\n\s+el\(doc, "div", \{ class: "chud-gauge-column" \}, \[accel\.el\]\),\n\s+el\(doc, "div", \{ class: "chud-gauge-column" \}, \[steer\.el, def\.el\]\),/);
  assert.match(index, /const zoneBR = el\(doc, "div", \{ class: "chud-zone chud-zone--br" \}, \[tpms\.el\]\);/);
  assert.doesNotMatch(index, /label: "fuel"/);
  assert.match(read("../src/features/drive/contents/vision/hud/style.js"), /\.chud-zone--br\{right:0;bottom:0;/);
});

test("obdData reaches the drive HUD stream and goes stale after 5 s", () => {
  const compact = read("../js/realtime/vision_compact.js");
  assert.match(compact, /"longitudinalPlan", "obdData",\n {2}\];/);
  assert.match(compact, /\[22, \["obdData", \[\n\s+\["connected", "bool"\],\n\s+\["tires", "structlist", \[\["pressurePsi", "f32"\], \["temperatureC", "f32"\]\]\],\n\s+\["battTempMax", "text"\],\n\s+\["packVoltage", "text"\],\n\s+\["packPower", "text"\],\n\s+\["availDischargePower", "text"\],\n\s+\["availChargePower", "text"\],/);
  assert.match(read("../index.html"), /vision_compact\.js\?v=032/);
  const python = read("../../realtime/compact_state.py");
  assert.match(python, /"obdData": \(22, \(\n\s+\("connected", "bool"\),\n\s+\("tires", \("struct_list", OBD_TIRE_SCHEMA\)\),\n\s+\("battTempMax", "text"\),.*\n\s+\("packVoltage", "text"\),\n\s+\("packPower", "text"\),.*\n\s+\("availDischargePower", "text"\),.*\n\s+\("availChargePower", "text"\),/);
  assert.match(python, /OBD_TIRE_SCHEMA = \(\n\s+\("pressurePsi", "f32"\),\n\s+\("temperatureC", "f32"\),/);
  const raw = read("../js/realtime/vision_raw.js");
  assert.match(raw, /const obdFresh = Date\.now\(\) - \(RAW_STATE_UPDATED_AT\.obdData \|\| 0\) < 5000;/);
});
