"use strict";

import { svg, setText } from "../dom.js";
import { COLORS } from "../tokens.js";

const LOW_PRESSURE_PSI = 31;
const TEMP_COLOR = "#fac775"; // amber, same as the C4 tire temperature
const BATT_COLOR = "#69d6f2"; // cyan, same as the C4 battery temperature
const REGEN_COLOR = "#00dc5a"; // negative kW (regen), same green as the C4
// OBD dongle mode (owner 12-12): 2x2 grid in the same 80x68 box, psi with one decimal over degC, no car outline.
const OBD_CELLS = { fl: [20, 14], fr: [60, 14], rl: [20, 46], rr: [60, 46] };

export function createTpmsBadge(doc) {
  const root = svg(doc, "svg", {
    class: "chud-tpms", viewBox: "0 0 80 68", role: "img", "aria-label": "Tire pressure",
  });
  const carX = 32.5;
  const carY = 17;
  const car = svg(doc, "g", { class: "chud-tpms-car" }, [
    svg(doc, "rect", { x: carX, y: carY, width: 15, height: 34, rx: 5 }),
    svg(doc, "rect", { x: carX + 3, y: carY + 5, width: 9, height: 10, rx: 3 }),
    svg(doc, "rect", { x: 30, y: 22, width: 3, height: 8, rx: 1.2 }),
    svg(doc, "rect", { x: 47, y: 22, width: 3, height: 8, rx: 1.2 }),
    svg(doc, "rect", { x: 30, y: 38, width: 3, height: 8, rx: 1.2 }),
    svg(doc, "rect", { x: 47, y: 38, width: 3, height: 8, rx: 1.2 }),
  ]);
  const positions = {
    fl: [10, 20],
    fr: [70, 20],
    rl: [10, 48],
    rr: [70, 48],
  };
  const values = Object.fromEntries(Object.entries(positions).map(([key, [x, y]]) => [
    key,
    svg(doc, "text", {
      class: "chud-tpms-value", x, y, "font-size": 16,
      "text-anchor": "middle", "dominant-baseline": "central",
    }),
  ]));
  const temps = Object.fromEntries(Object.entries(OBD_CELLS).map(([key, [x, y]]) => [
    key,
    svg(doc, "text", {
      class: "chud-tpms-value", x, y: y + 15, "font-size": 10, fill: TEMP_COLOR,
      "text-anchor": "middle", "dominant-baseline": "central",
    }),
  ]));
  // EV battery (BMS max) under the grid; the box grows to 80x84 only while it is shown
  const batt = svg(doc, "text", {
    class: "chud-tpms-value", x: 40, y: 77, "font-size": 11, fill: BATT_COLOR,
    "text-anchor": "middle", "dominant-baseline": "central",
  });
  // EV pack voltage and power (kW, + driving / - regen) on a line above the grid (owner 12-12); drawn at negative y so
  // the grid keeps its coordinates and the viewBox just grows upward while the line is shown
  const top = (x) => svg(doc, "text", {
    class: "chud-tpms-value", x, y: -9, "font-size": 11, fill: COLORS.white,
    "text-anchor": "middle", "dominant-baseline": "central",
  });
  const volt = top(20);
  const power = top(60);
  root.append(car, values.fl, values.fr, values.rl, values.rr, temps.fl, temps.fr, temps.rl, temps.rr, batt, volt, power);

  function update(data = {}) {
    const tpms = data.tpms && typeof data.tpms === "object" ? data.tpms : {};
    const obd = tpms.obd === true;
    car.style.display = obd ? "none" : "";
    const battTemp = obd ? Number(tpms.batt) : NaN;
    const showBatt = tpms.batt != null && Number.isFinite(battTemp);
    batt.style.display = showBatt ? "" : "none";
    setText(batt, showBatt ? `BAT ${Math.round(battTemp)}°` : "");
    const voltage = obd && tpms.volt != null ? Number(tpms.volt) : NaN;
    const kw = obd && tpms.power != null ? Number(tpms.power) : NaN;
    setText(volt, Number.isFinite(voltage) ? `${Math.round(voltage)}V` : "");
    setText(power, Number.isFinite(kw) ? `${Math.round(kw)}kW` : "");
    power.setAttribute("fill", kw < 0 ? REGEN_COLOR : COLORS.white);
    const topLine = Number.isFinite(voltage) || Number.isFinite(kw) ? 18 : 0;
    root.setAttribute("viewBox", `0 ${-topLine} 80 ${68 + (showBatt ? 16 : 0) + topLine}`);
    // owner 12-12: a value that is not there is not drawn (no "--"); no tire at all hides the whole badge
    let anyTire = false;
    Object.entries(values).forEach(([key, text], i) => {
      const [x, y] = obd ? OBD_CELLS[key] : positions[key];
      text.setAttribute("x", x);
      text.setAttribute("y", y);
      text.setAttribute("font-size", obd ? 14 : 16);
      const raw = tpms[key];
      const pressure = raw == null ? NaN : Number(raw);
      const valid = Number.isFinite(pressure) && pressure >= 5 && pressure <= 100;
      anyTire ||= valid;
      text.setAttribute("fill", pressure < LOW_PRESSURE_PSI ? COLORS.limit : COLORS.white);
      setText(text, valid ? (obd ? pressure.toFixed(1) : Math.round(pressure)) : "");
      const rawTemp = obd ? tpms.temp?.[i] : null;
      const temp = rawTemp == null ? NaN : Number(rawTemp);
      temps[key].style.display = obd ? "" : "none";
      setText(temps[key], valid && Number.isFinite(temp) ? `${Math.round(temp)}°` : "");
    });
    root.style.display = anyTire || showBatt || topLine ? "" : "none";
  }

  return { el: root, update };
}
