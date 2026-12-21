"use strict";

import { svg, setText } from "../dom.js";
import { COLORS } from "../tokens.js";

const LOW_PRESSURE_PSI = 31;
// owner 12-12, same as the C4 column: battery group (V, kW, battery temperature) green, tire group white, low tire red
const BATTERY_COLOR = "#00dc5a";
const CHARGE_COLOR = "#ffa03c";  // owner 12-12: charging (regen kW, available charge power) orange, the C4's colour
const TEMP_COLOR = COLORS.white;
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
  // EV battery lines above the tire grid: "742V 13kW", "277kW -147kW" (BMS available discharge green / charge orange;
  // owner 12-12: both on mobile, the C4 shows the one in use), then "BAT 10°". Drawn at negative y so the grid keeps its
  // coordinates and the viewBox only grows upward, one 18-unit line each.
  const line = (x) => svg(doc, "text", {
    class: "chud-tpms-value", x, y: -9, "font-size": 11, fill: BATTERY_COLOR,
    "text-anchor": "middle", "dominant-baseline": "central",
  });
  const batt = line(40);
  const volt = line(20);
  const power = line(60);  // kW, + driving / - regen
  const limitOut = line(20);
  const limitIn = line(60);
  limitIn.setAttribute("fill", CHARGE_COLOR);
  root.append(car, values.fl, values.fr, values.rl, values.rr, temps.fl, temps.fr, temps.rl, temps.rr, batt, volt, power,
    limitOut, limitIn);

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
    power.setAttribute("fill", Math.round(kw) < 0 ? CHARGE_COLOR : BATTERY_COLOR);  // same rounding as the text
    const showPack = Number.isFinite(voltage) || Number.isFinite(kw);
    const out = obd && tpms.limitOut != null ? Number(tpms.limitOut) : NaN;
    const inp = obd && tpms.limitIn != null ? Number(tpms.limitIn) : NaN;
    const showLimits = Number.isFinite(out) || Number.isFinite(inp);
    setText(limitOut, Number.isFinite(out) ? `${Math.round(out)}kW` : "");
    setText(limitIn, Number.isFinite(inp) ? `-${Math.round(inp)}kW` : "");  // minus like the regen kW / the C4
    // stack the shown lines upward from the grid: the last one at y -9, each earlier one 18 higher
    const shown = [[volt, showPack], [limitOut, showLimits], [batt, showBatt]].filter(([, on]) => on);
    shown.forEach(([node], i) => node.setAttribute("y", -9 - 18 * (shown.length - 1 - i)));
    if (showPack) power.setAttribute("y", volt.getAttribute("y"));
    if (showLimits) limitIn.setAttribute("y", limitOut.getAttribute("y"));
    const topLine = 18 * shown.length;
    root.setAttribute("viewBox", `0 ${-topLine} 80 ${68 + topLine}`);
    // OBD (owner 12-12): a value that is not there is not drawn (no "--"); nothing at all hides the whole badge.
    // CAN TPMS keeps its "--" and muted colour.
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
      if (obd) {
        text.setAttribute("fill", pressure < LOW_PRESSURE_PSI ? COLORS.limit : COLORS.white);  // tire group white
        setText(text, valid ? pressure.toFixed(1) : "");
      } else {
        text.setAttribute("fill", !valid ? COLORS.muted : pressure < LOW_PRESSURE_PSI ? COLORS.limit : COLORS.white);
        setText(text, valid ? Math.round(pressure) : "--");
      }
      const rawTemp = obd ? tpms.temp?.[i] : null;
      const temp = rawTemp == null ? NaN : Number(rawTemp);
      temps[key].style.display = obd ? "" : "none";
      setText(temps[key], valid && Number.isFinite(temp) ? `${Math.round(temp)}°` : "");
    });
    root.style.display = !obd || anyTire || showBatt || topLine ? "" : "none";
  }

  return { el: root, update };
}
