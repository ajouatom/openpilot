// Conversion is confined to the editor. Profiles, history and API values stay raw.
export const DISPLAY_UNITS = Object.freeze({
  raw: "", speedKph: "km/h", speedSelected: "km/h", distanceCm: "cm", distanceM: "m",
  timeSec: "s", timeMs: "ms", timeMin: "min", percent: "%", degree: "deg",
});

export function isMetricValue(value) {
  return value == null || ![false, 0, "0", "false", "False"].includes(value);
}

export function settingUnits(item = {}, metric = true) {
  const type = item.display_unit || "raw";
  let unit = DISPLAY_UNITS[type] || "";
  let scale = 1;
  let precision = 4;
  if (!metric) {
    if (type === "speedKph") { unit = "mph"; scale = 1 / 1.609344; precision = 2; }
    if (type === "speedSelected") unit = "mph"; // Already interpreted in the selected speed unit by cruise.py.
    if (type === "distanceCm") { unit = "ft"; scale = 1 / 30.48; }
    if (type === "distanceM") {
      const miles = Math.max(Math.abs(Number(item.min)), Math.abs(Number(item.max))) >= 1609.344;
      unit = miles ? "mi" : "ft"; scale = miles ? 1 / 1609.344 : 1 / 0.3048; precision = miles ? 5 : 3;
    }
  }
  const sentinel = (value) => (item.unit_sentinels || []).includes(Number(value));
  const toDisplay = (value) => sentinel(value) ? Number(value) : Number(value) * scale;
  const toRaw = (value) => sentinel(value) ? Number(value) : Number(value) / scale;
  const number = (value) => scale === 1 ? String(value) : String(Number(toDisplay(value).toFixed(precision)));
  return Object.freeze({
    unit, scale, toDisplay, toRaw, number,
    step: unit === "mi" ? 0.01 : 1,
    format: (value) => sentinel(value) ? String(value) : `${number(value)}${unit}`,
  });
}
