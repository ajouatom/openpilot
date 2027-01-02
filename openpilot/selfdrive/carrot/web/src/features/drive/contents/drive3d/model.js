// The 3D view's shared numbers: the scene's measures, smoothing, colours and the words made of numbers.
// From leehyuk1108/carrotpilot (branch WIP-FR, an openpilot fork under the MIT License), as most of this folder; without what only his Jetson tells.
//
// Lateral metres are to the right, forward metres from the comma camera.

// ---------- the scene ----------
export const EYE_M = 7, EGO_DEPTH = 13.2;      // the eye over the road and behind our rear bumper, in the design of a screen (layout.js)
export const REAR_M = -3.2;                    // our rear bumper from the camera in the car
export const SCENE_FAR_M = 130;
const FADE_FROM_M = 26;                        // cars are bright up to here, then softly gone toward the horizon
export const PATH_MIN_END_M = 9, PATH_FAR_M = 95;       // our way goes to where the model means to be, or under the car we follow
export const CAR_WIDTH_M = 1.86, CAR_HEIGHT_M = 1.44;
export const EDGE_OUT_M = 0.42;                // the road goes on a little past its last line
export const OPEN_SIDE_M = 3;                  // where its end is not known it is gone after this much more

const clamp01 = (v) => Math.max(0, Math.min(1, v));
export const smooth = (v, lo, hi) => { const t = clamp01((v - lo) / (hi - lo)); return t * t * (3 - 2 * t); };
export const sideFade = (vp, x) => smooth(Math.min(x - vp.left, vp.right - x), 0, vp.fade);
export const farFade = (forward) => (1 - clamp01((forward - FADE_FROM_M) / (SCENE_FAR_M - FADE_FROM_M))) ** 1.7;
export const ease = (dt, tau) => (dt <= 0 ? 0 : tau <= 0 ? 1 : 1 - Math.exp(-dt / tau));
export function approach(value, target, dt, seconds) {
  if (seconds <= 0) return target;
  const step = Math.max(0, dt) / seconds;
  return target > value ? Math.min(target, value + step) : Math.max(target, value - step);
}

// A model line is [[forward, lateral], ...] with forward ascending.
export function lateralAt(points, forward) {
  if (!points || !points.length) return null;
  if (forward <= points[0][0]) return points[0][1];
  for (let i = 1; i < points.length; i++) {
    const a = points[i - 1], b = points[i];
    if (b[0] >= forward) {
      const span = b[0] - a[0];
      return a[1] + (b[1] - a[1]) * (span <= 1e-6 ? 0 : (forward - a[0]) / span);
    }
  }
  return points[points.length - 1][1];
}
export function forwardSamples(start, end, stepFloor, stepScale) {
  const xs = [];
  let x = start;
  while (x <= end + 1e-6) { xs.push(x); x += Math.max(stepFloor, (x + 2) * stepScale); }
  if (xs[xs.length - 1] < end) xs.push(end);
  return xs;
}

/** The model's path up to where no car could follow it: when it means to stop, its last points jump metres to the side
 * within one. (Our tightest turn, 6 m, is 0.17 rad a metre, and there the camera, far before the rear axle, itself goes up
 * to 0.27 rad to the side.) */
export function steadyPath(points) {
  const out = [];
  let heading = 0;
  for (const p of points) {
    const last = out[out.length - 1];
    if (last) {
      const dx = p[0] - last[0], dy = p[1] - last[1], far = Math.hypot(dx, dy);
      if (far < 0.5) continue;
      const now = Math.atan2(dy, dx);
      if (Math.abs(now - heading) > (out.length > 1 ? 0.1 : 0.35) + 0.2 * far) break;
      heading = now;
    }
    out.push(p);
  }
  return out.length > 1 ? out : points.slice(0, 2);
}
const OFF_RAD = 0.7, OFF_LONG_M = 4, OFF_LEAST_M = 0.7, OFF_STANDING_M = 1;
/** Whether a path (steadyPath's) turns off to a side. How far ahead of us it ends says nothing of how long it is then: it may even come back.
 * (One that is short because we stop points up to 0.52 rad to a side on logs, standing.) */
export function turnsOff(points, standing = false) {
  let long = 0, off = 0;
  for (let i = 1; i < points.length; i++) {
    const dx = points[i][0] - points[i - 1][0], dy = points[i][1] - points[i - 1][1];
    const step = Math.hypot(dx, dy); long += step; if (Math.abs(Math.atan2(dy, dx)) > OFF_RAD) off += step;
  }
  return off >= (standing ? OFF_STANDING_M : OFF_LEAST_M) && long > OFF_LONG_M;
}
/** A path as far as it leads ahead: what comes back towards us, after more than a right angle, is left out, and what is `steep`er than that (metres
 * to a side for each one ahead). */
export function aheadOnly(points, steep = Infinity) {
  if (!turnsOff(points)) return points;
  let far = 1;
  for (let i = 2; i < points.length; i++) {
    const [x, y] = points[i], [x0, y0] = points[i - 1];
    if (Math.abs(y - y0) > steep * Math.max(x - x0, 1e-6)) break;
    if (x > points[far][0]) far = i;
  }
  return points.slice(0, far + 1);
}

// ---------- colours ----------
const rgb = (hex, a = 1) => [(hex >> 16) & 255, (hex >> 8) & 255, hex & 255, a];
/** As the page around it, dark. The road is as black as what is around it; its paint is duller than white words; where it ends there is a thin brown line. */
export const PALETTE = Object.freeze({
  bg0: rgb(0x040506), bg1: rgb(0x050607), fg: rgb(0xF4F5F6), fg2: rgb(0x9B9FA6), fg3: rgb(0x5C6067), accent: rgb(0x3B86FF), warn: rgb(0xFFB547), red: rgb(0xFF4D4F),
  line: rgb(0xFFFFFF, 0.13), pill: rgb(0x040506, 0.8), panel: rgb(0x18191C, 0.9), hint: rgb(0xFFFFFF, 0.055), alertIconText: rgb(0x07090D), signal: rgb(0x2BD66F), bsm: rgb(0xFF9858),
  road: rgb(0x080809), edge: rgb(0x3E3428, 0.37), kerb: rgb(0x3C3630), paint: { white: rgb(0xD6CABA), yellow: rgb(0xE0A416), blue: rgb(0x468CFF) },
  path: rgb(0x1296FF), pathFar: rgb(0x0876FA), car: [202, 184, 162, 0], lead: [214, 197, 175, 0], shadow: 0.75,
});
export function css(c, alpha = 1) {
  const a = Math.max(0, Math.min(1, c[3] * alpha));
  return `rgba(${c[0]},${c[1]},${c[2]},${Math.round(a * 1000) / 1000})`;
}

// ---------- turn signals, blind spot and alerts ----------
// carState tells that a signal is on, not when its lamp flashes: the view flashes on its own clock, from the moment a side comes on.
const SIGNAL_PERIOD_S = 0.8, SIGNAL_ON_S = 0.4, SIGNAL_RISE_S = 0.04, SIGNAL_FALL_S = 0.16;      // 75 flashes a minute; up quickly, dimmed a little slower
const SIGNAL_SHOW_S = 0.12, SIGNAL_HIDE_S = 0.3, GLOW_FADE_S = 0.35, ALERT_FADE_IN_S = 0.18, ALERT_FADE_OUT_S = 0.3, RESET_GAP_S = 1;
function signalLevel(elapsed) {
  const p = elapsed % SIGNAL_PERIOD_S;
  return p < SIGNAL_ON_S ? Math.min(1, p / SIGNAL_RISE_S) : Math.max(0, 1 - (p - SIGNAL_ON_S) / SIGNAL_FALL_S);
}
/** [left, right, hazard]: both signals at once are how the car tells of its hazard lights. */
export const signalSides = (s) => [!!s?.left, !!s?.right, !!s?.left && !!s?.right];

/** What comes and goes softly besides the road; update() once a drawn frame. input: { bsm: [left, right], signals: { left, right } | null, alert: { text1, text2, status } | null }. */
export class Soft {
  constructor() { this.t = null; this.bsm = [0, 0]; this.since = [null, null]; this.show = [0, 0]; this.lit = [0, 0]; this.hazard = 0; this.hazardOn = false; this.alert = null; this.alertShow = 0; }
  update({ bsm, signals, alert }, now) {
    const snap = this.t === null || now < this.t || now - this.t > RESET_GAP_S, dt = snap ? 0 : now - this.t, over = (v, on, seconds) => (snap ? Number(on) : approach(v, on ? 1 : 0, dt, seconds));
    this.t = now;
    this.bsm = this.bsm.map((v, i) => over(v, bsm[i], GLOW_FADE_S));
    const [left, right, hazard] = signalSides(signals), on = [left, right];
    // hazards flash both sides together, from the moment they came on
    if (hazard && !this.hazardOn) this.since = [now, now]; else if (!hazard && this.hazardOn) this.since = [null, null];
    this.hazardOn = hazard;
    for (let i = 0; i < 2; i++) {
      if (!on[i]) this.since[i] = null; else if (this.since[i] === null) this.since[i] = now;
      // let go mid-flash: the lamp dims as it would, not cut
      this.lit[i] = on[i] ? signalLevel(now - this.since[i]) : snap ? 0 : Math.max(0, this.lit[i] - dt / SIGNAL_FALL_S);
      this.show[i] = over(this.show[i], on[i], on[i] ? SIGNAL_SHOW_S : SIGNAL_HIDE_S);
    }
    this.hazard = over(this.hazard, hazard, hazard ? SIGNAL_SHOW_S : SIGNAL_HIDE_S);
    if (snap) this.alert = null;
    if (alert) { if (!this.alert) this.alertShow = snap ? 1 : 0; this.alert = alert; }
    if (this.alert) this.alertShow = approach(this.alertShow, alert ? 1 : 0, dt, alert ? ALERT_FADE_IN_S : ALERT_FADE_OUT_S);
    if (!alert && this.alertShow <= 0) this.alert = null;
    return { now, bsm: [...this.bsm], alert: this.alert, alertOpacity: this.alert ? this.alertShow : 0,
      signals: { left: { show: this.show[0], lit: this.lit[0] }, right: { show: this.show[1], lit: this.lit[1] }, hazard: this.hazard } };
  }
}

// ---------- numbers as words ----------
/** carrotMan.xTurnInfo as one of the arrows that are drawn. */
export const turnIcon = (info) => ({ 1: 'left', 3: 'left', 2: 'right', 4: 'right', 7: 'uturn' }[info] || 'straight');
/** The next maneuver that carrotMan has, or null. */
export function guidanceOf(cm) {
  if (!cm || !(cm.externalRouteActive || cm.activeCarrot >= 2) || !(cm.xTurnInfo > 0 && cm.xDistToTurn > 0)) return null;
  return { turnDistance: cm.xDistToTurn, turnInfo: cm.xTurnInfo, mainText: String(cm.szTBTMainText || '').trim(), goalDistance: Math.max(0, cm.nGoPosDist || 0), goalTime: Math.max(0, cm.nGoPosTime || 0) };
}
export function formatTurnDistance(m) {
  const metres = Math.round(Math.trunc(m) / 10) * 10;
  return metres >= 1000 ? [(m / 1000).toFixed(1), 'km'] : [String(metres), 'm'];
}
export const clock12 = (date) => `${date.getHours() % 12 || 12}:${String(date.getMinutes()).padStart(2, '0')}`;
export const wholeKph = (kph) => Math.round(Math.max(0, kph || 0));
