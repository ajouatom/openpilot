// The traffic light we stop at: what longitudinalPlan says of it, and where it hangs.
import { approach, ease } from './model.js';

const MIN_M = 7, FAR_M = 60, DEFAULT_M = 30, PASS_M = -2;      // nearer than MIN_M it stays where it is, over our car
const FADE_S = 0.3, TAU_S = 0.5, RED_HOLD_S = 0.6, GREEN_SHOW_S = 2;
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

/** trafficState 1 (red) means the model stops for one; 2 only means the model wants to go on: on an open road it is 2 all the time, and also once whatever
 * told of a red light has fallen silent. It is no green light. Green is drawn for 2 s after a red, and only when the camera saw it (signalObservationColor).
 * Without that a red one that is over just goes out. */
export class TrafficLight {
  constructor() { this.show = 0; this.lit = [0, 0, 0]; this.x = null; this.color = null; this.redAt = this.greenAt = -99; }
  /** stop: metres to where the model means to stop, or null; v: m/s. Returns { show, lit: [red, yellow, green], forward } or null. */
  update({ traffic = 0, observed = 0 } = {}, stop, t, dt, v) {
    const seesRed = observed === 1;
    let color = null;
    if (traffic === 1 || (seesRed && this.color === 'red')) { color = 'red'; this.redAt = t; }
    else if (this.color === 'red') color = observed === 2 ? 'green' : t - this.redAt < RED_HOLD_S ? 'red' : null;
    else if (this.color === 'green' && !seesRed && t - this.greenAt < GREEN_SHOW_S) color = 'green';
    if (color === 'green' && this.color !== 'green') this.greenAt = t;
    if (this.x !== null) this.x -= v * dt;
    const fresh = color && this.show <= 0, to = color === 'red' ? clamp((traffic === 1 ? stop : null) ?? this.x ?? DEFAULT_M, MIN_M, FAR_M) : null;      // (a green one is driven through, not held)
    this.color = color;
    if (fresh) this.x = to ?? DEFAULT_M; else if (to !== null && this.x !== null) this.x += (to - this.x) * ease(dt, TAU_S);
    this.show = approach(this.show, color && !(this.x < PASS_M) ? 1 : 0, dt, FADE_S);
    if (color) this.lit = this.lit.map((l, i) => approach(l, i === (color === 'red' ? 0 : 2) ? 1 : 0, dt, FADE_S));
    if (this.show <= 0) { this.lit = [0, 0, 0]; if (!color) this.x = null; return null; }
    return { show: this.show, lit: this.lit, forward: clamp(this.x, MIN_M, FAR_M) };
  }
}
