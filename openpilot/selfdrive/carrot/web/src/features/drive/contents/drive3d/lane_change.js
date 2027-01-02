// Into the next lane. The model is not sure
// of the lines meanwhile, and has them more where they are for a car in the middle of a lane: they come along beside us, and are those of
// the next lane all at once. So the road lies where it is, and we drive over it. Plain calculation, y to the right, metres and seconds.
const HOLD_S = 1.5, FROM = 0.25, SLOW_MPS = 4;                  // how long it holds, from how many lanes aside on, and no slower
const LEAN = [0.2, 0.35, 1.7];                                  // no steeper: then we turn off. When the model says that it changes lanes, that many m/s, up to the second
const QUIET = [0.12, 0.15, 0.3], BLIND_S = 5;                   // only the signal: lanes aside and m/s to the side by the model, and lanes from there to ours. The lines are not seen
const OVER = [0.7, 0.55];                                       // lanes from the middle of ours: we are in the next one; when somebody says that we go there
const SEEN = 0.12, WIDE_M = [2.4, 4.8], LOOK_M = 8, STEP_MOST_S = 0.5;
export const BENDS_AT_M = [2, 12];                              // there the road lies right; beyond it bends as the model has it
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

/** What modelV2.meta says: we go into the next lane, -1 to the left, 1 to the right, else 0. */
export function changeOf(meta) {
  const { laneChangeState: state, laneChangeDirection: to } = meta || {};
  if (![2, 3, 'laneChangeStarting', 'laneChangeFinishing'].includes(state)) return 0;
  return to === 1 || to === 'left' ? -1 : to === 2 || to === 'right' ? 1 : 0;
}
/** Where [[x ...], [y ...]] is x metres ahead; NaN where it does not say. */
export function lateral(xy, x) {
  const [xs, ys] = xy || [[], []];
  for (let i = 1; i < xs.length; i++) if (xs[i] >= x) return xs[i - 1] <= x ? ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / Math.max(1e-6, xs[i] - xs[i - 1]) : NaN;
  return NaN;
}
/** The middle of the lane that the model has us in, x metres ahead, by its own lines however unsure it is; NaN when it sees neither. */
function laneMiddle({ ll, lp }, width, x) {
  const l = lateral(ll[1], x), r = lateral(ll[2], x), left = Number.isFinite(l) ? lp[1] ?? 0 : 0, right = Number.isFinite(r) ? lp[2] ?? 0 : 0;
  if (left > SEEN && right > SEEN && r - l > WIDE_M[0] && r - l < WIDE_M[1]) return (l + r) / 2;
  if (!(Math.max(left, right) > SEEN)) return NaN;
  return left >= right ? l + width / 2 : r - width / 2;
}

export class LaneChange {
  constructor() { this.reset(); }
  /** hold: s, we may still be changing lanes; other: s for which the model is sure that the lanes are elsewhere; unseen: s for which it has not seen the lines; way: to which side, -1, 1
   * or 0 (not known); crossed: we are over the line; aside: m to the right that the model has the lines of where they lie. */
  reset() { this.hold = 0; this.other = 0; this.unseen = 0; this.way = 0; this.crossed = false; this.at = null; this.aside = 0; }
  /** With each picture of the model (`md`: LiveState.md, taken at `at`). told: { signal (-1, 0, 1), speed, width, wide (that it is going to) }; held(x): how far to the
   * right the middle of our lane is x metres ahead, by all that was told before. null: we are not changing lanes. Else { lanes: so many to
   * the right we are now of where we were, by: so far to the right the road lies of where it was told, wider: m that the lane is }. */
  hear(md, at, { signal, speed, width, wide = width }, held) {
    const since = this.at === null ? 0 : Math.max(0, at - this.at), unseen = Number.isFinite(laneMiddle(md, width, 0)) ? 0 : this.unseen + since;
    let dt = since;
    if (!(dt > 0 && dt < STEP_MOST_S)) { this.reset(); dt = 0; }
    this.at = at; this.unseen = unseen;
    const here = held(0), back = held(-1.5), lean = Number.isFinite(back) ? (held(1.5) - back) / 3 : (held(1.5) - here) / 1.5, change = md.change || 0;
    if (!Number.isFinite(here + lean) || Math.abs(lean) > (change ? clamp(LEAN[2] / Math.max(speed, 1), LEAN[0], LEAN[1]) : LEAN[0]) || speed < SLOW_MPS) this.hold = 0;
    else this.hold = change || signal || Math.abs(here) > FROM * width ? HOLD_S : Math.max(0, this.hold - dt);
    const way = this.way = change || (lean * signal < -0.004 ? signal : 0);
    if (!(this.hold > 0)) { this.crossed = false; return null; }
    // only the signal is on, for now or for long, and we stay in the middle of our lane: then the model has the road right, however it bends
    const own = laneMiddle(md, width, 0), aside = Math.abs(laneMiddle(md, width, 1.5) - own) / 1.5 * speed;
    if (this.unseen > BLIND_S || (!change && Math.min(md.lp[1] ?? 0, md.lp[2] ?? 0) > 0.5 && Math.abs(own) < QUIET[0] * width && aside < QUIET[1] && Math.abs(here - own) < QUIET[2] * width)) return null;
    // until we are over the line that we go to, the model has it where it is, however unsure it is of it
    const near = held(LOOK_M), line = lateral(md.ll[way > 0 ? 2 : 1], LOOK_M) - (near + way * width / 2);
    let by = way && !this.crossed && line * way < 0 && line * way > -0.5 * width ? line * (1 - Math.exp(-3 * dt)) : 0;
    const there = held(Math.min(4, 0.3 * speed)) + by, lanes = Math.abs(there) > OVER[way ? 1 : 0] * width ? -Math.round(there / width) : 0;
    if (lanes) this.crossed = true;
    // and over to where it has the nearest lane, as far as it is sure; what goes along with us is most likely no line
    const off = laneMiddle(md, width, LOOK_M) - (near + by + lanes * width);
    this.aside = Number.isFinite(off) ? off - Math.round(off / width) * width : 0;
    if (Number.isFinite(off)) {
      const rest = this.aside, far = Math.abs(rest) / width, sure = clamp((Math.max(md.lp[1] ?? 0, md.lp[2] ?? 0) - 0.2) / 0.4, 0, 1);
      this.other = far > 0.2 && sure > 0.7 ? this.other + dt : 0;
      by += rest * (1 - Math.exp(-2.1 * dt)) * sure * (this.other > 1.2 ? 1 : clamp(1.5 - 4 * far, 0, 1)) * (rest * way > 0 ? 0.25 : 1);
    } else this.other = 0;
    const l = lateral(md.ll[1], LOOK_M), r = lateral(md.ll[2], LOOK_M), both = Math.min(md.lp[1] ?? 0, md.lp[2] ?? 0) > 0.5 && r - l > WIDE_M[0] && r - l < WIDE_M[1];
    return { lanes, by, dt, wider: both ? (r - l - wide) * (1 - Math.exp(-dt)) : 0 };      // (with the signal on we may drive on for long, and the lane may get another width)
  }
}
