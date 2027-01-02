// The camera over the road: where it stands by itself, where fingers put it, and what it sees. Plain calculation: nothing here draws or touches the page.
//
// Metres: `lateral` to the right, `forward` from the comma camera, height up. A pose is what the camera looks at (`ahead`, `side`
// from the middle of our car, on the road), how far away it is (`ln`: the logarithm of its share of the design's distance), how
// far down it looks (`pitch`), which way (`yaw`, to the right), and where that point is on the screen (`aim`, a share of its height).
import { REAR_M, sideFade, smooth } from './model.js';
import { CAR_SCALE, EGO_LENGTH_M } from './look.js';

const RAD = Math.PI / 180, clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v)), lerp = (a, b, t) => a + (b - a) * t;
/** Along [[x, y], ...], straight between the points. */
function along(table, x) {
  if (!(x > table[0][0])) return table[0][1];
  for (let i = 1; i < table.length; i++) if (x <= table[i][0]) return lerp(table[i - 1][1], table[i][1], (x - table[i - 1][0]) / (table[i][0] - table[i - 1][0]));
  return table[table.length - 1][1];
}

// ---------- what it sees ----------
export const EGO_MIDDLE_M = REAR_M + EGO_LENGTH_M / 2;      // our car's middle, forward of the comma camera
const DESIGN_SCALE = 0.92;                                   // the size our car has in the design's lens: it stays as large on the screen, the camera comes nearer
const CLOSER = Object.freeze({ wide: 2.2, upright: 1.3 });      // and so much nearer than the design's the camera stands, for our car and the road to fill the screen
const LOOK_DOWN = 72 * RAD;                                  // looking down this far, the camera looks straight at its target
/** The design's lens (layout.js) as a base for poses: { W, H, cx, focal, pitch, tilt, dist, aim, low }. */
function viewBase(vp) {
  const { eye, back, tilt, focal, cy } = vp.lens, near = CAR_SCALE / DESIGN_SCALE, far = back + EGO_LENGTH_M / near / 2, closer = CLOSER[vp.w > vp.h ? 'wide' : 'upright'], pitch = Math.atan2(eye, far);
  return { W: vp.w, H: vp.h, cx: vp.cx, focal, pitch, tilt, dist: Math.hypot(far, eye) * near / closer, closer, aim: (cy + focal * Math.tan(pitch - tilt)) / vp.h, low: Math.min(vp.h, vp.low ?? vp.h), wide: vp.w > vp.h };
}

/** The camera of a pose. From behind it looks down less than its target is below it, and its lens is moved for the rest; the further
 * down it looks, the more it turns to its target. */
class Sight {
  constructor(base, pose) {
    const { pitch, yaw } = pose, dist = base.dist * Math.exp(pose.ln), over = clamp((pitch - base.pitch) / (LOOK_DOWN - base.pitch), 0, 1);
    const off = (1 - base.tilt / base.pitch) * (pitch <= base.pitch ? pitch : base.pitch * (1 - over * over * (3 - 2 * over))), tilt = pitch - off;     // off: how far below the lens's axis the target is
    const cy = Math.cos(yaw), sy = Math.sin(yaw), ct = Math.cos(tilt), st = Math.sin(tilt), back = dist * Math.cos(pitch);
    this.W = base.W; this.H = base.H; this.focal = base.focal; this.cx = base.cx; this.cy = pose.aim * base.H - base.focal * Math.tan(off);
    this.pitch = pitch; this.yaw = yaw; this.tilt = tilt; this.dist = dist;
    /** How much it is a view from above: 0 from behind, 1 from over the road. */
    this.above = over * over * (3 - 2 * over);
    // [lateral, height, forward]
    this.eye = [pose.side - back * sy, dist * Math.sin(pitch), EGO_MIDDLE_M + pose.ahead - back * cy];
    this.right = [cy, 0, -sy]; this.up = [sy * st, ct, cy * st]; this.axis = [sy * ct, -st, cy * ct];
  }
  /** Where a point is on the screen (design pixels), its depth, and pixels to a metre there. seen: false behind the eye. */
  at(lateral, forward, height = 0) {
    const { eye, right, up, axis } = this, a = lateral - eye[0], b = height - eye[1], c = forward - eye[2];
    const depth = a * axis[0] + b * axis[1] + c * axis[2], k = this.focal / Math.max(0.05, depth);
    return { x: this.cx + k * (a * right[0] + c * right[2]), y: this.cy - k * (a * up[0] + b * up[1] + c * up[2]), depth, k, seen: depth > 0.3 };
  }
  /** Its view and projection as column-major 4 x 4 matrices, for x to the right, y up and z backward (three.js). */
  matrices(near = 0.3, far = 900) {
    const { eye, right: r, up: u, axis: a } = this, n = near / this.focal, x = [r[0], r[1], -r[2]], y = [u[0], u[1], -u[2]], z = [-a[0], -a[1], a[2]], e = [eye[0], eye[1], -eye[2]];
    const dot = (p) => -(p[0] * e[0] + p[1] * e[1] + p[2] * e[2]);
    const left = -this.cx * n, right = (this.W - this.cx) * n, top = this.cy * n, bottom = (this.cy - this.H) * n;
    return { view: [x[0], y[0], z[0], 0, x[1], y[1], z[1], 0, x[2], y[2], z[2], 0, dot(x), dot(y), dot(z), 1],
      projection: [2 * near / (right - left), 0, 0, 0, 0, 2 * near / (top - bottom), 0, 0,
        (right + left) / (right - left), (top + bottom) / (top - bottom), -(far + near) / (far - near), -1, 0, 0, -2 * far * near / (far - near), 0] };
  }
}

// ---------- by itself ----------
const STOP_KPH = 1, STOP_AFTER_S = 1.5, GO_KPH = 3, GO_AFTER_S = 0.4, GO_AT_ONCE_KPH = 8, REVERSE_AFTER_S = 0.3, STAY_S = 3;
const STOP_WITHIN_S = 2, GO_WITHIN_S = 1.8, SETTLED = 4.744;         // a critically damped spring is 95 % there after 4.744 / its rate
const REDUCED_S = 0.3, SLOW = 0.7 /* rate of a spring, 1/s */, WIDTH_AFTER_S = 2, MAX_DT_S = 0.25;
const ROAD_WIDTH_M = 10.5;                                     // the design's: three lanes
const SPEED_SHARE = [[0, 0.82], [30, 0.90], [55, 1], [80, 1.14], [110, 1.35]], WIDTH_SHARE = [[3.5, 0.90], [7, 0.95], [10.5, 1], [14, 1.07], [17.5, 1.14]];
const SPEED_PITCH = [[30, 3], [55, 0], [110, -4]], SPEED_AHEAD = [[55, 0], [110, 3]];
const ZOOM = Object.freeze({ auto: [0.8, 1.45], hand: [0.35, 3] });
const STOP_PITCH = 52 * RAD, REVERSE_PITCH = 78 * RAD, TOP_AHEAD_M = { wide: 12, upright: 15 }, REVERSE_BEHIND_M = { wide: 7, upright: 11 }, BEND_SIDE_M = 1.5, BEND_YAW = 4 * RAD;
const CURVE_M = [6, 14], CURVE_S = 1.6, CURVE_LEAST_M = 4, CURVE_SHARE = 1.7, CURVE_MOST = 40 * RAD, CURVE_FREE = 4 * RAD, CURVE_LAG_S = 0.7;
const CURVE_CHANGE = [12 * RAD, 20 * RAD];                                   // into the next lane: a way less to the side than that is no curve, more than that is one
const CURVE_MPS = [[2.24, 0], [4.47, 1]], STILL_MPS = 0.3, STILL_S = 0.8;       // slower than that it stays as far round as it is, until we have stood for a while

/** The road's width in metres, from one end of it to the other; null when they are not known. */
export function roadWidth({ lines }) {
  if (!lines) return null;
  const [l, r] = lines.rims, at = (values) => lines.at(values, 12);
  return at(l.glow) > 0.5 && at(r.glow) > 0.5 ? at(l.dist) + at(r.dist) : null;
}
/** Where the road goes on: -1 far to the left .. 1 far to the right; a turn signal counts too. */
export function bendAhead(view) {
  const { signals: s, lines } = view, blink = !(s.hazard > 0) ? 0.6 * (s.right.show - s.left.show) : 0;
  const off = lines ? lines.lateral(0.5, 40) - lines.lateral(0.5, 0) : 0, turn = Math.sign(off) * clamp((Math.abs(off) - 2) / 10, 0, 1);
  return clamp(turn + blink, -1, 1);
}
/** How far the camera turns with the curve we drive into (radians, to the right): more than the way itself does, but nothing while that is
 * nearly straight. way: [[ahead, to the right], ...] that the model means to go; speed: m/s; changing: into the next lane, which is no curve. */
export function curveAhead(way, speed, changing = false) {
  let left = clamp(CURVE_S * Math.abs(speed), ...CURVE_M), gone = 0;
  for (let i = 1; i < (way?.length || 0); i++) {
    const [x0, y0] = way[i - 1], [x1, y1] = way[i], step = Math.hypot(x1 - x0, y1 - y0), u = step > left ? left / step : 1;
    gone += step * u; left -= step * u;
    if (u < 1 || i === way.length - 1) {
      const off = Math.atan2(lerp(y0, y1, u), Math.max(lerp(x0, x1, u), 0.3)), turn = clamp(CURVE_SHARE * off, -CURVE_MOST, CURVE_MOST), share = changing ? clamp((Math.abs(off) - CURVE_CHANGE[0]) / (CURVE_CHANGE[1] - CURVE_CHANGE[0]), 0, 1) : 1;
      return gone < CURVE_LEAST_M ? 0 : Math.sign(turn) * Math.max(Math.abs(turn) - CURVE_FREE, 0) * share;
    }
  }
  return 0;
}
/** How much of a car is to be seen, the road being gone at the sides and at the far end: all of it as long as one corner of it, or its middle, is well
 * inside. forward: to its near end; its length and width in metres. */
export function carShare(sight, vp, { lateral, heading = 0 }, forward, length, width) {
  const c = Math.cos(heading), s = Math.sin(heading);
  let most = 0;
  for (const [on, aside] of [[0.5, 0], [0, -0.5], [0, 0.5], [1, -0.5], [1, 0.5]]) {
    const at = sight.at(lateral + s * on * length + c * aside * width, forward + c * on * length - s * aside * width);
    if (at.seen) most = Math.max(most, sideFade(vp, at.x) * smooth(at.y, vp.quiet.top, vp.quiet.from));
  }
  return most;
}
/** How far away it stands from the road's width and our speed, as a share of the design's distance. */
const driveZoom = (kph, width) => clamp(along(SPEED_SHARE, kph) * along(WIDTH_SHARE, width), ...ZOOM.auto);

/** The poses from above, for this screen: at a stop the road ahead of us fits between the top and our car, in reverse the road
 * behind us between it and what is written at the bottom. */
function topPoses(base) {
  const pose = (aim, pitch = STOP_PITCH) => ({ ln: 0, pitch, yaw: 0, ahead: 0, side: 0, aim });
  /** The nearest distance from which `forward` metres from our car's middle are at least `share` of the screen's height away from it. */
  const fit = (one, forward, y) => {
    let lo = Math.log(0.2), hi = Math.log(4 * base.closer);
    for (let i = 0; i < 24; i++) {
      const ln = (lo + hi) / 2, at = new Sight(base, { ...one, ln }).at(0, EGO_MIDDLE_M + forward).y / base.H;
      if (forward > 0 ? at < y : at > y) lo = ln; else hi = ln;
    }
    return { ...one, ln: hi };
  };
  /** The same, and our car above what is written at the bottom: no higher than that takes. */
  const under = (one) => (new Sight(base, one).at(0, REAR_M).y - base.low) / base.H;
  const clear = (one, forward, y) => {
    let now = fit(one, forward, y), lo = 0, hi = 0.3;
    if (under(now) > 0) { for (let i = 0; i < 12; i++) { const up = (lo + hi) / 2; if (under(fit({ ...one, aim: one.aim - up }, forward, y)) > 0) lo = up; else hi = up; } now = fit({ ...one, aim: one.aim - hi }, forward, y); }
    return now;
  };
  const kind = base.wide ? 'wide' : 'upright', half = EGO_LENGTH_M / 2, stop = clear(pose(0.6), half + TOP_AHEAD_M[kind], base.wide ? 0.07 : 0.2), low = Math.min(0.94, base.low / base.H + 0.04);
  return {
    /** wide: how much further away it is on a wide road, less than 0 on a narrow one (as ln). */
    stop(wide) { const one = { ...pose(stop.aim), ln: stop.ln + wide }; one.aim -= Math.max(0, under(one)); return one; },
    reverse: fit(pose(base.wide ? 0.4 : 0.42, REVERSE_PITCH), -half - REVERSE_BEHIND_M[kind], low),
  };
}

/** A critically damped spring: it never goes past its target, whatever the time between two frames. */
class Spring {
  constructor(value = 0) { this.value = value; this.speed = 0; }
  to(target, rate, dt) {
    const from = this.value - target, push = this.speed + rate * from, fade = Math.exp(-rate * dt);
    this.value = target + (from + push * dt) * fade;
    this.speed = (this.speed - rate * push * dt) * fade;
    if (Math.abs(this.value - target) < 1e-5 && Math.abs(this.speed) < 1e-5) this.jump(target);
    return this.value;
  }
  jump(value) { this.value = value; this.speed = 0; }
}

/** Where the camera stands when nobody touches it: behind us on the way, over us at a stop. */
class AutoView {
  constructor() { this.reset(); }
  reset() {
    this.state = null; this.since = STAY_S; this.slowFor = this.goFor = this.gearFor = 0;
    this.top = new Spring(); this.reverse = new Spring(); this.rate = SETTLED / GO_WITHIN_S;
    this.width = ROAD_WIDTH_M; this.newWidth = null; this.newFor = 0; this.curve = 0; this.stillFor = 0;
    this.slow = null; this.pull = {};
  }
  /** now: { kph (null: not known), reverse (the gear), width (m, null: not known), bend (-1 left .. 1 right),
   * curve (curveAhead), speed (m/s), reduced }. */
  update(now, dt) {
    dt = clamp(dt, 0, MAX_DT_S);
    const known = Number.isFinite(now.kph), kph = Math.abs(now.kph), first = !this.state;
    if (known) this.choose(kph, !!now.reverse, dt);
    this.widen(now.width, dt); this.round(now, first ? Infinity : dt);
    // from speed and width, slowly
    const to = known || !this.slow ? this.aims(known ? kph : 55, known ? now.bend : 0) : null;
    if (to && (!this.slow || this.fresh)) { this.slow = to; for (const k of Object.keys(to)) this.pull[k] = new Spring(to[k]); if (known) this.fresh = false; else this.fresh = true; }
    else if (to) for (const k of Object.keys(to)) this.slow[k] = this.pull[k].to(to[k], SLOW, dt);
    const rate = now.reduced ? SETTLED / REDUCED_S : this.rate, top = this.state === 'stop' || this.state === 'reverse' ? 1 : 0;
    this.top.to(top, rate, dt);
    this.reverse.to(this.state === 'reverse' ? 1 : 0, rate, dt);
  }
  /** Round the curve that we drive into (at first without a move). */
  round({ curve = 0, speed = NaN, reduced }, dt) {
    const v = Math.abs(speed);
    this.stillFor = v < STILL_MPS ? this.stillFor + Math.min(dt, MAX_DT_S) : 0;
    const to = reduced || this.stillFor > STILL_S ? 0 : Number.isFinite(v) ? lerp(this.curve, curve, along(CURVE_MPS, v)) : this.curve;
    this.curve += (to - this.curve) * (1 - Math.exp(-dt / CURVE_LAG_S));
  }
  aims(kph, bend) {
    const turn = clamp(Number(bend) || 0, -1, 1);
    return { ln: Math.log(driveZoom(kph, this.width)), wide: Math.log(along(WIDTH_SHARE, this.width)), pitch: along(SPEED_PITCH, kph) * RAD,
      ahead: along(SPEED_AHEAD, kph), side: turn * BEND_SIDE_M, yaw: turn * BEND_YAW };
  }
  choose(kph, back, dt) {
    if (!this.state) {        // the first speed decides, without a move
      this.state = back ? 'reverse' : kph < STOP_KPH ? 'stop' : 'drive';
      this.top.jump(this.state === 'drive' ? 0 : 1); this.reverse.jump(back ? 1 : 0); this.fresh = true;
      return;
    }
    this.since += dt;
    this.slowFor = kph < STOP_KPH ? this.slowFor + dt : 0;
    this.goFor = kph > GO_KPH ? this.goFor + dt : 0;
    this.gearFor = back !== (this.state === 'reverse') ? this.gearFor + dt : 0;
    let next = this.state;
    if (back) next = this.gearFor >= REVERSE_AFTER_S ? 'reverse' : next;
    else if (this.state === 'reverse') next = this.gearFor >= REVERSE_AFTER_S ? (kph > GO_KPH ? 'drive' : 'stop') : next;
    else if (this.state === 'drive' && this.slowFor >= STOP_AFTER_S) next = 'stop';
    else if (this.state === 'stop' && this.goFor >= GO_AFTER_S) next = 'drive';
    if (next === this.state) return;
    const gear = next === 'reverse' || this.state === 'reverse', off = this.state === 'stop' && next === 'drive' && kph > GO_AT_ONCE_KPH;
    if (this.since < STAY_S && !gear && !off) return;
    this.rate = SETTLED / (next === 'drive' ? GO_WITHIN_S : STOP_WITHIN_S);
    this.state = next; this.since = 0; this.gearFor = 0;
  }
  /** Another width counts only once it has held: the number of lanes jumps now and then. */
  widen(width, dt) {
    if (!(width > 2)) { this.newFor = 0; this.newWidth = null; return; }
    if (this.newWidth === null || Math.abs(width - this.newWidth) > 1) { this.newWidth = width; this.newFor = 0; } else this.newFor += dt;
    if (Math.abs(this.newWidth - this.width) <= 1 || this.newFor >= WIDTH_AFTER_S) this.width = width;
  }
  /** The pose for this screen. tops: topPoses(base). */
  pose(base, tops) {
    const s = this.slow || this.aims(55, 0), m = clamp(this.top.value, 0, 1), r = clamp(this.reverse.value, 0, 1);
    const drive = { ln: s.ln, pitch: base.pitch + s.pitch, ahead: s.ahead / base.closer, side: s.side / base.closer, yaw: s.yaw, aim: base.aim };
    const under = new Sight(base, drive).at(0, REAR_M).y / base.H - base.low / base.H;      // our car stays above what is written at the bottom
    if (under > 0) drive.aim -= under;
    // with the curve it goes around the back of our car, which stays where it is on the screen: the eye to the outside
    const long = drive.ahead + EGO_MIDDLE_M - REAR_M, across = drive.side, c = Math.cos(this.curve), n = Math.sin(this.curve);
    drive.yaw += this.curve; drive.side = across * c + long * n; drive.ahead = long * c - across * n - EGO_MIDDLE_M + REAR_M;
    const out = {}, over = tops.stop(s.wide), back = { ...tops.reverse, ln: tops.reverse.ln + s.wide };
    for (const k of Object.keys(back)) out[k] = lerp(drive[k], lerp(over[k], back[k], r), m);
    out.aim -= Math.max(0, (new Sight(base, out).at(0, REAR_M).y - base.low) / base.H);
    return out;
  }
}

// ---------- by hand ----------
const HAND = Object.freeze({ pitch: [5 * RAD, 89 * RAD], ahead: 60, side: 30, idle: 10, home: 1.2, homeNow: 0.6 });
const GLIDE_S = 0.13, TURN_PER_PX = 0.35 * RAD, TILT_PER_PX = 0.28 * RAD;
const soft = (t) => t * t * t * (t * (6 * t - 15) + 10);

/** The camera as it is shown: by itself, or where fingers put it until it goes back. */
export class Camera {
  constructor() { this.auto = new AutoView(); this.hand = null; this.home = null; this.held = false; this.glide = null; this.idle = 0; this.t = null; this.shown = null; }
  /** Someone has moved it (it does not follow by itself). */
  get touched() { return !!this.hand; }
  /** Once per drawn frame. vp: layout.js's scene; returns the pose. */
  update(vp, now, t) {
    const dt = this.t === null ? 0 : clamp(t - this.t, 0, MAX_DT_S);
    this.t = t; this.reduced = !!now.reduced;
    if (this.vp !== vp) { this.vp = vp; this.base = viewBase(vp); this.tops = topPoses(this.base); }
    this.auto.update(now, dt);
    const own = this.auto.pose(this.base, this.tops);
    if (this.hand) {
      this.zoom(1);      // (another screen has other limits)
      this.coast(dt);
      // a pose set by hand stays while we stand; on the way it goes back once it has been left alone for a while
      if (this.held || (Number.isFinite(now.kph) && Math.abs(now.kph) < STOP_KPH)) this.idle = 0;
      else if (Number.isFinite(now.kph) && (this.idle > 0 || Math.abs(now.kph) > GO_KPH)) this.idle += dt;
      if (this.idle >= HAND.idle) this.release(HAND.home);
    }
    if (this.hand) return (this.shown = { ...this.hand });
    if (this.home) {
      this.home.at += dt / this.home.within;
      if (this.home.at >= 1) this.home = null;
      else { const left = 1 - soft(this.home.at); for (const k of Object.keys(own)) own[k] += this.home.from[k] * left; }
    }
    return (this.shown = own);
  }
  sight() { return new Sight(this.base, this.shown); }
  /** Fingers are on it: it stops where it is. */
  grab() { if (!this.shown) return false; if (!this.hand) { this.hand = { ...this.shown }; this.home = null; } this.held = true; this.glide = null; this.idle = 0; return true; }
  /** The fingers left it. glide: how fast they went, { turn, tilt, right, down (px a second), ln (a second), twist (rad a second) }. */
  let(glide = null) { this.held = false; this.glide = glide && !this.reduced ? { ...glide } : null; }
  /** Back to where it stands by itself. */
  release(within = HAND.homeNow) {
    if (!this.hand) return;
    const own = this.auto.pose(this.base, this.tops), from = {};
    for (const k of Object.keys(own)) from[k] = this.hand[k] - own[k];
    from.yaw = Math.atan2(Math.sin(from.yaw), Math.cos(from.yaw));      // the short way round
    this.hand = null; this.glide = null; this.idle = 0;
    this.home = { from, at: 0, within: this.reduced ? REDUCED_S : within };
  }
  /** The wheel: so much nearer (the logarithm), not at once but sliding there. */
  push(ln) { this.held = false; if (this.reduced) this.zoom(Math.exp(ln)); else this.glide = { ln: (this.glide?.ln || 0) + ln / GLIDE_S }; }
  /** One finger, in CSS pixels: around our car, and up and down. */
  orbit(dx, dy) { const h = this.hand; if (h) { h.yaw += dx * TURN_PER_PX; h.pitch = clamp(h.pitch + dy * TILT_PER_PX, ...HAND.pitch); } }
  /** Two fingers apart (more than 1) or together. */
  zoom(times) { const h = this.hand; if (h && times > 0) h.ln = clamp(h.ln - Math.log(times), Math.log(ZOOM.hand[0]), Math.log(ZOOM.hand[1] * this.base.closer)); }
  twist(angle) { if (this.hand) this.hand.yaw -= angle; }
  /** Two fingers along the screen, in design pixels: the road goes with them. */
  pan(dx, dy) {
    const h = this.hand;
    if (!h) return;
    const metre = this.base.dist * Math.exp(h.ln) / this.base.focal, right = -dx * metre, on = dy * metre / Math.max(0.35, Math.sin(h.pitch)), c = Math.cos(h.yaw), s = Math.sin(h.yaw);
    h.side = clamp(h.side + right * c + on * s, -HAND.side, HAND.side);
    h.ahead = clamp(h.ahead - right * s + on * c, -HAND.ahead, HAND.ahead);
  }
  /** Lets it slide on a little after the fingers left. */
  coast(dt) {
    const g = this.glide;
    if (!g || !(dt > 0)) return;
    const way = GLIDE_S * (1 - Math.exp(-dt / GLIDE_S)), left = Math.exp(-dt / GLIDE_S);
    if (g.turn || g.tilt) this.orbit((g.turn || 0) * way, (g.tilt || 0) * way);
    if (g.right || g.down) this.pan((g.right || 0) * way, (g.down || 0) * way);
    if (g.ln) this.zoom(Math.exp(g.ln * way));
    if (g.twist) this.twist(g.twist * way);
    let most = 0;
    for (const k of Object.keys(g)) { g[k] *= left; most = Math.max(most, Math.abs(g[k]) * (k === 'ln' || k === 'twist' ? 300 : 1)); }
    if (most < 4) this.glide = null;
  }
}

// ---------- where the road gives way to the words (road3d.js: sides) ----------
/** What reaches the words goes nearly all of it from behind, too: as large as the road is drawn that is cars beside us and the other way's lines. */
export const hushed = (sight) => 0.92 + 0.08 * sight.above;
