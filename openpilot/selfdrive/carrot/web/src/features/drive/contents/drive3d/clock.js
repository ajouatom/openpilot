// The one clock and one place: where our car is at any moment, worked out from what the comma last said and carried on until it says more.
// Everything on the road is kept on the ground and drawn from there (motion.js), so that all of it moves as one.
//
// The ground: x, y in metres, h our heading (rad, to the left), s metres driven. Seen from the car, x is forward and y to the right.
import { ANOTHER_FOR, STALE_S, rising } from './state.js';

const STEP_S = 0.02, KEEP_S = 2, DRIFT_S = 0.001, ANOTHER_RUN_S = 3;
const ON_S = 0.5, TURN_ON_S = 0.6;            // a speed goes on with its acceleration this long; the model's own turn too
const TURN_STALE_S = 1;                       // a turn nobody has told anew for so long is one that was lost, as a speed after STALE_S
const SPEED_MOST = 100, TURN_MOST = 3, WHEELS = 30;
const WHEEL_LATE_S = 0.14, WHEEL_BEND = 3e-4;      // the car turns so long after its steering wheel, by so much (1/m) for a degree of it (measured on logs)
const HOME = 6;                               // how fast a corrected place is reached (1/s)
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
/** What was told last, to go on from at `t`; { t } alone where that is so long ago that it was lost in between. */
const since = (last, t, stale) => (last && t - last.t > stale ? { t } : last);

/** What is left of a way, x[i], and its speed v[i], `dt` later: critically damped toward 0, so that neither jumps. most: never faster than
 * about this (m/s); what is too much for that waits. */
export function settle(x, v, i, rate, dt, most = Infinity) {
  const all = x[i], a = most < Infinity ? clamp(all, -2 * most / rate, 2 * most / rate) : all, push = v[i] + rate * a, fade = Math.exp(-rate * dt);
  x[i] = all - a + (a + push * dt) * fade; v[i] = (v[i] - rate * push * dt) * fade;
}
/** One number that follows another the same way. speed: how fast the other one goes by itself. */
export class Follow {
  constructor(value = null) { this.x = [0]; this.v = [0]; this.value = value; }
  jump(value) { this.value = value; this.v[0] = 0; return value; }
  to(target, rate, dt, most = Infinity, speed = 0) {
    if (this.value === null) return this.jump(target);
    this.x[0] = this.value - (target - speed * dt); this.v[0] -= speed;
    settle(this.x, this.v, 0, rate, dt, most);
    this.v[0] += speed; this.value = target + this.x[0];
    return this.value;
  }
}

/** The comma's clock on ours. The shortest way from it to us is steady: placing everything by the comma's own times takes the jitter of
 * its ticks and of the network out of the motion. */
export class CommaTime {
  constructor() { this.offset = null; this.at = 0; this.other = 0; this.others = 0; }
  /** mono: the comma's seconds when it sent something that came at `at`. One that is far off only came late; when several in a row are,
   * by as much, the comma has begun anew. */
  hear(mono, at) {
    if (!(mono > 0)) return;
    const offset = at - mono, far = (from) => Math.abs(offset - from) > ANOTHER_RUN_S;
    if (this.offset !== null && far(this.offset)) {
      this.others = this.others && !far(this.other) ? this.others + 1 : 1; this.other = offset;
      if (this.others < ANOTHER_FOR) return;
      this.offset = null;
    }
    this.offset = this.offset === null ? offset : Math.min(offset, this.offset + DRIFT_S * Math.max(0, at - this.at));
    this.at = at; this.others = 0;
  }
  /** Our time of the comma's `mono`; `otherwise` where that is not known. */
  ours(mono, otherwise) { return mono > 0 && this.offset !== null ? Math.min(otherwise, mono + this.offset) : otherwise; }
}

/** Where our car is. Speeds and turns are told for moments a little ago; from the last of them on it goes on as it would. When a new one
 * shows that it went otherwise, the way since then is worked out again, and what is drawn glides over to it. */
export class EgoClock {
  constructor() { this.reset(); }
  reset() {
    this.t = null; this.first = 0; this.nodes = []; this.speed = null; this.turn = null; this.wheel = [];
    this.left = new Float64Array(4); this.going = new Float64Array(4);      // what is left of the way over: x, y, h, s
    this.x = this.y = this.h = this.s = this.v = this.w = 0;
  }
  /** Less than 0 in reverse. Braking ends where we stand: only a message makes us go the other way. When none comes any more nobody knows
   * how fast we are: the road comes to rest. */
  speedAt(t) {
    const o = this.speed;
    if (!o) return 0;
    const v = (o.v + o.a * clamp(t - o.t, 0, ON_S)) * (1 - clamp(t - o.t - STALE_S, 0, 1));
    return o.v < 0 ? Math.min(0, v) : Math.max(0, v);
  }
  turnAt(t) {
    const o = this.turn;
    if (!o) return 0;
    const on = Math.max(0, t - o.t), { times, rates } = o, stays = 1 - clamp((on - TURN_ON_S) / 1, 0, 1);
    const wheel = this.wheel.length ? o.w + WHEEL_BEND * this.speedAt(t) * (this.wheelAt(t - WHEEL_LATE_S) - this.wheelAt(o.t - WHEEL_LATE_S)) : null;
    if (!times) return (wheel ?? o.w) * stays;
    const to = Math.min(on, TURN_ON_S);
    let i = 1;
    while (i < times.length - 1 && times[i] < to) i++;
    const plan = rates[i - 1] + (rates[i] - rates[i - 1]) * clamp((to - times[i - 1]) / (times[i] - times[i - 1]), 0, 1);
    return (wheel === null ? plan : (plan + wheel) / 2) * stays;      // together they are nearer than either
  }
  /** The steering wheel (degrees, to the left) at `t`, the last one from then on. */
  wheelAt(t) {
    const { wheel } = this;
    let i = wheel.length - 1;
    if (t >= wheel[i].t) return wheel[i].angle;
    while (i > 0 && wheel[i].t > t) i--;
    const a = wheel[i], b = wheel[i + 1];
    return b && t > a.t ? a.angle + (b.angle - a.angle) * (t - a.t) / (b.t - a.t) : a.angle;
  }
  /** The way from the node before k on. */
  relay(k) {
    const { nodes } = this;
    for (let i = Math.max(1, k); i < nodes.length; i++) {
      const p = nodes[i - 1], n = nodes[i], ds = (p.v + n.v) / 2 * STEP_S, dh = (p.w + n.w) / 2 * STEP_S, mid = p.h + dh / 2;
      n.x = p.x + ds * Math.cos(mid); n.y = p.y - ds * Math.sin(mid); n.h = p.h + dh; n.s = p.s + ds;
    }
  }
  /** Where it was, as well as is known now: { x, y, h, s, v, w }. */
  at(t) {
    const { nodes, first } = this;
    if (!nodes.length) return { x: 0, y: 0, h: 0, s: 0, v: 0, w: 0 };
    const u = t / STEP_S - first, i = Math.floor(clamp(u, 0, nodes.length - 1.000001)), a = nodes[i], b = nodes[Math.min(i + 1, nodes.length - 1)], f = u - i, g = 1 - f;
    return { x: a.x * g + b.x * f, y: a.y * g + b.y * f, h: a.h * g + b.h * f, s: a.s * g + b.s * f, v: a.v * g + b.v * f, w: a.w * g + b.w * f };
  }
  /** Changes something about the way; what is drawn stays where it is and goes on as fast, and then over to the new way. */
  change(from, make) {
    const { t, nodes } = this, before = t === null || !nodes.length ? null : this.at(t);
    make();
    if (!before) return;
    this.relay(Math.floor(from / STEP_S) - this.first);
    const now = this.at(t), { left, going } = this;
    left[0] += before.x - now.x; left[1] += before.y - now.y; left[2] += before.h - now.h; left[3] += before.s - now.s;
    going[0] += before.v * Math.cos(before.h) - now.v * Math.cos(now.h); going[1] -= before.v * Math.sin(before.h) - now.v * Math.sin(now.h); going[2] += before.w - now.w; going[3] += before.v - now.v;
  }
  /** `name` of the nodes after the last time it was told, up to `t`: straight over to `value`; from there on as it would go on. Where it was
   * lost in between (since) nobody knows how it went meanwhile: what was drawn then stays. */
  tell(name, last, t, value, on) {
    const { nodes, first } = this, from = last ? last.t : -Infinity, was = last ? last.value : value;
    for (let i = Math.max(0, Math.floor(from / STEP_S) - first); i < nodes.length; i++) {
      const at = (first + i) * STEP_S;
      if (at <= from) continue;
      nodes[i][name] = at >= t ? on(at) : from === -Infinity ? value : was + (value - was) * (at - from) / (t - from);
    }
  }
  hearSpeed(t, v, a) {
    const last = since(this.speed, t, STALE_S);
    if (!(Math.abs(v) < SPEED_MOST) || t <= this.speed?.t) return;
    this.change(last ? last.t : t, () => { this.speed = { t, v, value: v, a: Number.isFinite(a) ? clamp(a, -8, 5) : 0 }; this.tell('v', last, t, v, (at) => this.speedAt(at)); });
  }
  hearWheel(t, angle) {
    const { wheel, turn } = this;
    if (!Number.isFinite(angle) || (wheel.length && t <= wheel[wheel.length - 1].t)) return;
    const add = () => { wheel.push({ t, angle }); if (wheel.length > WHEELS) wheel.shift(); };
    if (!turn) { add(); return; }
    this.change(turn.t, () => { add(); this.tell('w', turn, turn.t, turn.w, (at) => this.turnAt(at)); });
  }
  /** rates: how fast we turn (rad/s, to the left) now and `times` seconds on, as the model means to; or one number. */
  hearTurn(t, rates, times = null) {
    const last = since(this.turn, t, TURN_STALE_S), w = times ? rates[0] : rates;
    if (!(times ? times.length > 1 && rising(times) && rates.every((v) => Math.abs(v) < TURN_MOST) : Math.abs(w) < TURN_MOST) || t <= this.turn?.t) return;
    this.change(last ? last.t : t, () => { this.turn = { t, w, value: w, rates, times }; this.tell('w', last, t, w, (at) => this.turnAt(at)); });
  }
  /** Once a drawn frame. */
  advance(t) {
    if (this.t !== null && (t < this.t || t - this.t > 1)) this.reset();
    const { nodes } = this, dt = this.t === null ? 0 : t - this.t, to = Math.ceil(t / STEP_S) + 1;
    if (!nodes.length) { this.first = Math.floor(t / STEP_S) - 1; nodes.push({ x: 0, y: 0, h: 0, s: 0, v: this.speedAt(t), w: this.turnAt(t) }); }
    const from = nodes.length;
    for (let i = this.first + from; i <= to; i++) nodes.push({ x: 0, y: 0, h: 0, s: 0, v: this.speedAt(i * STEP_S), w: this.turnAt(i * STEP_S) });
    this.relay(from);
    const old = nodes.length - Math.round(KEEP_S / STEP_S);
    if (old > 20) { nodes.splice(0, old); this.first += old; }
    this.t = t;
    const p = this.at(t), { left, going } = this;
    for (let i = 0; i < 4; i++) settle(left, going, i, HOME, dt);
    this.x = p.x + left[0]; this.y = p.y + left[1]; this.h = p.h + left[2]; this.s = p.s + left[3];
    this.cos = Math.cos(this.h); this.sin = Math.sin(this.h);
    this.v = p.v + going[0] * this.cos - going[1] * this.sin; this.w = p.w + going[2];
    return dt;
  }
}

/** [x, y, ...] seen from the pose p, on the ground. */
export function onGround(xy, p, out = new Float64Array(xy.length)) {
  const c = Math.cos(p.h), s = Math.sin(p.h);
  for (let i = 0; i + 1 < xy.length; i += 2) { const x = xy[i], y = xy[i + 1]; out[i] = p.x + x * c + y * s; out[i + 1] = p.y - x * s + y * c; }
  return out;
}
