// Everything on the road moves as one. There is one place of our car (clock.js), worked out again and again from what the comma says and carried
// on in between; the road (lines.js), the light and the cars (tracks.js) all lie on the ground and are drawn from there. A message that puts
// something elsewhere moves nothing at once: it glides, at the speed it had.
import { PATH_FAR_M, PATH_MIN_END_M, Soft, approach, lateralAt, smooth, steadyPath, turnsOff } from './model.js';
import { CommaTime, EgoClock, Follow, onGround, settle } from './clock.js';
import { Lines, ModelRoad } from './lines.js';
import { Tracks } from './tracks.js';
import { NOSE_M } from './look.js';
import { RADAR_AHEAD_M, RADAR_STALE_S } from './state.js';
import { LaneChange, lateral } from './lane_change.js';
import { TrafficLight } from './light.js';
import { pointsOf } from './input.js';

const CS_LATE_S = 0.015, MODEL_LATE_S = 0.09;       // how old they are when they come, where the comma's times are not known
const MODEL_FRESH_S = 0.5, SURE_S = 1.5, LATE_S = 1.2;      // nothing at all for so long is a slow connection yet: the road goes on under us as it was last told
const PATH_AT = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 12, 14, 16, 18, 20, 23, 26, 30, 36, 43, 51, 60, 70, 81, 95], PATH_GLIDE = 4, PATH_FADE_S = 0.35, ANCHOR_M = 14, WAY_ON_M = 6, WAY_LEAST_M = 8, WAY_FAR_M = 130, WAY_STEEP = 1.7;
const LOOK_AT_M = 8, LEAD_GONE_S = 0.5;
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v)), easy = (v) => v * v * (3 - 2 * v);

/** Our own way: the model's path, laid on the ground when it was told, always beginning at our bumper. */
class Way {
  constructor() { this.now = null; this.left = new Float64Array(PATH_AT.length); this.going = new Float64Array(PATH_AT.length); this.y = new Float64Array(PATH_AT.length); this.show = 0; this.end = new Follow(); this.turns = Infinity; }
  /** The model's path always further ahead, as far as it does not turn off to the side (turns: how far ahead that is), and straight on to
   * where nothing is drawn any more. */
  whole(points) {
    const at = [];
    this.turns = Infinity;
    for (const [x, y] of points) {
      const last = at[at.length - 1];
      if (last && Math.abs(y - last[1]) > WAY_STEEP * (x - last[0]) && Math.hypot(x - last[0], y - last[1]) > 0.5) { this.turns = last[0]; break; }
      if (!last || x > last[0] + 0.5) at.push([x, y]);
    }
    if (at.length < 2) at.push([at[0][0] + 1, at[0][1]]);
    const [x, y] = at[at.length - 1], a = at[Math.max(0, at.findLastIndex((q) => q[0] < x - WAY_ON_M))], slope = x > a[0] ? clamp((y - a[1]) / (x - a[0]), -WAY_STEEP, WAY_STEEP) : 0;
    at.push([x + WAY_FAR_M, y + slope * WAY_FAR_M]);
    return at.flat();
  }
  /** Lateral places of `pts` (x, y ahead of each other on the ground) at PATH_AT, seen from p, on a smooth curve through them. */
  seen(pts, p, out = new Float64Array(PATH_AT.length)) {
    const c = Math.cos(p.h), s = Math.sin(p.h), xs = [], ys = [];
    for (let i = 0; i < pts.length; i += 2) {
      const dx = pts[i] - p.x, dy = pts[i + 1] - p.y, x = dx * c - dy * s;
      if (!xs.length || x > xs[xs.length - 1] + 0.05) { xs.push(x); ys.push(dx * s + dy * c); }
    }
    const n = xs.length, run = (i) => (ys[i + 1] - ys[i]) / (xs[i + 1] - xs[i]);
    if (n < 2) return out.fill(ys[0]);
    const slope = (i) => { if (i === 0 || i === n - 1) return run(i ? n - 2 : 0); const a = xs[i] - xs[i - 1], b = xs[i + 1] - xs[i]; return (run(i - 1) * b + run(i) * a) / (a + b); };
    let i = 0, m0 = slope(0), m1 = slope(1);
    for (let k = 0; k < PATH_AT.length; k++) {
      while (i < n - 2 && xs[i + 1] < PATH_AT[k]) { i++; m0 = m1; m1 = slope(i + 1); }
      const h = xs[i + 1] - xs[i], u = (PATH_AT[k] - xs[i]) / h, v = 1 - u;
      out[k] = u < 0 ? ys[0] + m0 * Math.max(-1, u) * h : u > 1 ? ys[n - 1] : ys[i] * v * v * (1 + 2 * u) + ys[i + 1] * u * u * (3 - 2 * u) + h * u * v * (m0 * v - m1 * u);
    }
    return out;
  }
  hear(points, pose, clock) {
    const pts = onGround(this.whole(points), pose), was = this.now;
    this.now = pts;
    if (!was || this.show <= 0) { this.left.fill(0); this.going.fill(0); return; }
    // what is drawn stays, and goes on as fast as it did
    const h = 0.02, here = clock, before = { x: here.x - here.v * h * here.cos, y: here.y + here.v * h * here.sin, h: here.h - here.w * h };
    const a = this.seen(was, here), b = this.seen(pts, here), a0 = this.seen(was, before), b0 = this.seen(pts, before);
    for (let k = 0; k < a.length; k++) { this.left[k] += a[k] - b[k]; this.going[k] += clamp((a[k] - a0[k] - b[k] + b0[k]) / h, -5, 5); }
  }
  /** Returns { path: [[x, y], ...], opacity, end }. lead: how far ahead what we follow is, and how much faster than us it goes. */
  step(clock, dt, on, end, lead) {
    this.show = approach(this.show, on && this.now ? 1 : 0, dt, PATH_FADE_S);
    if (!this.now || (this.show <= 0 && !on)) return { path: [], opacity: 0, end: this.end.value ?? PATH_FAR_M };
    this.seen(this.now, clock, this.y);
    for (let k = 0; k < PATH_AT.length; k++) { settle(this.left, this.going, k, PATH_GLIDE, dt); this.y[k] += this.left[k]; }
    const nose = this.y[1] + (this.y[2] - this.y[1]) * (NOSE_M - PATH_AT[1]), path = PATH_AT.map((x, k) => [x, this.y[k] - nose * (1 - smooth(x, NOSE_M, NOSE_M + ANCHOR_M))]);
    const own = clamp(Math.min(Number.isFinite(end) ? end : PATH_FAR_M, this.turns), PATH_MIN_END_M, PATH_FAR_M), behind = lead ? Math.max(NOSE_M + 1.2, lead.forward + 1) : Infinity;
    this.end.to(Math.min(own, behind), 3.2, dt, 30, behind < own ? lead.speed : 0);
    return { path, opacity: easy(this.show), end: this.end.value };
  }
}

/** The road as the model tells it, and the one that goes while another comes. */
class Ground {
  constructor(clock, near) { this.clock = clock; this.near = near; this.lines = new Lines(near); this.leaving = []; this.model = new ModelRoad(); this.change = new LaneChange(); this.sureAt = -99; this.heard = 0; }
  reset() { this.leaving = []; this.lines.reset(); this.sureAt = -99; }
  /** A picture's road: into the one we have, or a new one that takes its place when it is another road. */
  road(road, pose) { if (!this.lines.hear(road, pose)) this.instead(road, pose); }
  instead(road, pose) { this.lines.lose(); this.leaving.push(this.lines); this.lines = new Lines(this.near); this.lines.hear(road, pose); }
  /** st: the live state; pose: where we were when the model's last picture was taken. Returns [{ lines, w: how much of it there is }], ours the last if there is one now. */
  step(st, pose, t, dt) {
    const { clock, lines } = this, { md, told, at, cs } = st;
    if (md && t - at.model < MODEL_FRESH_S && told.md.n !== this.heard) {
      this.heard = told.md.n;
      const road = this.model.read(md, lines.width);
      if (lines.keep(this.change, md, pose, { signal: +cs.right - +cs.left, speed: clock.v }, road)) { this.relook(road, md); if (!this.change.unseen) this.sureAt = t; }
      else if (road?.sure) { this.road(road, pose); this.sureAt = t; }
      else if (!(lines.total && lines.sure && t - this.sureAt < SURE_S)) {      // only where we mean to go: a lane's width along it
        if (!road) lines.lose(); else if (lines.total && lines.sure) this.instead(road, pose); else this.road(road, pose);
      }
    } else if (!(t - at.model < LATE_S)) lines.lose();
    const there = this.lines.update(clock, dt), roads = [];
    this.leaving = this.leaving.filter((one) => one.update(clock, dt));
    for (const one of this.leaving) roads.push({ lines: one, w: easy(one.show) * one.square });
    if (there) roads.push({ lines: this.lines, w: easy(this.lines.show) * this.lines.square });
    return { lines: there ? this.lines : null, roads };
  }
  /** While a lane change goes on a line takes the look that is told now of the line that lies where it lies, 8 m ahead, whatever number either has. */
  relook(road, md) {
    const { lines } = this, own = lines.toldAt(LOOK_AT_M), lane = (i) => (lateral(md.ll[i], LOOK_AT_M) - own) / lines.width + 0.5;
    for (const l of road?.lines || []) {
      const at = lane(l.place + 1), place = Math.round(at), o = l.known && Math.abs(at - place) < 0.3 && lines.tracks.find((k) => k.place === place);
      if (o) lines.look(o, l.style, l.color);
    }
    // the model is hardly sure of any line then, but the car's camera tells what is left and right of us: the lines on either side of our middle
    const middle = -own / lines.width + 0.5;
    if (Math.abs(middle - Math.round(middle)) > 0.12) for (const i of [1, 2]) {
      const o = md.solid[i] && md.colours[i] && lines.tracks.find((k) => k.place === Math.floor(middle) + i - 1);
      if (o) lines.look(o, md.solid[i] === 1 ? 'solid' : 'dashed', md.colours[i]);
    }
  }
}

export class Motion {
  /** behind: metres ahead of the camera (less than 0) where the road that is drawn begins. */
  constructor(behind) {
    this.time = new CommaTime(); this.clock = new EgoClock(); this.ground = new Ground(this.clock, behind); this.tracks = new Tracks(); this.way = new Way(); this.soft = new Soft();
    this.light = new TrafficLight(); this.lightAt = new Follow(); this.lightSide = new Follow(); this.t = null; this.heard = { cs: 0, md: 0, rs: 0 }; this.leadAt = -99; this.seen = { way: [], changing: false };
  }
  reset() { this.seen = { way: [], changing: false }; this.clock.reset(); this.ground.reset(); this.tracks.reset(); this.way = new Way(); this.heard = { cs: 0, md: 0, rs: 0 }; }

  /** Once a drawn frame. input: input.js viewInput; st: LiveState. Returns what there is to draw. */
  update(input, st, t) {
    if (this.t !== null && (t < this.t || t - this.t > 1)) this.reset();
    const { clock, time, heard } = this, { told, md, cs } = st, dt = this.t === null ? 0 : t - this.t, { live } = input;
    this.t = t;
    // our own way first: everything else lies on it
    const moved = told.cs.n !== heard.cs, pictured = !!md && told.md.n !== heard.md;
    if (moved) time.hear(told.cs.made, told.cs.at);
    const movedAt = time.ours(told.cs.made, told.cs.at - CS_LATE_S), modelAt = md ? time.ours(md.eof, told.md.at - MODEL_LATE_S) : t;
    if (pictured) time.hear(told.md.made, told.md.at);
    if (moved) {
      heard.cs = told.cs.n;
      const way = cs.v > 0 && cs.gear === 'R' ? -1 : 1;      // our wheels tell how fast but not that it is backward
      clock.hearSpeed(movedAt, way * cs.v, way * cs.a); clock.hearWheel(movedAt, cs.wheel);
    }
    if (pictured && md.turn) clock.hearTurn(modelAt, md.turn.rates, md.turn.times);
    clock.advance(t);
    const along = live ? steadyPath(pointsOf(md.path)) : [], pose = clock.at(modelAt);
    pose.t = modelAt;
    if (pictured) heard.md = told.md.n;
    // (one that ends near ahead of us because we stop may point anywhere: the last one stays; not where it ends there because it turns off)
    if (live && pictured && along.length > 1 && (along[along.length - 1][0] > WAY_LEAST_M || turnsOff(along, Math.abs(clock.v) < 0.5) || !this.way.now)) this.way.hear(along, pose, clock);
    if (!live || pictured) this.seen = { way: along, changing: live && !!md.change };      // (a picture that counts for nothing does not turn the camera)
    const ours = PATH_AT.map((x, k) => [x, this.way.y[k]]), { lines, roads } = this.ground.step(st, pose, t, dt);
    const signal = this.shine(input, lines ? (x) => lines.at(lines.lat, x) : (x) => lateralAt(ours, Math.max(0, x)), t, dt);
    // the cars; where radarState tells of nobody, or does not come, it is the model that says whom we follow: with each of its pictures, no
    // matter how often a radarState comes meanwhile
    const radar = told.rs.n !== heard.rs, byModel = !!input.lead?.model || t - told.rs.at >= RADAR_STALE_S;
    heard.rs = told.rs.n;
    if (byModel ? live && pictured : radar) this.follow(input.lead, byModel ? time.ours(told.md.made, told.md.at - CS_LATE_S) : time.ours(told.rs.made, told.rs.at - CS_LATE_S), t);
    else if (byModel && radar && t - this.leadAt > LEAD_GONE_S) this.tracks.nobody();
    if (!live) st.seen.length = 0;
    const cars = this.tracks.update(st.seen, clock, t, lines, input.bsm), first = cars.find((c) => c.lead);
    // our way ends behind the car we follow
    const ahead = first && Math.abs(first.lateral - lateralAt(ours, Math.max(0, first.forward))) < 2 ? { forward: first.forward, speed: first.speed - clock.v } : null;
    const way = this.way.step(clock, dt, input.engaged && along.length > 1, input.pathEnd, ahead);
    return { ...this.soft.update(input, t), cars, roads, lines, signal, lead: first ? { forward: Math.max(0, first.forward - RADAR_AHEAD_M) } : null,
      path: way.path, pathOpacity: way.opacity, pathEnd: way.end, way: this.seen.way, changing: this.seen.changing, speed: clock.v, turning: clock.w };
  }
  /** Whom we follow: what radarState says, or the model where that says nothing (told at `at`). One that is only kept for a moment is
   * nothing new: its track goes on by itself. */
  follow(lead, at, t) {
    if (!lead) { if (t - this.leadAt > LEAD_GONE_S) this.tracks.nobody(); return; }
    this.leadAt = t;
    if (lead.held) this.tracks.hold(at); else this.tracks.follow({ x: lead.forward + RADAR_AHEAD_M, y: lead.lateral, speed: lead.speed, radar: lead.radar }, at, this.clock, t);
  }
  /** The light stays where it is while we drive up to it. middle(x): how far to the right the middle of our lane is there. */
  shine({ plan, pathEnd }, middle, t, dt) {
    const before = this.light.show, signal = this.light.update(plan || undefined, Number.isFinite(pathEnd) ? pathEnd : null, t, dt, this.clock.v);
    if (!signal) return null;
    if (before <= 0) { this.lightAt.jump(signal.forward); this.lightSide.jump(middle(signal.forward)); }
    const held = signal.forward <= 7 || signal.forward >= 60;
    signal.forward = this.lightAt.to(signal.forward, 2.5, dt, 14, held ? 0 : -this.clock.v);
    signal.lateral = this.lightSide.to(middle(Math.max(0, signal.forward)), 3, dt, 6); signal.show = easy(signal.show);
    return signal;
  }
}
