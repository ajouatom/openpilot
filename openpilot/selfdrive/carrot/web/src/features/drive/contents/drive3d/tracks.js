// The other cars: one track each, on the ground (clock.js), from the radars' objects and from whom the comma follows. Between what they say a
// track goes on at its own speed; what is drawn glides to it.
import { SCENE_FAR_M, approach, smooth } from './model.js';
import { Follow, settle } from './clock.js';
import { TOWARD_US } from './radar.js';

const RADAR_LATE_S = 0.11, LEAD_LATE_S = 0.06;       // measured on logs: when what they say was so
const FADE_S = 0.35, WAIT_S = 0.2, HOLD_S = 0.45;
/** Who drives the other way after all is turned round once that has been told for so long. No car turns on the spot: its circle is so wide. */
const ROUND_S = 0.5, CIRCLE_M = 5.5, CREEP = 4 * Math.PI / 180;
const LANE_AFTER_S = 0.5, LANE_ROOM_M = 0.45;
const FAR_M = 90, BACK_M = -7, SIDE_M = 9;
const GLIDE = 5, GLIDE_MPS = 4, TURN = 4, TURN_MOST = Math.PI / 3;
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v)), RAD = Math.PI / 180;

/** How sure a track is of where it is and how fast, along one axis; `gain` gives what of a difference goes into its place and its speed. */
class Doubt {
  constructor(place, speed) { this.a = place * place; this.b = 0; this.c = speed * speed; }
  pass(dt, push) { this.a += dt * (2 * this.b + dt * this.c) + push * dt ** 3 / 3; this.b += dt * this.c + push * dt * dt / 2; this.c += push * dt; }
  place(noise) { const s = this.a + noise * noise, k = this.a / s, l = this.b / s; this.c -= l * this.b; this.b *= 1 - k; this.a *= 1 - k; return [k, l]; }
  speed(noise) { const s = this.c + noise * noise, k = this.b / s, l = this.c / s; this.a -= k * this.b; this.b *= 1 - l; this.c *= 1 - l; return [k, l]; }
}

let made = 0;
class Track {
  constructor(t, x, y, vx, vy) {
    this.key = `t${++made}`; this.t = t; this.born = t; this.x = x; this.y = y; this.vx = vx; this.vy = vy; this.on = new Doubt(1.5, 1); this.side = new Doubt(0.8, 1.5);
    this.radar = this.told = -99; this.radarId = ''; this.dyn = 0; this.left = new Float64Array(2); this.going = new Float64Array(2); this.show = 0; this.shown = false; this.lead = false; this.oncoming = false;
    this.roundFor = 0; this.turn = new Follow(); this.lane = null; this.laneFor = 0; this.shift = new Follow(); this.glow = 0; this.confirmed = false; this.heard = 0;
  }
  at(t) { const d = t - this.t; return [this.x + this.vx * d, this.y + this.vy * d]; }
  get last() { return Math.max(this.radar, this.told); }
  /** What was seen at `t` from the pose p: dx, dy (metres on and to the right of where it should have been), noise of either, rate: how much
   * faster it goes on than it should, and its noise. */
  correct(t, p, now, dx, dy, noise, noiseSide, rate, noiseRate) {
    const [bx, by] = this.at(now), ux = this.vx, uy = this.vy, dt = t - this.t;
    if (dt > 0) { this.x += this.vx * dt; this.y += this.vy * dt; this.t = t; this.on.pass(dt, 5); this.side.pass(dt, 0.8); }
    const [k, l] = this.on.place(noise), [m, n] = this.side.place(noiseSide), ay = m * dy, vy = n * dy, [q, r] = this.on.speed(noiseRate), d = rate - l * dx;
    const ax = k * dx + q * d, vx = l * dx + r * d, c = Math.cos(p.h), s = Math.sin(p.h);
    this.x += ax * c + ay * s; this.y += -ax * s + ay * c; this.vx += vx * c + vy * s; this.vy += -vx * s + vy * c;
    const [x, y] = this.at(now);
    this.left[0] += bx - x; this.left[1] += by - y; this.going[0] += ux - this.vx; this.going[1] += uy - this.vy;
    this.heard++;
  }
  /** Where it is drawn now, on the ground. */
  drawn(now, dt) {
    settle(this.left, this.going, 0, GLIDE, dt, GLIDE_MPS); settle(this.left, this.going, 1, GLIDE, dt, GLIDE_MPS);
    const [x, y] = this.at(now);
    return [x + this.left[0], y + this.left[1]];
  }
}

export class Tracks {
  constructor() { this.reset(); this.sin = 0; this.cos = 1; }
  reset() { this.all = []; this.t = null; }

  start(t, p, o, speed) {
    const c = Math.cos(p.h), s = Math.sin(p.h), k = new Track(t, p.x + o.x * c + o.y * s, p.y - o.x * s + o.y * c, speed * c, -speed * s);
    this.all.push(k);
    return k;
  }
  /** All that the radars see at once (state.js): each to the track it is nearest to, the nearest pairs first. */
  radar(seen, t, clock, now) {
    const at = t - RADAR_LATE_S, p = clock.at(at), c = Math.cos(p.h), s = Math.sin(p.h), pairs = [], taken = new Set();
    for (const o of seen) for (const k of this.all) {
      const [gx, gy] = k.at(at), ax = gx - p.x, ay = gy - p.y, dx = o.x - (ax * c - ay * s), dy = o.y - (ax * s + ay * c), far = Math.hypot(dx / (2.5 + (k.radar > -99 ? 0.03 : 0.14) * o.x), dy / (1.4 + 0.03 * o.x));
      if (far < 1) pairs.push([far - (k.radarId === o.id ? 0.6 : 0), o, k, dx, dy]);
    }
    pairs.sort((a, b) => a[0] - b[0]);
    for (const [, o, k, dx, dy] of pairs) if (!o.track && !taken.has(k)) { o.track = k; o.dx = dx; o.dy = dy; taken.add(k); }
    for (const o of seen) {
      let k = o.track;
      if (!k) {
        if (!(o.x < FAR_M && Math.abs(o.y) < SIDE_M + 1)) continue;
        k = this.start(at, p, o, p.v + o.rate); o.dx = o.dy = 0;
      }
      // it tells how fast that goes away along the ray: that much of it is along our way
      const side = o.y / Math.max(3, o.x), on = p.v + o.rate * Math.sqrt(1 + side * side) - (k.vx * s + k.vy * c) * side;
      k.correct(at, p, now, o.dx, o.dy, 0.3, 0.35 + 0.02 * o.x, on - (k.vx * c - k.vy * s), 0.35);
      k.radar = t; k.radarId = o.id; k.dyn = o.dyn;
    }
  }
  /** Whom the comma follows: { x, y (right), speed, radar }, told at t. */
  follow(lead, t, clock, now) {
    const at = t - LEAD_LATE_S, p = clock.at(at), c = Math.cos(p.h), s = Math.sin(p.h);
    let best = null, far = 1;
    for (const k of this.all) {
      const [gx, gy] = k.at(at), ax = gx - p.x, ay = gy - p.y, dx = lead.x - (ax * c - ay * s), dy = lead.y - (ax * s + ay * c);
      const d = Math.hypot(dx / (3 + (lead.radar ? 0.06 : 0.14) * lead.x), dy / (1.6 + 0.03 * lead.x)) - (k.lead ? 0.4 : 0);
      if (d < far) { far = d; best = { k, dx, dy }; }
    }
    const { k, dx, dy } = best || { k: this.start(at, p, lead, lead.speed), dx: 0, dy: 0 };
    for (const o of this.all) o.lead = o === k;
    k.confirmed = true;
    if (t - k.radar > 0.3) k.correct(at, p, now, dx, dy, lead.radar ? 0.5 : 1 + 0.05 * lead.x, 0.4 + 0.01 * lead.x, lead.speed - (k.vx * c - k.vy * s), lead.radar ? 0.5 : 1.5);
    k.told = t;
  }
  nobody() { for (const k of this.all) k.lead = false; }
  /** Nobody tells the one we follow just now (t): it is not gone yet. */
  hold(t) { for (const k of this.all) if (k.lead) k.told = Math.max(k.told, t); }

  /** Once a drawn frame. heard: LiveState.seen, emptied here; lines: our road (lines.js) or null; warned: the blind spot lamps [left, right].
   * Returns the cars, the furthest first. */
  update(heard, clock, t, lines, warned) {
    const dt = this.t === null ? 0 : t - this.t, out = [], { cos: c, sin: s } = clock;
    this.t = t; this.sin = s; this.cos = c;
    for (const { seen, t: at } of heard.splice(0)) if (t - at < 1) this.radar(seen, at, clock, t);
    for (const k of this.all) {
      const age = t - k.last, [gx, gy] = k.drawn(t, dt), dx = gx - clock.x, dy = gy - clock.y, x = dx * c - dy * s, y = dx * s + dy * c;
      const on = k.vx * c - k.vy * s, across = k.vx * s + k.vy * c, speed = Math.hypot(on, across);
      const room = k.show > 0 ? 1.5 : 0, here = x > BACK_M - room && x < FAR_M + 3 * room && Math.abs(y) < SIDE_M + room && age < HOLD_S;
      const wanted = here && k.heard > 2 && (t - k.born > (!k.confirmed || k.on.c < 9 ? WAIT_S : 2 * WAIT_S) || k.lead) && !this.covered(k, t);
      const fresh = wanted && !k.shown;
      if (fresh) { k.shown = true; k.left.fill(0); k.going.fill(0); }
      k.show = approach(k.show, wanted ? 1 : 0, dt, FADE_S);
      if (k.show <= 0) { k.shown = false; continue; }
      // which way it looks: along the road, or the way it goes where that is another one
      const way = lines ? Math.atan(lines.slopeAt(clamp(x + 2, 0, SCENE_FAR_M))) : 0;
      const toward = k.dyn === TOWARD_US || on < -2.5 ? true : on > 1 ? false : k.oncoming;
      if (toward === k.oncoming) k.roundFor = 0; else if (fresh || (k.roundFor += dt) > ROUND_S) { k.oncoming = toward; k.roundFor = 0; }
      const sign = k.oncoming ? -1 : 1, bend = Math.atan2(across * sign, on * sign), off = Math.atan2(Math.sin(bend - way), Math.cos(bend - way)), odd = Math.abs(off) / RAD;
      const was = k.turn.value, heading = way + clamp(off, -2.4, 2.4) * smooth(speed, 2, 5) * smooth(odd, 7, 18);
      if (fresh || was === null) k.turn.jump(heading); else k.turn.to(heading, TURN, dt, TURN_MOST);
      if (!fresh && was !== null && dt > 0) { const most = Math.min(TURN_MOST, speed / CIRCLE_M + CREEP) * dt; if (Math.abs(k.turn.value - was) > most) k.turn.jump(was + Math.sign(k.turn.value - was) * most); }
      const shift = this.settleIn(k, x, y, odd, lines, dt);
      k.glow = approach(k.glow, x < 8 && ((warned[0] && y < -1.5) || (warned[1] && y > 1.5)) ? 1 : 0, dt, 0.25);
      out.push({ key: k.key, lateral: y + shift, forward: x, lead: k.lead, oncoming: k.oncoming, glow: k.glow, opacity: k.show * k.show * (3 - 2 * k.show), heading: k.turn.value, speed: on, rush: on - clock.v });
    }
    this.all = this.all.filter((k) => k.show > 0 || t - k.last < 1);
    return out.sort((a, b) => b.forward - a.forward);
  }
  /** Two of them where only one can be: the one we follow stays, or the older. */
  covered(k, t) {
    const [x, y] = k.at(t);
    for (const o of this.all) {
      if (o === k || t - o.last > 0.3) continue;
      if (!(((o.lead - k.lead) || (k.born - o.born) || (o.key < k.key ? 1 : -1)) > 0)) continue;
      const [a, b] = o.at(t), dx = a - x, dy = b - y, far = Math.hypot(dx, dy);
      if (far < 2.2 || (far < 6 && Math.abs(dx * this.sin + dy * this.cos) < 1.6)) return true;
    }
    return false;
  }
  /** Cars in the lane next to ours run near its middle: how far over it is drawn. One that changes lanes does it once it has been over the line for a while. */
  settleIn(k, x, y, odd, lines, dt) {
    let to = 0;
    // the lanes are counted from another one when we go over into it: his own is the same
    if (k.road !== lines) k.lane = null; else if (lines && k.lane !== null) k.lane -= lines.lanes - k.lanes;
    k.road = lines; k.lanes = lines?.lanes;
    const sure = lines && odd < 25 ? lines.show * (1 - smooth(x, 55, 85)) : 0;
    if (sure > 0) {
      const w = lines.width, d = (y - lines.at(lines.lat, x)) * lines.at(lines.cos, x), n = Math.round(d / w);
      const rim = lines.rims[n < 0 ? 0 : 1], past = lines.at(rim.glow, x) > 0.5 && Math.abs(n) * w + 0.3 > lines.at(rim.dist, x);
      if (past || (Math.abs(n) > 1 && (n < lines.left - 0.5 || n + 1 > lines.right + 0.5))) k.lane = null;        // no lane of ours there
      else {
        if (k.lane === null) { k.lane = n; k.laneFor = 0; } else if (n !== k.lane) { k.laneFor += dt; if (k.laneFor >= LANE_AFTER_S || Math.abs(d / w - k.lane) > 1.2) { k.lane = n; k.laneFor = 0; } } else k.laneFor = 0;
        const off = d - k.lane * w, r = LANE_ROOM_M * Math.tanh(off / LANE_ROOM_M);
        to = (r - off) * sure;
      }
    } else k.lane = null;
    if (k.shift.value === null) return k.shift.jump(to);
    return k.shift.to(to, 3, dt, 1.6);
  }
}
