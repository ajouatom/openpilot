// The road: the middle of our lane as a row of places on the ground, 2.5 m apart, with everything that runs along it (the lines, their dashes, where
// the road ends). A place stays where it is while we drive over it. Each picture of the model moves it a little across the road, the less the further
// ahead it is, and what is drawn glides there.
import { EDGE_OUT_M, SCENE_FAR_M, aheadOnly, approach, forwardSamples, lateralAt, smooth, steadyPath } from './model.js';
import { Follow, settle } from './clock.js';
import { BENDS_AT_M, lateral } from './lane_change.js';
import { DASH, aside } from './look.js';
import { soundMiddle } from './state.js';

const STEP_M = 2.5, MOST = 100, BACK_MOST = 40, BACK_M = 56, ON_M = SCENE_FAR_M + 6, NEAR_X = 25;
const FADE_S = 0.3, SHOW_S = 0.4, GONE_S = 3;
const ODD_SHARE = 0.36, ODD_FOR = 5;             // so far off (of a lane) it is another road, once that many pictures say so
const EDGE_JUMP_M = 0.9, EDGE_FOR = 3;           // an end of the road that is somewhere else goes and comes again there
const WAVER_S = 0.3, CALM_S = 0.8, SWING = [1, 2.4], SURE_M = 25, TAIL_M = 12, ASKEW = [0.45, 0.68];      // m/s across the road; the cosine of how far it has turned from us
const GLIDE = 4, WIDTH_RATE = 3, JOIN = 0.16;
const PAST_M = 0.15, WITHIN_M = 0.4, PAST_NEAR_M = 50;      // a line this near the road's end, or beyond it, is not one; it is again this far within
const BESIDE_M = 8, NEW_AT = 0.3, ASKS_S = 1;                 // while we may change lanes: a line that was not seen before is one of ours that near to its place (lanes), and what it looks like is asked for until so long after the first answer
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
/** Two drawings of the same thing changing places: the new one comes in over the old one, which leaves after that, so that where both have paint
 * nothing gets fainter on the way. */
const comes = (w) => Math.min(1, 2 * w), leaves = (w) => Math.min(1, 2 * (1 - w));
/** How far off a message's road is x metres ahead (m), and how much a place may have moved by the next one (m²): a place takes over the more of
 * a message the less sure it is of itself, so that far ones, which swing, wait until we are nearer. */
const off_ = (x) => 0.08 + 0.6 * (Math.max(0, x) / 60) ** 2, Q = [0.0003, 0.005], drift = (x) => Q[0] + Q[1] * (Math.max(0, x) / 60) ** 4;

/** The middle a message tells: x ahead, y to the right at its points, with a smooth curve through them. */
class Middle {
  constructor(xy) {
    const n = this.n = xy.length >> 1; this.x = new Float64Array(n); this.y = new Float64Array(n); this.m = new Float64Array(n);
    for (let i = 0; i < n; i++) { this.x[i] = xy[2 * i]; this.y[i] = xy[2 * i + 1]; }
    for (let i = 0; i < n; i++) { const a = Math.max(0, i - 1), b = Math.min(n - 1, i + 1); this.m[i] = (this.y[b] - this.y[a]) / (this.x[b] - this.x[a]); }
    this.bends = [this.bend(0, Math.min(n - 1, 5)), this.bend(Math.max(0, n - 6), n - 1)];
    for (const [i, k] of [[0, 1], [n - 1, n - 2]]) this.m[i] += this.bends[i ? 1 : 0] * (this.x[i] - this.x[k]) / 2;      // (a slope between two points is that half way)
    this.from = this.x[0]; this.to = this.x[n - 1]; this.lateral = 0; this.slope = 0; this.i = 0; this.f = 0;
  }
  /** How it bends between two of its points (1/m). */
  bend(a, b) { return b - a < 3 ? 0 : clamp((this.m[b] - this.m[a]) / (this.x[b] - this.x[a]), -0.02, 0.02); }
  /** Into lateral and slope: where it is at x, beyond its ends as it bends there; i, f: between which points. */
  at(x) {
    const { n } = this;
    let i = 0;
    while (i < n - 2 && this.x[i + 1] < x) i++;
    const h = this.x[i + 1] - this.x[i], u = (x - this.x[i]) / h, v = 1 - u;
    this.i = i; this.f = clamp(u, 0, 1);
    if (u <= 0 || u >= 1) { const k = u <= 0 ? i : i + 1, on = clamp(x - this.x[k], -40, 40), bend = this.bends[u <= 0 ? 0 : 1]; this.slope = this.m[k] + bend * on; this.lateral = this.y[k] + (this.m[k] + bend * on / 2) * on + this.slope * (x - this.x[k] - on); return this; }
    this.lateral = this.y[i] * v * v * (1 + 2 * u) + this.y[i + 1] * u * u * (3 - 2 * u) + h * u * v * (this.m[i] * v - this.m[i + 1] * u);
    this.slope = this.m[i] * v + this.m[i + 1] * u;
    return this;
  }
}

/** How the model's path runs is told unevenly from point to point: evened out over so many metres of it. */
const EVEN_M = 1.5, FIRST = 7, ROOM = 8, PLACE_MOST = 1000;
/** The curve along `points` ([ahead, to the right], ...) as places `step` metres apart on it from near to end: { m, x, y, s, c } (s, c: sin
 * and cos of the way it runs). It is a cubic spline through them whose direction is evened out, so that its edges have no corners. There
 * are none of points that are no numbers or do not lie ever further ahead. */
export function rounded(points, near, end, step = 0.5) {
  if (points.length < 2 || !(end - near < PLACE_MOST) || !points.every(([x, y], i) => Number.isFinite(x + y) && (!i || x > points[i - 1][0]))) return { m: 0, x: [], y: [], s: [], c: [] };
  const n = points.length, X = (i) => points[i][0], Y = (i) => points[i][1], bend = new Float64Array(n), up = new Float64Array(n);
  for (let i = 1; i < n - 1; i++) {      // (it runs straight at both its ends)
    const a = X(i) - X(i - 1), b = X(i + 1) - X(i), d = 2 * (a + b) - a * up[i - 1];
    up[i] = b / d; bend[i] = (6 * ((Y(i + 1) - Y(i)) / b - (Y(i) - Y(i - 1)) / a) - a * bend[i - 1]) / d;
  }
  for (let i = n - 2; i > 0; i--) bend[i] -= up[i] * bend[i + 1];
  let i = 0, lateral = 0, slope = 0;
  const at = (x) => {
    while (i < n - 2 && X(i + 1) < x) i++;
    while (i > 0 && X(i) > x) i--;
    const h = X(i + 1) - X(i), u = clamp((x - X(i)) / h, 0, 1), v = 1 - u;
    slope = (Y(i + 1) - Y(i)) / h + h / 6 * ((3 * u * u - 1) * bend[i + 1] - (3 * v * v - 1) * bend[i]);
    lateral = Y(i) * v + Y(i + 1) * u + h * h / 6 * ((v * v * v - v) * bend[i] + (u * u * u - u) * bend[i + 1]) + slope * (x - X(i) - u * h);
  };
  // which way it runs, also a little beyond end; before near it bends as it does after it
  const wide = Math.ceil(2.5 * EVEN_M / step), share = Array.from({ length: wide + 1 }, (_, k) => Math.exp(-((k * step / EVEN_M) ** 2) / 2)), way = [];
  at(near);
  const from = lateral, most = 2 * wide + 1 + ROOM * Math.max(0, end - near) / step;       // (however steep it is: only so far along it)
  for (let x = near, more = -1; more < 2 * wide && way.length < most; more += x > end || more >= 0 ? 1 : 0) { at(x); way.push(Math.atan(slope)); x += step / Math.sqrt(1 + slope * slope); }
  let first = 0;       // the way it sets out: of a straight run through the first few of them
  for (let k = 0; k < FIRST; k++) first += way[Math.min(way.length - 1, k)] * (4 * FIRST - 2 - 6 * k) / (FIRST * (FIRST + 1));
  const even = (k) => {
    let sum = way[Math.min(way.length - 1, k)], all = 1;
    for (let j = 1; j <= wide; j++) { sum += share[j] * ((k >= j ? way[k - j] : 2 * first - way[j - k]) + way[Math.min(way.length - 1, k + j)]); all += 2 * share[j]; }
    return sum / all;
  };
  const out = { m: 0, x: [], y: [], s: [], c: [] };
  for (let k = 0, x = near, y = from, turn = even(0), last = false; k < way.length; k++) {
    out.x.push(x); out.y.push(y); out.s.push(Math.sin(turn)); out.c.push(Math.cos(turn));
    if (last) break;
    const next = even(k + 1), mid = (turn + next) / 2, go = Math.min(step, (end - x) / Math.cos(mid));
    last = go < step || !(go > 0); x += go * Math.cos(mid); y += go * Math.sin(mid); turn += (next - turn) * go / step;
  }
  out.m = out.x.length;
  return out;
}

const FIT_AT = Array.from({ length: 11 }, (_, i) => i / 10);
/** [a, b, c] of the curve a + b u + c u² nearest to the values at AT (u: 0..1 over the first 40 m). */
function curveThrough(values) {
  const s = [0, 0, 0, 0, 0], r = [0, 0, 0];
  FIT_AT.forEach((u, i) => { for (let k = 0, p = 1; k < 5; k++, p *= u) { s[k] += p; if (k < 3) r[k] += p * values[i]; } });
  const m = [[s[0], s[1], s[2], r[0]], [s[1], s[2], s[3], r[1]], [s[2], s[3], s[4], r[2]]];
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) {
    if (i === j) continue;
    const f = m[j][i] / m[i][i];
    for (let k = i; k < 4; k++) m[j][k] -= f * m[i][k];
  }
  return m.map((row, i) => row[3] / row[i]);
}


const LINE_ON = 0.5, LINE_OFF = 0.3, EDGE_ON = 1.1, EDGE_OFF = 1.5, AT = Array.from({ length: 21 }, (_, i) => i * 5), FIT_M = 40, PATH_STEEP = 1.7;
/** The road as the model sees it. It says how sure it is of every line; one counts until it is much less so. */
export class ModelRoad {
  constructor() { this.lines = [false, false, false, false]; this.edges = [false, false]; }
  /** md: LiveState.md; width: our lane's before. Returns { middle, wide, sure, lines: [{ place (0: our left one), style, known, color }], left, right: metres to where the road
   * ends at each of the middle's points, or null } or null. */
  read(md, width) {
    const pts = (xy) => { const out = []; for (let i = 0; i < (xy?.[0]?.length || 0); i++) if (Number.isFinite(xy[0][i]) && Number.isFinite(xy[1][i]) && xy[0][i] <= 120) out.push([xy[0][i], xy[1][i]]); return out; };
    const all = md.ll.map(pts), at = (p, x) => lateralAt(p, x);
    for (let i = 0; i < 4; i++) this.lines[i] = all[i].length > 3 && (md.lp[i] ?? 0) >= (this.lines[i] ? LINE_OFF : LINE_ON);
    const [, l, r] = all, [, left, right] = this.lines, path = steadyPath(pts(md.path)), gaps = l.length > 3 && r.length > 3 ? [5, 10, 15, 20, 25].map((x) => at(r, x) - at(l, x)).sort((a, b) => a - b) : null;
    const own = gaps ? gaps[2] : 0, whole = own > 2.4 && own < 4.8, wide = left && right && whole ? own : width, sure = left || right;
    // where no line is seen the road is where we mean to go; one that comes back towards us ends near, but it led further ahead
    const reach = path.length > 3 ? Math.max(path[path.length - 1][0], aheadOnly(path, PATH_STEEP).at(-1)[0]) : 0;
    let to = AT, middle = null;
    if (left && right && whole) middle = (x) => (at(l, x) + at(r, x)) / 2;
    else if (sure) middle = left && !(right && Math.abs(at(r, 10) - width / 2) < Math.abs(at(l, 10) + width / 2)) ? (x) => at(l, x) + wide / 2 : (x) => at(r, x) - wide / 2;
    else if (reach > 15) { middle = (x) => at(path, x); to = AT.filter((x) => x <= reach); }
    else return null;
    const xy = to.flatMap((x) => [x, middle(x)]);
    if (!soundMiddle(xy)) return null;
    const road = { middle: new Middle(xy), wide, sure, lines: [], left: null, right: null };
    for (let i = 0; i < 4; i++) {
      if (!this.lines[i] || Math.abs(at(all[i], 10) - middle(10) - (i - 1.5) * wide) > 1) continue;
      road.lines.push({ place: i - 1, style: md.solid[i] === 1 ? 'solid' : 'dashed', known: md.solid[i] > 0, color: md.colours[i] || 'white' });
    }
    [-1, 1].forEach((side, i) => {
      const line = pts(md.re?.[i]), far = line.length > 3 ? Array.from({ length: 11 }, (_, k) => side * (at(line, k * 4) - middle(k * 4))) : null, std = md.rs?.[i];
      this.edges[i] = !!far && far.every((v) => v > 1 && v < 30) && std >= 0 && std <= (this.edges[i] ? EDGE_OFF : EDGE_ON);
      if (!this.edges[i]) return;
      const [a, b, c] = curveThrough(far);
      road[i ? 'right' : 'left'] = to.map((x) => { const u = Math.min(1, x / FIT_M); return Math.max(0.5, a + b * u + c * u * u); });
    });
    return road;
  }
}

/** Where the road ends on one side (-1 left, 1 right): at each place along it metres from the middle (far) and what is left of the way there, and the same
 * for the drawing at every step: dist: metres to the kerb; glow: how much of it is seen; out: how far the road's surface goes; shut: whether it ends there or melts away. */
class Rim {
  constructor(side, n) {
    this.side = side;
    for (const name of ['to', 'tilt', 'part', 'far', 'left', 'going', 'sure', 'here', 'astray', 'away']) this[name] = new Float64Array(MOST);
    for (const name of ['dist', 'seen', 'out', 'shut', 'glow']) this[name] = new Float64Array(n);
    this.reset();
  }
  reset() { this.on = false; this.show = 0; this.most = 0; this.open = 0; }
  /** Place i: `far` metres and `sure` (0, 1) as this picture has it. */
  hear(i, far, sure, gain, fresh) {
    if (fresh) { this.far[i] = far; this.left[i] = this.going[i] = 0; this.sure[i] = sure; this.here[i] = 0; this.astray[i] = this.away[i] = 0; return; }
    this.sure[i] = sure;
    if (!sure) return;
    if (this.here[i] < 0.02) { this.far[i] = far; this.left[i] = this.going[i] = 0; this.astray[i] = this.away[i] = 0; return; }     // nothing of it is seen: it may begin anywhere
    const off = far - this.far[i];
    this.astray[i] = Math.abs(off) > EDGE_JUMP_M ? this.astray[i] + 1 : 0;
    if (this.astray[i] >= EDGE_FOR) this.away[i] = 1;
    if (!this.astray[i]) { this.far[i] += off * gain; this.left[i] -= off * gain; }
  }
  move(from, to) { for (const name of ['far', 'left', 'going', 'sure', 'here', 'astray', 'away']) this[name][to] = this[name][from]; }
  /** Place i on the way to where it belongs. */
  glide(i, dt) {
    settle(this.left, this.going, i, GLIDE, dt);
    this.here[i] = approach(this.here[i], this.away[i] ? 0 : this.sure[i], dt, FADE_S);
  }
  /** The slopes at the points: a curve through them without humps of its own. */
  bend(kx, count) {
    const { to, tilt } = this;
    for (let i = 0; i < count; i++) {
      const a = i ? (to[i] - to[i - 1]) / (kx[i] - kx[i - 1]) : 0, b = i < count - 1 ? (to[i + 1] - to[i]) / (kx[i + 1] - kx[i]) : 0;
      tilt[i] = a * b > 0 ? 2 * a * b / (a + b) : 0;
    }
  }
  /** Step j of the drawing: u of the way from place i to the next, h metres. Where it is not the same end of the road from one place to the next each
   * goes on by itself, less and less, up to the other. */
  lay(j, i, h, u) {
    const { to, tilt, part } = this;
    if (u <= 0 || u >= 1) { const k = u <= 0 ? i : i + 1; this.dist[j] = to[k]; this.seen[j] = part[k]; return; }
    const v = 1 - u, a = part[i] * v, b = part[i + 1] * u, apart = smooth(Math.abs(to[i + 1] - to[i]), 0.5, 1.3);
    this.dist[j] = to[i] * v * v * (1 + 2 * u) + to[i + 1] * u * u * (3 - 2 * u) + h * u * v * (tilt[i] * v - tilt[i + 1] * u);
    this.seen[j] = a + b;
    if (apart > 0) { this.dist[j] += ((a >= b ? to[i] : to[i + 1]) - this.dist[j]) * apart; this.seen[j] += (Math.abs(a - b) - this.seen[j]) * apart; }
  }
  /** base: how far out the last line runs: where the end is not seen that is what there is; trust: how much of the road is shown at each step. */
  step(dt, base, trust) {
    const { dist, seen, out, shut, glow } = this;
    this.show = approach(this.show, this.on ? 1 : 0, dt, FADE_S); this.most = 0;
    let least = 1;
    for (let j = 0; j < dist.length; j++) {
      dist[j] = Math.max(0, dist[j]);
      const s = shut[j] = clamp(seen[j], 0, 1) * this.show;
      out[j] = base + (dist[j] - base) * s + EDGE_OUT_M * s; glow[j] = s * trust[j];
      if (glow[j] > this.most) this.most = glow[j];
      if (s < least) least = s;
    }
    this.open = 1 - least;
  }
}

/** The road. near: how far behind the camera it is drawn. update() once a drawn frame, then stations() and paints() give what to draw. */
export class Lines {
  constructor(near) {
    this.along = Float64Array.from(forwardSamples(near, SCENE_FAR_M, 1.5, 0.08)); const n = this.n = this.along.length;
    // at each step along it: the middle of our lane, which way it runs, metres along the road, how much of it is shown
    for (const name of ['lat', 'slope', 'sin', 'cos', 'sigma', 'way']) this[name] = new Float64Array(n);
    this.trust = new Float64Array(n).fill(1); this.rims = [new Rim(-1, n), new Rim(1, n)];
    // the places: bx, by on the ground (the pictures'), nx, ny across the road to the right, left_, going: what is left of the way there; kx, ky, km: of those drawn now
    for (const name of ['bx', 'by', 'nx', 'ny', 'left_', 'going', 'doubt', 'waver', 'ax', 'ay', 'ad', 'gx', 'gy', 'kx', 'ky', 'km']) this[name] = new Float64Array(MOST);
    this.wideNow = new Follow(3.4); this.reset();
  }
  reset() {
    this.total = 0; this.first = 0; this.count = 0; this.lanes = 0; this.odd = 0; this.silent = 0; this.square = 1; this.show = 0; this.on = false; this.sure = false;
    this.width = this.wide = 3.4; this.tracks = []; this.left = 0; this.right = 1;       // tracks: the lines; left, right: the outermost ones' places
    for (const rim of this.rims) rim.reset();
  }
  lose() { this.on = false; for (const o of this.tracks) o.on = false; for (const rim of this.rims) rim.on = false; }
  /** What a line looks like: the last of its looks, coming in over the one before it. While that is still to be seen another change has to
   * wait, the last one that was asked for (o.next): however often a line changes, there are two at most, and it ends as it was last told. */
  look(o, style, color) {
    const now = o.looks[o.looks.length - 1];
    o.next = null;
    if (now?.style === style && now.color === color) return;
    if (now && comes(now.w) < 1) { o.next = { style, color }; return; }
    if (now) now.w = 1;
    const one = { style, color, w: now ? 0 : 1 };
    o.looks = now ? [now, one] : [one];
  }
  lookOn(o, dt) {
    const now = o.looks[o.looks.length - 1];
    now.w = approach(now.w, 1, dt, FADE_S);
    if (o.next) this.look(o, o.next.style, o.next.color);
    if (now.w >= 1 && o.looks.length > 1 && o.looks[1] === now) o.looks = [now];
  }
  /** Metres to the right of the middle of our lane at a place (0: our left line, 1: our right line). */
  offset(place) { return (place - 0.5) * this.width; }
  at(values, forward) {
    const { along, n } = this;
    let i = 1;
    while (i < n - 1 && along[i] < forward) i++;
    const f = clamp((forward - along[i - 1]) / (along[i] - along[i - 1]), 0, 1);
    return values[i - 1] * (1 - f) + values[i] * f;
  }
  slopeAt(forward) { return this.at(this.slope, forward); }
  /** How far to the right the line at `place` is. */
  lateral(place, forward) { return this.at(this.lat, forward) + this.offset(place) * Math.sqrt(1 + this.slopeAt(forward) ** 2); }
  /** Metres along the road of place i. */
  mark(i) { return (this.first + i) * STEP_M; }

  /** The model's road seen from `pose` (EgoClock.at). Returns false when it is another road than this one. */
  hear(road, pose) {
    const { middle } = road, c = Math.cos(pose.h), s = Math.sin(pose.h);
    this.silent = 0; this.sure = road.sure;
    if (!this.total) { this.lay(road, pose, c, s); this.take(road); return true; }
    const { bx, by, nx, ny, ax, ad, width } = this, near = [];
    for (let i = 0; i < this.total; i++) {
      const dx = bx[i] - pose.x, dy = by[i] - pose.y, x = dx * c - dy * s, y = dx * s + dy * c, sin = nx[i] * c - ny[i] * s, cos = nx[i] * s + ny[i] * c;
      ax[i] = x; ad[i] = NaN;
      if (x < middle.from - 1 || cos < 0.2) continue;
      middle.at(x);
      const across = cos - middle.slope * sin;
      if (across < 0.8 * Math.sqrt(1 + middle.slope * middle.slope)) continue;
      ad[i] = (middle.lateral - y) / across;
      if (x > -2 && x < NEAR_X) near.push(ad[i]);
    }
    near.sort((a, b) => a - b);
    const all = near.length >= 5, off = all ? near[near.length >> 1] : 0, lanes = all ? Math.round(off / width) : 0;
    if (!all || Math.abs(off - lanes * width) > ODD_SHARE * width || near[near.length - 1] - near[0] > 2.2) { this.odd++; return this.odd < ODD_FOR; }
    this.odd = 0;
    if (lanes) { this.over(lanes); for (let i = 0; i < this.total; i++) ad[i] -= lanes * width; }
    for (let i = 0; i < this.total; i++) {
      if (!Number.isFinite(ad[i])) continue;
      const x = ax[i], wide = off_(x), p = this.doubt[i] + drift(x), g = p / (p + wide * wide), way = g * clamp(ad[i], -3 * wide - 0.1, 3 * wide + 0.1);
      this.doubt[i] = (1 - g) * p;
      bx[i] += nx[i] * way; by[i] += ny[i] * way; this.left_[i] -= way;
      this.rimsAt(road, i, x, ad[i] - way, g, false);
    }
    // where one far ahead has come next to the one before it (they went to the side on a road that turned) nothing beyond it can be drawn: laid anew from there
    for (let i = 1; i < this.total; i++) if (ax[i] > NEAR_X && (bx[i] - bx[i - 1]) * ny[i - 1] - (by[i] - by[i - 1]) * nx[i - 1] < 0.4 * STEP_M) { this.total = i; break; }
    this.extend(road, pose, c, s);
    this.take(road);
    return true;
  }
  /** We are in another lane now, so many to the right: the places go over to its middle, and every line keeps its own. */
  over(lanes) {
    const { bx, by, nx, ny, rims } = this, way = lanes * this.width;
    for (let i = 0; i < this.total; i++) { bx[i] += nx[i] * way; by[i] += ny[i] * way; for (const rim of rims) rim.far[i] -= rim.side * way; }
    for (const o of this.tracks) o.place -= lanes;
    this.left -= lanes; this.right -= lanes; this.lanes += lanes;
  }
  /** Where the middle of our lane is x metres ahead of where ax, ay were counted: by what was told, not by what is drawn on its way there. */
  toldAt(x) {
    const { ax, ay } = this;
    let best = NaN;
    for (let i = 1; i < this.total; i++) if (ax[i - 1] <= x && ax[i] > x) { const y = ay[i - 1] + (ay[i] - ay[i - 1]) * (x - ax[i - 1]) / (ax[i] - ax[i - 1]); if (!(Math.abs(y) >= Math.abs(best))) best = y; }
    return best;
  }
  /** How far to the right place i is, seen from `pose` (c, s: of its heading). */
  sideAt(i, pose, c, s) { return (this.bx[i] - pose.x) * s + (this.by[i] - pose.y) * c; }
  track(place) { const o = { place, alpha: 0, past: null, beyond: false, on: true, looks: [] }; this.tracks.push(o); return o; }
  /** The model's picture (md, seen from `pose`) while we may be changing lanes: the road stays where it lies (lane_change.js). road: as the
   * model sees it, only for how it goes on far ahead. Returns false when we are not. */
  keep(change, md, pose, told, road) {
    if (!this.total || !this.sure || !this.tracks.some((o) => o.on)) { change.reset(); return false; }      // (nothing lies there but where we meant to go, or it is on its way out)
    const { bx, by, nx, ny, ax, ay, left_, total } = this, c = Math.cos(pose.h), s = Math.sin(pose.h);
    for (let i = 0; i < total; i++) { const dx = bx[i] - pose.x, dy = by[i] - pose.y; ax[i] = dx * c - dy * s; ay[i] = dx * s + dy * c; }
    const now = change.hear(md, pose.t, { ...told, width: this.width, wide: this.wide }, (x) => this.toldAt(x));
    if (!now) return false;
    if (now.lanes) this.over(now.lanes);
    this.wide += now.wider;
    // it bends as the model has it, and which way it runs beside us is known better from what it did
    const { ll } = md, theirs = (x) => (lateral(ll[1], x) + lateral(ll[2], x)) / 2, [a, b] = BENDS_AT_M, la = this.toldAt(a), sa = theirs(a), turn = ((this.toldAt(b) - la) - (theirs(b) - sa)) / (b - a), ease = 1 - Math.exp(-3 * now.dt);
    for (let i = 0; i < total; i++) {
      const more = ax[i] > b ? (la + (ax[i] - a) * turn + theirs(ax[i]) - sa - ay[i]) * (nx[i] * s + ny[i] * c) * ease * clamp((ax[i] - b) / 10, 0, 1) : 0, way = now.by + (Number.isFinite(more) ? more : 0);
      bx[i] += nx[i] * way; by[i] += ny[i] * way; left_[i] -= way; this.doubt[i] += drift(ax[i]);
    }
    for (let i = 1; i < total - 1; i++) if (ax[i] > b) { const dx = bx[i + 1] - bx[i - 1], dy = by[i + 1] - by[i - 1], l = Math.hypot(dx, dy); if (l > 0.1) { nx[i] = -dy / l; ny[i] = dx / l; } }
    this.extend(road, pose, c, s, true);
    this.odd = 0; this.on = true; this.silent = 0;
    // in the lane that we are in: a line that nobody saw until now, where it belongs, and once we went over into it both of them, seen or not
    const own = this.toldAt(BESIDE_M);
    for (const place of [0, 1]) {
      const l = road?.sure ? road.lines.find((k) => k.place === place) : null, seen = l && Math.abs(lateral(ll[place + 1], BESIDE_M) - own - (place - 0.5) * this.wide) < NEW_AT * this.wide;
      if (!seen && !change.crossed) continue;
      let o = this.tracks.find((k) => k.place === place);
      if (!o) { o = this.track(place); this.look(o, seen ? l.style : 'dashed', 'white'); o.asks = Infinity; }
      else {
        // it was gone: what it looks like now, once somebody says so, who may need a moment to be sure
        if (!o.on) o.asks = Infinity;
        if (pose.t <= o.asks && seen && l.known) { this.look(o, l.style, l.color); o.asks = Math.min(o.asks, pose.t + ASKS_S); }
      }
      o.on = true;
    }
    this.tracks.sort((a, b) => a.place - b.place);
    // and so the kerbs
    for (const rim of this.rims) if (!rim.on && road?.[rim.side < 0 ? 'left' : 'right']) {
      for (let i = 0; i < this.total; i++) { road.middle.at(ax[i]); this.rimsAt(road, i, ax[i], (road.middle.lateral - this.sideAt(i, pose, c, s)) / Math.sqrt(1 + road.middle.slope * road.middle.slope), 1, true, rim); }
      rim.on = true;
    }
    return true;
  }
  /** Where the road ends beside place i, x metres ahead: the picture measures from its own middle, `off` metres to the right of the place. */
  rimsAt(road, i, x, off, gain, fresh, only = null) {
    const { middle } = road;
    middle.at(x);
    for (const rim of this.rims) {
      if (only && rim !== only) continue;
      const dist = road[rim.side < 0 ? 'left' : 'right'], { i: k, f } = middle;
      if (dist) rim.hear(i, clamp(dist[k] * (1 - f) + dist[k + 1] * f, 0, 60) + rim.side * off, 1, gain, fresh); else if (fresh) rim.hear(i, 5, 0, 1, true); else rim.sure[i] = 0;
    }
  }
  /** The first picture: places all along its middle, and straight on behind us. */
  lay(road, pose, c, s) {
    const { middle } = road;
    this.reset(); this.first = 0; this.piece = null;
    let x = middle.from;
    for (let k = 0; x > -BACK_M && k < BACK_MOST; k++) { middle.at(x); x -= STEP_M / Math.sqrt(1 + middle.slope * middle.slope); }
    middle.at(x);
    this.put(0, x, middle.lateral, middle.slope, pose, c, s); this.rimsAt(road, 0, x, 0, 1, true); this.total = 1;
    this.extend(road, pose, c, s);
    this.width = this.wide = this.wideNow.jump(road.wide); this.anew = true;
  }
  put(i, x, y, slope, pose, c, s) {
    const l = Math.sqrt(1 + slope * slope), sin = slope / l, cos = 1 / l;
    this.bx[i] = pose.x + x * c + y * s; this.by[i] = pose.y - x * s + y * c;
    this.nx[i] = -sin * c + cos * s; this.ny[i] = sin * s + cos * c;
    this.left_[i] = this.going[i] = this.waver[i] = 0; this.doubt[i] = off_(x) ** 2; this.ax[i] = x;
  }
  /** Places we left far behind go, new ones come at the far end: from the last one on along the message's middle. beside: only the way it runs
   * there counts, not where it is (null: straight on). */
  extend(road, pose, c, s, beside = false) {
    const { rims, nx, ny } = this, last = this.total - 1, middle = road?.middle || { at() {}, lateral: 0, slope: (ny[last] * s - nx[last] * c) / Math.max(0.3, nx[last] * s + ny[last] * c) };
    let gone = 0;
    while (gone < this.total - 2 && this.ax[gone] < -BACK_M) gone++;
    if (gone) {
      for (let i = gone; i < this.total; i++) { for (const name of ['bx', 'by', 'nx', 'ny', 'left_', 'going', 'doubt', 'waver', 'ax']) this[name][i - gone] = this[name][i]; for (const rim of rims) rim.move(i, i - gone); }
      this.total -= gone; this.first += gone;
    }
    while (this.total < MOST && this.ax[this.total - 1] < ON_M) {
      const i = this.total, k = i - 1, dx = this.bx[k] - pose.x, dy = this.by[k] - pose.y, x0 = dx * c - dy * s, y0 = dx * s + dy * c;
      middle.at(x0); const l0 = 1 / Math.sqrt(1 + middle.slope * middle.slope);
      middle.at(x0 + l0 * STEP_M / 2); const { slope } = middle, l = 1 / Math.sqrt(1 + slope * slope), x = x0 + l * STEP_M, told = y0 + slope * l * STEP_M;
      middle.at(x); const off = beside ? told : told + (middle.lateral - told) * JOIN;      // (what the last one is off by is soon left behind)
      this.put(i, x, off, middle.slope, pose, c, s); this.left_[i] = this.left_[k]; this.going[i] = this.going[k]; this.waver[i] = this.waver[k]; this.doubt[i] = Math.min(off_(x) ** 2, this.doubt[k] + 0.02);
      if (beside) for (const rim of rims) rim.move(k, i); else this.rimsAt(road, i, x, (middle.lateral - off) / Math.sqrt(1 + middle.slope * middle.slope), 1, true);
      this.total++;
      if (l < 0.3) break;
    }
  }
  /** Its lines. The model does not see what one looks like: it keeps the look it had until the car's camera tells another one. */
  take(road) {
    this.lose(); this.on = true; this.silent = 0;
    if (road.lines.length > 1) this.wide = road.wide;
    this.rims[0].on = !!road.left; this.rims[1].on = !!road.right;
    for (const l of road.lines) {
      const o = this.tracks.find((k) => k.place === l.place) || this.track(l.place);
      o.on = true;
      if (!o.looks.length || l.known) this.look(o, l.style, l.color);
    }
    this.tracks.sort((a, b) => a.place - b.place);
  }

  /** The places from where our car is now, what of them lies ahead of each other, and the road at `along`. */
  carry(ego, dt = 0) {
    const { bx, by, nx, ny, left_, going, gx, gy, total, along, n, rims, sigma, waver } = this, { cos: c, sin: s, x: ex, y: ey } = ego;
    if (total < 4) return false;
    let from = 0, best = Infinity;
    for (let i = 0; i < total; i++) {
      const x0 = (bx[i] - ex) * c - (by[i] - ey) * s;
      if (dt > 0) { settle(left_, going, i, GLIDE, dt); const fast = Math.abs(going[i]); waver[i] += (fast - waver[i]) * Math.min(1, dt / (fast > waver[i] ? WAVER_S : CALM_S)); for (const rim of rims) rim.glide(i, dt); }
      const dx = bx[i] + nx[i] * left_[i] - ex, dy = by[i] + ny[i] * left_[i] - ey;
      gx[i] = dx * c - dy * s; gy[i] = dx * s + dy * c;
      const d = Math.abs(gx[i] - 1) + Math.max(0, Math.abs(gy[i]) - 6) * 2;
      if (d < best) { best = d; from = i; }
    }
    if (best > 12) return false;
    let lo = from, hi = from;
    const least = 0.34 * STEP_M;        // what turns further away than 70 degrees cannot be told by how far ahead it is
    while (hi < total - 1 && gx[hi + 1] - gx[hi] > least) hi++;
    while (lo > 0 && gx[lo] - gx[lo - 1] > least) lo--;
    if (hi - lo < 4) return false;
    const { kx, ky, km } = this, count = this.count = hi - lo + 1;
    for (let k = 0; k < count; k++) { const i = lo + k; kx[k] = gx[i]; ky[k] = gy[i]; for (const rim of rims) { rim.to[k] = Math.max(0, rim.far[i] + rim.left[i]); rim.part[k] = rim.here[i]; } }
    for (let i = 0; i < count; i++) { const a = Math.max(0, i - 1), b = Math.min(count - 1, i + 1); km[i] = (ky[b] - ky[a]) / (kx[b] - kx[a]); }
    this.low = lo;
    for (const rim of rims) rim.bend(kx, count);
    const { lat, slope } = this;
    for (let j = 0, i = 0; j < n; j++) {
      const x = along[j];
      while (i < count - 2 && kx[i + 1] < x) i++;
      const h = kx[i + 1] - kx[i], u = (x - kx[i]) / h, v = 1 - u;
      sigma[j] = this.sigmaOn(i, u);
      if (u <= 0 || u >= 1) { const k = u <= 0 ? i : i + 1; lat[j] = ky[k] + km[k] * (x - kx[k]); slope[j] = km[k]; }
      else { lat[j] = ky[i] * v * v * (1 + 2 * u) + ky[i + 1] * u * u * (3 - 2 * u) + h * u * v * (km[i] * v - km[i + 1] * u); slope[j] = km[i] * v + km[i + 1] * u; }
      rims[0].lay(j, i, h, u); rims[1].lay(j, i, h, u);
    }
    this.tail = hi < total - 1 ? kx[count - 1] : 1e4; this.head = lo > 0 ? kx[0] : -1e4;
    // where it still swings far ahead it is not shown yet; nor what turns away from us, softly
    const { first } = this, before = this.piece, at = from - lo, l = Math.sqrt(1 + km[at] * km[at]), turned = smooth(this.tail, 1, 10);
    if (before && Math.min(before[1], first + hi) - Math.max(before[0], first + lo) < 3) this.trust.fill(0);        // round a corner: another piece of the road, that comes softly
    this.piece = [first + lo, first + hi];
    this.square = this.show > 0 ? approach(this.square, smooth(1 / l, ASKEW[0], ASKEW[1]), dt, SHOW_S) : smooth(1 / l, ASKEW[0], ASKEW[1]);
    for (let j = 0, i = 0, sure = 1; j < n; j++) {
      const x = along[j];
      while (i < count - 2 && kx[i + 1] < x) i++;
      const f = clamp((x - kx[i]) / (kx[i + 1] - kx[i]), 0, 1), k = lo + i;
      if (x > SURE_M) sure = Math.min(sure, 1 - smooth(waver[k] * (1 - f) + waver[k + 1] * f, SWING[0], SWING[1]) * smooth(x, SURE_M, SURE_M + 20));
      const trust = sure * turned * (1 - smooth(x, this.tail - TAIL_M, this.tail - 1)) * smooth(x, this.head + 1, this.head + TAIL_M);
      this.trust[j] = this.show > 0 ? approach(this.trust[j], trust, dt, SHOW_S) : trust;
    }
    return true;
  }
  /** Metres along the road between places i and i + 1 of those drawn, u of the way ahead: a smooth curve too. */
  sigmaOn(i, u) {
    const { kx, count, low } = this, h = kx[i + 1] - kx[i], at = (k) => (kx[Math.min(count - 1, k + 1)] - kx[Math.max(0, k - 1)]) / (Math.min(count - 1, k + 1) - Math.max(0, k - 1));
    const a = this.mark(low + i), m0 = STEP_M / at(i), m1 = STEP_M / at(i + 1);
    if (u <= 0) return a + u * h * m0;
    if (u >= 1) return a + STEP_M + (u - 1) * h * m1;
    const v = 1 - u;
    return a + STEP_M * u * u * (3 - 2 * u) + h * u * v * (m0 * v - m1 * u);
  }
  /** Returns whether there is anything to draw. */
  update(ego, dt) {
    if (!this.on) this.silent += dt;
    if (!this.total) return false;
    if (this.anew) {      // it comes as one: nothing of it by itself on top of that
      this.anew = false;
      for (const rim of this.rims) { rim.here.set(rim.sure); rim.show = rim.on ? 1 : 0; }
      for (const o of this.tracks) { o.alpha = 1; for (const look of o.looks) look.w = 1; }
    }
    if ((!this.on && this.show <= 0 && this.silent > GONE_S) || !this.carry(ego, dt)) { this.total = 0; this.count = 0; this.show = 0; this.tracks = []; return false; }
    for (let j = 0; j < this.n; j++) { this.cos[j] = 1 / Math.sqrt(1 + this.slope[j] * this.slope[j]); this.sin[j] = this.slope[j] * this.cos[j]; }
    this.width = this.wideNow.to(this.wide, WIDTH_RATE, dt, 0.4);
    for (const o of this.tracks) { o.alpha = approach(o.alpha, o.on ? 1 : 0, dt, FADE_S); this.lookOn(o, dt); }
    this.show = approach(this.show, this.on ? 1 : 0, dt, SHOW_S);
    const { tracks } = this;
    if (tracks.some((o) => !o.on && o.alpha <= 0)) this.tracks = tracks.filter((o) => o.on || o.alpha > 0);
    // how far the road goes to each side (without lines just now it stays as wide as it was)
    if (this.tracks.some((o) => o.on)) {
      this.left = 0; this.right = 1;
      for (const { place, alpha, past } of [...this.tracks].reverse()) if (place < 0) this.left += (Math.min(this.left, place) - this.left) * alpha * (1 - past);
      for (const { place, alpha, past } of this.tracks) if (place > 1) this.right += (Math.max(this.right, place) - this.right) * alpha * (1 - past);
    }
    for (const rim of this.rims) rim.step(dt, rim.side * this.offset(rim.side < 0 ? this.left : this.right), this.trust);
    for (const o of this.tracks) this.within(o, dt);
    return this.show > 0;
  }
  /** Once in a while the model has a line on the road's end or beyond it. Nobody drives there: it fades. Our own lane's two always stay. */
  within(o, dt) {
    if (o.place === 0 || o.place === 1) { o.past = 0; o.beyond = false; return; }
    const rim = this.rims[o.place < 0 ? 0 : 1], out = Math.abs(this.offset(o.place)), { along, n } = this;
    let sum = 0, whole = 0;
    for (let j = 0; j < n && along[j] < PAST_NEAR_M; j++) if (along[j] >= 0) { sum += (rim.dist[j] - out) * rim.glow[j]; whole += rim.glow[j]; }
    o.beyond = whole >= 1 && sum / whole < (o.beyond ? WITHIN_M : PAST_M);
    o.past = o.past === null ? +o.beyond : approach(o.past, o.beyond ? 1 : 0, dt, FADE_S);
  }
  /** For the drawing: places along it from the nearest to the furthest. x, y, s, c: ahead, to the right, sin and cos of the way it runs; way: metres along the road,
   * from the beginning of a dash; part: how much of it there is; rims: where it ends. */
  stations() {
    const { along, lat, sin, cos, sigma, way, trust, rims, n } = this, base = Math.floor(sigma[0] / DASH.period) * DASH.period;
    for (let j = 0; j < n; j++) way[j] = sigma[j] - base;
    return { m: n, x: along, y: lat, s: sin, c: cos, way, part: trust, rims };
  }
  /** Every line there is now, its old look before its new one: [{ off (metres from the middle), color, alpha, dashed }]. */
  paints() {
    const out = [];
    for (const old of [true, false]) for (const o of this.tracks) {
      const last = o.looks.length - 1, off = this.offset(o.place), w = o.looks[last].w;
      o.looks.forEach((look, k) => {
        if ((k < last) !== old) return;
        const alpha = o.alpha * (1 - o.past) * (old ? look.w * leaves(w) : last ? comes(w) : 1);
        if (alpha > 0.004) out.push({ off, color: look.color, alpha: alpha * aside(off), dashed: look.style === 'dashed' });
      });
    }
    return out;
  }
}
