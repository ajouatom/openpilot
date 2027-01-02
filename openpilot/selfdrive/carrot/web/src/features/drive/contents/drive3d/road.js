// What can be told of the road from the comma's own messages, for the 3D view only: which road ends are steady, where the other side of the
// road begins, and the colour of the lines. What is not known is left out. Distances in metres, y to the right, times in the comma's seconds.
const AWAY_MPS = 3;            // over the ground toward us: drives on the other side
const LINE_SEEN = 0.3, EDGE_SECONDS = 3;

export function interp(x, xs, ys) {
  const n = xs.length;
  if (x <= xs[0]) return ys[0];
  for (let i = 1; i < n; i++) if (xs[i] >= x) return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
  return ys[n - 1];
}
/** The value below which `share` (0..1) of the list lies. */
function part(list, share) {
  const s = [...list].sort((a, b) => a - b), at = (s.length - 1) * share, i = Math.floor(at);
  return i + 1 < s.length ? s[i] + (s[i + 1] - s[i]) * (at - i) : s[i];
}
const median = (list) => part(list, 0.5);
const colourOf = (code) => (code >= 0 ? { 1: "white", 2: "yellow", 3: "blue" }[Math.floor(code / 10)] : null) || null;
/** Messages come 20 times a second in the logs these numbers were found on, 10 times to a browser: there one counts for two. */
const counts = (dt) => (dt > 0.075 ? 2 : 1);

/** A road end as metres from the middle of our lane. From picture to picture the model moves it by more than a metre, so what counts is
 * where the middle of the last 3 s lies and how wide they are spread. (Found on 89 minutes of driving.) */
class Edge {
  constructor() { this.reset(); this.off = null; }
  reset() { this.heard = []; this.on = false; this.bad = 0; }
  /** off: metres outside at each of x; room: how far outside of the outermost line known there it lies, the least of 5 to 40 m. */
  hear(t, x, off, std, room, dt) {
    const { heard } = this, near = interp(10, x, off), far = interp(30, x, off);
    heard.push([t, near, far, std, room]);
    while (t - heard[0][0] > EDGE_SECONDS) heard.shift();
    const all = (k) => heard.map((h) => h[k]), spread = (k) => part(all(k), 0.8) - part(all(k), 0.2);
    const near3 = median(all(1)), std3 = median(all(3)), a = spread(1), b = spread(2), real = near3 > 1.2 && Math.max(near, far) < 30 && median(all(4)) > 0.25;
    if (!this.on) {
      this.on = t - heard[0][0] > 2.9 && real && a < 0.8 && b < 1 && std3 < 1.3; this.bad = 0;
      if (this.on) this.off = off.map((v) => v + near3 - near);
    } else {
      this.bad = real && a < 1.2 && b < 1.5 && std3 < 1.7 ? 0 : this.bad + dt;
      const share = 1 - Math.exp(-dt / 1.5);
      this.off = this.off.map((v, i) => v + (off[i] - v) * share);
      if (this.bad > 1) this.on = false;
    }
    return this.on;
  }
}

/** Where the other side of the road begins: how many lanes left of our own left line the nearest lane with cars coming toward us is. Who was
 * seen within the last 30 m of way counts first, else within 60 m (a lane for turning left may open at any time). Forgotten at a turn and when
 * the next line jumps; moved along when we change lanes. */
class Oncoming {
  constructor() { this.cars = new Map(); this.way = 0; this.turned = 0; }
  go(dt, v, yaw) {
    this.way += v * dt; this.turned = this.turned * Math.exp(-v * dt / 60) + yaw * dt;
    if (Math.abs(this.turned) > 28 * Math.PI / 180) this.cars.clear();
  }
  /** We are `lanes` further left than before. */
  crossed(lanes) { for (const at of this.cars.values()) for (const o of at) o.lane -= lanes; }
  hear(t, key, lane, count) {
    if (!this.cars.has(key)) this.cars.set(key, []);
    this.cars.get(key).push({ way: this.way, lane, t, count });
  }
  /** 0: right beside our lane (our left line is the centre line), 1: one lane between, ...; null: not known. */
  lane() {
    for (const [key, at] of this.cars) if (this.way - at.at(-1).way >= 60) this.cars.delete(key);
    for (const most of [30, 60]) {
      const seen = [];
      for (const at of this.cars.values()) {
        const last = at.at(-1);
        if (this.way - last.way < most && last.t - at[0].t >= 0.4 && at.length * last.count >= 6) seen.push(median(at.slice(-20 / last.count).map((o) => o.lane)));
      }
      const left = seen.filter((l) => l > 0.1);
      if (left.length) return Math.floor(Math.min(...left) - 0.1);
    }
    return null;
  }
}

/** A value that counts once it has been told for so long. */
class Hold {
  constructor(seconds) { this.seconds = seconds; this.now = this.next = null; this.t = 0; }
  hear(value, t) {
    if (value !== this.next) { this.next = value; this.t = t; }
    if (t - this.t >= this.seconds || this.now === null) this.now = this.next;
    return this.now;
  }
}

export class Road {
  constructor() {
    this.edges = [new Edge(), new Edge()]; this.other = new Oncoming(); this.own = [new Hold(0.35), new Hold(0.35)]; this.lines = null; this.out = null;
    this.t = null; this.tracksAt = null; this.left = null; this.quiet = -9; this.turns = 0; this.next = [];
  }
  /** Once for every modelV2. cs: the last carState. Returns what is to be drawn of it, for the lines and ends of the road from left to right:
   * { edge: [metres to the right at laneLines[1].x | null] x 2, prob, colour, solid (0 not known, 1 solid, 2 dashed), centre (lanes) }. */
  model(m, cs, t) {
    const dt = this.t === null ? 0.05 : Math.min(0.2, t - this.t), count = counts(dt), lines = m.laneLines, prob = m.laneLineProbs, x = lines[1].x, at = (i, d) => interp(d, lines[i].x, lines[i].y);
    this.other.go(this.t === null ? 0 : dt, cs.vEgo, m.orientationRate?.z?.[0] || 0);
    this.t = t;
    const wide = median([5, 10, 15, 20, 25].map((d) => at(2, d) - at(1, d))), whole = Math.min(prob[1], prob[2]) > LINE_SEEN && wide > 2.3 && wide < 4.8, here = at(1, 4);
    // we are over a line when the model's own lane jumps by most of a lane
    if (this.left !== null && wide > 2.3 && Math.abs(here - this.left) > 0.55 * wide) {
      this.other.crossed(here < this.left ? 1 : -1); this.quiet = t; this.turns++;
      for (const e of this.edges) e.reset();
    }
    this.left = here; this.lines = { at, prob, whole };
    const middle = whole ? x.map((_, i) => (lines[1].y[i] + lines[2].y[i]) / 2) : x.map((d) => interp(d, m.position.x, m.position.y));
    const out = { edge: [null, null], prob: [...prob], colour: [null, null, null, null], solid: [0, 0, 0, 0] };
    if (whole && prob[0] >= LINE_SEEN) {      // the next line to the left, in lanes from ours: another one in its place is another road
      const { next } = this;
      next.push([t, (at(1, 8) - at(0, 8)) / wide]);
      while (t - next[0][0] > 1.2) next.shift();
      const q = next.map(([, n]) => n), some = Math.ceil(5 / count);
      if (q.length * count > 12 && Math.abs(median(q.slice(-some)) - median(q.slice(0, some))) > 0.25) { this.other.cars.clear(); next.length = 0; }
    }
    [cs.leftLaneLine, cs.rightLaneLine].forEach((code, i) => {
      const c = this.own[i].hear(code, t);
      if (!(c >= 0 && t - this.quiet > 0.9)) return;      // (just after we went over a line the two may mean different ones)
      out.colour[i + 1] = colourOf(c) || "white"; out.solid[i + 1] = c % 10 === 1 ? 1 : 2;
    });
    const lane = this.other.lane(), yellow = out.colour[1] === "yellow", centre = yellow ? 0 : lane;      // the camera says it, or those who come toward us
    if (centre === 0) { out.colour[1] = "yellow"; out.solid[1] ||= 1; out.prob[0] = 0; }
    if (centre === 1) { out.colour[0] = "yellow"; out.solid[0] = 1; } else if (centre === null || centre > 1) { out.colour[0] = "white"; out.solid[0] = 2; }
    out.colour[3] = "white"; out.solid[3] = 2;
    [-1, 1].forEach((side, i) => {
      const r = m.roadEdges[i], off = x.map((d, k) => side * (interp(d, r.x, r.y) - middle[k])), near = x.flatMap((d, k) => (d >= 5 && d <= 40 ? [k] : []));
      const known = (i ? [2, 3] : [1, 0]).filter((k) => prob[k] >= LINE_SEEN).map((k) => Math.min(...near.map((n) => off[n] - side * (lines[k].y[n] - middle[n]))));
      const on = this.edges[i].hear(t, x, off, m.roadEdgeStds[i], known.length ? Math.min(...known) : Math.min(...near.map((n) => off[n])), dt);
      if (on && (i || centre === null)) out.edge[i] = middle.map((v, k) => v + side * this.edges[i].off[k]);
    });
    out.centre = centre; out.by = yellow ? "camera" : lane !== null ? "cars" : null;
    this.out = out;
    return out;
  }
  /** How many lanes to the left of our left line something is (d ahead, y to the left); null where our lines are not known. */
  place(d, y) {
    const { lines } = this;
    if (!lines?.whole || Math.min(lines.prob[1], lines.prob[2]) < 0.5) return null;
    const left = lines.at(1, d), w = lines.at(2, d) - left;
    return w > 2.3 && w < 4.8 ? (left + y) / w : null;
  }
  /** Once for every liveTracks. v: our speed. */
  tracks(points, v, t) {
    const count = counts(this.tracksAt === null ? 0.05 : t - this.tracksAt);
    this.tracksAt = t;
    if (!(v > 3)) return;
    for (const p of points) {
      if (!(p.dRel > 5 && p.dRel < 60 && p.vRel + v < -AWAY_MPS)) continue;
      const lane = this.place(p.dRel, p.yRel);
      if (lane !== null) this.other.hear(t, `${p.radarSource}${p.trackId}`, lane, count);
    }
  }
  /** Whether that place is on the other side of the road. */
  beyond(d, y) {
    const centre = this.out?.centre ?? null, lane = centre === null ? null : this.place(d, y);
    return lane !== null && lane > centre + 0.35;
  }
}
