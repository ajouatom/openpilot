// Radar objects worth drawing, out of liveTracks: every object of the corner radars (they track whole cars, standing ones too), and of the front
// radar's points only what has really driven: the rest is the rail, posts and ghosts beside us. Metres from our front bumper, y to the left.
const MOVED_MPS = 2, FRONT_FAST_MPS = 5;      // toward us or away for sure; a point of the front radar that drives (the rail beside us reads up to 2.5)
const MOST = 20;
export const TOWARD_US = 4, OUR_WAY = 3, STOPPED = 2;

/** How fast values [t, b] grow: the straight line nearest to them. */
function slope(list) {
  const n = list.length, t0 = list[0][0];
  let st = 0, sb = 0, stt = 0, stb = 0;
  for (const [t, b] of list) { const u = t - t0; st += u; sb += b; stt += u * u; stb += u * b; }
  return (n * stb - st * sb) / (n * stt - st * st);
}

export class RadarObjects {
  /** road: road.js Road. */
  constructor(road) { this.road = road; this.known = new Map(); this.rear = { left: [], right: [] }; this.t = null; }
  good(key, p, t, count) {
    let k = this.known.get(key);
    // a number used again is another object
    if (!k || t - k.t > 0.3 || Math.abs(p.dRel - k.d) > 4 || Math.abs(p.yRel - k.y) > 1.5) { k = { fast: 0, n: 0 }; this.known.set(key, k); }
    k.t = t; k.d = p.dRel; k.y = p.yRel; k.n += count;
    if (Math.abs(p.vLead) > FRONT_FAST_MPS) k.fast += count;
    return key[0] === "c" ? k.n > 4 : k.fast > 6;
  }
  /** The car in the blind spot: how far behind the corner radar has it (carState *RearLongDist), which is 0 when it is 1.5 m ahead of our bumper
   * by the front corner radar (37 cars): it goes on without a gap as an object of that one. Only from 6.5 m on, where it is beside us:
   * further back it would fill the picture. */
  behind(cs, t) {
    const out = [];
    for (const [name, side] of [["left", 1], ["right", -1]]) {
      const b = cs[`${name}RearLongDist`], y = cs[`${name}RearLatDist`], there = b > 0 && b < 8 && y > 0;
      let q = this.rear[name];
      if (!there || (q.length && Math.abs(b - q.at(-1)[1]) > 1)) q = [];
      if (there) {
        q.push([t, b]);
        q = q.filter(([at]) => t - at < 0.8);
        if (t - q[0][0] > 0.25) out.push({ key: `b${name}`, d: 1.5 - b, y: side * (y + 0.3), rate: -slope(q) });
      }
      this.rear[name] = q;
    }
    return out;
  }
  /** Once for every liveTracks. v: our speed, cs: the last carState. Returns [{ key, d, y, vRel, vAcross, dyn, speed }], the nearest first. */
  hear(points, v, cs, t) {
    const count = this.t !== null && t - this.t > 0.075 ? 2 : 1, out = [], corner = [];
    this.t = t;
    for (const ours of [true, false]) for (const p of points) {
      if ((p.radarSource === "corner235") !== ours || p.radarSource === "scc" || !(p.dRel > 0 && p.dRel < 100 && Math.abs(p.yRel) < 9.5)) continue;
      const key = `${ours ? "c" : "f"}${p.trackId}`;
      if (!this.good(key, p, t, count)) continue;
      // both radars see the same car: the corner radar's object is the steadier one
      if (ours) corner.push(p); else if (corner.some((q) => Math.abs(p.dRel - q.dRel) < 6 && Math.abs(p.yRel - q.yRel) < 1.8)) continue;
      const other = this.road.beyond(p.dRel, p.yRel);
      if (other && p.vRel + v > 3) continue;      // nobody of our direction drives on the other side
      out.push({ key, d: p.dRel, y: p.yRel, vRel: p.vRel, vAcross: Number.isFinite(p.yvRel) ? p.yvRel : 0, speed: p.vLead,
        dyn: other || p.vLead < -MOVED_MPS ? TOWARD_US : p.vLead > 0.5 ? OUR_WAY : STOPPED });
    }
    for (const { key, d, y, rate } of this.behind(cs, t)) {
      if (!corner.some((p) => Math.abs(p.dRel - d) < 3.5 && Math.abs(p.yRel - y) < 1.5)) out.push({ key, d, y, vRel: rate, vAcross: 0, speed: v + rate, dyn: OUR_WAY });
    }
    if (this.known.size > 400) for (const [key, k] of this.known) if (t - k.t > 0.3) this.known.delete(key);
    return out.sort((a, b) => Math.abs(a.d) - Math.abs(b.d)).slice(0, MOST);
  }
}
