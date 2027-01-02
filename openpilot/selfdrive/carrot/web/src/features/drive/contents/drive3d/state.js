// What the comma last said, each thing with when it came: each counts no longer than its own time, whatever still comes from the others.
// x forward (m, from the comma camera), y to the right.
import { changeOf } from './lane_change.js';
import { guidanceOf } from './model.js';

const GEAR = { park: 'P', reverse: 'R', neutral: 'N', drive: 'D', sport: 'D', low: 'D', manumatic: 'D', eco: 'D', brake: 'D' };
export const STALE_S = 1.5;            // what a service said counts no longer than this
export const NAVI_FRESH_S = 4, PLAN_FRESH_S = 1.5, RADAR_STALE_S = 0.5, LEAD_HOLD_S = 0.8;
export const RADAR_AHEAD_M = 1.6;      // the front radar is so far ahead of the comma camera

// A message is looked at once, where it comes in. One with numbers that cannot be is dropped whole: the last good one goes on for as long as it is fresh.
export const ANOTHER_FOR = 3;          // so many in a row from another time: the comma has begun anew
const SPEED_MOST = 100, TURN_MOST = 3, WHEEL_MOST = 1500, PLACE_MOST = 1000, STEP_LEAST_M = 0.1, STEEP_MOST = 5;
const every = (list, good) => { for (let i = 0; i < (list?.length || 0); i++) if (!good(list[i])) return false; return true; };
const unlikely = (v, most) => Math.abs(v) >= most;      // (one that is no number is left out where it is read)
/** A road's middle [x, y, x, y, ...]: ever further ahead, and no steeper than a road can run away to the side. */
export function soundMiddle(xy) {
  if (xy.length % 2) return false;
  for (let i = 0; i < xy.length; i += 2) {
    if (!(Math.abs(xy[i]) < PLACE_MOST && Math.abs(xy[i + 1]) < PLACE_MOST)) return false;
    if (i && !(xy[i] - xy[i - 2] >= STEP_LEAST_M && Math.abs(xy[i + 1] - xy[i - 1]) <= STEEP_MOST * (xy[i] - xy[i - 2]))) return false;
  }
  return true;
}
/** times: seconds, ever later. */
export function rising(times) { for (let i = 0; i < times.length; i++) if (!Number.isFinite(times[i]) || (i && !(times[i] > times[i - 1]))) return false; return true; }

/** The model's own first lead (x from the camera), for when the radar has none. */
function modelLead(l) {
  const x = Number(l?.x?.[0]), y = Number(l?.y?.[0]), v = Number(l?.v?.[0]), prob = Number(l?.prob);
  return Number.isFinite(x) && Number.isFinite(y) && Number.isFinite(prob) ? { prob, x, y, v: Number.isFinite(v) ? v : null } : null;
}
const TURN_FOR_S = 1.2;
function turnPlan(rate) {
  const times = [], rates = [], n = Math.min(rate?.z?.length || 0, rate?.t?.length || 0);
  for (let i = 0; i < n && !(rate.t[i] > TURN_FOR_S); i++) { if (!(Math.abs(rate.z[i]) < TURN_MOST)) return null; times.push(rate.t[i]); rates.push(-rate.z[i]); }
  return times.length > 1 && times[0] === 0 && rising(times) ? { times, rates } : null;
}

export class LiveState {
  constructor() {
    this.cs = {}; this.sd = {}; this.cc = {}; this.md = null; this.rs = {}; this.plan = null; this.guidance = null; this.limitKph = null;
    this.seen = [];                       // radar objects since the last picture, for their tracks (tracks.js): [{ t, seen }]
    this.at = { car: -99, model: -99, drives: -99, control: -99, plan: -99, navi: -99 }; this.eof = 0;
    // when the comma sent the last carState, modelV2 and radarState (`made`, seconds of its own clock), when each came (`at`), and how many of them there were
    this.told = { cs: { made: 0, at: -99, n: 0 }, md: { made: 0, at: -99, n: 0 }, rs: { made: 0, at: -99, n: 0 } };
  }
  tell(name, t, made) { const o = this.told[name]; o.made = made; o.at = t; o.n++; }
  onCarState(c, t, made) {
    if (!(Math.abs(c.vEgo) < SPEED_MOST) || unlikely(c.steeringAngleDeg, WHEEL_MOST)) return;
    this.tell('cs', t, made); this.at.car = t;
    this.cs = { v: c.vEgo, a: c.aEgo || 0, shown: c.vEgoCluster > 0 ? c.vEgoCluster : c.vEgo, wheel: c.steeringAngleDeg || 0, gear: GEAR[c.gearShifter] || '', left: !!c.leftBlinker, right: !!c.rightBlinker,
      bsm: [!!c.leftBlindspot, !!c.rightBlindspot], brake: !!c.brakeLights, cruise: !!c.cruiseState?.enabled, setKph: c.vCruiseCluster > 0 && c.vCruiseCluster < 250 ? c.vCruiseCluster : null,
      gap: c.pcmCruiseGap >= 1 && c.pcmCruiseGap <= 4 ? c.pcmCruiseGap : 0, heard: !!c.canValid && !c.canTimeout };
  }
  onSelfdrive(s, t) { this.at.drives = t; this.sd = { on: !!s.enabled, gap: (s.personality || 0) + 1, alert: s.alertSize > 0 && (s.alertText1 || s.alertText2) ? { text1: s.alertText1, text2: s.alertText2, status: s.alertStatus } : null }; }
  onCarControl(c, t) { this.at.control = t; this.cc = { lat: !!c.latActive, lon: !!c.longActive }; }
  onCarrotMan(c, t) {
    this.at.navi = t; this.guidance = guidanceOf(c);
    const known = c.activeCarrot > 0 || c.vehicleNaviActive || c.externalNavigationConnected, limit = c.nRoadLimitSpeed;      // without any navigation the limit is only a default (30)
    this.limitKph = known && limit > 0 && limit < 200 ? limit : null;
  }
  onLongitudinalPlan(p, t, made) { this.at.plan = t; this.plan = { traffic: p.trafficState, observed: p.signalObservationColor, made }; }
  onRadar(r, t, made) {
    const l = r.leadOne;      // (where it says there is none, the rest of it means nothing)
    if (l?.status && (unlikely(l.dRel, PLACE_MOST) || unlikely(l.yRel, PLACE_MOST) || unlikely(l.vRel, SPEED_MOST) || unlikely(l.vLead, SPEED_MOST))) return;
    this.tell('rs', t, made);
    this.rs = l?.status ? { d: l.dRel, y: l.yRel || 0, v: Number.isFinite(l.vLead) ? l.vLead : (this.cs.v || 0) + (l.vRel || 0), radar: !!l.radar } : {};
  }
  /** radar.js: whom the radar sees at once. rate: how fast it goes away along the ray. */
  onRadarObjects(objects, t) {
    this.seen.push({ t, seen: objects.map(({ key, d, y, vRel, vAcross, dyn }) => { const side = y / Math.max(3, d); return { id: key, x: d + RADAR_AHEAD_M, y: -y, rate: (vRel + vAcross * side) / Math.sqrt(1 + side * side), dyn }; }) });
  }
  onModel(m, t, made) {
    if (![...m.laneLines, ...m.roadEdges, m.position].every((l) => every(l?.x, (v) => !unlikely(v, PLACE_MOST)) && every(l?.y, (v) => !unlikely(v, PLACE_MOST)))) return;
    // the same picture sent again keeps the screen on, but nothing in it is seen once more; one from before it is nothing at all (but one from
    // long before it, when nothing newer comes any more: the comma has started again)
    const eof = Number(m.timestampEof) * 1e-9 || 0, back = this.eof - eof, on = t - this.at.model < STALE_S;
    if (this.md && eof > 0 && back >= 0 && (back < 1 || on)) { if (back === 0 && on) this.at.model = t; return; }
    this.eof = eof; this.tell('md', t, made); this.at.model = t;
    const xy = (l) => [l?.x || [], l?.y || []];
    this.md = { ll: m.laneLines.map(xy), lp: m.laneLineProbs, re: m.roadEdges.map(xy), rs: m.roadEdgeStds, path: xy(m.position), lead: modelLead(m.leadsV3?.[0]),
      eof, turn: turnPlan(m.orientationRate),      // when its picture was taken (seconds of the comma's clock) and how it means to turn: [seconds on, rad/s to the left]
      change: changeOf(m.meta),                    // into the next lane: -1 left, 1 right
      colours: m.lineColours, solid: m.lineSolid };       // of the four lines, as road.js has them (solid: 0 not known, 1 solid, 2 dashed)
  }
}
