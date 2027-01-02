// What of the live state (state.js) counts at this moment, for what moves (motion.js) and what is written (screen.js).
import { aheadOnly, steadyPath, turnsOff } from './model.js';
import { LEAD_HOLD_S, NAVI_FRESH_S, PLAN_FRESH_S, RADAR_STALE_S, STALE_S } from './state.js';

const RADAR_TO_CAMERA_M = 1.52, MODEL_LEAD_ON = 0.35, MODEL_LEAD_OFF = 0.25, WAY_MOST_M = 110;
/** A line of the model as [[ahead, to the right], ...]. */
export function pointsOf([xs, ys]) {
  const out = [];
  for (let i = 0; i < xs.length; i++) if (Number.isFinite(xs[i]) && Number.isFinite(ys[i]) && xs[i] >= 0 && xs[i] <= WAY_MOST_M) out.push([xs[i], ys[i]]);
  return out;
}

/** Whom the comma follows: radarState's when it has one; otherwise the model's own first lead, switched on at 0.35 and kept to 0.25; one that drops
 * out briefly is held 0.8 s. memo: an object of the caller's that is kept from one call to the next. */
function pickLead(st, t, memo) {
  const rs = t - st.told.rs.at < RADAR_STALE_S ? st.rs : {}, ml = st.md.lead, v = st.cs.v || 0;
  memo.modelOn = !!ml && ml.x > 2 && ml.prob >= (memo.modelOn ? MODEL_LEAD_OFF : MODEL_LEAD_ON);
  let lead = null;
  if (rs.d > 0) lead = { forward: rs.d, lateral: -rs.y, speed: rs.v, radar: rs.radar };
  else if (memo.modelOn) lead = { forward: ml.x - RADAR_TO_CAMERA_M, lateral: ml.y, speed: ml.v ?? v, radar: false, model: true };
  if (lead) { memo.last = { ...lead, t }; return lead; }
  const { last } = memo;
  return last && t - last.t < LEAD_HOLD_S ? { ...last, held: true, forward: Math.max(0.5, last.forward + (last.speed - v) * Math.max(0, t - last.t)) } : null;
}

export function viewInput(st, t, memo) {
  const { cs, sd, cc, md, at } = st, live = !!md && t - at.model < STALE_S, car = t - at.car < STALE_S, says = t - at.drives < STALE_S, steers = t - at.control < STALE_S, navi = t - at.navi < NAVI_FRESH_S;
  const longActive = live && ((steers && cc.lon) || (car && says && cs.cruise && sd.on)), latActive = live && steers && cc.lat, way = live ? aheadOnly(steadyPath(pointsOf(md.path))) : [], last = live ? md.path[0].at(-1) : NaN;
  return {
    live, car, longActive: !!longActive, latActive: !!latActive, engaged: !!(longActive || latActive), cruiseOn: live && ((car && cs.cruise) || (says && sd.on)),
    alert: live && says ? sd.alert : null, bsm: live && car ? cs.bsm : [false, false], signals: live && car ? cs : null, lead: live ? pickLead(st, t, memo) : null,
    gap: (car && cs.gap) || (says && sd.gap) || 0, guidance: navi ? st.guidance : null, limitKph: navi ? st.limitKph : null, plan: live && t - at.plan < PLAN_FRESH_S && cs.gear !== 'P' && cs.gear !== 'R' ? st.plan : null,      // (parked or backing up we wait at no light)
    pathEnd: turnsOff(way) ? Math.max(last, way.at(-1)[0]) : last,       // where the model means to be at the end of its horizon, or, where that is on its way back, where it is the furthest ahead
  };
}
