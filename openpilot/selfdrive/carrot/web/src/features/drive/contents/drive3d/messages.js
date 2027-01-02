// From what the comma sends (feed.js) to what the view knows (state.js LiveState), with what road.js and radar.js make of it in between.
import { Road } from "./road.js";
import { RadarObjects } from "./radar.js";

const LOST_S = 2;            // nothing for so long, or something from before: what was known of the road is another place
const TRUSTED_STD = 0.3, NO_EDGE_STD = 9;

/** Returns hear(frame, t) for Feed. */
export function listen(st) {
  let road = null, radar = null, car = null, last = 0;
  return ({ service, made, message: m }, t) => {
    if (!road || made - last > LOST_S || last - made > LOST_S) { road = new Road(); radar = new RadarObjects(road); }
    last = Math.max(made, last > made + LOST_S ? 0 : last);
    if (service === "carState") { car = m; st.onCarState(m, t, made); }
    else if (service === "selfdriveState") st.onSelfdrive(m, t);
    else if (service === "carControl") st.onCarControl(m, t);
    else if (service === "radarState") st.onRadar(m, t, made);
    else if (service === "longitudinalPlan") st.onLongitudinalPlan(m, t, made);
    else if (service === "carrotMan") st.onCarrotMan(m, t);
    else if (service === "modelV2" && car && m.position?.x?.length > 30 && m.laneLines?.length === 4 && m.roadEdges?.length === 2) {
      const out = road.model(m, car, made), { x } = m.laneLines[1];
      m.laneLineProbs = out.prob; m.lineColours = out.colour; m.lineSolid = out.solid;
      m.roadEdges = m.roadEdges.map((edge, i) => (out.edge[i] ? { x, y: out.edge[i] } : edge)); m.roadEdgeStds = out.edge.map((edge) => (edge ? TRUSTED_STD : NO_EDGE_STD));
      st.onModel(m, t, made);
    } else if (service === "liveTracks" && car && Array.isArray(m.points)) {
      road.tracks(m.points, car.vEgo, made);
      st.onRadarObjects(radar.hear(m.points, car.vEgo, car, made), t);
    }
  };
}
