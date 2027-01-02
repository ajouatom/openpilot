import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import { gunzipSync } from "node:zlib";
import { listen } from "../src/features/drive/contents/drive3d/messages.js";
import { viewInput } from "../src/features/drive/contents/drive3d/input.js";
import { Motion } from "../src/features/drive/contents/drive3d/motion.js";
import { RadarObjects } from "../src/features/drive/contents/drive3d/radar.js";
import { Road, interp } from "../src/features/drive/contents/drive3d/road.js";
import { LiveState } from "../src/features/drive/contents/drive3d/state.js";

// Ten logged seconds on two city roads (20 messages a second, rounded) and what the Python these rules were found with (road.py, convert.py) makes of the same
// numbers: cars coming toward us tell the centre line, road ends come and go, a car passes beside us.
const cases = JSON.parse(gunzipSync(readFileSync(new URL("./fixtures/drive_3d_road.gzip", import.meta.url))));
const SOURCES = ["frontRadar", "scc", "corner235", "corner180"], zeros = (x) => x.map(() => 0);

function decoded([t, kind, v], x) {
  const made = t + 1;      // seconds of the comma's clock
  if (kind === "car") {
    const [vEgo, leftLaneLine, rightLaneLine, leftRearLongDist, leftRearLatDist, rightRearLongDist, rightRearLatDist] = v;
    return { service: "carState", made, message: { vEgo, leftLaneLine, rightLaneLine, leftRearLongDist, leftRearLatDist, rightRearLongDist, rightRearLatDist, steeringAngleDeg: 0, gearShifter: "drive", canValid: true } };
  }
  if (kind === "tracks") return { service: "liveTracks", made, message: { points: v.map(([trackId, source, dRel, yRel, vRel, yvRel, vLead]) => ({ trackId, radarSource: SOURCES[source], dRel, yRel, vRel, yvRel, vLead })) } };
  const line = (y) => ({ x, y }), [wayX, wayY] = v.way;
  return { service: "modelV2", made, message: { timestampEof: made * 1e9, laneLines: v.lines.map(line), laneLineProbs: v.prob, roadEdges: v.edges.map(line), roadEdgeStds: v.std, position: { x: wayX, y: wayY }, orientationRate: { z: [v.yaw, ...zeros(x).slice(1)], t: x.map((_, i) => i / 10) } } };
}

test("the road and the radar objects are those of the Python on the same logged seconds", () => {
  let roads = 0, objects = 0;
  for (const { x, messages, expected } of cases) {
    const road = new Road(), radar = new RadarObjects(road), want = expected[Symbol.iterator]();
    let car = null;
    for (const one of messages) {
      const { service, made, message: m } = decoded(one, x);
      if (service === "carState") { car = m; continue; }
      if (!car) continue;
      const told = want.next().value;
      if (service === "modelV2") {
        const out = road.model(m, car, made), [centre, by, prob, colour, solid, turns, edge] = told;
        assert.deepEqual([out.centre, out.by, out.prob, out.colour, out.solid, road.turns], [centre, by, prob, colour, solid, turns], `road at ${made}`);
        out.edge.forEach((y, i) => assert.equal(y === null, edge[i] === null, `road end ${i} at ${made}`));
        out.edge.forEach((y, i) => y && [5, 30].forEach((d, k) => assert.ok(Math.abs(interp(d, x, y) - edge[i][k]) < 2e-3)));
        roads += 1;
      } else {
        road.tracks(m.points, car.vEgo, made);
        const got = radar.hear(m.points, car.vEgo, car, made);
        assert.deepEqual(got.map(({ key }) => (key[0] === "b" ? "b" : key)), told.map((o) => o[3]), `objects at ${made}`);
        got.forEach(({ d, y, speed }, i) => assert.ok(Math.abs(d - told[i][0]) < 0.0051 && Math.abs(y - told[i][1]) < 0.0051 && Math.abs(speed - told[i][2]) < 0.051));
        objects += got.length;
      }
    }
    assert.equal(want.next().done, true);
  }
  assert.ok(roads > 200 && objects > 1000, `${roads} roads, ${objects} objects`);
});

test("half as many messages, as a browser gets them, still make one steady road with cars on it", () => {
  for (const { x, messages } of cases) {
    const st = new LiveState(), hear = listen(st), motion = new Motion(-46), memo = {}, due = {};
    let k = 0, view = null, most = 0, shown = 0, frames = 0;
    for (let t = 1; t < 6; t += 1 / 30) {
      for (; k < messages.length && messages[k][0] + 1 <= t; k++) {
        const frame = decoded(messages[k], x), { service, made } = frame;
        if (made < (due[service] ?? 0)) continue;
        due[service] = Math.max((due[service] ?? made) + 0.1, made + 0.05);
        hear(frame, made);
      }
      view = motion.update(viewInput(st, t, memo), st, t);
      frames += 1;
      most = Math.max(most, view.cars.length); if (view.lines) shown += 1;
      for (const car of view.cars) assert.ok([car.lateral, car.forward, car.heading, car.opacity].every(Number.isFinite));
      for (const { lines, w } of view.roads) { const { y, part } = lines.stations(); assert.ok(Number.isFinite(w) && y.every(Number.isFinite) && part.every((v) => v >= 0 && v <= 1)); }
    }
    assert.ok(shown > frames * 0.9 && most >= 3, `${shown} of ${frames} pictures with a road, ${most} cars`);
    // nothing comes any more: the road goes, and no car stays
    for (let t = 6; t < 10; t += 1 / 30) view = motion.update(viewInput(st, t, memo), st, t);
    assert.equal(view.roads.length + view.cars.length, 0);
  }
});
