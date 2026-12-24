import assert from 'node:assert/strict';
import test from 'node:test';
import { createProjection, roadCamera } from '../apps/web/src/device/drive/overlay/projection.ts';
import { COLORS } from '../apps/web/src/widgets/drive-workspace/legacy/hud/tokens.js';
import { createScene } from '../apps/web/src/device/drive/overlay/scene.ts';

const view = { width: 1928, height: 1208, pixel: 1, visible: { left: 0, top: 0, right: 1928, bottom: 1208 } };
const x = Array.from({ length: 33 }, (_, i) => 120 * (i / 32) ** 2);
const line = (y, z) => ({ x, y: x.map(() => y), z: x.map(() => z) });
const model = {
  frameId: 1, path: line(0, 0),
  laneLines: [-5.4, -1.8, 1.8, 5.4].map(y => line(y, 1.22)), laneLineProbs: [0.9, 0.9, 0.9, 0.9],
  roadEdges: [line(-6, 1.22), line(6, 1.22)], roadEdgeStds: [0.3, 0.3], lead: null,
};
const style = {
  metric: true, lanes: 2, mode: 0, laneMode: 0, color: 13, laneColor: 13, offColor: 19, width: 100, radar: 0, radarSeconds: 0,
  palette: Array.from({ length: 10 }, (_, i) => 'color' + i), yellowLane: 'yellow',
};
const input = { model, rpy: [0, 0, 0], sensor: 'ox03c10', laneMode: false, engaged: true };
const track = { dRel: 30, yRel: 0, vLead: 10, vLat: 0, radar: true, trackId: 5 };
const build = (changes, next = {}) => createScene(COLORS).build({ ...input, ...changes }, view, { ...style, ...next }, 1000);
const kinds = (shapes, kind) => shapes.filter(shape => shape.kind === kind);

test('B13 projects road metres to picture pixels for a known sensor only', () => {
  const project = createProjection(roadCamera('ox03c10'), [0, 0, 0], 1928, 1208);
  assert.deepEqual(project(10, 0, 0), { x: 964, y: 604 });
  assert.equal(project(10, 1, 0).x, 964 + 264.8);
  assert.equal(project(-1, 0, 0), undefined);
  // The encoder halves the picture and the lens with it.
  assert.equal(createProjection(roadCamera('ox03c10'), [0, 0, 0], 964, 604)(10, 1, 0).x, 482 + 132.4);
  // Nose up by a hundredth of a radian moves the horizon down.
  assert.ok(createProjection(roadCamera('os04c10'), [0, 0.01, 0], 1344, 760)(100, 0, 0).y < 380);
  assert.equal(roadCamera(undefined, 'tici').focal, 2648);
  assert.equal(roadCamera(undefined, 'mici'), undefined);
  assert.equal(roadCamera('unknown', 'tici'), undefined);
  assert.deepEqual(build({ sensor: null, device: 'mici' }), []);
});

test('B13 draws only what the driver selected and what the model saw', () => {
  const count = lanes => kinds(build({}, { lanes }), 'area').length;
  assert.deepEqual([-1, 0, 1, 2].map(count), [0, 1, 5, 7]);
  const unseen = { ...model, laneLineProbs: [0, 0.9, 0.9, 0.001] };
  assert.equal(kinds(build({ model: unseen }), 'area').length, 5);
  for (const shape of build({})) {
    const points = [...shape.ribbon.left, ...shape.ribbon.right];
    assert.ok(points.length > 4 && points.every(p => Number.isFinite(p.x) && Number.isFinite(p.y)));
  }
  assert.equal(kinds(build({}), 'area').at(-1).fill, 'color3');
  assert.equal(kinds(build({ engaged: false }), 'area').at(-1).fill, 'color9');
  // An unknown control state is not presented as switched off.
  assert.equal(kinds(build({ engaged: undefined }), 'area').at(-1).fill, 'color3');
  assert.equal(kinds(build({ laneMode: true }, { laneColor: 4 }), 'area').at(-1).fill, 'color4');
});

test('B13 marks the vehicle ahead with its own distances and drops it with the reading', () => {
  const lead = { prob: 0.9, x: 32.52 };
  const radar = { leadOne: track, leadTwo: { ...track, dRel: 60, trackId: 6 }, tracks: [] };
  const shapes = build({ radar, model: { ...model, lead } });
  assert.equal(kinds(shapes, 'box').length, 2);
  assert.deepEqual(kinds(shapes, 'badge').map(badge => badge.text), ['30', '31']);
  assert.equal(kinds(build({ radar: { leadOne: { ...track, dRel: 7.25 }, leadTwo: null, tracks: [] } }), 'badge')[0].text, '7.3');
  // The path stops behind the vehicle.
  const top = shapes => Math.min(...kinds(shapes, 'area').at(-1).ribbon.center.map(p => p.y));
  assert.ok(top(shapes) > top(build({})));
  const scene = createScene(COLORS);
  scene.build({ ...input, radar }, view, style, 1000);
  assert.deepEqual(kinds(scene.build(input, view, style, 1050), 'box'), []);
});

test('B13 keeps a box inside the visible part of a cropped picture', () => {
  const cropped = { ...view, visible: { left: 700, right: 1200, top: 0, bottom: 1208 } };
  const radar = { leadOne: { ...track, dRel: 4, yRel: 3 }, leadTwo: null, tracks: [] };
  const [box] = kinds(createScene(COLORS).build({ ...input, radar }, cropped, style, 1000), 'box');
  assert.ok(box.x >= 700 && box.x + box.width <= 1200);
});

test('B13 lists radar vehicles only when asked, with the sign of oncoming traffic', () => {
  const tracks = [track, { ...track, trackId: 6, vLead: -15, yRel: 3 }, { ...track, trackId: 7, vLead: 0, yRel: -3 }];
  const radar = { leadOne: null, leadTwo: null, tracks };
  const badges = level => kinds(build({ radar }, { radar: level }), 'badge').map(badge => badge.text);
  assert.deepEqual(badges(0), []);
  assert.deepEqual(badges(1), ['36', '-54']);
  assert.equal(kinds(build({ radar }, { radar: 2 }), 'text').length, 4);
  assert.equal(kinds(build({ radar }, { radar: 3 }), 'text').length, 5);
  assert.equal(kinds(build({ radar }, { radar: 1, radarSeconds: 1 }), 'line').length, 2);
});
