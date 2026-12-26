import assert from 'node:assert/strict';
import test from 'node:test';
import { checkMount, mountZone } from '../apps/web/src/device/mount/model.ts';
import { createMountSensor, createSample, leanOf } from '../apps/web/src/device/mount/sensor.ts';

const radians = degrees => degrees * Math.PI / 180;
/** What a still sensor feels when the device looks down and turns clockwise. */
function force(pitch, roll) {
  const [p, r] = [radians(pitch), radians(roll)];
  return [-9.81 * Math.sin(p), -9.81 * Math.cos(p) * Math.sin(r), -9.81 * Math.cos(p) * Math.cos(r)];
}

/** Ten samples a second, like the device. */
function car(start = {}) {
  const sensor = createMountSensor();
  let nowMs = 5000;
  const input = { started: true, device: 'tici', camera: 'ox03c10', speedMps: 0, learned: null, ...start };
  return function run(seconds, change = {}, pose = [0, 0], shake = 0.2) {
    Object.assign(input, change);
    let state;
    for (let i = 0; i < seconds * 10; i++) {
      nowMs += 100;
      state = sensor.next({ ...input, nowMs, lean: pose && { timeMs: nowMs, force: force(...pose), shake } });
    }
    return state;
  };
}
const near = (value, expected, spare = 0.1) => assert.ok(Math.abs(value - expected) <= spare, `${value} is not ${expected}`);

test('the lean follows the signs of openpilot', () => {
  const lean = leanOf(force(4.9, -2));
  near(lean.pitch, 4.9, 1e-6);
  near(lean.roll, -2, 1e-6);
});

test('each device and camera has its own limits and best place', () => {
  assert.deepEqual(mountZone('tici', 'ar0231'), { up: 5.2, down: 9.7, yaw: 3.96, roll: 2, best: 4.9 });
  assert.equal(mountZone('tizi', 'os04c10').best, 2.3);
  assert.deepEqual(mountZone('mici'), { up: 8.2, down: 12.7, yaw: 3.96, roll: 2, best: 3.6 });
  const [pitch, roll, yaw] = checkMount({ pitch: 12, roll: -1, yaw: null }, mountZone(), 0);
  assert.deepEqual([pitch.angle, pitch.points, pitch.amount, pitch.way, pitch.level], [12, 'Down', 7.1, 'Up', 'bad']);
  assert.deepEqual([roll.angle, roll.points, roll.level], [1, 'Ccw', 'good']);
  assert.deepEqual([yaw.angle, yaw.level], [null, 'unknown']);
  // What the device's own screen calls up 1.5° and 0.0° is within the limits and points nowhere sideways.
  const saved = checkMount({ pitch: -1.53, roll: 0, yaw: -0.04 }, mountZone(), 0);
  assert.deepEqual(saved.map(check => [check.angle, check.points, check.level]),
    [[1.5, 'Up', 'good'], [0, undefined, 'good'], [0, undefined, 'good']]);
});

test('a first installation uses gravity with narrower limits and never guesses left or right', () => {
  const run = car();
  const state = run(4, {}, [5, 0.5]);
  assert.equal(state.note, 'parked');
  near(state.seen.pitch, 5);
  assert.equal(state.seen.yaw, null);
  near(state.zone.down, 5.7);
  assert.equal(state.level, 'good');
  // Within the limits of the device, but not surely so in a parked car.
  assert.equal(run(4, {}, [8, 0.5]).level, 'unknown');
  assert.equal(run(4, {}, [10.5, 0.5]).level, 'bad');
});

test('a learned angle cancels the slope until the device leaves its place', () => {
  const run = car({ learned: { pitch: 1.5, yaw: 1 } });
  let state = run(4, {}, [4.5, 0.4]);
  assert.equal(state.note, 'live');
  near(state.seen.pitch, 1.5);
  assert.equal(state.seen.yaw, 1);
  // The hand turns it three degrees further down on the same slope.
  state = run(5, {}, [7.5, 0.4]);
  assert.equal(state.note, 'moved');
  near(state.seen.pitch, 4.5);
  assert.equal(state.seen.yaw, null);
  // The old values say nothing about the new place, not even back in the old one.
  assert.equal(run(4, {}, [4.5, 0.4]).seen.yaw, null);
  assert.equal(run(10, { speedMps: 15 }, [4, 0.4]).note, 'learning');
  state = run(10, { learned: { pitch: 4.4, yaw: -0.5 } }, [4, 0.4]);
  assert.equal(state.note, 'live');
  assert.deepEqual([state.seen.pitch, state.seen.yaw], [4.4, -0.5]);
  assert.equal(run(4, { speedMps: 0 }, [2, 0.4]).seen.yaw, -0.5);
});

test('a learned angle shows at once and stays through a stop', () => {
  const run = car({ learned: { pitch: -1.5, yaw: 0 } });
  let state = run(0.2, {}, [-1.8, 0]);
  assert.deepEqual([state.note, state.seen.pitch, state.level], ['live', -1.5, 'good']);
  run(10, { speedMps: 15 }, [-1, 0]);
  state = run(0.2, { speedMps: 0 }, [-3, 0]);
  assert.deepEqual([state.note, state.seen.pitch], ['live', -1.5]);
});

test('the rounded angle that was saved is no new calibration', () => {
  const run = car({ learned: { pitch: 1.5, yaw: 0 } });
  run(4, {}, [1.5, 0]);
  assert.equal(run(5, {}, [4.5, 0]).note, 'moved');
  assert.equal(run(1, { learned: { pitch: 1.54, yaw: -0.04 } }, [4.5, 0]).note, 'moved');
});

test('a learned angle far from what gravity says is not used', () => {
  const state = car({ learned: { pitch: 1.5, yaw: 1 } })(4, {}, [7, 0]);
  assert.equal(state.note, 'parked');
  near(state.seen.pitch, 7);
});

test('a jolt alone also ends what was known about left and right', () => {
  const run = car({ learned: { pitch: 1.5, yaw: 1 } });
  run(4, {}, [1.5, 0]);
  assert.equal(run(2, {}, [1.5, 0], 6).note, 'shaky');
  const state = run(3, {}, [1.5, 0]);
  assert.deepEqual([state.note, state.seen.yaw], ['moved', null]);
});

test('missing readings give no verdict', () => {
  const run = car();
  assert.equal(run(1, {}, null).note, 'wait');
  assert.equal(run(4, {}, null).note, 'nosensor');
  assert.equal(run(1, { started: false }, null).note, 'off');
  assert.equal(run(3, { started: true, speedMps: 12 }, [5, 0]).note, 'learning');
  assert.equal(run(1, {}, null).level, 'unknown');
});

test('the sample starts out of place and stops at its own limits', () => {
  const sample = createSample();
  assert.equal(sample.read().level, 'bad');
  sample.move({ pitch: -7.5, roll: -6.5, yaw: 5.6 });
  assert.equal(sample.read().level, 'good');
  sample.move({ pitch: 900, roll: 0, yaw: 0 });
  assert.equal(sample.read().seen.pitch, 30);
});
