import assert from 'node:assert/strict';
import test from 'node:test';
import { advanceHistory } from '../apps/web/src/device/drive/history.ts';
import { readPacket } from '../apps/web/src/device/drive/video/packet.ts';
import { createScenes, patienceMs } from '../apps/web/src/device/drive/video/scenes.ts';

const message = (...parts) => new Uint8Array(parts.flatMap(part => [...part])).buffer;
const u32 = value => new Uint8Array(new Uint32Array([value]).buffer);
const text = value => new TextEncoder().encode(value);

test('reads the three messages of the video socket', () => {
  const format = readPacket(message([1, 3], text('mp4'), [9, 8]));
  assert.equal(format.mime, 'mp4');
  assert.deepEqual([...format.init], [9, 8]);
  const scene = readPacket(message([2], u32(70_001), [3], u32(2), [5, 6], [7, 8, 9]));
  assert.deepEqual([scene.frame, scene.key, scene.wide], [70_001, true, true]);
  assert.deepEqual([[...scene.values], [...scene.picture]], [[5, 6], [7, 8, 9]]);
  const cabin = readPacket(message([2], u32(1), [0], u32(0), [7]));
  assert.deepEqual([cabin.key, cabin.values, [...cabin.picture]], [false, undefined, [7]]);
  const alone = readPacket(message([3], u32(4), [2], [5, 6]));
  assert.deepEqual([alone.frame, alone.wide, [...alone.values], alone.picture], [4, true, [5, 6], undefined]);
  for (const damaged of [[], [1, 9, 1], [2, 0, 0], [2, 0, 0, 0, 0, 1, 9, 0, 0, 0, 1], [7, 0, 0, 0, 0, 0, 0]]) {
    assert.equal(readPacket(new Uint8Array(damaged).buffer), undefined);
  }
});

const filmed = frame => ({ frame, key: false, wide: false, values: u32(frame), picture: u32(frame) });
const alone = frame => ({ frame, key: false, wide: false, values: u32(frame) });
const frames = turn => turn && [turn.scenes.map(scene => scene.frame), turn.video];

test('values wait for their own picture and are played in order', () => {
  const scenes = createScenes();
  for (const frame of [10, 11, 12, 13]) scenes.receive(filmed(frame), 0);
  // The video needs a moment to start. Nothing is drawn without it meanwhile.
  assert.equal(scenes.next(undefined, 300), undefined);
  assert.deepEqual(frames(scenes.next(10, 310)), [[10], true]);
  assert.equal(scenes.next(10, 326), undefined);
  // The browser skipped a picture. Its values still count.
  assert.deepEqual(frames(scenes.next(12, 410)), [[11, 12], true]);
  // A new connection repeats what is known.
  assert.equal(scenes.receive(filmed(12), 420), 'old');
  assert.deepEqual(frames(scenes.next(13, 460)), [[13], true]);
});

test('the screen goes on with values alone and returns to the video in step', () => {
  const scenes = createScenes();
  scenes.receive(filmed(1), 0);
  assert.deepEqual(frames(scenes.next(1, 50)), [[1], true]);
  scenes.receive(alone(2), 100);
  // A short gap keeps the last picture.
  assert.equal(scenes.next(1, patienceMs), undefined);
  scenes.receive(alone(30), 1540);
  assert.deepEqual(frames(scenes.next(1, 51 + patienceMs)), [[2, 30], false]);
  // Pictures are back, but older than what was drawn. Wait until they caught up.
  scenes.receive(filmed(33), 1700);
  assert.equal(scenes.next(29, 1800), undefined);
  assert.deepEqual(frames(scenes.next(33, 1900)), [[33], true]);
  // Without a camera from the start there is nothing to wait for.
  const blind = createScenes();
  blind.receive(alone(5), 0);
  assert.deepEqual(frames(blind.next(undefined, 1)), [[5], false]);
});

test('a restarted camera starts over', () => {
  const scenes = createScenes();
  scenes.receive(filmed(5000), 0);
  assert.equal(scenes.receive(filmed(3), 50), 'restart');
  assert.equal(scenes.next(undefined, 60), undefined);
  assert.deepEqual(frames(scenes.next(3, 90)), [[3], true]);
});

test('nothing piles up while nobody draws', () => {
  const scenes = createScenes();
  for (let frame = 0; frame < 1000; frame++) scenes.receive(alone(frame), frame);
  assert.ok(scenes.next(undefined, 5000).scenes.length <= 200);
});

test('the insight history shows the time gap only for a fresh lead vehicle', () => {
  const at = (ms, topic, payload, more) => ({
    topic, payload, valid: true, stale: false, age_ms: 0, ttl_ms: 500, source_monotonic_time: String(ms * 1e6), ...more,
  });
  const car = (ms, vEgo) => at(ms, 'carState', { vEgo });
  const radar = (more, lead = { dRel: 40 }) => at(0, 'radarState', { leadOne: lead }, more);
  let history = advanceHistory(undefined, car(1000, 20), radar());
  assert.deepEqual(history.gapSeries.map(point => point.value), [2]);
  history = advanceHistory(history, car(1200, 10), radar());
  assert.deepEqual(history.gapSeries.map(point => point.value), [2, 4]);
  for (const [speed, source] of [[20, undefined], [20, radar({ stale: true })], [20, radar({ age_ms: 500 })],
    [20, radar({}, null)], [0, radar()]]) {
    assert.deepEqual(advanceHistory(history, car(1400, speed), source).gapSeries, []);
  }
  assert.equal(advanceHistory(history, { ...car(1400, 20), stale: true }, radar()), undefined);
});
