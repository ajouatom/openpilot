import assert from 'node:assert/strict';
import test from 'node:test';
import { decodeLog } from '../apps/web/src/device/logs/replay/decompress.ts';
import { TimelineBuilder } from '../apps/web/src/device/logs/replay/timeline.ts';
import { tripSignal } from '../apps/web/src/device/logs/trip/decode.ts';
import { TripAccumulator } from '../apps/web/src/device/logs/trip/totals.ts';
import { replayBzip2 } from './replay-fixture.mjs';

const segment = index => ({ index, segment: `route--${index}`, video: true, start: 0, end: 0 });
const ns = ms => 12_345_678_900_000_001n + BigInt(ms) * 1_000_000n;
const timeline = ms => ({ originNs: String(ns(ms)), frames: [] });
const control = (ms, enabled, active = enabled) => ({ type: 'control', time: ns(ms), enabled, active });
const warnings = (ms, fcw, ldw, distracted) => ({ type: 'warnings', time: ns(ms), fcw, ldw, distracted });
const car = (ms, fields) => ({
  type: 'car', time: ns(ms), speed: 10, accel: 0, drivingGear: true, standstill: false,
  steeringPressed: false, brakePressed: false, gasPressed: false, ...fields,
});

test('L03 streams the replay log into trip totals with camera-aligned event links', async () => {
  const trip = new TripAccumulator(segment(0));
  const builder = new TimelineBuilder(0, event => {
    const signal = tripSignal(event);
    if (signal) trip.push(signal);
  });
  await decodeLog(new Response(replayBzip2).body, 'bzip2', bytes => builder.push(bytes));
  const result = trip.finish(builder.finish());
  assert.equal(result.samples, 40);
  assert.ok(Math.abs(result.durationSec - 3.9) < 1e-9);
  assert.ok(Math.abs(result.distanceKm - 0.054) < 1e-9);
  assert.equal(result.activeSec, result.durationSec);
  assert.equal(result.autoKm, result.distanceKm);
  assert.equal(result.maxSpeedKph, 54);
  assert.deepEqual(result.events, [{ item: segment(0), kind: 'hardAccel', peak: 4, timeMs: 1000 }]);
});

test('L03 carries edges and active state across consecutive segments without integrating the gap', () => {
  const first = new TripAccumulator(segment(5));
  const stopped = { speed: 0, steeringPressed: true, standstill: true };
  first.push(control(0, true));
  first.push(warnings(0, true, false, true));
  first.push(car(0, stopped));
  first.push(car(250, stopped));
  const next = new TripAccumulator(segment(6), structuredClone(first.finish(timeline(0))));
  next.push(car(2000, stopped));
  next.push(warnings(2000, true, true, true));
  next.push(car(2250, stopped));
  next.push(control(2251, true, false));
  next.push(car(2500, { steeringPressed: true, gasPressed: true, yawRate: 0.35 }));
  next.push(control(2600, false));
  next.push(control(2700, false));
  next.push(warnings(2700, false, false, false));
  next.push(warnings(2800, false, true, false));
  next.push(car(3500, { gasPressed: true, yawRate: -0.3 }));
  next.push(car(3500, { speed: 100 }));
  next.push(car(3200, { speed: 100 }));
  next.push(car(3750, { brakePressed: true }));
  next.push(car(4000, { speed: 0, drivingGear: false, brakePressed: true }));
  const state = next.finish(timeline(2000));
  assert.equal(state.samples, 8);
  assert.equal(state.stops, 1);
  assert.equal(state.stopSec, 0.5);
  assert.equal(state.overrides, 1);
  assert.equal(state.overrideSec, 0.75);
  assert.equal(state.disengagements, 1);
  assert.deepEqual(state.warnings, { fcw: 1, ldw: 2, distracted: 1 });
  assert.equal(state.corners, 1);
  assert.equal(state.maxLatAccel, 3.5);
  assert.equal(state.activeSec, 0.5);
  assert.equal(state.autoSec, 0.75);
  assert.equal(state.durationSec, 1.5);
  assert.equal(state.gasSec, 0.5);
  assert.equal(state.brakeSec, 0.25);
  assert.equal(state.maxSpeedKph, 36);
  assert.equal(state.distanceKm, 0.01);
  assert.equal(state.autoKm, 0.0025);
});

test('L03 missing car data is retryable and a skipped index breaks the edge history', () => {
  const first = new TripAccumulator(segment(0));
  first.push(control(0, true));
  first.push(warnings(0, true, false, false));
  first.push(car(0, { standstill: true, speed: 0, accel: -2 }));
  const previous = first.finish(timeline(0));
  const snapshot = structuredClone(previous);
  const failed = new TripAccumulator(segment(1), structuredClone(previous));
  failed.push(control(100, false));
  failed.push(warnings(100, false, true, true));
  failed.push(car(100, { speed: NaN }));
  assert.equal(failed.finish(timeline(100)), undefined);
  assert.deepEqual(previous, snapshot);

  const next = new TripAccumulator(segment(2), previous);
  next.push(control(200, false));
  next.push(warnings(200, true, false, false));
  next.push(car(200, { standstill: true, speed: 0, accel: -3 }));
  const result = next.finish(timeline(200));
  assert.equal(result.disengagements, 0);
  assert.equal(result.stops, 2);
  assert.deepEqual(result.warnings, { fcw: 2, ldw: 0, distracted: 0 });
  assert.equal(result.durationSec, 0);
  assert.deepEqual(result.events.map(e => e.kind), ['overDecel', 'hardBrake']);
});

test('L03 grades raw signed peaks once at the original crossing even after a segment change', () => {
  const first = new TripAccumulator(segment(1));
  first.push(car(100, { accel: 1.5 }));
  first.push(car(101, { accel: -2 }));
  first.push(car(102));
  const next = new TripAccumulator(segment(2), structuredClone(first.finish(timeline(80))));
  next.push(car(1599, { accel: 2.5 }));
  next.push(car(1600, { accel: -3.179 }));
  next.push(car(3099, { accel: 2.499 }));
  next.push(car(3100, { accel: -2.999 }));
  const state = next.finish(timeline(1500));
  assert.deepEqual(state.counts, { hardAccel: 1, hardBrake: 1, overAccel: 1, overDecel: 1 });
  assert.deepEqual(state.events, [
    { item: segment(1), kind: 'hardAccel', timeMs: 20, peak: 2.5 },
    { item: segment(1), kind: 'hardBrake', timeMs: 21, peak: -3.18 },
    { item: segment(2), kind: 'overAccel', timeMs: 1599, peak: 2.5 },
    { item: segment(2), kind: 'overDecel', timeMs: 1600, peak: -3 },
  ]);
});

test('L03 retains full counts and the first 60 details per grade, including a late promotion', () => {
  const first = new TripAccumulator(segment(0));
  for (let i = 0; i < 62; i++) {
    first.push(car(i * 1500, { accel: 1.5 }));
    first.push(car(i * 1500 + 200, { accel: -3 }));
  }
  const next = new TripAccumulator(segment(1), first.finish(timeline(0)));
  next.push(car(92000, { accel: 3 }));
  const result = next.finish(timeline(92000));
  assert.deepEqual(result.counts, { overAccel: 61, hardAccel: 1, hardBrake: 62, overDecel: 0 });
  assert.equal(result.events.length, 121);
  assert.deepEqual(result.events.at(-1), { item: segment(0), kind: 'hardAccel', timeMs: 91500, peak: 3 });
});

test('L03 uses recorded steering geometry when yaw is unavailable and ignores low-speed corners', () => {
  const trip = new TripAccumulator(segment(0));
  trip.push({ type: 'params', time: ns(0), steerRatio: 10, wheelbase: 2 });
  trip.push(car(0, { speed: 5, yawRate: 2 }));
  trip.push(car(100, { steeringDeg: -40 }));
  trip.push(car(200, { yawRate: 0.05, steeringDeg: -80 }));
  const result = trip.finish(timeline(0));
  assert.equal(result.corners, 1);
  assert.ok(Math.abs(result.maxLatAccel - 50 * Math.tan(4 * Math.PI / 180)) < 1e-9);
});
