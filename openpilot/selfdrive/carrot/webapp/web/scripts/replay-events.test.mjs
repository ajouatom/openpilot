import assert from 'node:assert/strict';
import test from 'node:test';
import { indexEvents } from '../apps/web/src/device/logs/replay/events.ts';

test('signed excursions merge below 1.5 s, upgrade at the raw peak and retain the first crossing', () => {
  const samples = [
    [0, 1.499], [50, 1.5], [100, 0], [500, -2], [1000, 0], [1549, 2.5],
    [1600, -3], [1650, -3.179], [2000, 0], [2500, -1.99], [3049, 2.499], [3150, -2],
  ].map(([timeMs, accelMps2]) => Object.freeze({ timeMs, accelMps2 }));
  assert.deepEqual(indexEvents(samples), [
    { timeMs: 50, kind: 'hardAccel', peak: 2.5, severity: 'danger' },
    { timeMs: 500, kind: 'hardBrake', peak: -3.18, severity: 'danger' },
    { timeMs: 3049, kind: 'overAccel', peak: 2.5, severity: 'warning' },
    { timeMs: 3150, kind: 'overDecel', peak: -2, severity: 'warning' },
  ]);
});

test('elapsed gaps and missing acceleration split episodes even inside the merge window', () => {
  const events = indexEvents([
    { timeMs: 0, accelMps2: -3, speedLimitKph: 60 },
    { timeMs: 1001, accelMps2: -2, speedLimitKph: 40 },
    { timeMs: 1100, speedKph: 90 },
    { timeMs: 1200, accelMps2: -4, speedLimitKph: 80 },
  ]);
  assert.deepEqual(events, [
    { timeMs: 0, kind: 'hardBrake', peak: -3, severity: 'danger' },
    { timeMs: 1001, kind: 'overDecel', peak: -2, severity: 'warning' },
    { timeMs: 1200, kind: 'hardBrake', peak: -4, severity: 'danger' },
  ]);
});

test('uses recorded alert edges, per-side turn cooldowns, and changes between valid road limits', () => {
  const samples = [
    { timeMs: 0, speedLimitKph: 60, laneChange: 'none', cutIn: false },
    { timeMs: 100, speedLimitKph: 50, laneChange: 'left', cutIn: true },
    { timeMs: 200, speedLimitKph: 50, laneChange: 'left', cutIn: true },
    { timeMs: 300, speedLimitKph: 0, laneChange: 'none', cutIn: false },
    { timeMs: 400, speedLimitKph: 80, laneChange: 'left', cutIn: false },
    { timeMs: 500, laneChange: 'none' },
    { timeMs: 600, laneChange: 'right' },
    { timeMs: 800, laneChange: 'none' },
    { timeMs: 1600, laneChange: 'left' },
  ];
  assert.deepEqual(indexEvents(samples), [
    { timeMs: 100, kind: 'laneChange', side: 'left', severity: 'info' },
    { timeMs: 100, kind: 'speedLimit', severity: 'info' },
    { timeMs: 100, kind: 'leadCutIn', severity: 'warning' },
    { timeMs: 600, kind: 'laneChange', side: 'right', severity: 'info' },
    { timeMs: 1600, kind: 'laneChange', side: 'left', severity: 'info' },
  ]);
});

test('no inferred accelerations, cut-ins, or changes from missing or invalid observations', () => {
  assert.deepEqual(indexEvents([]), []);
  assert.deepEqual(indexEvents([
    { timeMs: -1, accelMps2: 3 }, { timeMs: NaN, cutIn: true },
    { timeMs: 0, speedKph: 10, speedLimitKph: 50, lead: null },
    { timeMs: 0, speedLimitKph: 60, laneChange: 'right' },
    { timeMs: 100, speedKph: 60, accelMps2: NaN, speedLimitKph: Infinity, lead: { distanceM: 4, relSpeedKph: -30 } },
    { timeMs: 50, cutIn: true }, { timeMs: 200, accelMps2: -Infinity, speedLimitKph: 60 },
  ]), []);
});

test('an unavailable alert field does not clear a cut-in, an explicit clear or elapsed gap does', () => {
  const events = indexEvents([
    { timeMs: 0, cutIn: true }, { timeMs: 50 }, { timeMs: 100, cutIn: true },
    { timeMs: 150, cutIn: false }, { timeMs: 200, cutIn: true }, { timeMs: 1201, cutIn: true },
  ]);
  assert.deepEqual(events.map(event => event.timeMs), [0, 200, 1201]);
});

test('caps each kind independently and emits reproducible chronological results', () => {
  const samples = Array.from({ length: 100 }, (_, i) => ({ timeMs: i * 50, speedLimitKph: i % 2 ? 60 : 70 }));
  samples[2].accelMps2 = 3;
  samples[99].cutIn = true;
  const events = indexEvents(samples);
  assert.deepEqual(events, indexEvents(samples));
  assert.equal(events.filter(event => event.kind === 'speedLimit').length, 60);
  assert.equal(events.length, 62);
  assert.equal(events.at(-1).kind, 'leadCutIn');
  assert.ok(events.every((event, i) => !i || event.timeMs >= events[i - 1].timeMs));
});
