import assert from 'node:assert/strict';
import test from 'node:test';
import { connectStream, expireStream, protocolVersion, reduceStream } from '@carrot/protocol';

const hello = {
  kind: 'hello', protocol_version: protocolVersion, stream_epoch: 'A', server_build_id: 'test',
  supported_features: ['carState', 'controlsState', 'deviceState', 'obdData', 'jobs', 'future'],
};
const car = {
  topic: 'carState', valid: true, stale: false, payload: { vEgo: 12.5 },
  source_monotonic_time: '18446744073709551615', received_monotonic_ms: 1_000_000, age_ms: 70, ttl_ms: 100,
};
const snapshot = { kind: 'snapshot', stream_epoch: 'A', seq: 0, states: [car], cursor: 3, jobs: { jobs: [] } };
const state = { kind: 'state', stream_epoch: 'A', seq: 1, states: [] };
const event = {
  kind: 'event', stream_epoch: 'A', topic: 'jobs', cursor: 4, event_id: 'A:4',
  payload: { jobs: [{
    job_id: '1', request_id: 'r1', kind: 'diagnostics', status: 'running', cancelable: true,
    total: 5, succeeded: 0, failed: 0, created_at_ms: 1700000000000, updated_at_ms: 1700000000000,
  }] },
};
const pending = reduceStream(null, hello, 0);
const live = reduceStream(pending, snapshot, 5);

test('a queued update is visible before the worker starts', () => {
  const job = { ...event.payload.jobs[0], kind: 'git_update', status: 'queued', total: 1, cancelable: false };
  const payload = { jobs: [job] };
  assert.deepEqual(reduceStream(live, { ...event, payload }, 6).jobs, payload);
});

test('age advances only by local elapsed time, independently of ordered job events', () => {
  const changed = reduceStream(live, event, 34);
  assert.equal(changed.jobs, event.payload);
  assert.equal(changed.states.carState, car);
  assert.equal(changed.cursor, 4);
  const expired = expireStream(changed, 35);
  assert.deepEqual(expired.states.carState, { ...car, stale: true, payload: null });
  assert.equal(live.states.carState.stale, false);
  assert.deepEqual(reduceStream(changed, state, 36).states, {});
  const late = reduceStream(live, { ...state, states: [{ ...car, age_ms: 101 }] }, 40);
  assert.equal(late.states.carState.payload, null);
});

test('nullable telemetry survives validation, invalid values remain unavailable', () => {
  const device = { memoryUsagePercent: 30, freeSpacePercent: null, cpuTempC: [null, 42], deviceType: 'c3', started: true };
  const obd = { connected: true, tires: [{ pressurePsi: 31, temperatureC: null }], battTempMax: null,
    packVoltage: 370, packPower: 0, availChargePower: null, availDischargePower: null };
  const states = [
    { ...car, valid: false, payload: null }, { ...car, topic: 'controlsState', payload: { curvature: null } },
    { ...car, topic: 'deviceState', payload: device }, { ...car, topic: 'obdData', payload: obd },
  ];
  assert.deepEqual(Object.values(reduceStream(live, { ...state, states }, 8).states), states);
  for (const bad of [
    { valid: false }, { stale: true }, { topic: 'unknown' }, { topic: 'controlsState' }, { age_ms: -1 },
    { source_monotonic_time: 42 }, { payload: { vEgo: Infinity } }, { topic: 'obdData', payload: { ...obd, tires: [{}] } },
  ]) assert.equal(reduceStream(live, { ...state, states: [{ ...car, ...bad }] }, 9), null);
  assert.equal(reduceStream(live, { ...state, states: [car, car] }, 9), null);
  assert.equal(reduceStream(pending, snapshot, 9, ['jobs']), null);
  const jobsOnly = reduceStream(null, { ...hello, supported_features: ['jobs'] }, 0);
  assert.equal(reduceStream(jobsOnly, snapshot, 5), null);
  assert.equal(reduceStream(jobsOnly, { ...snapshot, states: [] }, 5).seq, 0);
});

test('discontinuities require a new snapshot before accepting updates', () => {
  assert.equal(reduceStream(null, snapshot, 0), null);
  for (const bad of [
    { ...hello, protocol_version: protocolVersion + 1 }, { ...hello, supported_features: [0] },
    { ...state, seq: 0 }, { ...state, seq: 2 }, { ...state, stream_epoch: 'B' },
    { ...event, cursor: 5, event_id: 'A:5' }, { ...event, event_id: 'B:4' }, { ...event, payload: { jobs: [{}] } },
  ]) assert.equal(reduceStream(live, bad, 15), null);
  const gap = reduceStream(live, { kind: 'gap', stream_epoch: 'A', cursor: 3 }, 10);
  assert.deepEqual(gap, { ...pending, cursor: 3 });
  assert.equal(reduceStream(gap, event, 11), null);
  assert.equal(reduceStream(gap, { ...snapshot, cursor: 1 }, 12), null);
  assert.equal(reduceStream(gap, { ...snapshot, cursor: 7 }, 12).cursor, 7);
  const restarted = reduceStream(live, { ...hello, stream_epoch: 'B' }, 15);
  assert.equal(reduceStream(restarted, snapshot, 16), null);
  assert.equal(reduceStream(restarted, { ...snapshot, stream_epoch: 'B', cursor: 0 }, 17).seq, 0);
});

test('one visible socket, coalesced states, immediate jobs, timed expiry and fresh reconnect', t => {
  const sockets = [], updates = [];
  class Socket {
    constructor(url) { this.url = url.href; sockets.push(this); }
    sendFrame(frame) { this.onmessage({ data: JSON.stringify(frame) }); }
    close() { this.closed = true; }
  }
  const doc = new EventTarget();
  const globals = {
    document: doc, location: new URL('http://localhost:7000/app'), WebSocket: Socket,
    requestAnimationFrame: fn => setTimeout(fn, 16), cancelAnimationFrame: id => clearTimeout(id),
  };
  for (const [key, value] of Object.entries(globals)) {
    const old = Object.getOwnPropertyDescriptor(globalThis, key);
    t.after(() => old ? Object.defineProperty(globalThis, key, old) : delete globalThis[key]);
    globalThis[key] = value;
  }
  t.mock.timers.enable({ apis: ['setTimeout'] });
  let now = 0;
  t.mock.method(performance, 'now', () => now);
  const tick = ms => { now += ms; t.mock.timers.tick(ms); };
  const stop = connectStream(value => updates.push(value), ['carState', 'jobs']);
  const [first] = sockets;
  assert.equal(first.url, 'ws://localhost:7000/api/v1/stream?topics=carState,jobs');
  first.sendFrame(hello);
  first.sendFrame(snapshot);
  first.sendFrame(state);
  first.sendFrame({ ...state, seq: 2, states: [car] });
  assert.equal(updates.at(-1).seq, 0);
  tick(16);
  assert.equal(updates.at(-1).seq, 2);
  first.sendFrame(event);
  assert.equal(updates.at(-1).cursor, 4);
  tick(14);
  assert.equal(updates.at(-1).states.carState.payload, null);
  doc.hidden = true;
  doc.dispatchEvent(new Event('visibilitychange'));
  assert.ok(first.closed);
  assert.equal(updates.at(-1), null);
  tick(50_000);
  assert.equal(sockets.length, 1);
  doc.hidden = false;
  doc.dispatchEvent(new Event('visibilitychange'));
  first.sendFrame(hello);
  assert.equal(updates.at(-1), null);
  sockets[1].sendFrame(snapshot);
  assert.ok(sockets[1].closed);
  tick(500);
  sockets[2].sendFrame(hello);
  sockets[2].sendFrame(snapshot);
  tick(45_000);
  assert.ok(sockets[2].closed);
  assert.equal(updates.at(-1), null);
  tick(500);
  sockets[3].sendFrame({ ...hello, extra: '나'.repeat(12_000) });
  assert.ok(sockets[3].closed);
  tick(1000);
  sockets[4].onclose();
  assert.ok(sockets[4].closed);
  stop();
  tick(50_000);
  assert.equal(sockets.length, 5);
});
