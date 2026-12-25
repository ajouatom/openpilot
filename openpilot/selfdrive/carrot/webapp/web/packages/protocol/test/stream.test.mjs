import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import test from 'node:test';
import { connectStream, expireStream, protocolVersion, reduceStream } from '@carrot/protocol';
import { jobKinds, jobStatuses } from '../src/schema.ts';

const hello = {
  kind: 'hello', protocol_version: protocolVersion, stream_epoch: 'A', server_build_id: 'test',
  supported_features: ['carState', 'controlsState', 'deviceState', 'obdData', 'roadCameraState', 'liveCalibration',
    'uiDebug', 'selfdriveState', 'carrotMan', 'modelV2', 'radarState', 'carControl', 'longitudinalPlan',
    'accelerometer', 'jobs', 'future'],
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
const camera = {
  ...car, topic: 'roadCameraState', ttl_ms: 500,
  payload: { frameId: 0, timestampSof: '9007199254740992', timestampEof: '9007199254740993' },
};
const calibration = {
  ...car, topic: 'liveCalibration', ttl_ms: 2500, payload: { calibrated: false, rpyCalib: [0, -0.02, 0.03] },
};

test('recording and alert samples require typed fields and expire independently', () => {
  const read = (...states) => reduceStream(pending, { ...snapshot, states }, 0);
  const ui = { ...car, topic: 'uiDebug', payload: { recording: false } };
  const sound = { ...car, topic: 'selfdriveState', ttl_ms: 5000, payload: { enabled: false, alert: 0, promptSequence: 0 } };
  const countdown = { ...car, topic: 'carrotMan', payload: { countdown: -1 } };
  const stream = read(ui, sound, countdown);
  assert.equal(stream.states.uiDebug.payload.recording, false);
  const expired = expireStream(stream, 30);
  assert.equal(expired.states.uiDebug.payload, null);
  assert.equal(expired.states.carrotMan.payload, null);
  assert.deepEqual(expired.states.selfdriveState.payload, sound.payload);
  for (const [entry, bad] of [[ui, { recording: 1 }], [sound, { alert: -1 }],
    [sound, { promptSequence: 2 ** 32 }], [countdown, { countdown: 0.5 }]]) {
    assert.equal(read({ ...entry, payload: { ...entry.payload, ...bad } }), null);
  }
});

test('road, radar and cluster samples are complete or refused, and an older host may omit them', () => {
  const read = sample => reduceStream(pending, { ...snapshot, states: [{ ...car, ttl_ms: 500, ...sample }] }, 0);
  const line = { x: [0, 10], y: [0, 0.5], z: [1.2, 1.2] };
  const track = { dRel: 30, yRel: 0, vLead: 10, vLat: 0, radar: true, trackId: 4 };
  const model = { topic: 'modelV2', payload: { frameId: 7, path: line, laneLines: [line], laneLineProbs: [0.9],
    roadEdges: [line], roadEdgeStds: [0.2], lead: { prob: 0.8, x: 31 } } };
  const radar = { topic: 'radarState', payload: { leadOne: track, leadTwo: null, tracks: [track] } };
  const cluster = { speedMps: null, setSpeedKph: 80, gearStep: 4, leftBlinker: false, rightBlinker: true,
    leftBlindspot: false, rightBlindspot: false, brakeLights: false, leftLaneLine: 20, rightLaneLine: 0, laneMode: false,
    fuel: 0.5, urea: null, tiresPsi: [35, 35, null, 34], evActive: false };
  const vehicle = { payload: { vEgo: 12.5, cluster } };
  const plan = { topic: 'longitudinalPlan', payload: { drivingMode: 3, trafficLight: 1, cruiseTargetKph: 90 } };
  const control = { topic: 'carControl', payload: { latActive: true, longActive: false } };
  const lean = { topic: 'accelerometer', payload: { acceleration: [-0.5, 0, -9.75], shake: 0.1 } };
  for (const sample of [model, radar, vehicle, plan, control, lean]) {
    const topic = sample.topic ?? 'carState';
    const result = read(sample);
    assert.deepEqual(result.states[topic].payload, sample.payload);
    assert.equal(expireStream(result, 430).states[topic].payload, null);
  }
  for (const [sample, bad] of [
    [model, { path: { ...line, y: [0] } }], [model, { path: { ...line, z: [0, null] } }], [model, { laneLineProbs: [] }],
    [model, { laneLines: Array(5).fill(line), laneLineProbs: Array(5).fill(1) }], [model, { lead: { prob: 1 } }],
    [radar, { leadOne: { ...track, dRel: NaN } }], [radar, { tracks: Array(25).fill(track) }], [radar, { leadTwo: undefined }],
    [vehicle, { cluster: { ...cluster, tiresPsi: [1] } }], [vehicle, { cluster: { ...cluster, brakeLights: null } }],
    [plan, { trafficLight: 3 }], [lean, { acceleration: [0, 1] }], [lean, { shake: null }], [control, { longActive: null }],
  ]) assert.equal(read({ ...sample, payload: { ...sample.payload, ...bad } }), null);
  assert.equal(read({}).states.carState.payload.cluster, undefined);
});

test('only a bounded server warning can outlive a valid selfdrive payload', () => {
  const sound = { ...car, topic: 'selfdriveState', ttl_ms: 5000, age_ms: 0,
    payload: { enabled: true, alert: 0, promptSequence: 0 } };
  const read = sample => reduceStream(pending, { ...snapshot, states: [sample] }, 0);
  const local = expireStream(read(sound), 5000);
  assert.equal(local.states.selfdriveState.payload, null);
  assert.equal(local.states.selfdriveState.warning_until_age_ms, undefined);
  const loss = { ...sound, stale: true, payload: null, age_ms: 5001, warning_until_age_ms: 15000 };
  const confirmed = reduceStream(local, { ...state, states: [loss] }, 5001);
  assert.equal(confirmed.states.selfdriveState.warning_until_age_ms, 15000);
  const queued = reduceStream(confirmed, { ...state, seq: 2, states: [loss] }, 14999);
  assert.equal(queued.states.selfdriveState.age_ms, 14999);
  assert.equal(expireStream(queued, 15000).states.selfdriveState.warning_until_age_ms, undefined);
  assert.equal(reduceStream(confirmed, { ...state, seq: 2,
    states: [{ ...loss, age_ms: 5100, warning_until_age_ms: 15001 }] }, 5100), null);
  for (const invalid of [{ valid: false }, { stale: false, payload: sound.payload }, { topic: 'carrotMan' },
    { age_ms: 5000 }, { age_ms: 15000 }, { warning_until_age_ms: 99999 }]) {
    assert.equal(read({ ...loss, ...invalid }), null);
  }
});

test('camera and calibration preserve exact timestamps, status and independent expiry', () => {
  const read = (...states) => reduceStream(pending, { ...snapshot, states }, 0);
  const initial = read(camera, calibration);
  assert.deepEqual(initial.states.roadCameraState.payload, camera.payload);
  const expired = expireStream(initial, 430);
  assert.equal(expired.states.roadCameraState.payload, null);
  assert.deepEqual(expired.states.liveCalibration.payload, calibration.payload);
  assert.equal(expireStream(expired, 2430).states.liveCalibration.payload, null);
  assert.equal(read({ ...camera, valid: false, payload: null }).states.roadCameraState.valid, false);
  for (const bad of [
    { frameId: -1 }, { frameId: 1.5 }, { frameId: 2 ** 32 }, { timestampSof: 1 }, { timestampSof: '0' },
    { timestampSof: '9007199254740993', timestampEof: '9007199254740992' },
    { timestampEof: '18446744073709551616' }, { timestampEof: '1e18' },
  ]) assert.equal(read({ ...camera, payload: { ...camera.payload, ...bad } }), null);
  assert.equal(read({ ...camera, source_monotonic_time: camera.payload.timestampSof }), null);
  for (const bad of [
    { calibrated: 1 }, { rpyCalib: [0, 1] }, { rpyCalib: [0, 1, 2, 3] }, { rpyCalib: [0, NaN, 0] },
    { rpyCalib: [0, null, 0] }, { rpyCalib: [0, 1e100, 0] },
  ]) assert.equal(read({ ...calibration, payload: { ...calibration.payload, ...bad } }), null);
});

test('car projections preserve valid zeros, units and legacy speed-only frames', () => {
  const read = payload => reduceStream(pending, { ...snapshot, states: [{ ...car, payload }] }, 5);
  for (const payload of [
    { vEgo: 0 },
    { vEgo: 0, aEgo: 0, steeringAngleDeg: 0, gearShifter: 'park', cruiseSpeedMps: null },
    { vEgo: 12.5, aEgo: -1.25, steeringAngleDeg: 15.5, gearShifter: 'drive', cruiseSpeedMps: 20 },
    { vEgo: 0, aEgo: null, steeringAngleDeg: null, gearShifter: null, cruiseSpeedMps: 0 },
  ]) {
    const stream = read(payload);
    assert.deepEqual(stream.states.carState.payload, payload);
    assert.equal(expireStream(stream, 35).states.carState.payload, null);
  }
  for (const bad of [
    { aEgo: '0' }, { steeringAngleDeg: Infinity }, { gearShifter: 'D' }, { gearShifter: 2 },
    { cruiseSpeedMps: -1 }, { cruiseSpeedMps: Infinity }, { cruiseSpeedMps: '0' },
  ]) assert.equal(read({ vEgo: 0, ...bad }), null);
});

test('Rust job examples cover every wire kind and status in snapshots and events', () => {
  const payload = JSON.parse(readFileSync(new URL('../../../../schemas/fixtures/jobs.json', import.meta.url)));
  assert.deepEqual(new Set(payload.jobs.map(job => job.kind)), new Set(jobKinds));
  assert.deepEqual(new Set(payload.jobs.map(job => job.status)), new Set(jobStatuses));
  assert.deepEqual(reduceStream(pending, { ...snapshot, jobs: payload }, 5).jobs, payload);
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

test('queued repeats cannot revive a sample or rewind a 64-bit source clock', () => {
  const repeat = { ...state, states: [car] };
  const repeated = reduceStream(live, repeat, 30);
  assert.equal(repeated.states.carState.age_ms, 95);
  assert.equal(repeated.states.carState.source_monotonic_time, car.source_monotonic_time);
  const expired = expireStream(repeated, 35);
  assert.equal(expired.states.carState.payload, null);
  assert.equal(reduceStream(expired, { ...repeat, seq: 2 }, 36).states.carState.payload, null);
  for (const source_monotonic_time of ['18446744073709551614', '18446744073709551616']) {
    assert.equal(reduceStream(live, { ...state, states: [{ ...car, source_monotonic_time }] }, 6), null);
  }
});

test('nullable telemetry survives validation, invalid values remain unavailable', () => {
  const device = { memoryUsagePercent: 30, freeSpacePercent: null, cpuTempC: [null, 42], deviceType: 'c3', started: true };
  const obd = { connected: true, tires: [{ pressurePsi: 31, temperatureC: null }], battTempMax: null,
    packVoltage: 370, packPower: 0, availChargePower: null, availDischargePower: null };
  const states = [
    { ...car, valid: false, payload: null }, { ...car, topic: 'controlsState', payload: { curvature: null } },
    { ...car, topic: 'deviceState', payload: device }, { ...car, topic: 'obdData', payload: obd },
    camera, calibration,
  ];
  assert.deepEqual(Object.values(reduceStream(pending, { ...snapshot, states }, 8).states), states);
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
    { ...hello, protocol_version: protocolVersion + 1 }, { ...hello, server_build_id: 'other' },
    { ...hello, supported_features: [0] }, { ...state, kind: 'future' },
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

function mockBrowser(t) {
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
  return { sockets, updates, doc, tick };
}

test('one visible socket, coalesced states, immediate jobs, timed expiry and fresh reconnect', t => {
  const { sockets, updates, doc, tick } = mockBrowser(t);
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

test('unknown events preserve ordering and expiry, unreadable history recovers without reconnect', t => {
  const { sockets, updates, tick } = mockBrowser(t);
  const stop = connectStream(value => updates.push(value));
  const [socket] = sockets;
  const future = fields => ({ jobs: [{ ...event.payload.jobs[0], ...fields }] });
  socket.sendFrame(hello);
  socket.sendFrame({ ...snapshot, jobs: future({ kind: 'future' }) });
  assert.equal(updates.at(-1).jobs, null);
  socket.sendFrame(event);
  tick(20);
  socket.sendFrame({ kind: 'notice', stream_epoch: 'A' });
  socket.sendFrame({ ...event, topic: 'future', payload: {}, cursor: 5, event_id: 'A:5' });
  assert.deepEqual(updates.at(-1).jobs, event.payload);
  assert.equal(updates.at(-1).cursor, 5);
  socket.sendFrame({ ...event, payload: future({ status: 'future' }), cursor: 6, event_id: 'A:6' });
  assert.equal(updates.at(-1).jobs, null);
  tick(10);
  assert.equal(updates.at(-1).states.carState.payload, null);
  socket.sendFrame({ ...event, cursor: 7, event_id: 'A:7' });
  assert.deepEqual(updates.at(-1).jobs, event.payload);
  assert.equal(updates.at(-1).seq, 0);
  assert.ok(!socket.closed);
  socket.sendFrame({ ...event, topic: 'future', cursor: 9, event_id: 'A:9' });
  assert.ok(socket.closed);
  assert.equal(updates.at(-1), null);
  stop();
});

test('incompatible protocol or changed build stops retries even after tab return', t => {
  const { sockets, updates, doc, tick } = mockBrowser(t);
  for (const bad of [{ ...hello, protocol_version: protocolVersion + 1 }, { ...hello, server_build_id: 'new' }]) {
    const stop = connectStream(value => updates.push(value), ['jobs'], hello.server_build_id);
    const count = sockets.length;
    sockets.at(-1).sendFrame(bad);
    assert.ok(sockets.at(-1).closed);
    assert.equal(updates.at(-1), null);
    doc.dispatchEvent(new Event('visibilitychange'));
    tick(60_000);
    assert.equal(sockets.length, count);
    stop();
  }
  const stop = connectStream(value => updates.push(value));
  sockets.at(-1).sendFrame(hello);
  sockets.at(-1).sendFrame(snapshot);
  sockets.at(-1).onclose();
  tick(500);
  const count = sockets.length;
  sockets.at(-1).sendFrame({ ...hello, server_build_id: 'other' });
  assert.ok(sockets.at(-1).closed);
  tick(60_000);
  assert.equal(sockets.length, count);
  stop();
});

test('browser policy denying socket creation leaves no retry or visibility listener', t => {
  const { updates, doc, tick } = mockBrowser(t);
  globalThis.WebSocket = class { constructor() { throw new Error('blocked'); } };
  const stop = connectStream(value => updates.push(value));
  doc.dispatchEvent(new Event('visibilitychange'));
  tick(60_000);
  assert.deepEqual(updates, [null]);
  stop();
});
