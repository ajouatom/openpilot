import assert from 'node:assert/strict';
import test from 'node:test';
import { advanceHistory } from '../apps/web/src/device/drive/history.ts';
import { createHold, createFrameSync } from '../apps/web/src/device/drive/frame-sync.ts';

const origin = 12_345_678_900_000_000n; // Boot times can exceed Number.MAX_SAFE_INTEGER.
function snapshot(seq, frameId, { calibrated = true, delay = 0, epoch = 'A' } = {}) {
  const ns = ms => String(origin + BigInt(seq * 50 + ms) * 1_000_000n);
  const signal = (ttl_ms, payload) => ({
    valid: true, stale: false, ttl_ms, age_ms: 0, source_monotonic_time: ns(0), payload,
  });
  return {
    seq, hello: { stream_epoch: epoch }, receivedAtMs: seq * 50,
    states: {
      carState: signal(100, { vEgo: seq }),
      controlsState: signal(100, { curvature: 0 }),
      liveCalibration: signal(2500, { calibrated, rpyCalib: [0, 0, 0] }),
      roadCameraState: signal(500, { frameId, timestampSof: ns(-20 - delay), timestampEof: ns(-10 - delay) }),
    },
  };
}

test('D02 matches the displayed road frame, including late CVF1, zero IDs and RTP wrap', () => {
  const sync = createFrameSync();
  sync.receive(snapshot(0, 0));
  sync.receive(snapshot(1, 1));
  sync.frame(0xffffffff);
  assert.equal(sync.match(51), undefined);
  sync.mapping(0, 0xffffffff);
  assert.equal(sync.match(51).carState.payload.vEgo, 0);
  sync.mapping(1, 0);
  sync.frame(0);
  assert.equal(sync.match(51).carState.payload.vEgo, 1);
  sync.frame(undefined);
  assert.equal(sync.match(52), undefined);
  sync.frame(42);
  assert.equal(sync.match(52), undefined);
});

test('D02 drops out-of-window, uncalibrated, stalled and previous-session readings', () => {
  for (const invalid of [null, snapshot(2, 2, { calibrated: false }), snapshot(2, 2, { epoch: 'B' })]) {
    const sync = createFrameSync();
    sync.mapping(1, 711);
    sync.frame(711);
    sync.receive(snapshot(1, 1));
    assert.equal(sync.match(55).controlsState.payload.curvature, 0);
    assert.equal(sync.match(150), undefined);
    sync.receive(invalid);
    sync.receive(snapshot(3, 1));
    assert.equal(sync.match(151), undefined);
  }
  const sync = createFrameSync();
  sync.receive(snapshot(0, 3, { delay: 130 }));
  sync.mapping(3, 422);
  sync.frame(422);
  assert.equal(sync.match(1), undefined);
  sync.receive(snapshot(1, 3));
  for (let i = 2; i <= 10; i++) sync.receive(snapshot(i, i + 2));
  assert.equal(sync.match(540), undefined);
  sync.reset();
  sync.receive(snapshot(11, 3));
  assert.equal(sync.match(550), undefined);
});

test('D02 keeps a local expiry boundary when only one sensor resumes', () => {
  const sync = createFrameSync();
  const first = snapshot(0, 0);
  sync.receive(first);
  sync.mapping(0, 0);
  sync.frame(0);
  sync.receive({ ...first, states: { ...first.states, carState: { ...first.states.carState, stale: true } } });
  sync.receive(snapshot(3, 3));
  assert.equal(sync.match(150).carState, undefined);
  assert.equal(sync.match(150).controlsState.payload.curvature, 0);
});

test('B13 matches the road and radar to the picture and drops them with their source', () => {
  const road = (seq, frameId) => {
    const state = snapshot(seq, frameId);
    const { carState } = state.states;
    const line = { x: [0, 10], y: [0, 0], z: [0, 0] };
    const track = { dRel: 30 + seq, yRel: 0, vLead: 0, vLat: 0, radar: true, trackId: 1 };
    Object.assign(state.states, {
      modelV2: { ...carState, ttl_ms: 500, payload: { frameId, path: line, laneLines: [] } },
      radarState: { ...carState, ttl_ms: 500, payload: { leadOne: track, leadTwo: null, tracks: [] } },
      selfdriveState: { ...carState, ttl_ms: 5000, payload: { alert: 0, enabled: true } },
    });
    state.states.roadCameraState.payload.sensor = 'ox03c10';
    return state;
  };
  const sync = createFrameSync();
  sync.receive(road(0, 10));
  sync.receive(road(1, 12)); // The 50 ms stream skipped frame 11.
  for (const id of [10, 11, 12, 15]) sync.mapping(id, id * 100);
  const at = (id, now) => { sync.frame(id * 100); return sync.match(now); };
  assert.equal(at(10, 60).model.frameId, 10);
  assert.equal(at(10, 60).radarState.payload.leadOne.dRel, 30);
  assert.equal(at(10, 60).sensor, 'ox03c10');
  assert.equal(at(11, 60).model.frameId, 10);
  assert.equal(at(12, 60).model.frameId, 12);
  assert.equal(at(12, 60).selfdriveState.payload.enabled, true);
  assert.equal(at(15, 60), undefined);
  const stopped = road(2, 13);
  stopped.states.modelV2 = { ...stopped.states.modelV2, stale: true, payload: null };
  sync.receive(stopped);
  assert.equal(at(12, 110).model, undefined);
  assert.equal(at(12, 110).radarState.payload.leadOne.dRel, 31);
  assert.equal(at(12, 260), undefined);
});

test('B13 bridges a late frame ID briefly and never keeps an old road on a new picture', () => {
  const sync = createFrameSync();
  sync.receive(snapshot(0, 0));
  sync.mapping(0, 100);
  sync.frame(100);
  assert.ok(sync.match(20));
  sync.receive(snapshot(1, 1));
  sync.frame(200); // Its ID is still on the way.
  assert.equal(sync.match(60).carState.payload.vEgo, 0);
  assert.equal(sync.match(60).expires, 170);
  sync.mapping(1, 200);
  assert.equal(sync.match(70).carState.payload.vEgo, 1);
  sync.receive(snapshot(4, 4));
  sync.frame(300);
  assert.ok(sync.match(219));
  assert.equal(sync.match(220), undefined);
  sync.frame(200);
  sync.match(221);
  sync.receive(snapshot(5, 5, { calibrated: false }));
  assert.equal(sync.match(251), undefined);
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

test('B13 holds the fast figures through one late packet, then drops them', () => {
  const hold = createHold();
  const [carState, radarState] = [{ topic: 'carState' }, { topic: 'radarState' }];
  assert.equal(hold({ carState, radarState }, 0).carState, carState);
  assert.equal(hold({}, 249).carState, carState);
  assert.equal(hold({}, 249).radarState, undefined);
  assert.equal(hold(undefined, 250).carState, undefined);
  assert.equal(hold(undefined, 251).carState, undefined);
});
