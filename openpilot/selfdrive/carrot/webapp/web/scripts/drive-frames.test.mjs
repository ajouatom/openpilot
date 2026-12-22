import assert from 'node:assert/strict';
import test from 'node:test';
import { createFrameSync } from '../apps/web/src/device/drive/frame-sync.ts';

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
