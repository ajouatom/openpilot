import assert from 'node:assert/strict';
import test from 'node:test';
import {
  clearVisionConfig, saveVisionConfig, saveVisionSettings, visionConfig, visionFailure, visionSnapshot, visionStatus,
} from '@carrot/protocol';
import { visionConfigFixture, visionStatusFixture } from './vision-fixture.mjs';

const signal = new AbortController().signal;
const jpeg = Uint8Array.of(0xff, 0xd8, 0xff, 0xe0, 0xff, 0xd9);
const headers = { 'Content-Type': 'image/jpeg', 'Content-Length': String(jpeg.length) };

function intercept(t, respond) {
  const previous = globalThis.location;
  globalThis.location = new URL('http://localhost:7000/xiaoge/');
  t.after(() => {
    if (previous) globalThis.location = previous;
    else delete globalThis.location;
  });
  return t.mock.method(globalThis, 'fetch', respond);
}

function fails(promise, kind) {
  return assert.rejects(promise, error => {
    assert.equal(visionFailure(error), kind);
    return true;
  });
}

test('legacy diagnostics stay on the current origin and only send supported fields', async t => {
  const status = visionStatusFixture();
  const config = visionConfigFixture();
  const patch = { laneThreshold: 0.3 };
  const updated = visionStatusFixture();
  updated.lane.threshold = patch.laneThreshold;
  const replies = [status, {}, config, config, { success: true }, updated];
  const fetch = intercept(t, () => replies.length ? Response.json(replies.shift()) : new Response(new ReadableStream({
    start(stream) {
      stream.enqueue(jpeg.slice(0, 1));
      stream.enqueue(jpeg.slice(1));
      stream.close();
    },
  }), { headers }));
  assert.deepEqual(await visionStatus(signal), status);
  assert.equal(await visionConfig(signal), null);
  assert.deepEqual(await visionConfig(signal), config);
  assert.deepEqual(await saveVisionConfig({ ...config, extra: true }, signal), config);
  assert.equal(await clearVisionConfig(signal), undefined);
  assert.deepEqual(await saveVisionSettings({ ...patch, bsdEnabled: false }, signal), updated);
  for (const stream of ['wide', 'road']) {
    const frame = await visionSnapshot(stream, signal);
    assert.equal(frame.type, 'image/jpeg');
    assert.deepEqual(await frame.bytes(), jpeg);
  }
  const calls = fetch.mock.calls.map(({ arguments: [url, init] }) => {
    assert.equal(url.origin, location.origin);
    assert.deepEqual([init.mode, init.credentials, init.cache, init.redirect, init.referrerPolicy],
      ['same-origin', 'omit', 'no-store', 'error', 'no-referrer']);
    if (init.method === 'POST') assert.equal(new Headers(init.headers).get('content-type'), 'application/json');
    else assert.equal(init.body, undefined);
    return [init.method, url.pathname + url.search, init.body ? JSON.parse(init.body) : null];
  });
  assert.deepEqual(calls, [
    ['GET', '/xiaoge/api/status', null], ['GET', '/xiaoge/api/config', null], ['GET', '/xiaoge/api/config', null],
    ['POST', '/xiaoge/api/config', config], ['DELETE', '/xiaoge/api/config', null], ['POST', '/xiaoge/api/settings', patch],
    ['GET', '/xiaoge/api/snapshot?stream=wide', null], ['GET', '/xiaoge/api/snapshot?stream=road', null],
  ]);
});

test('unavailable cameras and empty inference windows are valid diagnostic data', async t => {
  const status = visionStatusFixture();
  status.camera = { available: false, error: 'waiting for wide road camera', lastFrameAgeSeconds: null };
  status.lastInferenceAgeSeconds = status.inference.lastAgeSeconds = status.lane.inference.lastAgeSeconds = null;
  Object.assign(status.lane, {
    cameraAvailable: false, cameraError: 'waiting for road camera', lastFrameAgeSeconds: null, resultFresh: false,
    result: {
      leftLine: -1, rightLine: -1, leftConf: 0, rightConf: 0, candidatesCount: 0,
      valid: false, error: '', updatedMonoTimeNanos: 0,
    },
  });
  intercept(t, () => Response.json(status));
  assert.deepEqual(await visionStatus(signal), status);
});

test('only snapshot errors without a proxy code report a missing frame', async t => {
  const cases = [
    [503, { error: 'no road camera frame available' }, 'frame'],
    [503, { error: 'vision_unavailable', code: 'vision_unavailable' }, 'unavailable'],
    [504, { error: 'vision_timeout', code: 'vision_timeout' }, 'timeout'],
    [502, { error: 'vision_bad_response', code: 'vision_bad_response' }, 'invalid'],
    [503, { error: 'other', code: 'other' }, 'invalid'],
    [503, {}, 'invalid'],
  ];
  const replies = [...cases, [503, { error: 'other' }], [400, { error: 'threshold must be 0.00 to 1.00' }]];
  const fetch = intercept(t, () => {
    if (!replies.length) throw new TypeError('offline');
    const [status, body] = replies.shift();
    return Response.json(body, { status });
  });
  for (const [, , kind] of cases) await fails(visionSnapshot('road', signal), kind);
  await fails(visionStatus(signal), 'invalid');
  await fails(saveVisionSettings({ threshold: 1.1 }, signal), 'rejected');
  await fails(clearVisionConfig(signal), 'network');
  assert.equal(fetch.mock.callCount(), cases.length + 3);
});

test('malformed status, configuration, receipts and JSON cannot indicate a successful write', async t => {
  const status = visionStatusFixture();
  const config = visionConfigFixture();
  const replies = [
    Response.json({ ...status, lane: { ...status.lane, result: { ...status.lane.result, leftLine: 7 } } }),
    Response.json({ ...status, vehicleSide: { left: {} } }),
    Response.json({ ...config, poly_left: [[0, 0], [2, 1], [1928, 4]] }),
    Response.json({}), Response.json({ success: false }),
    new Response('{}'), new Response('{', { headers: { 'content-type': 'application/json' } }),
    Response.json(status, { headers: { 'content-length': '4194305' } }),
  ];
  const fetch = intercept(t, () => replies.shift());
  await fails(visionStatus(signal), 'invalid');
  await fails(saveVisionSettings({ threshold: 0.9 }, signal), 'invalid');
  await fails(visionConfig(signal), 'invalid');
  await fails(saveVisionConfig(config, signal), 'invalid');
  await fails(clearVisionConfig(signal), 'invalid');
  while (replies.length) await fails(visionStatus(signal), 'invalid');
  await fails(visionSnapshot('wide&url=test', signal), 'invalid');
  await fails(saveVisionConfig({ ...config, poly_left: Array(65).fill([0, 0]) }, signal), 'invalid');
  await fails(saveVisionSettings({ threshold: NaN }, signal), 'invalid');
  assert.equal(fetch.mock.callCount(), 8);
});

test('JPEG checks reject missing length, oversize, truncation, wrong format and partial responses', async t => {
  const replies = [
    new Response(jpeg, { headers: { 'content-type': 'image/jpeg' } }),
    new Response(jpeg, { headers: { ...headers, 'Content-Length': '4194305' } }),
    new Response(jpeg.slice(0, -1), { headers }),
    new Response(jpeg, { headers: { ...headers, 'Content-Type': 'image/png' } }),
    new Response(jpeg.with(0, 0), { headers }), new Response(jpeg.with(-1, 0), { headers }),
    new Response(jpeg, { headers, status: 206 }),
  ];
  intercept(t, () => replies.shift());
  while (replies.length) await fails(visionSnapshot('wide', signal), 'invalid');
});

test('the relay gets its full five seconds and both timed-out and cancelled reads release the body', async t => {
  t.mock.timers.enable({ apis: ['setTimeout'] });
  let cancelled = 0;
  let started;
  const fetch = intercept(t, () => new Response(new ReadableStream({
    pull() { started.resolve(); },
    cancel() { cancelled++; },
  }, { highWaterMark: 0 }), { headers }));
  await fails(visionSnapshot('road', AbortSignal.abort()), 'cancelled');
  for (const kind of ['cancelled', 'timeout']) {
    const controller = new AbortController();
    started = Promise.withResolvers();
    const pending = visionSnapshot('wide', controller.signal);
    await started.promise;
    t.mock.timers.tick(5000);
    assert.equal(fetch.mock.calls.at(-1).arguments[1].signal.aborted, false);
    if (kind === 'cancelled') controller.abort();
    else t.mock.timers.tick(5000);
    await fails(pending, kind);
  }
  assert.equal(cancelled, 2);
  assert.equal(fetch.mock.callCount(), 2);
});
