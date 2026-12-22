import assert from 'node:assert/strict';
import test from 'node:test';
import { apiJson, guidePageBlob, navigationPreview, HttpError, updateSetting } from '@carrot/protocol';
import { apiBlob } from '../src/http.ts';
import { partial } from './consumer.ts';

const status = '/api/v1/system/update';
const patch = { name: 'brightness', value: 70, expected_version: 'before' };
const saved = { name: patch.name, value: patch.value, version: 'after', history_failed: false };

function intercept(t, respond) {
  const initial = globalThis.location;
  globalThis.location = new URL('http://localhost:7000/system/update');
  t.after(() => {
    if (initial) globalThis.location = initial;
    else delete globalThis.location;
  });
  return t.mock.method(globalThis, 'fetch', respond);
}

test('typed routes encode one segment and separate bodyless operations from JSON writes', async t => {
  const fetch = intercept(t, () => Response.json(saved));
  const profiles = '/api/v1/settings/profiles/{id}';
  await apiJson('get', profiles, { path: { id: 'a/b? #%' } });
  await assert.rejects(apiJson('get', profiles, { path: { id: '..' } }), { kind: 'invalid' });
  await apiJson('get', status, { query: { after_change: true } });
  await apiJson('post', status + '/check', {});
  assert.deepEqual(await updateSetting(patch), saved);
  const calls = fetch.mock.calls.map(c => c.arguments);
  assert.deepEqual(calls.map(([url, init]) => [init.method, url.pathname + url.search]), [
    ['GET', '/api/v1/settings/profiles/a%2Fb%3F%20%23%25'],
    ['GET', status + '?after_change=true'], ['POST', status + '/check'], ['PATCH', '/api/v1/settings/value'],
  ]);
  for (const [url, init] of calls) {
    assert.equal(url.origin, location.origin);
    assert.deepEqual([init.mode, init.credentials, init.cache, init.redirect, init.referrerPolicy],
      ['same-origin', 'omit', 'no-store', 'error', 'no-referrer']);
    if (init.method !== 'PATCH') {
      assert.equal(init.headers, undefined);
      assert.equal(init.body, undefined);
    } else {
      assert.equal(new Headers(init.headers).get('content-type'), 'application/json');
      assert.deepEqual(JSON.parse(init.body), patch);
    }
  }
});

const png = Uint8Array.of(137, 80, 78, 71, 13, 10, 26, 10, 1);
const imageHeaders = { 'Content-Type': 'image/png', 'Content-Length': String(png.length) };

test('map preview distinguishes advisory status from a complete PNG', async t => {
  const frame = (status, reason) => new Response(status === 200 ? png : null, {
    status, headers: { ...imageHeaders, 'X-Nav-Map-Status': reason },
  });
  const replies = [frame(204, 'position'), frame(200, 'ready'), frame(200, 'stale'), frame(204, 'ready')];
  intercept(t, () => replies.shift());
  const { signal } = new AbortController();
  assert.deepEqual(await navigationPreview(signal), { status: 'position' });
  const next = await navigationPreview(signal);
  assert.equal(next.status, 'ready');
  assert.deepEqual(await next.image.bytes(), png);
  while (replies.length) await assert.rejects(navigationPreview(signal), { kind: 'invalid' });
});

test('guide pages use the device transport and validate a split PNG prefix up to 4 MiB', async t => {
  const bytes = new Uint8Array(4 * 1024 * 1024);
  bytes.set(png);
  const fetch = intercept(t, () => new Response(new ReadableStream({
    start(stream) {
      stream.enqueue(bytes.subarray(0, 3));
      stream.enqueue(bytes.subarray(3));
      stream.close();
    },
  }), { headers: { ...imageHeaders, 'Content-Length': String(bytes.length) } }));
  const { signal } = new AbortController();
  for (const page of [0, 1.5, 256]) await assert.rejects(guidePageBlob(page, signal), { kind: 'invalid' });
  await assert.rejects(guidePageBlob(1, AbortSignal.abort()), { kind: 'cancelled' });
  const blob = await guidePageBlob(3, signal);
  assert.equal(blob.type, 'image/png');
  assert.equal(blob.size, bytes.length);
  assert.deepEqual(await blob.slice(0, png.length).bytes(), png);
  assert.equal(fetch.mock.callCount(), 1);
  const [url, init] = fetch.mock.calls[0].arguments;
  assert.equal(url.href, location.origin + '/api/v1/device/guide/3');
  assert.deepEqual([init.method, init.mode, init.redirect, init.credentials], ['GET', 'same-origin', 'error', 'omit']);
});

test('invalid guide responses stop reading immediately and truncated pages never resolve', async t => {
  const signal = new AbortController().signal;
  let cancelled = 0;
  const pending = (headers, chunk, status = 200) => new Response(new ReadableStream({
    start(stream) { if (chunk) stream.enqueue(chunk); },
    cancel() { cancelled++; },
  }), { headers, status });
  const replies = [
    pending(imageHeaders, undefined, 206),
    pending({ ...imageHeaders, 'Content-Type': 'text/html' }),
    pending({ 'Content-Type': 'image/png' }),
    ...['0', '8.5', '9e0', '4194305'].map(length => pending({ ...imageHeaders, 'Content-Length': length })),
    pending(imageHeaders, Uint8Array.of(0)),
    pending(imageHeaders, new Uint8Array([...png, 1])),
    new Response(png.slice(0, -1), { headers: imageHeaders }),
    new Response(null, { headers: imageHeaders }),
  ];
  const expectedCancellations = replies.length - 2;
  intercept(t, () => replies.shift());
  while (replies.length) await assert.rejects(guidePageBlob(1, signal), { kind: 'invalid' });
  assert.equal(cancelled, expectedCancellations);
});

test('guide errors preserve HTTP status and only matching request IDs', async t => {
  const ids = [partial.request_id, 'wrong'];
  intercept(t, () => Response.json(partial, {
    status: 500, headers: { 'Content-Type': 'application/problem+json', 'X-Request-ID': ids.shift() },
  }));
  for (const problem of [partial, undefined]) {
    await assert.rejects(guidePageBlob(1, new AbortController().signal), { kind: 'http', status: 500, problem });
  }
});

test('oversized problem bodies are cancelled without losing the HTTP status', async t => {
  let cancelled = false;
  intercept(t, () => new Response(new ReadableStream({
    start(stream) { stream.enqueue(new Uint8Array(1024 * 1024 + 1)); },
    cancel() { cancelled = true; },
  }), { status: 503, headers: { 'Content-Type': 'application/problem+json' } }));
  await assert.rejects(guidePageBlob(1, new AbortController().signal), { kind: 'http', status: 503, problem: undefined });
  assert.ok(cancelled);
});

test('caller cancellation and deadlines both release a pending guide reader', async t => {
  let cancelled = 0;
  const started = Promise.withResolvers();
  intercept(t, () => new Response(new ReadableStream({
    pull() { started.resolve(); },
    cancel() { cancelled++; },
  }, { highWaterMark: 0 }), { headers: imageHeaders }));
  const controller = new AbortController();
  const reading = guidePageBlob(1, controller.signal);
  await started.promise;
  controller.abort();
  await assert.rejects(reading, { kind: 'cancelled' });
  const request = apiBlob('/api/v1/device/guide/{page}', { path: { page: 2 }, timeoutMs: 5 });
  await assert.rejects(request, { kind: 'timeout' });
  assert.equal(cancelled, 2);
});

test('HTTP status survives an absent or malformed error body and lost writes never retry', async t => {
  const responses = [
    new Response(null, { status: 409 }),
    new Response('{', { status: 403, headers: { 'content-type': 'application/problem+json' } }),
    new Response('unavailable', { status: 503 }), undefined,
  ];
  const fetch = intercept(t, () => {
    const response = responses.shift();
    if (!response) throw new TypeError('disconnected');
    return response;
  });
  for (const expected of ['conflict', 'failed', 'unknown', 'unknown']) assert.equal(await updateSetting(patch), expected);
  assert.equal(fetch.mock.callCount(), 4);
});

test('only a matching problem envelope exposes the partial result and request ID', async t => {
  const headers = { 'Content-Type': 'application/problem+json; charset=UTF-8' };
  const messages = [
    Response.json(partial, { status: 500, headers }),
    Response.json(partial, { status: 403, headers }),
    Response.json(partial, { status: 500 }),
    Response.json({ ...partial, request_id: '' }, { status: 500, headers }),
    Response.json(partial, { status: 500, headers: { ...headers, 'x-request-id': '24' } }),
  ];
  intercept(t, () => messages.shift());
  for (const [code, problem] of [[500, partial], [403], [500], [500], [500]]) {
    await assert.rejects(apiJson('post', '/api/v1/settings/profiles/apply', {
      body: { id: 'one', keys: ['Saved', 'Failed'], expected_revision: 'a' },
    }), { kind: 'http', status: code, problem });
  }
});

test('an acceptance receipt cannot be used as an installation result or vice versa', async t => {
  const body = { key: '0123456789abcdef', action: 'install', branch: 'main', name: 'origin/main',
    head: '1'.repeat(40), target: '2'.repeat(40) };
  const job = { job_id: 'job-1', status: 'queued' };
  const replies = [202, 202, 200];
  intercept(t, () => Response.json(job, { status: replies.shift() }));
  const submit = () => apiJson('post', status + '/jobs', { body, expectedStatus: 202 });
  assert.deepEqual(await submit(), job);
  await assert.rejects(apiJson('post', status + '/apply', { body }), { kind: 'invalid', status: 202 });
  await assert.rejects(submit(), { kind: 'invalid', status: 200 });
});

test('job cancellation receives JSON and clearing finished jobs requires a 204', async t => {
  const path = { job_id: 'one/two' };
  const job = { ...path, status: 'cancel_requested' };
  const replies = [
    Response.json(job, { status: 202 }), new Response(null, { status: 204 }),
    Response.json({}), new Response(null, { status: 403 }),
  ];
  const fetch = intercept(t, () => replies.shift());
  assert.deepEqual(await apiJson('post', '/api/v1/jobs/{job_id}/cancel', { path, expectedStatus: 202 }), job);
  const clear = () => apiJson('delete', '/api/v1/jobs/finished', { expectedStatus: 204 });
  assert.equal(await clear(), undefined);
  await assert.rejects(clear(), { kind: 'invalid', status: 200 });
  await assert.rejects(clear(), { kind: 'http', status: 403 });
  assert.equal(fetch.mock.calls[0].arguments[0].pathname, '/api/v1/jobs/one%2Ftwo/cancel');
  assert.equal(fetch.mock.callCount(), 4);
  for (const { arguments: [url, init] } of fetch.mock.calls.slice(1)) {
    assert.equal(url.pathname, '/api/v1/jobs/finished');
    assert.equal(init.method, 'DELETE');
    assert.equal(init.body, undefined);
  }
});

test('malformed JSON and wrong media types are not network outages', async t => {
  const messages = [
    new Response('{}'), new Response('{', { headers: { 'content-type': 'application/json' } }),
    new Response(null, { status: 204 }),
  ];
  intercept(t, () => {
    if (!messages.length) throw new TypeError('disconnected');
    return messages.shift();
  });
  for (const kind of ['invalid', 'invalid', 'invalid', 'network'])
    await assert.rejects(apiJson('get', '/api/v1/capabilities', {}), e => e instanceof HttpError && e.kind === kind);
});

test('cancellation before dispatch and during body reads is distinct from a deadline', async t => {
  const fetch = intercept(t, (_, { signal }) => new Response(new ReadableStream({
    start(stream) {
      signal.addEventListener('abort', () => stream.error(new DOMException('aborted', 'AbortError')), { once: true });
    },
  }), { headers: { 'content-type': 'application/json' } }));
  await assert.rejects(apiJson('get', status, { signal: AbortSignal.abort() }), { kind: 'cancelled' });
  assert.equal(fetch.mock.callCount(), 0);
  const controller = new AbortController();
  const reading = apiJson('get', status, { signal: controller.signal });
  await Promise.resolve();
  controller.abort();
  await assert.rejects(reading, { kind: 'cancelled' });
  const visit = new AbortController();
  await assert.rejects(apiJson('get', status, { signal: visit.signal, timeoutMs: 5 }), { kind: 'timeout' });
  assert.equal(visit.signal.aborted, false);
  assert.equal(fetch.mock.callCount(), 2);
});
