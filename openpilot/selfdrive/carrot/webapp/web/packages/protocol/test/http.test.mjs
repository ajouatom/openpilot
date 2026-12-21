import assert from 'node:assert/strict';
import test from 'node:test';
import { apiJson, guidePageUrl, HttpError, updateSetting } from '@carrot/protocol';
import { partial } from './consumer.ts';

const status = '/api/v1/system/update';
const patch = { name: 'brightness', value: 70, expected_version: 'before' };
const saved = { name: patch.name, value: patch.value, version: 'after' };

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
  assert.equal(guidePageUrl(3), location.origin + '/api/v1/device/guide/3');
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
