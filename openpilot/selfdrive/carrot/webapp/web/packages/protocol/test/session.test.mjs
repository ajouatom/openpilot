import assert from 'node:assert/strict';
import test from 'node:test';
import { sessionFetch, updatePreferences } from '@carrot/protocol';

const path = '/api/v1/session';
const pair = { session: 'test-session', csrf: 'test-csrf' };

test('reject invalid targets, methods and credentials before making any request', async t => {
  const fetch = t.mock.method(globalThis, 'fetch', () => {});
  for (const target of [
    'https://peer.invalid' + path, '//peer.invalid' + path, '/\\peer.invalid' + path,
    '/api/v1/../other', '/api/v1/%2e%2e/other', path + '?query', path + '#fragment', [path],
  ]) await assert.rejects(sessionFetch(target, pair), /Invalid session request/);
  for (const method of ['TRACE', { mode: 'cors', redirect: 'follow' }]) {
    await assert.rejects(sessionFetch(path, pair, method), /Invalid session request/);
  }
  for (const invalid of ['', ' ', undefined, 'test\r\nextra: header']) {
    await assert.rejects(sessionFetch(path, { ...pair, session: invalid }), /Invalid session credentials/);
    await assert.rejects(sessionFetch(path, { ...pair, csrf: invalid }, 'DELETE'), /Invalid session credentials/);
    await assert.rejects(sessionFetch(path, { ...pair, csrf: invalid }, 'POST'), /Invalid session credentials/);
  }
  assert.equal(fetch.mock.callCount(), 0);
});

test('preference changes use the guarded JSON endpoint', async t => {
  const fetch = t.mock.method(globalThis, 'fetch', () => {});
  await assert.rejects(updatePreferences({ ...pair, csrf: '' }, { web_language: 'en' }), /Invalid session/);
  const previous = globalThis.location;
  globalThis.location = new URL('http://localhost/');
  try {
    await updatePreferences(pair, { web_language: '' });
    assert.equal(fetch.mock.callCount(), 1);
    const [url, options] = fetch.mock.calls[0].arguments;
    assert.equal(url.href, 'http://localhost/api/v1/web-settings');
    assert.equal(options.method, 'PATCH');
    assert.equal(options.headers.get('X-Carrot-CSRF'), pair.csrf);
    assert.equal(options.headers.get('Content-Type'), 'application/json');
    assert.deepEqual(JSON.parse(options.body), { web_language: '' });
  } finally {
    if (previous) globalThis.location = previous;
    else delete globalThis.location;
  }
});
