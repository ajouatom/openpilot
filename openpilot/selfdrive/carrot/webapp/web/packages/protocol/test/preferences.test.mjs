import assert from 'node:assert/strict';
import test from 'node:test';
import { updatePreferences } from '@carrot/protocol';

test('local preference changes send only the requested fields without login', async t => {
  const fetch = t.mock.method(globalThis, 'fetch', () => {});
  const previous = globalThis.location;
  globalThis.location = new URL('http://localhost/');
  try {
    await updatePreferences({ web_language: '' });
    assert.equal(fetch.mock.callCount(), 1);
    const [url, options] = fetch.mock.calls[0].arguments;
    assert.equal(url.href, 'http://localhost/api/v1/web-settings');
    assert.equal(options.method, 'PATCH');
    assert.equal(options.credentials, 'omit');
    assert.deepEqual(Object.fromEntries(new Headers(options.headers)), { 'content-type': 'application/json' });
    assert.deepEqual(JSON.parse(options.body), { web_language: '' });
  } finally {
    if (previous) globalThis.location = previous;
    else delete globalThis.location;
  }
});
