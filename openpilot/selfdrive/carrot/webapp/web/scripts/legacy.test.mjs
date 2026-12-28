import assert from 'node:assert/strict';
import test from 'node:test';
import { changeLegacy, LegacyError, readLegacy } from '../apps/web/src/device/legacy.ts';

test('a refusal, a missing server and any other failure stay apart, with the server\'s own words', async t => {
  let answer;
  const calls = [];
  t.mock.method(globalThis, 'fetch', async (path, init) => {
    calls.push([path, init.method, init.body]);
    return answer();
  });
  answer = () => Response.json({ ok: true, on: 1 });
  assert.deepEqual(await changeLegacy('/api/virtual-shift/enable', { on: true }), { ok: true, on: 1 });
  assert.deepEqual(calls, [['/api/virtual-shift/enable', 'POST', '{"on":true}']]);
  const failures = [
    [() => Response.json({ ok: false, error: 'setup requires a parked car' }, { status: 409 }), 'refused', 'setup requires a parked car'],
    [() => new Response('gear ratios must fall', { status: 400 }), 'failed', 'gear ratios must fall'],
    [() => Response.json({ ok: false, error: 'legacy_unavailable' }, { status: 503 }), 'off', ''],
    [() => { throw new TypeError('network'); }, 'off', ''],
  ];
  for (const [reply, kind, message] of failures) {
    answer = reply;
    await assert.rejects(readLegacy('/api/virtual-shift'), error => {
      assert.ok(error instanceof LegacyError);
      assert.deepEqual([error.kind, error.message], [kind, message]);
      return true;
    });
  }
  const closed = AbortSignal.abort(new Error('closed'));
  await assert.rejects(readLegacy('/api/virtual-shift', closed), /closed/);
});
