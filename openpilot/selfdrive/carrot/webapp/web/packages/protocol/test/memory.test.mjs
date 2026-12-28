import assert from 'node:assert/strict';
import test from 'node:test';
import { apiJson, createMemory } from '../src/index.ts';

test('a last reading is shown again until something may have changed', async t => {
  let now = 0;
  t.mock.method(performance, 'now', () => now);
  globalThis.location = { origin: 'http://127.0.0.1' };
  let answer;
  t.mock.method(globalThis, 'fetch', () => new Promise(done => { answer = () => done(new Response('{}', { headers: { 'Content-Type': 'application/json' } })); }));
  const memory = createMemory();
  assert.equal(memory.recall(), undefined);
  memory.keep('first', memory.mark());
  assert.equal(memory.recall(), 'first');

  const read = apiJson('get', '/api/v1/system/status', {});
  answer();
  await read;
  assert.equal(memory.recall(), 'first', 'reading changes nothing');

  const clock = apiJson('post', '/api/v1/diagnostics/clock', { body: {} });
  answer();
  await clock;
  assert.equal(memory.recall(), 'first', 'a report of the page changes nothing');

  const early = memory.mark();
  const write = apiJson('patch', '/api/v1/settings/value', { body: {} });
  assert.equal(memory.recall(), undefined);
  memory.keep('from before the change', early);
  assert.equal(memory.recall(), undefined);
  memory.keep('during the change', memory.mark());
  answer();
  await write;
  assert.equal(memory.recall(), undefined, 'the change may have landed after that read');

  memory.keep('after', memory.mark());
  now = 299_999;
  assert.equal(memory.recall(), 'after');
  now = 300_000;
  assert.equal(memory.recall(), undefined);
});
