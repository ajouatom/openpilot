import assert from 'node:assert/strict';
import test from 'node:test';
import { wholeRoute } from '../apps/web/src/device/logs/snapshot.ts';

const route = '0000000a--123456789a';
const segment = index => ({ segment: route + '--' + index, index, start: 0, end: 0, video: false });

test('L03 collects every page by ascending index and counts a numeric alias only once', async () => {
  const pages = [];
  const data = Array.from({ length: 104 }, (_, index) => segment(index));
  data.splice(99, 0, { ...segment(99), segment: route + '--099' });
  const signal = new AbortController().signal;
  const list = await wholeRoute(route, signal, async (id, order, offset, limit, active) => {
    assert.equal(id, route);
    assert.equal(order, 'asc');
    assert.equal(active, signal);
    pages.push(offset);
    return { total: data.length, revision: 'one', items: data.slice(offset, offset + limit) };
  });
  assert.deepEqual(pages, [0, 100]);
  assert.deepEqual(list, Array.from({ length: 104 }, (_, index) => segment(index)));
});

test('L03 rejects stale offsets, invalid routes, stalled pages and aborted collections', async () => {
  const controller = new AbortController();
  const list = items => wholeRoute(route, controller.signal, async (_, __, offset) => ({
    revision: offset ? 'two' : 'one', total: 2, items,
  }));
  await assert.rejects(list([segment(0)]));
  await assert.rejects(list([]));
  await assert.rejects(list([segment(0), { ...segment(1), segment: 'other--1' }]));
  await assert.rejects(list([segment(0), { ...segment(1), index: 2 }]));
  controller.abort();
  await assert.rejects(list([segment(0), segment(1)]), { name: 'AbortError' });
});

test('L01 playback refuses a new revision or length before the first playlist page', async () => {
  const signal = new AbortController().signal;
  const opened = { revision: 'one', total: 2, items: [segment(0)] };
  const changed = { revision: 'two', total: 2, items: [segment(0), segment(1)] };
  await assert.rejects(wholeRoute(route, signal, async () => changed, opened));
  await assert.rejects(wholeRoute(route, signal, async () => ({ ...opened, total: 1 }), opened));
});
