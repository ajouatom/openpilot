import assert from 'node:assert/strict';
import { test } from 'node:test';
import { logsHref, readLink } from '../apps/web/src/device/logs/link.ts';

test('the Logs address keeps the list and the player through a round trip', () => {
  for (const href of [
    '/logs', '/logs?filter=screen', '/logs?sort=oldest', '/logs?filter=screen&sort=oldest&video=a1',
    '/logs?video=0000000d--c4ed939d0d--3', '/logs?video=0000000d--c4ed939d0d--3&analysis=1&at=12.5',
  ]) assert.equal(logsHref(readLink(href)), href);
  assert.equal(logsHref(readLink('/logs?filter=dashcam')), '/logs');
});

test('closing the player drops everything that belongs to it, and the start of a clip is kept', () => {
  assert.equal(readLink('/logs?video=a&at=0').at, 0);
  assert.equal(logsHref({ ...readLink('/logs?sort=oldest&video=a&analysis=1&at=3'), video: undefined }), '/logs?sort=oldest');
});
