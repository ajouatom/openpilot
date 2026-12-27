import assert from 'node:assert/strict';
import test from 'node:test';
import { relativeTime } from '../apps/web/src/device/notifications/time.ts';

test('job times are relative until the clocks disagree', () => {
  const now = Date.UTC(2026, 0, 20, 12);
  const minutes = count => now - count * 60_000;
  assert.equal(relativeTime(minutes(0), now, 'en'), 'now');
  assert.equal(relativeTime(minutes(3), now, 'en'), '3 minutes ago');
  assert.equal(relativeTime(minutes(120), now, 'ko'), '2시간 전');
  assert.equal(relativeTime(minutes(60 * 24), now, 'en'), 'yesterday');
  assert.equal(relativeTime(now - 9_000, now, 'ko'), '9초 전');
  assert.equal(relativeTime(minutes(60 * 24 * 8), now, 'en'), '8 days ago');
  // Slight skew reads as now. A clock that is far ahead shows its own date.
  assert.equal(relativeTime(minutes(-0.5), now, 'en'), 'now');
  assert.match(relativeTime(minutes(-10), now, 'en'), /\/26/);
});
