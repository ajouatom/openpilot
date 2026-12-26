import assert from 'node:assert/strict';
import test from 'node:test';
import { OnroadTrack } from '../apps/web/src/device/onroad/track.ts';

// One byte per entry, its own number, every 50 ms for ten seconds.
const times = Float64Array.from({ length: 200 }, (_, i) => i * 50 + 20);
const record = { times, offsets: Uint32Array.from({ length: 201 }, (_, i) => i), bytes: Uint8Array.from({ length: 200 }, (_, i) => i) };
const shot = { wide: false, video: true };

function fakeScreen() {
  const seen = [];
  return {
    seen,
    step: (values, seconds) => { assert.equal(seconds, times[values[0]] / 1000); seen.push(values[0]); return true; },
    reset: () => seen.push('reset'),
    take: () => seen.splice(0),
  };
}

test('playing steps every entry once and in order', () => {
  const track = new OnroadTrack(record);
  const screen = fakeScreen();
  assert.equal(track.show(screen, 0, shot), true); // the first entry comes a little after the first picture
  assert.deepEqual(screen.take(), ['reset', 0]);
  track.show(screen, 60, shot);
  assert.deepEqual(screen.take(), []);
  track.show(screen, 170, shot);
  assert.deepEqual(screen.take(), [1, 2, 3]);
});

test('a jump, going back or a new screen starts over a little earlier', () => {
  const track = new OnroadTrack(record);
  const screen = fakeScreen();
  track.show(screen, 1000, shot);
  screen.take();
  for (const [ms, last] of [[5021, 100], [3021, 60]]) {
    track.show(screen, ms, shot);
    const steps = screen.take();
    assert.equal(steps[0], 'reset');
    assert.equal(steps.at(-1), last);
    assert.deepEqual(steps.slice(1), Array.from({ length: steps.length - 1 }, (_, i) => last - steps.length + 2 + i));
    assert.ok(steps.length >= 40 && steps.length <= 42, String(steps.length));
  }
  const other = fakeScreen();
  track.show(other, 3021, shot);
  assert.equal(other.take()[0], 'reset');
});

test('a picture that arrives late is put under the same values', () => {
  const track = new OnroadTrack(record);
  const screen = fakeScreen();
  track.show(screen, 1000, { wide: false, video: false });
  screen.take();
  track.show(screen, 1000, shot);
  assert.deepEqual(screen.take(), [19]);
});

test('there is nothing to show far from the log', () => {
  const track = new OnroadTrack(record);
  assert.equal(track.show(fakeScreen(), 12_000, shot), false);
  assert.equal(new OnroadTrack({ times: new Float64Array(), offsets: new Uint32Array(1), bytes: new Uint8Array() }).show(fakeScreen(), 0, shot), false);
});
