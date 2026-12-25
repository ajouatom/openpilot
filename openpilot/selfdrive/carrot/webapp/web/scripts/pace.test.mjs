import assert from 'node:assert/strict';
import test from 'node:test';
import { createPace } from '../apps/web/src/device/drive/pace.ts';

/** Plays twenty pictures a second. `late` gives the seconds that a picture is late. */
function play(seconds, spare, late = () => 0) {
  const pace = createPace(0);
  const seen = [];
  let stalls = 0;
  for (let i = 1; i <= seconds * 20; i++) {
    const now = i * 50;
    const left = spare - late(i);
    if (left < 0) {
      stalls++;
      pace.stalled(now);
      spare -= left; // the video waited for the picture
    }
    const rate = pace.rate(Math.max(left, 0), now);
    spare -= (rate - 1) * 0.05;
    seen.push(spare);
  }
  return { spare, stalls, seen };
}

test('an even connection ends close to the newest picture from anywhere', () => {
  for (const start of [0.01, 0.1, 0.4]) {
    const { spare, stalls } = play(15, start);
    assert.ok(spare >= 0.035 && spare <= 0.085, start + ' became ' + spare);
    assert.equal(stalls, 0);
  }
});

test('an uneven connection gets the room it needs and gives it back', () => {
  const rough = i => i % 50 === 0 ? 0.15 : 0;
  const { stalls, seen } = play(60, 0.1, i => i < 600 ? rough(i) : 0);
  assert.ok(stalls <= 4, stalls + ' stalls');
  assert.ok(seen[590] > 0.15);
  // Long after the last late picture the delay is small again.
  assert.ok(play(200, 0.1, i => i < 600 ? rough(i) : 0).spare < 0.085);
});
