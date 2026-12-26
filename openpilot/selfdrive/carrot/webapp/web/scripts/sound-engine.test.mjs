import assert from 'node:assert/strict';
import test from 'node:test';
import { nextCue, readSound } from '../apps/web/src/device/sound/cues.ts';

const clips = [1, 5, 6, 8, 11, 24, 25, 33].map(alert => ({ alert, once: alert === 1 || alert === 6 }));
const idle = { epoch: 'A', seq: 1, alert: 0, prompt: 0, countdown: 100 };
const cue = (previous, next) => nextCue(previous, next, clips);

test('D06 uses the alert channel first, without replaying a suppressed countdown', () => {
  const warning = { ...idle, alert: 5, countdown: 2 };
  assert.equal(cue(idle, warning).clip.alert, 5);
  assert.equal(cue(warning, { ...warning, countdown: 1, prompt: 1 }), undefined);
  assert.equal(cue(warning, { ...idle, countdown: 2 }), 'release');
  assert.equal(cue(warning, { ...idle, alert: 255 }), 'stop');
  for (const [countdown, alert] of [[11, 8], [10, 33], [2, 25], [1, 24], [0, 11]]) {
    const next = { ...idle, countdown };
    assert.equal(cue(idle, next).kind, 'countdown');
    assert.equal(cue(idle, next).clip.alert, alert);
    assert.equal(cue(next, next), undefined);
    assert.equal(cue(next, idle), 'stop-countdown');
  }
  assert.equal(cue(undefined, { ...idle, countdown: 0 }), undefined);
});

test('D06 honors prompt edges across coalesced updates and retires one-shots on reconnect', () => {
  const held = { ...idle, alert: 6, prompt: 2 };
  assert.equal(cue(idle, held).clip.alert, 6);
  assert.equal(cue(held, held), undefined);
  assert.equal(cue(held, { ...held, prompt: 3 }).clip.alert, 6);
  assert.equal(cue(held, { ...idle, prompt: 4, countdown: 2 }).clip.alert, 6);
  assert.equal(cue(held, { ...idle, prompt: 0 }), 'release');
  for (const before of [null, { ...held, epoch: 'B' }, { ...held, seq: 3 }]) {
    assert.equal(cue(before, held), 'stop');
    assert.equal(cue(before, { ...idle, countdown: 1 }), 'stop');
    assert.equal(cue(before, { ...idle, alert: 5 }).clip.alert, 5);
  }
});

test('D06 limits confirmed signal loss to its remaining time and resets prompt history on recovery', () => {
  const state = { hello: { stream_epoch: 'A' }, seq: 2, receivedAtMs: 10, states: {
    selfdriveState: { valid: true, stale: true, payload: null, age_ms: 14500, ttl_ms: 5000, warning_until_age_ms: 15000 },
    carrotMan: { valid: true, stale: false, payload: { countdown: 2 }, age_ms: 0, ttl_ms: 1000 },
  } };
  const warning = readSound(state, 20);
  assert.equal(warning.warningMs, 490);
  assert.equal(warning.countdown, undefined);
  assert.equal(cue(idle, warning).clip.alert, 5);
  assert.equal(cue(warning, readSound(state, 509)), undefined);
  assert.equal(readSound(state, 510), undefined);
  const recovery = { ...idle, seq: 3, prompt: 12, countdown: 2 };
  assert.equal(cue(warning, recovery), 'stop');
  assert.equal(cue(warning, { ...recovery, alert: 5 }).clip.alert, 5);
  assert.equal(cue({ ...idle, alert: 5 }, warning).clip.alert, 5);
});

test('D06 rechecks both lifetimes at decode time and never invents a missing-state warning', () => {
  const sample = (ttl_ms, payload) => ({ valid: true, stale: false, ttl_ms, age_ms: 10, payload });
  const selfdriveState = sample(100, { alert: 0, enabled: true, promptSequence: 0 });
  const carrotMan = sample(50, { countdown: 2 });
  const state = { hello: { stream_epoch: 'A' }, seq: 1, receivedAtMs: 20, states: { selfdriveState, carrotMan } };
  assert.equal(readSound(state, 59).countdown, 2);
  assert.equal(readSound(state, 60).countdown, undefined);
  assert.equal(readSound(state, 110), undefined);
  selfdriveState.valid = false;
  assert.equal(readSound(state, 20), undefined);
  selfdriveState.valid = selfdriveState.stale = true;
  assert.equal(readSound(state, 20), undefined);
  assert.equal(readSound(null, 20), undefined);
});
