import type { SoundClip, StateSample, StreamState } from '@carrot/protocol';

export interface Reading {
  epoch: string;
  seq: number;
  alert: number;
  prompt: number;
  countdown?: number;
  warningMs?: number;
}

// CarControl.HUDControl.AudibleAlert.warningImmediate, resolved by the device sound pack.
const warningImmediate = 5;

function fresh(sample: StateSample | undefined, elapsed: number) {
  if (sample?.valid && !sample.stale && sample.age_ms + elapsed < sample.ttl_ms) return sample.payload;
}

export function readSound(state: StreamState | null | undefined, now: number): Reading | undefined {
  if (!state || state.seq === null) return;
  const elapsed = Math.max(0, now - state.receivedAtMs);
  const sample = state.states.selfdriveState;
  const epoch = state.hello.stream_epoch;
  if (sample?.valid && sample.stale && sample.warning_until_age_ms != null) {
    const warningMs = sample.warning_until_age_ms - sample.age_ms - elapsed;
    if (warningMs > 0) return { epoch, seq: state.seq, alert: warningImmediate, prompt: 0, warningMs };
  }
  const drive = fresh(sample, elapsed);
  // Without a fresh alert channel we cannot determine whether a countdown is safe to play.
  if (!drive || !('alert' in drive)) return;
  const navi = fresh(state.states.carrotMan, elapsed);
  return {
    epoch, seq: state.seq, alert: drive.alert, prompt: drive.promptSequence,
    countdown: navi && 'countdown' in navi ? navi.countdown : undefined,
  };
}

function countdownAlert(seconds: number) {
  if (seconds === 0) return 11;
  if (seconds === 11) return 8;
  if (seconds >= 1 && seconds <= 10) return 23 + seconds;
}

type Cue = { clip: SoundClip; kind: 'alert' | 'countdown' } | 'stop' | 'release' | 'stop-countdown';

// undefined is the first connection, null means a gap. Only continuous alerts
// can restart from a snapshot after an interruption.
export function nextCue(previous: Reading | undefined | null, next: Reading, clips: readonly SoundClip[]): Cue | undefined {
  const reset = previous === null || (previous && (previous.epoch !== next.epoch || previous.seq > next.seq
    || !!previous.warningMs !== !!next.warningMs));
  const prompted = previous && !reset && next.prompt > previous.prompt;
  const alert = prompted && !next.alert ? 6 : next.alert;
  if (alert) {
    if (!reset && previous?.alert === alert && !(prompted && alert === 6)) return;
    const clip = clips.find(item => item.alert === alert);
    return clip && !(reset && clip.once) ? { clip, kind: 'alert' } : 'stop';
  }
  if (reset) return 'stop';
  if (next.countdown !== undefined && next.countdown !== previous?.countdown
    && (next.countdown !== 0 || previous?.countdown !== undefined)) {
    const id = countdownAlert(next.countdown);
    const clip = clips.find(item => item.alert === id);
    if (clip) return { clip, kind: 'countdown' };
  }
  if (previous?.alert) return 'release';
  if (previous?.countdown !== undefined && previous.countdown !== next.countdown) return 'stop-countdown';
}
