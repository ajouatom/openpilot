import { maxSampleAgeMs, type ReplayEvent, type ReplaySample } from './data.ts';

// server/features/dashcam/report.py counts each excursion once, at its
// first crossing. The strongest signed acceleration determines its grade.
const mergeGapMs = 1500;
const maxPerKind = 60;
const turnCooldownMs = 1500;

function validLimit(value?: number) {
  return value !== undefined && value > 0 && value < 255;
}

function excursions(accelerating: boolean, emit: (event: ReplayEvent) => void) {
  let current: { start: number; last: number; peak: number } | undefined;

  function finish() {
    if (!current) return;
    const { start, peak } = current;
    const hard = accelerating ? peak >= 2.5 : peak <= -3;
    emit({
      timeMs: start,
      kind: accelerating ? (hard ? 'hardAccel' : 'overAccel') : (hard ? 'hardBrake' : 'overDecel'),
      peak: Number(peak.toFixed(2)),
      severity: hard ? 'danger' : 'warning',
    });
    current = undefined;
  }

  function observe(timeMs: number, value: number) {
    if (accelerating ? value < 1.5 : value > -2) return;
    if (current && timeMs - current.last >= mergeGapMs) finish();
    if (!current) current = { start: timeMs, last: timeMs, peak: value };
    else {
      current.last = timeMs;
      if (Math.abs(value) > Math.abs(current.peak)) current.peak = value;
    }
  }
  return { observe, finish };
}

/** The decoder supplies ordered snapshots. Missing readings are not zeroes. */
export function indexEvents(samples: readonly ReplaySample[]): ReplayEvent[] {
  const events: ReplayEvent[] = [];
  const counts = new Map<ReplayEvent['kind'], number>();
  function emit(event: ReplayEvent) {
    const count = counts.get(event.kind) ?? 0;
    if (count >= maxPerKind) return;
    counts.set(event.kind, count + 1);
    events.push(event);
  }

  const accel = excursions(true, emit);
  const decel = excursions(false, emit);
  const lastTurn = { left: -Infinity, right: -Infinity };
  let lastCutIn = -Infinity;
  let previous: ReplaySample | undefined;
  for (const sample of samples) {
    const { timeMs, accelMps2, laneChange, speedLimitKph, cutIn } = sample;
    if (!Number.isFinite(timeMs) || timeMs < 0 || (previous && timeMs <= previous.timeMs)) continue;
    if (previous && timeMs - previous.timeMs > maxSampleAgeMs) {
      previous = undefined;
      lastTurn.left = lastTurn.right = -Infinity;
    }
    const measured = accelMps2 !== undefined && Number.isFinite(accelMps2);
    if (!previous || !measured) {
      accel.finish();
      decel.finish();
    }
    if (measured) {
      accel.observe(timeMs, accelMps2);
      decel.observe(timeMs, accelMps2);
    }

    // Match replay_events.py's per-direction turn cooldown and road-limit
    // changes. The first valid limit is a baseline, not a change.
    if (laneChange && laneChange !== 'none' && previous?.laneChange !== laneChange
      && timeMs - lastTurn[laneChange] >= turnCooldownMs) {
      emit({ timeMs, kind: 'laneChange', side: laneChange, severity: 'info' });
      lastTurn[laneChange] = timeMs;
    }
    const before = previous?.speedLimitKph;
    if (validLimit(before) && validLimit(speedLimitKph) && before !== speedLimitKph) {
      emit({ timeMs, kind: 'speedLimit', severity: 'info' });
    }
    // Only selfdriveState's recorded radarCutin alert qualifies. Acquiring
    // a lead or closing the gap alone does not establish a cut-in.
    if (cutIn) {
      if (timeMs - lastCutIn > maxSampleAgeMs) emit({ timeMs, kind: 'leadCutIn', severity: 'warning' });
      lastCutIn = timeMs;
    } else if (cutIn === false) lastCutIn = -Infinity;
    previous = sample;
  }
  accel.finish();
  decel.finish();
  return events.sort((a, b) => a.timeMs - b.timeMs);
}
