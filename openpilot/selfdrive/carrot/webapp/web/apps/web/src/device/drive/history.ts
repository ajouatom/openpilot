import type { StateSample } from '@carrot/protocol';
import type { InsightPoint } from '@/widgets/drive-workspace/insights';

type Series = readonly InsightPoint[];

export interface History {
  timeMs: number;
  ttlMs: number;
  speedSeries: Series;
  steerSeries: Series;
  accelerationSeries: Series;
}

// Keep the last actual observation in each 200 ms bucket (at most 301 per channel).
const bucket = (ms: number) => Math.floor(ms / 200);

function append(previous: Series = [], timeMs: number, value: unknown, scale = 1): Series {
  if (typeof value !== 'number' || !Number.isFinite(value * scale)) return [];
  const last = previous.at(-1);
  const end = last && bucket(last.timeMs) === bucket(timeMs) ? previous.length - 1 : previous.length;
  let start = 0;
  while (start < end && timeMs - previous[start].timeMs > 60_000) start++;
  return [...previous.slice(start, end), { timeMs, value: value * scale }];
}

export function advanceHistory(previous?: History, sample?: StateSample): History | undefined {
  const car = sample?.payload;
  if (!sample || sample.topic !== 'carState' || sample.stale || !sample.valid
    || sample.age_ms >= sample.ttl_ms || !car) return;

  // Full stream frames can repeat carState while other topics change.
  const timeMs = Number(BigInt(sample.source_monotonic_time) / 1_000_000n);
  const prior = previous && timeMs >= previous.timeMs && timeMs - previous.timeMs < previous.ttlMs
    ? previous : undefined;
  return {
    timeMs, ttlMs: sample.ttl_ms,
    speedSeries: append(prior?.speedSeries, timeMs, 'vEgo' in car ? car.vEgo : null, 3.6),
    steerSeries: append(prior?.steerSeries, timeMs, 'steeringAngleDeg' in car ? car.steeringAngleDeg : null),
    accelerationSeries: append(prior?.accelerationSeries, timeMs, 'aEgo' in car ? car.aEgo : null),
  };
}
