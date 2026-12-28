import type { StateSample } from '@carrot/protocol';
import type { InsightPoint } from '@/widgets/drive-workspace/insights';

type Series = readonly InsightPoint[];

export interface History {
  timeMs: number;
  ttlMs: number;
  speedSeries: Series;
  steerSeries: Series;
  /** Seconds to the lead vehicle. Empty while there is none or the car is standing. */
  gapSeries: Series;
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

const live = (sample?: StateSample) => !!sample && !sample.stale && sample.valid && sample.age_ms < sample.ttl_ms;

function leadSeconds(speed: unknown, radar?: StateSample) {
  if (typeof speed !== 'number' || speed < 1 || radar?.topic !== 'radarState' || !live(radar) || !radar.payload) return null;
  const lead = 'leadOne' in radar.payload ? radar.payload.leadOne : undefined;
  return lead ? lead.dRel / speed : null;
}

export function advanceHistory(previous?: History, sample?: StateSample, radar?: StateSample): History | undefined {
  const car = sample?.payload;
  if (!sample || sample.topic !== 'carState' || !live(sample) || !car) return;

  // Full stream frames can repeat carState while other topics change.
  const timeMs = Number(BigInt(sample.source_monotonic_time) / 1_000_000n);
  const prior = previous && timeMs >= previous.timeMs && timeMs - previous.timeMs < previous.ttlMs
    ? previous : undefined;
  return {
    timeMs, ttlMs: sample.ttl_ms,
    speedSeries: append(prior?.speedSeries, timeMs, 'vEgo' in car ? car.vEgo : null, 3.6),
    steerSeries: append(prior?.steerSeries, timeMs, 'steeringAngleDeg' in car ? car.steeringAngleDeg : null),
    gapSeries: append(prior?.gapSeries, timeMs, leadSeconds('vEgo' in car ? car.vEgo : null, radar)),
    accelerationSeries: append(prior?.accelerationSeries, timeMs, 'aEgo' in car ? car.aEgo : null),
  };
}
