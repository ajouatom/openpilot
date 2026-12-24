import { maxSampleAgeMs, type ReplaySample } from './data.ts';

export const fields = ['speed', 'steer', 'gap', 'distance'] as const;
export type Field = typeof fields[number];
export const units: Record<Field, string> = { speed: 'km/h', steer: '°', gap: 's', distance: 'm' };

export function reading(sample: ReplaySample | undefined, field: Field) {
  if (!sample) return;
  switch (field) {
    case 'speed': return sample.speedKph;
    case 'steer': return sample.steeringDeg;
    case 'distance': return sample.lead?.distanceM;
    case 'gap':
      // The following-distance setting is a level, not measured headway.
      if (sample.lead && sample.speedKph !== undefined && sample.speedKph > 0)
        return sample.lead.distanceM * 3.6 / sample.speedKph;
  }
}

type Point = { timeMs: number; value: number };

export function statistics(samples: readonly ReplaySample[], field: Field, duration: number) {
  let min: Point | undefined;
  let max: Point | undefined;
  let sum = 0;
  let count = 0;
  for (const sample of samples) {
    const { timeMs } = sample;
    if (timeMs > duration) break;
    const value = reading(sample, field);
    if (value === undefined || !Number.isFinite(value)) continue;
    if (!min || value < min.value) min = { timeMs, value };
    if (!max || value > max.value) max = { timeMs, value };
    sum += value;
    count++;
  }
  if (min && max) return { min, max, mean: sum / count };
}

export function series(samples: readonly ReplaySample[], field: Field, duration: number) {
  const stats = statistics(samples, field, duration);
  if (!stats) return;
  const { min, max } = stats;
  const xAt = (timeMs: number) => 6 + 288 * Math.min(1, timeMs / Math.max(1, duration));
  const yAt = (value: number) => max.value === min.value ? 41 : 76 - 70 * (value - min.value) / (max.value - min.value);
  let path = '';
  let previous: number | undefined;
  for (const sample of samples) {
    const { timeMs } = sample;
    if (timeMs > duration) break;
    const value = reading(sample, field);
    if (value === undefined || !Number.isFinite(value)) {
      previous = undefined;
      continue;
    }
    const start = previous === undefined || timeMs - previous > maxSampleAgeMs;
    // A round line cap makes isolated observations visible without filling gaps.
    path += (start ? 'M' : 'L') + xAt(timeMs).toFixed(2) + ' ' + yAt(value).toFixed(2) + (start ? 'h0' : '');
    previous = timeMs;
  }
  return { ...stats, xAt, yAt, path };
}
