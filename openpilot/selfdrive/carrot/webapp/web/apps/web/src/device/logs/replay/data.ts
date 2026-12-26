import type { OnroadRecord } from '../../onroad';
import type { AccelerationKind } from './event-policy.ts';
import type { WebPreferences } from '@carrot/protocol';
import { latestAt, type Timeline } from './timeline.ts';

export const maxSampleAgeMs = 1000;
export type ReplayTab = WebPreferences['replay_insights_tab'];
export type ReplayEventKind = AccelerationKind | 'laneChange' | 'leadCutIn' | 'speedLimit';
export type ReplayEvent = {
  kind: ReplayEventKind;
  timeMs: number;
  peak?: number;
  side?: 'left' | 'right';
  severity: 'info' | 'warning' | 'danger';
};

export type ReplaySample = {
  timeMs: number;
  speedKph?: number;
  steeringDeg?: number;
  accelMps2?: number;
  gear?: string;
  setSpeedKph?: number;
  speedLimitKph?: number;
  followingGapLevel?: number;
  engaged?: boolean;
  cutIn?: boolean;
  laneChange?: 'none' | 'left' | 'right';
  // null means an explicit observation of no lead. Missing means no recent reading.
  lead?: { distanceM: number; relSpeedKph: number; speedKph?: number } | null;
};

export type ReplayData = Timeline & {
  samples: ReplaySample[];
  events: ReplayEvent[];
  /** What the device's own screen showed. Absent when this log cannot tell. */
  screen?: OnroadRecord;
};

/** The most recent observation at the displayed frame, including after a backwards seek. */
export function sampleAt(samples: readonly ReplaySample[], position: number) {
  const sample = latestAt(samples, position);
  return sample && position - sample.timeMs <= maxSampleAgeMs ? sample : undefined;
}
