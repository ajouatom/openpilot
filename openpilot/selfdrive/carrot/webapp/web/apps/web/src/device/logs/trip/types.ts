import type { AccelerationKind } from '../replay/event-policy.ts';
import type { DashcamSegment } from '@carrot/protocol';

export type TripSignal = { time: bigint } & (
  | { type: 'car'; speed: number; accel?: number; steeringDeg?: number; yawRate?: number; drivingGear: boolean;
      standstill: boolean; steeringPressed: boolean; brakePressed: boolean; gasPressed: boolean }
  | { type: 'control'; enabled: boolean; active: boolean }
  | { type: 'params'; steerRatio?: number; wheelbase?: number }
  | { type: 'warnings'; fcw: boolean; ldw: boolean; distracted: boolean }
);

export type TripKind = AccelerationKind;
export type TripEvent = { kind: TripKind; item: DashcamSegment; timeMs: number; peak: number };

export type TripTotals = {
  durationSec: number;
  distanceKm: number;
  maxSpeedKph: number;
  autoSec: number;
  autoKm: number;
  activeSec: number;
  gasSec: number;
  brakeSec: number;
  overrides: number;
  overrideSec: number;
  disengagements: number;
  stops: number;
  stopSec: number;
  corners: number;
  maxLatAccel: number;
  warnings: Record<'fcw' | 'ldw' | 'distracted', number>;
  samples: number;
  counts: Record<TripKind, number>;
  events: TripEvent[];
};
