export type ReplayEventKind = 'hardAccel' | 'overAccel' | 'overDecel' | 'hardBrake' | 'laneChange' | 'leadCutIn' | 'speedLimit';
export type ReplayEventSeverity = 'info' | 'warning' | 'danger';
export type ReplayStatus = 'idle' | 'loading' | 'ready' | 'not_found' | 'error';

export interface ReplayEvent {
  id: string;
  timeSec: number;
  kind: ReplayEventKind;
  peak?: number;
  side?: 'left' | 'right';
  severity: ReplayEventSeverity;
}

export interface TripSummary {
  durationSec: number;
  distanceKm: number;
  avgSpeedKph: number;
  maxSpeedKph: number;
  events: (ReplayEvent & { segmentId: string; index: number; epoch: number })[];
  autoSec: number;
  activeSec: number;
  autoKm: number;
  gasSec: number;
  brakeSec: number;
  overrideSec: number;
  overrides: number;
  disengagements: number;
  stopSec: number;
  stops: number;
  warnings: number;
  maxLatAccel: number;
  corners: number;
  segmentCount: number;
  samples: number;
  startEpoch: number;
  endEpoch: number;
}

/** Structural copy of the live HUD fields so entities stay decoupled. */
export interface ReplayTelemetry {
  speedKph: number;
  setSpeedKph: number;
  speedLimitKph: number;
  followingGapSec: number;
  followingGapLevel?: number;
  gear: string;
  driveMode: 'cruise' | 'manual';
  lead: { present: boolean; distanceM: number };
  alert: { code: 'gap' | 'speed'; tone: 'warning' | 'danger' } | null;
}

export interface ReplayGraphs {
  speed: number[];
  steering: number[];
  gap: number[];
}

export interface ReplayForward {
  leadPresent: boolean;
  rangeM: number;
  relSpeedKph: number;
}

export interface ReplayAnalysis {
  samples: number;
  maxSpeedKph: number;
  avgSpeedKph: number;
  eventCount: number;
}

export interface ReplaySegment {
  id: string;
  index: number;
  total: number;
  startEpoch: number;
  startedAt: string;
  durationSec: number;
  recordingDurationSec?: number;
  pedalSampleKph?: readonly number[];
  telemetry: ReplayTelemetry;
  graphs: ReplayGraphs;
  events: ReplayEvent[];
  forward: ReplayForward;
  analysis: ReplayAnalysis;
  prevId: string | null;
  nextId: string | null;
}
