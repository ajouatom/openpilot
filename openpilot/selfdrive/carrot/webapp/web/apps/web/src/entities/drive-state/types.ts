export type DriveStatus = 'idle' | 'loading' | 'ready' | 'error';
export type VisionPhase = 'idle' | 'connecting' | 'live' | 'unavailable';
export type DriveMode = 'cruise' | 'manual';
export type DriveAlertCode = 'gap' | 'speed';

export interface DriveLead {
  present: boolean;
  distanceM: number;
}

export interface DriveAlert {
  code: DriveAlertCode;
  tone: 'warning' | 'danger';
}

export interface DriveTelemetry {
  signals?: {
    steeringAngleDeg: number;
    aEgo: number;
    leftBlinker: boolean;
    rightBlinker: boolean;
    brakePressed: boolean;
    latActive: boolean;
    speedLimitKph: number;
    tpms: { fl: number; fr: number; rl: number; rr: number };
    cpuTempMaxC: number;
  };
  speedKph: number;
  setSpeedKph: number;
  speedLimitKph: number;
  followingGapSec: number;
  /** Device gap bars (selfdriveState.personality + 1), independent of headway time. */
  followingGapLevel?: number;
  isMetric?: boolean;
  gear: string;
  driveMode: DriveMode;
  lead: DriveLead;
  alert: DriveAlert | null;
}

export interface DriveNavigationSnapshot {
  maneuver: 'straight' | 'left' | 'right';
  distanceM: number;
  etaMin: number;
  remainingM: number;
  progress: number;
}

export interface DriveInsightsSnapshot {
  avgSpeedKph: number;
  gapSec: number;
  steeringAngleDeg: number;
  acceleration: number;
  leadDistanceM: number;
  gapSeries: number[];
  accelerationSeries: number[];
  speedSeries: number[];
  steerSeries: number[];
}

/** Disconnected by default. The explicit demo session supplies local samples. */
export interface DriveSnapshot {
  telemetry: DriveTelemetry | null;
  navigation: DriveNavigationSnapshot | null;
  insights: DriveInsightsSnapshot | null;
}
