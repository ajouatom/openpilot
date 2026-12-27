export interface WebMockConfig {
  // Settings catalog gateway (entities/settings-catalog)
  failSettings?: boolean;
  settingsDelayMs?: number;
  // Drive snapshot gateway + vision session timing (entities/drive-state)
  failDrive?: boolean;
  driveDelayMs?: number;
  visionDelayMs?: number;
  // Replay gateway (entities/drive-replay)
  failReplay?: boolean;
  skipReplayIds?: string[];
  externalNavigation?: boolean;
  mapboxConfigured?: boolean;
  replayDelayMs?: number;
  // Screen recording mock gateway (entities/screen-recording)
  failRecording?: boolean;
  recordingDelayMs?: number;
  // Logs record snapshot gateway (entities/logs)
  failLogs?: boolean;
  logsDelayMs?: number;
  // System task catalog gateway (entities/system)
  failSystem?: boolean;
  systemDelayMs?: number;
}

declare global {
  interface Window {
    __CW_WEB_MOCK__?: WebMockConfig;
  }
}

/**
 * Dev-only switches for exercising loading/error/retry states and describing
 * edge cases in tests and design review. Production has no dependency on this.
 */
export function readWebMock(): WebMockConfig {
  if (typeof window === 'undefined') return {};
  return window.__CW_WEB_MOCK__ && typeof window.__CW_WEB_MOCK__ === 'object' ? window.__CW_WEB_MOCK__ : {};
}

export function mockMs(value: unknown, fallback: number): number {
  return typeof value === 'number' && Number.isFinite(value) && value >= 0 ? value : fallback;
}
