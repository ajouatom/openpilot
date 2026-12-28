import { createSignal } from 'solid-js';
import { mockMs, readWebMock } from '@/shared/lib';
import { loadDriveSnapshot } from './api';
import { demoActive, demoPaused, demoSeconds, demoSnapshot, setDemoActive, setDemoPaused, setDemoSeconds, setDemoVideoFailed, setMapReason } from './demo';
import type { DriveSnapshot, DriveStatus, VisionPhase } from './types';

const [driveStatus, setDriveStatus] = createSignal<DriveStatus>('idle');
const [driveSnapshot, setDriveSnapshot] = createSignal<DriveSnapshot | null>(null);
const [visionPhase, setVisionPhase] = createSignal<VisionPhase>('idle');

export { driveSnapshot, driveStatus, visionPhase };

let pendingSnapshot: Promise<void> | null = null;
let visionTimer: number | undefined;

function clearVisionTimer(): void {
  if (visionTimer !== undefined) {
    window.clearTimeout(visionTimer);
    visionTimer = undefined;
  }
}

export function loadDriveState(force = false): Promise<void> {
  if (!force && driveStatus() === 'ready' && driveSnapshot()) return Promise.resolve();
  if (pendingSnapshot) return pendingSnapshot;
  setDriveStatus('loading');
  pendingSnapshot = loadDriveSnapshot()
    .then((snapshot) => {
      setDriveSnapshot(snapshot);
      setDriveStatus('ready');
      pendingSnapshot = null;
    })
    .catch(() => {
      setDriveStatus('error');
      pendingSnapshot = null;
    });
  return pendingSnapshot;
}

export function reloadDriveState(): Promise<void> {
  return loadDriveState(true);
}

/** The default device path remains disconnected. Only the explicit demo can go live. */
export function startVision(): void {
  const current = visionPhase();
  if (current === 'connecting' || current === 'live') return;
  clearVisionTimer();
  setVisionPhase('connecting');
  const delay = mockMs(readWebMock().visionDelayMs, demoActive() ? 350 : 900);
  visionTimer = window.setTimeout(() => {
    visionTimer = undefined;
    if (demoActive()) {
      setDemoVideoFailed(false);
      setDriveSnapshot(demoSnapshot(demoSeconds()));
      setVisionPhase('live');
    } else setVisionPhase('unavailable');
  }, delay);
}

export function stopVision(): void {
  clearVisionTimer();
  if (demoActive()) {
    setDemoActive(false);
    setDemoPaused(false);
    setDemoVideoFailed(false);
    setMapReason('ready');
    setDemoSeconds(0);
    setDriveSnapshot({ telemetry: null, insights: null, navigation: null });
  }
  setVisionPhase('idle');
}

export function startDemo(): void {
  if (demoActive()) return;
  clearVisionTimer();
  setDemoActive(true);
  setVisionPhase('idle');
  startVision();
}

export function disconnectDemo(): void {
  if (!demoActive()) return;
  clearVisionTimer();
  setDriveSnapshot({ telemetry: null, insights: null, navigation: null });
  setVisionPhase('unavailable');
}

/** Called only while a Drive workspace is mounted and visible. */
export function advanceDemo(): void {
  if (!demoActive() || demoPaused() || visionPhase() !== 'live') return;
  const next = demoSeconds() + 0.25;
  setDemoSeconds(next);
  setDriveSnapshot(demoSnapshot(next));
}

export function resetDriveSession(): void {
  stopVision();
  setDriveSnapshot(null);
  setDriveStatus('idle');
  pendingSnapshot = null;
}
