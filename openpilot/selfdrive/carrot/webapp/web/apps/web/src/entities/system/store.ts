import { createEffect, createSignal } from 'solid-js';
import { systemGateway } from './api';
import type { SystemActivityEntry, SystemCatalog, SystemLabel, SystemStatus } from './types';

const [systemCatalog, setSystemCatalog] = createSignal<SystemCatalog | null>(null);
const [systemStatus, setSystemStatus] = createSignal<SystemStatus>('idle');
const [systemActivity, setSystemActivity] = createSignal<readonly SystemActivityEntry[]>([]);

export { systemActivity, systemCatalog, systemStatus };

const [restartedAt, setRestartedAt] = createSignal<number>();
export function restartMockDevice() {
  setRestartedAt(Date.now());
}

/** Keep all views on the device clock. Wall time catches up after a hidden tab resumes. */
export function useDeviceMinutes() {
  const [elapsed, setElapsed] = createSignal<number>();
  createEffect(
    () => restartedAt() ?? Date.parse(systemCatalog()?.runtime.boot_time ?? ''),
    (start) => {
      if (!Number.isFinite(start)) return;
      let timer: number;
      const refresh = () => {
        const delta = Math.max(0, Date.now() - start);
        setElapsed(Math.floor(delta / 60_000));
        timer = window.setTimeout(refresh, 60_000 - delta % 60_000);
      };
      refresh();
      return () => window.clearTimeout(timer);
    },
  );
  return elapsed;
}

let pending: Promise<void> | null = null;
let activitySeq = 0;

/** Retain only the most recent local operations for the notification center. */
export function recordSystemActivity(
  message: SystemLabel,
  context: Omit<SystemActivityEntry, 'id' | 'message' | 'createdAt'> = {},
): void {
  activitySeq += 1;
  const entry: SystemActivityEntry = {
    id: `system-activity-${activitySeq}`,
    ...context,
    message,
    createdAt: Date.now(),
  };
  setSystemActivity((previous) => [entry, ...previous].slice(0, 20));
}

export function loadSystem(force = false): Promise<void> {
  if (!force && systemStatus() === 'ready' && systemCatalog()) return Promise.resolve();
  if (pending) return pending;
  setSystemStatus('loading');
  pending = systemGateway
    .loadSystem()
    .then((catalog) => {
      setSystemCatalog(catalog);
      setSystemStatus('ready');
      pending = null;
    })
    .catch(() => {
      setSystemStatus('error');
      pending = null;
    });
  return pending;
}

export function reloadSystem(): Promise<void> {
  return loadSystem(true);
}
