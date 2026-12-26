import { createSignal } from 'solid-js';
import { logsGateway } from './api';
import type { LogsSnapshot, LogsStatus } from './types';

const [logsSnapshot, setLogsSnapshot] = createSignal<LogsSnapshot | null>(null);
const [logsStatus, setLogsStatus] = createSignal<LogsStatus>('idle');

export { logsSnapshot, logsStatus };

let pending: Promise<void> | null = null;

export function loadLogs(force = false): Promise<void> {
  if (!force && logsStatus() === 'ready' && logsSnapshot()) return Promise.resolve();
  if (pending) return pending;
  setLogsStatus('loading');
  pending = logsGateway
    .loadLogs()
    .then((snapshot) => {
      setLogsSnapshot(snapshot);
      setLogsStatus('ready');
      pending = null;
    })
    .catch(() => {
      setLogsStatus('error');
      pending = null;
    });
  return pending;
}

export function reloadLogs(): Promise<void> {
  return loadLogs(true);
}
