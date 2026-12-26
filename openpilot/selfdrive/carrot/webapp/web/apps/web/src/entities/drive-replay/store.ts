import { createSignal } from 'solid-js';
import { replayGateway } from './api';
import type { ReplaySegment, ReplayStatus } from './types';

const [replayStatus, setReplayStatus] = createSignal<ReplayStatus>('idle');
const [replaySegment, setReplaySegment] = createSignal<ReplaySegment | null>(null);

export { replaySegment, replayStatus };

let pendingId: string | null = null;
let requestVersion = 0;

export function loadReplaySegment(id: string): Promise<void> {
  const normalized = id.trim();
  if (!normalized) {
    requestVersion++;
    pendingId = null;
    setReplaySegment(null);
    setReplayStatus('not_found');
    return Promise.resolve();
  }
  if (replayStatus() === 'ready' && replaySegment()?.id === normalized) return Promise.resolve();
  if (pendingId === normalized && replayStatus() === 'loading') return Promise.resolve();
  const version = ++requestVersion;
  pendingId = normalized;
  setReplaySegment(null);
  setReplayStatus('loading');
  return replayGateway
    .loadSegment(normalized)
    .then((segment) => {
      if (version !== requestVersion) return;
      setReplaySegment(segment);
      setReplayStatus('ready');
      pendingId = null;
    })
    .catch((error: unknown) => {
      if (version !== requestVersion) return;
      pendingId = null;
      const notFound = error instanceof Error && error.message === 'Replay segment not found';
      setReplaySegment(null);
      setReplayStatus(notFound ? 'not_found' : 'error');
    });
}

export function reloadReplaySegment(id: string): Promise<void> {
  pendingId = null;
  setReplayStatus('idle');
  return loadReplaySegment(id);
}
