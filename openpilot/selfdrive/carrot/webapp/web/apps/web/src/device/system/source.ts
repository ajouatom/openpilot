import { createEffect, createSignal } from 'solid-js';
import { supportsFeature, type Capabilities, type paths, type SystemSnapshot } from '@carrot/protocol';

const path = '/api/v1/system/status' satisfies keyof paths;
const refreshMs = 15_000;
type Result = 'loading' | 'error' | 'unsupported' | SystemSnapshot;

function textFields(group: object) {
  return group && typeof group === 'object' && !Array.isArray(group)
    && Object.values(group).every(value => value == null || typeof value === 'string');
}

async function read(signal: AbortSignal) {
  const response = await fetch(path, {
    mode: 'same-origin', credentials: 'omit', redirect: 'error', cache: 'no-store', referrerPolicy: 'no-referrer', signal,
  });
  if (!response.ok) throw new Error('System read failed');
  const data: SystemSnapshot = await response.json();
  const runtime = data?.runtime;
  const uptime = runtime?.uptime_seconds;
  if (!textFields(data?.identity) || !textFields(data.software) || !textFields(data.connectivity)
    || !Array.isArray(data.failed_fields) || !data.failed_fields.every(id => typeof id === 'string')
    || !['live', 'invalid', 'stale', 'unavailable'].includes(runtime?.state)
    || (uptime != null && (!Number.isSafeInteger(uptime) || uptime < 0))
    || [runtime.memory_usage_percent, runtime.free_space_percent].some(value =>
      value != null && (!Number.isFinite(value) || value < 0 || value > 100))
    || (runtime.cpu_temp_c != null && !Number.isFinite(runtime.cpu_temp_c))) {
    throw new Error('Invalid system snapshot');
  }
  return data;
}

export function createSystemSource(features: () => Capabilities | undefined) {
  const [result, setResult] = createSignal<Result>('loading');
  const [attempt, setAttempt] = createSignal(0);

  createEffect(() => ({ caps: features(), attempt: attempt() }), ({ caps }) => {
    if (!supportsFeature(caps, 'system_status')) {
      setResult('unsupported');
      return;
    }
    setResult('loading');
    let timer: number | undefined;
    let controller: AbortController | undefined;
    const pause = () => {
      window.clearTimeout(timer);
      controller?.abort();
      controller = undefined;
    };
    async function refresh() {
      pause();
      if (document.hidden) {
        // A suspended tab can outlive the boot that supplied the last diagnostics.
        setResult(previous => typeof previous === 'object'
          ? { ...previous, runtime: { state: 'stale', uptime_seconds: null } }
          : previous);
        return;
      }
      const request = new AbortController();
      controller = request;
      const timeout = window.setTimeout(() => request.abort(), 6000);
      try {
        const snapshot = await read(request.signal);
        request.signal.throwIfAborted();
        setResult(snapshot);
        timer = window.setTimeout(refresh, refreshMs);
      } catch {
        if (request === controller) setResult('error');
      } finally {
        window.clearTimeout(timeout);
      }
    }
    document.addEventListener('visibilitychange', refresh);
    void refresh();
    return () => {
      document.removeEventListener('visibilitychange', refresh);
      pause();
    };
  });

  return { result, retry: () => setAttempt(n => n + 1) };
}
