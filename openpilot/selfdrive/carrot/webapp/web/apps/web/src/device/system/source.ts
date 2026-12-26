import { createEffect, createMemo, createSignal } from 'solid-js';
import {
  apiJson, createMemory, supportsFeature, type Capabilities, type paths, type StateSample, type SystemSnapshot,
} from '@carrot/protocol';
import type { DeviceStream } from '../stream';

const path = '/api/v1/system/status' satisfies keyof paths;
const refreshMs = 15_000;
type Result = 'loading' | 'error' | 'unsupported' | SystemSnapshot;

function percent(value: number | null | undefined) {
  return typeof value === 'number' && value >= 0 && value <= 100 ? value : null;
}

// Mirror server/system.rs. Boot time and uptime come from the host, independently of deviceState.
function withDiagnostics(snapshot: SystemSnapshot, sample?: StateSample): SystemSnapshot {
  const { boot_time, uptime_seconds } = snapshot.runtime;
  const data = sample?.payload;
  if (!sample || sample.stale || !sample.valid || !data || !('cpuTempC' in data)) {
    const state = !sample ? 'unavailable' : sample.stale ? 'stale' : 'invalid';
    return { ...snapshot, runtime: { state, boot_time, uptime_seconds } };
  }
  const temperatures = data.cpuTempC.filter((temp): temp is number => Number.isFinite(temp));
  const identity = snapshot.identity.device_type == null && data.deviceType.trim() && !/\p{Cc}/u.test(data.deviceType)
    ? { ...snapshot.identity, device_type: data.deviceType } : snapshot.identity;
  return {
    ...snapshot, identity,
    runtime: {
      state: 'live', boot_time, uptime_seconds,
      memory_usage_percent: percent(data.memoryUsagePercent),
      free_space_percent: percent(data.freeSpacePercent),
      cpu_temp_c: temperatures.length ? Math.max(...temperatures) : null,
    },
  };
}

function textFields(group: object) {
  return group && typeof group === 'object' && !Array.isArray(group)
    && Object.values(group).every(value => value == null || typeof value === 'string');
}

async function read(signal: AbortSignal) {
  const data = await apiJson('get', path, { signal, timeoutMs: 6000 });
  const runtime = data?.runtime;
  const uptime = runtime?.uptime_seconds;
  const bootTime = runtime?.boot_time;
  if (!textFields(data?.identity) || !textFields(data.software) || !textFields(data.connectivity)
    || !Array.isArray(data.failed_fields) || !data.failed_fields.every(id => typeof id === 'string')
    || !['live', 'invalid', 'stale', 'unavailable'].includes(runtime?.state)
    || (uptime != null && (!Number.isSafeInteger(uptime) || uptime < 0))
    || (bootTime != null && (!Number.isSafeInteger(bootTime) || bootTime <= 0 || bootTime > 253_402_300_799))
    || [runtime.memory_usage_percent, runtime.free_space_percent].some(value => value != null && percent(value) == null)
    || (runtime.cpu_temp_c != null && !Number.isFinite(runtime.cpu_temp_c))) {
    throw new Error('Invalid system snapshot');
  }
  return data;
}

const memory = createMemory<SystemSnapshot>();

export function createSystemSource(features: () => Capabilities | undefined, stream: DeviceStream) {
  const [result, setResult] = createSignal<Result>('loading');
  const [attempt, setAttempt] = createSignal(0);
  // Ordered job events carry the last readings unchanged. Only react to a new
  // sample, its expiry, or a change of sensor availability.
  const diagnostics = createMemo(() => {
    const state = stream();
    if (!state) return;
    return state.hello.supported_features.includes('deviceState') ? state.states.deviceState ?? null : 'http';
  });
  let receive: ((data: ReturnType<typeof diagnostics>) => void) | undefined;
  createEffect(diagnostics, data => receive?.(data));

  createEffect(() => ({ caps: features(), attempt: attempt() }), ({ caps }) => {
    if (!caps || !supportsFeature(caps, 'system_status')) {
      setResult('unsupported');
      return;
    }
    let timer: number | undefined;
    let controller: AbortController | undefined;
    let snapshot = memory.recall();
    let device: StateSample | undefined;
    let mode: 'http' | 'pending' | 'stream' =
      supportsFeature(caps, 'stream') && typeof WebSocket !== 'undefined' ? 'pending' : 'http';
    const publish = () => {
      if (snapshot) setResult(mode === 'http' ? snapshot : withDiagnostics(snapshot, device));
    };
    if (snapshot) publish();
    else setResult('loading');
    const pause = () => {
      window.clearTimeout(timer);
      controller?.abort();
      controller = undefined;
    };
    async function refresh() {
      pause();
      if (document.hidden) {
        // A suspended tab can outlive the boot that supplied the last diagnostics.
        if (snapshot) setResult({ ...snapshot, runtime: { state: 'stale', uptime_seconds: null } });
        snapshot = undefined;
        device = undefined;
        return;
      }
      const request = new AbortController();
      controller = request;
      try {
        const mark = memory.mark();
        const data = await read(request.signal);
        request.signal.throwIfAborted();
        snapshot = memory.keep(data, mark);
        publish();
        timer = window.setTimeout(refresh, refreshMs);
      } catch {
        if (request === controller) {
          snapshot = undefined;
          setResult('error');
        }
      }
    }
    document.addEventListener('visibilitychange', refresh);
    if (mode === 'pending') {
      receive = data => {
        // A standalone server can advertise the stream operation for jobs alone.
        if (data === 'http') {
          device = undefined;
          // If the source disappeared on reconnect, drop the pre-disconnect HTTP data.
          if (mode === 'stream') {
            publish();
            snapshot = undefined;
            void refresh();
          }
          mode = 'http';
        } else {
          device = data ?? undefined;
          if (data !== undefined) mode = 'stream';
        }
        publish();
      };
      receive(diagnostics());
    }
    void refresh();
    return () => {
      receive = undefined;
      document.removeEventListener('visibilitychange', refresh);
      pause();
    };
  });

  return { result, retry: () => setAttempt(n => n + 1) };
}
