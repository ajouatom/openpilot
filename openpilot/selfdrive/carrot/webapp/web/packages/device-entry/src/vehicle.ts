import { createEffect, createSignal, onSettled } from 'solid-js';
import { apiJson, createMemory, HttpError, supportsFeature, type Capabilities, type paths, type VehiclePatch, type VehicleSnapshot } from '@carrot/protocol';

const endpoint = '/api/v1/device/vehicle' satisfies keyof paths;
type Status = 'loading' | 'ready' | 'unsupported' | 'error';
type Result = 'saved' | 'failed' | 'conflict';
const text = (value: unknown) => typeof value === 'string' && value.trim() !== '';

async function read(caps: Capabilities, signal: AbortSignal) {
  const data = await apiJson('get', endpoint, { signal });
  if (!Array.isArray(data?.vehicles) || !data.vehicles.every(v =>
    v && text(v.name) && (v.platform == null || text(v.platform)))
    || (data.selected != null && !text(data.selected)) || (data.fingerprint != null && !text(data.fingerprint))
    || (data.restart_required != null && typeof data.restart_required !== 'boolean'))
    throw new Error('Invalid vehicle data');
  if (!text(data.version) || !supportsFeature(caps, 'select_vehicle')) delete data.version;
  return data;
}

async function write(patch: VehiclePatch) {
  try {
    const receipt = await apiJson('patch', endpoint, { body: patch });
    if (receipt.selected === patch.name && text(receipt.version) && receipt.version !== patch.version)
      return { version: receipt.version };
  } catch (error) {
    if (error instanceof HttpError && error.status === 409) return { conflict: true };
  }
  return {};
}

// Both entry points observe the same device selection. Never infer it from a browser preference.
let pending: ReturnType<typeof write> | undefined;
const memory = createMemory<VehicleSnapshot>();
export function createVehicleSource(features: () => Capabilities | undefined) {
  const [snapshot, setSnapshot] = createSignal<VehicleSnapshot>();
  const [status, setStatus] = createSignal<Status>('loading');
  const [busy, setBusy] = createSignal(false);
  const [result, setResult] = createSignal<Result>();
  const [attempt, setAttempt] = createSignal(0);
  const retry = () => setAttempt(n => n + 1);
  let visit: AbortController | undefined;
  let reads = 0;

  /** Only the latest reading counts. An earlier one may be from before a change. */
  async function refresh(caps: Capabilities, signal: AbortSignal) {
    const turn = ++reads;
    const outdated = () => signal.aborted || turn !== reads;
    try {
      if (pending) await pending;
      signal.throwIfAborted();
      const mark = memory.mark();
      const current = await read(caps, signal);
      if (outdated()) return;
      setSnapshot(memory.keep(current, mark));
      setStatus('ready');
      return current;
    } catch {
      if (!outdated()) {
        setSnapshot(undefined);
        setStatus('error');
      }
    }
  }

  createEffect(() => ({ caps: features(), attempt: attempt() }), ({ caps }) => {
    const kept = caps && memory.recall();
    setSnapshot(kept);
    setBusy(false);
    setResult(undefined);
    setStatus(kept ? 'ready' : 'loading');
    if (!caps) return;
    if (!supportsFeature(caps, 'vehicle_selection')) {
      setStatus('unsupported');
      return;
    }
    const controller = visit = new AbortController();
    void refresh(caps, controller.signal);
    return () => controller.abort();
  });
  onSettled(() => {
    const restore = (event: PageTransitionEvent) => { if (event.persisted) retry(); };
    window.addEventListener('pageshow', restore);
    return () => window.removeEventListener('pageshow', restore);
  });

  async function save(name: string, version: string) {
    const caps = features();
    const signal = visit?.signal;
    const data = snapshot();
    if (!caps || !signal || signal.aborted || busy() || pending || !version || data?.version !== version
      || !data.vehicles.some(v => v.name === name && v.platform)) return;
    setResult(undefined);
    setBusy(true);
    pending = write({ name, version });
    const receipt = await pending;
    pending = undefined;
    if (signal.aborted) return;
    const current = await refresh(caps, signal);
    if (signal.aborted) return;
    setResult(!current ? 'failed' : receipt.conflict ? 'conflict' : !receipt.version ? 'failed'
      : current.version === receipt.version && current.selected === name ? 'saved' : 'conflict');
    setBusy(false);
  }

  return { snapshot, status, busy, result, retry, save };
}
