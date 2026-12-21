import { createEffect, createSignal } from 'solid-js';
import {
  apiJson, HttpError, supportsFeature, type Capabilities, type paths, type StockControl, type StockNetwork,
  type StockPatch, type StockSnapshot,
} from '@carrot/protocol';

const settings = '/api/v1/device/settings' satisfies keyof paths;
const station = '/api/v1/device/network' satisfies keyof paths;
type Feedback = 'saved' | 'failed' | 'conflict' | 'forbidden';
type Status = 'loading' | 'error' | 'unsupported' | 'ready';

function fields(data: Record<string, string>) {
  return data && typeof data === 'object' && !Array.isArray(data)
    && Object.values(data).every(value => typeof value === 'string');
}

async function readSettings(features: Capabilities, signal: AbortSignal) {
  const data = await apiJson('get', settings, { signal, timeoutMs: 6000 });
  const calibration = data?.calibration;
  if (!fields(data?.identity) || !fields(data.software) || !Array.isArray(data.controls)
    || !Number.isSafeInteger(data.guide_pages) || data.guide_pages < 0 || data.guide_pages > 255
    || (calibration != null && (typeof calibration.status !== 'string'
      || [calibration.pitch, calibration.yaw].some(angle => angle != null && !Number.isFinite(angle)))))
    throw new Error('Invalid device snapshot');
  const seen = new Set<string>();
  for (const item of data.controls) {
    if (!item || typeof item.key !== 'string' || seen.has(item.key)
      || (item.value != null && typeof item.value !== 'string') || typeof item.confirm !== 'boolean')
      throw new Error('Invalid device control');
    seen.add(item.key);
    item.writable = item.writable === true && item.value != null && typeof item.version === 'string'
      && !!item.version && supportsFeature(features, 'update_stock_setting');
  }
  if (!supportsFeature(features, 'get_guide_page')) data.guide_pages = 0;
  return data;
}

async function readNetwork(signal: AbortSignal) {
  const data = await apiJson('get', station, { signal, timeoutMs: 6000 });
  if (!Array.isArray(data?.networks) || (data.ipv4 != null && typeof data.ipv4 !== 'string')
    || !data.networks.every(row => row && typeof row.ssid === 'string' && typeof row.security === 'string'
      && typeof row.connected === 'boolean' && (row.signal == null
        || (Number.isInteger(row.signal) && row.signal >= 0 && row.signal <= 100))))
    throw new Error('Invalid network snapshot');
  return data;
}

async function write(patch: StockPatch): Promise<StockControl | Exclude<Feedback, 'saved'>> {
  try {
    const saved = await apiJson('patch', settings, { body: patch });
    if (saved.key === patch.key && saved.value === patch.value && typeof saved.version === 'string'
      && saved.version && saved.version !== patch.version) return saved;
  } catch (error) {
    if (error instanceof HttpError && error.status === 409) return 'conflict';
    if (error instanceof HttpError && error.status === 403) return 'forbidden';
  }
  return 'failed';
}

// A visit can end before a submitted change finishes. The next one must read after that request.
let pending: ReturnType<typeof write> | undefined;

export function createStockSource(features: () => Capabilities | undefined, group: () => string) {
  const [snapshot, setSnapshot] = createSignal<StockSnapshot>();
  const [network, setNetwork] = createSignal<StockNetwork>();
  const [status, setStatus] = createSignal<Status>('loading');
  const [busy, setBusy] = createSignal(false);
  const [result, setResult] = createSignal<Feedback>();
  const [attempt, setAttempt] = createSignal(0);
  let visit: AbortController | undefined;

  async function refresh(caps: Capabilities, wifi: boolean, signal: AbortSignal) {
    try {
      if (pending) await pending;
      signal.throwIfAborted();
      if (wifi) {
        const data = await readNetwork(signal);
        signal.throwIfAborted();
        setNetwork(data);
      } else {
        const data = await readSettings(caps, signal);
        signal.throwIfAborted();
        setSnapshot(data);
      }
      setStatus('ready');
    } catch {
      if (!signal.aborted) setStatus('error');
    }
  }

  createEffect(() => ({ caps: features(), wifi: group() === 'network', attempt: attempt() }), ({ caps, wifi }) => {
    setResult(undefined);
    setNetwork(undefined);
    setSnapshot(undefined);
    setBusy(false);
    setStatus('loading');
    if (!caps) return;
    if (!supportsFeature(caps, wifi ? 'get_stock_network' : 'get_stock_settings')) {
      setStatus('unsupported');
      return;
    }
    const controller = visit = new AbortController();
    void refresh(caps, wifi, controller.signal);
    return () => controller.abort();
  });

  async function save(item: StockControl, value: string, confirmed: boolean) {
    const signal = visit?.signal;
    const caps = features();
    if (pending || busy() || !signal || signal.aborted || !caps || !item.writable || !item.version
      || !snapshot()?.controls.includes(item) || (item.confirm && value === '1' && !confirmed)) return;
    setBusy(true);
    setResult(undefined);
    pending = write({ key: item.key, version: item.version, value, confirmed });
    const receipt = await pending;
    pending = undefined;
    if (signal.aborted) return;
    await refresh(caps, false, signal);
    if (signal.aborted) return;
    const current = snapshot()?.controls.find(control => control.key === item.key);
    setResult(status() !== 'ready' ? 'failed' : typeof receipt === 'string' ? receipt
      : current?.version === receipt.version && current?.value === value ? 'saved' : 'conflict');
    setBusy(false);
  }

  return { snapshot, network, status, busy, result, save, retry: () => setAttempt(n => n + 1) };
}
