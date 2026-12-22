import { createEffect, createSignal } from 'solid-js';
import {
  apiJson, HttpError, supportsFeature, type Capabilities, type GpuStatus, type ModelChoice,
  type ModelGroup, type ModelSnapshot, type paths,
} from '@carrot/protocol';

const models = '/api/v1/system/models' satisfies keyof paths;
const retry = '/api/v1/system/models/retry' satisfies keyof paths;
export type Kind = 'external' | 'internal';
export type Change =
  | { kind: Kind; choice: ModelChoice; expected: string }
  | { kind: 'retry'; key: string };
type Feedback = 'saved' | 'retrySaved' | 'conflict' | 'forbidden' | 'failed';

const bytes = (n: number) => Number.isSafeInteger(n) && n >= 0;
const optionalText = (value: unknown) => value == null || typeof value === 'string';
function validGroup(group: ModelGroup) {
  if (!group || !optionalText(group.current) || typeof group.pending !== 'string' || !group.pending
    || !Array.isArray(group.options)) return false;
  const ids = new Set<string>();
  for (const item of group.options) {
    if (!item || typeof item.id !== 'string' || !item.id || ids.has(item.id)
      || typeof item.name !== 'string' || !item.name || typeof item.noo !== 'boolean'
      || typeof item.jetson_only !== 'boolean' || typeof item.downloaded !== 'boolean' || !bytes(item.partial_bytes)
      || (item.size != null && !bytes(item.size)) || (item.jetson_bytes != null && !bytes(item.jetson_bytes))) return false;
    ids.add(item.id);
  }
  return true;
}

function validate(data: ModelSnapshot) {
  const gpu = data?.gpu;
  if (!data || !validGroup(data.external) || !validGroup(data.internal)
    || typeof data.internal_failed !== 'boolean' || typeof data.jetson_fresh !== 'boolean'
    || (gpu != null && (typeof gpu.blocked !== 'boolean' || typeof gpu.retry_pending !== 'boolean'
      || ![gpu.model, gpu.phase, gpu.failure_phase, gpu.retry_key].every(optionalText)
      || ![gpu.seen, gpu.active, gpu.loading].every(value => value == null || typeof value === 'boolean')
      || ![gpu.downloaded_bytes, gpu.total_bytes].every(value => value == null || bytes(value)))))
    throw new Error('Invalid model snapshot');
  return data;
}

export function retryKey(gpu: GpuStatus | null | undefined) {
  return gpu?.blocked && !gpu.retry_pending && gpu.retry_key?.trim() ? gpu.retry_key : undefined;
}

async function submit(change: Change): Promise<ModelSnapshot | Feedback> {
  try {
    if (change.kind === 'retry') {
      const data = validate(await apiJson('post', retry, { body: { key: change.key } }));
      return data.gpu?.retry_pending ? data : 'failed';
    }
    const { kind, expected, choice } = change;
    const data = validate(await apiJson('patch', models, { body: { kind, expected, id: choice.id } }));
    return data[kind].pending === choice.id ? data : 'conflict';
  } catch (error) {
    if (error instanceof HttpError && error.status === 409) return 'conflict';
    if (error instanceof HttpError && error.status === 403) return 'forbidden';
    return 'failed';
  }
}

// Returning to this page must wait for an outstanding write, even after changing panels.
let pending: ReturnType<typeof submit> | undefined;

export function createModelSource(features: () => Capabilities | undefined, gpuPanel: () => boolean) {
  const [snapshot, setSnapshot] = createSignal<ModelSnapshot>();
  const [status, setStatus] = createSignal<'loading' | 'ready' | 'error' | 'unsupported'>('loading');
  const [result, setResult] = createSignal<Feedback>();
  const [busy, setBusy] = createSignal(false);
  const [preview, setPreview] = createSignal<Change>();
  const canSelect = () => supportsFeature(features(), 'select_model');
  const canReport = () => supportsFeature(features(), 'egpu_report');
  const canRetry = () => supportsFeature(features(), 'retry_model');
  let read: AbortController | undefined;
  let visit: AbortController | undefined;
  let timer: number | undefined;

  function pause() {
    window.clearTimeout(timer);
    read?.abort();
    read = undefined;
  }

  function schedule() {
    if (gpuPanel() && !document.hidden) timer = window.setTimeout(refresh, 5000);
  }

  function publish(data: ModelSnapshot) {
    setSnapshot(data);
    setStatus('ready');
    schedule();
  }

  function refresh() {
    if (preview() || busy()) return;
    void load();
  }

  async function load() {
    pause();
    if (document.hidden || !supportsFeature(features(), 'get_models')) return;
    const request = read = new AbortController();
    const signal = request.signal;
    try {
      if (pending) await pending;
      signal.throwIfAborted();
      const data = validate(await apiJson('get', models, { signal, timeoutMs: 6000 }));
      signal.throwIfAborted();
      publish(data);
    } catch {
      if (!signal.aborted) {
        setSnapshot(undefined);
        setStatus('error');
      }
    }
  }

  createEffect(() => ({ caps: features(), gpu: gpuPanel() }), ({ caps }) => {
    setSnapshot(undefined);
    setResult(undefined);
    setPreview(undefined);
    setBusy(false);
    setStatus('loading');
    if (!caps) return;
    if (!supportsFeature(caps, 'get_models')) {
      setStatus('unsupported');
      return;
    }
    const controller = visit = new AbortController();
    void load();
    document.addEventListener('visibilitychange', refresh);
    window.addEventListener('online', refresh);
    return () => {
      controller.abort();
      pause();
      document.removeEventListener('visibilitychange', refresh);
      window.removeEventListener('online', refresh);
    };
  });

  function ask(change: Change) {
    if (busy() || pending || preview()) return;
    pause();
    setPreview(change);
  }

  async function confirm() {
    const change = preview();
    const data = snapshot();
    const signal = visit?.signal;
    if (busy() || pending || !change || !data || !signal || signal.aborted) return;
    if (change.kind === 'retry'
      ? !canRetry() || retryKey(data.gpu) !== change.key
      : !canSelect() || data[change.kind].pending !== change.expected || change.choice.id === change.expected
        || !data[change.kind].options.includes(change.choice)) return;
    setPreview(undefined);
    setBusy(true);
    setResult(undefined);
    pending = submit(change);
    const receipt = await pending;
    pending = undefined;
    if (signal.aborted) return;
    setBusy(false);
    if (typeof receipt === 'string') {
      setResult(receipt);
      setSnapshot(undefined);
      setStatus('loading');
      void load();
    } else {
      publish(receipt);
      setResult(change.kind === 'retry' ? 'retrySaved' : 'saved');
    }
  }

  return {
    snapshot, status, result, busy, preview, canSelect, canRetry, canReport, ask, confirm,
    cancel() { setPreview(undefined); schedule(); },
    reload() {
      setResult(undefined);
      setStatus('loading');
      setSnapshot(undefined);
      void load();
    },
  };
}
