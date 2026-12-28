import { createEffect, createSignal } from 'solid-js';
import {
  apiJson, createMemory, HttpError, supportsFeature, type Capabilities, type GpuStatus, type ModelChoice,
  type ModelGroup, type ModelSnapshot, type paths,
} from '@carrot/protocol';
import { changeLegacy, LegacyError, readLegacy } from '../legacy';
import type { ModelLibrary } from './library';

const models = '/api/v1/system/models' satisfies keyof paths;
const retry = '/api/v1/system/models/retry' satisfies keyof paths;
const details = '/api/egpu/model';
export type Kind = 'external' | 'internal';
export type Change =
  | { kind: Kind; choice: ModelChoice; expected: string }
  | { kind: 'retry'; key: string };
type Failure = 'conflict' | 'forbidden' | 'failed';
type Outcome = { kind: Change['kind']; state: 'saved' | Failure };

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
      || ![gpu.downloaded_bytes, gpu.total_bytes, gpu.retry_seconds].every(value => value == null || bytes(value))
      || ![gpu.error, gpu.block].every(optionalText)
      || (gpu.recovery != null && typeof gpu.recovery.state !== 'string')))
    || (data.jetlink != null && (typeof data.jetlink.host !== 'string' || typeof data.jetlink.state !== 'string'
      || typeof data.jetlink.severity !== 'string' || !Array.isArray(data.jetlink.addresses)
      || !data.jetlink.addresses.every(address => typeof address === 'string'))))
    throw new Error('Invalid model snapshot');
  return data;
}

// Polling must not replace rows or menus that did not change.
function reuse(old: ModelSnapshot | undefined, next: ModelSnapshot): ModelSnapshot {
  const same = <T,>(a: T | undefined, b: T) => JSON.stringify(a) === JSON.stringify(b) ? a! : b;
  return { ...next, external: same(old?.external, next.external), internal: same(old?.internal, next.internal) };
}

export function retryKey(gpu: GpuStatus | null | undefined) {
  return gpu?.blocked && !gpu.retry_pending && gpu.retry_key?.trim() ? gpu.retry_key : undefined;
}

async function submit(change: Change): Promise<ModelSnapshot | Failure> {
  try {
    if (change.kind === 'retry') {
      const data = validate(await apiJson('post', retry, { body: { key: change.key } }));
      return data.gpu?.retry_pending ? data : 'failed';
    }
    const { kind, expected, choice } = change;
    // The installed server also hands an external model to the Jetlink app.
    if (kind === 'external') await changeLegacy(details + '/library', { action: 'select', model: choice.id });
    const data = validate(kind === 'external' ? await apiJson('get', models, { signal: AbortSignal.timeout(6000) })
      : await apiJson('patch', models, { body: { kind, expected, id: choice.id } }));
    return data[kind].pending === choice.id ? data : 'conflict';
  } catch (error) {
    if (error instanceof HttpError ? error.status === 409 : error instanceof LegacyError && error.kind === 'refused') return 'conflict';
    if (error instanceof HttpError && error.status === 403) return 'forbidden';
    return 'failed';
  }
}

// The eGPU panel follows a recovery that reports every second.
const delays = { library: 15000, gpu: 3000 };
type Panel = keyof typeof delays;

// Returning to this page must wait for an outstanding write, even after changing panels.
let pending: ReturnType<typeof submit> | undefined;
const memory = createMemory<ModelSnapshot>();

export function createModelSource(features: () => Capabilities | undefined, panel: () => Panel | undefined) {
  const [snapshot, setSnapshot] = createSignal<ModelSnapshot>();
  const [library, setLibrary] = createSignal<ModelLibrary>();
  const [status, setStatus] = createSignal<'loading' | 'ready' | 'error' | 'unsupported'>('loading');
  const [result, setResult] = createSignal<Outcome>();
  const [busy, setBusy] = createSignal(false);
  const [preview, setPreview] = createSignal<Change>();
  // The latest confirmed change, so its row can say how it went.
  const [task, setTask] = createSignal<Change>();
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
    const current = panel();
    if (current && !document.hidden) timer = window.setTimeout(refresh, delays[current]);
  }

  function publish(data: ModelSnapshot) {
    setSnapshot(old => reuse(old, data));
    setStatus('ready');
    schedule();
  }

  /** Only adds to the snapshot, so the page works without it. */
  async function look(signal: AbortSignal) {
    if (panel() !== 'library') return;
    const data = await readLegacy<ModelLibrary>(details, signal).catch(() => undefined);
    if (!signal.aborted) setLibrary(data);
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
      void look(signal);
      const mark = memory.mark();
      const data = validate(await apiJson('get', models, { signal, timeoutMs: 6000 }));
      signal.throwIfAborted();
      publish(memory.keep(data, mark));
    } catch {
      if (!signal.aborted) {
        setSnapshot(undefined);
        setStatus('error');
      }
    }
  }

  let shown: Capabilities | undefined;
  createEffect(() => ({ caps: features(), panel: panel() }), ({ caps, panel }) => {
    if (!panel) return;
    setResult(undefined);
    setTask(undefined);
    setPreview(undefined);
    setBusy(false);
    // Switching between the two model tabs keeps the last reading while it refreshes.
    if (!caps || shown !== caps) {
      const kept = caps && memory.recall();
      setSnapshot(kept);
      setStatus(kept ? 'ready' : 'loading');
    }
    shown = caps;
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

  async function apply(change: Change | undefined) {
    const data = snapshot();
    const signal = visit?.signal;
    if (busy() || pending || !change || !data || !signal || signal.aborted) return;
    if (change.kind === 'retry'
      ? !canRetry() || retryKey(data.gpu) !== change.key
      : !canSelect() || data[change.kind].pending !== change.expected
        || !data[change.kind].options.includes(change.choice)) return;
    setPreview(undefined);
    setBusy(true);
    setTask(change);
    setResult(undefined);
    pending = submit(change);
    const receipt = await pending;
    pending = undefined;
    if (signal.aborted) return;
    setBusy(false);
    if (typeof receipt === 'string') {
      setResult({ kind: change.kind, state: receipt });
      setSnapshot(undefined);
      setStatus('loading');
      void load();
    } else {
      publish(receipt);
      void look(signal);
      setResult({ kind: change.kind, state: 'saved' });
    }
  }

  return {
    snapshot, library, status, result, busy, preview, task, canSelect, canRetry, canReport, ask, apply,
    confirm: () => apply(preview()),
    cancel() { setPreview(undefined); schedule(); },
    reload() {
      setResult(undefined);
      setStatus('loading');
      setSnapshot(undefined);
      void load();
    },
  };
}
export type ModelSource = ReturnType<typeof createModelSource>;
