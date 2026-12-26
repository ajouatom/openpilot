import { batchRequest, batchResult, type TrackBatch } from './batch';
import { createEffect, createMemo, createSignal } from 'solid-js';
import {
  apiJson, HttpError, supportsFeature, type ApplyResult, type Capabilities, type paths,
  type ProfileDetail, type ProfileIndex, type ProfileMutation, type SettingsSnapshot,
} from '@carrot/protocol';

const listPath = '/api/v1/settings/profiles' satisfies keyof paths;
const detailPath = '/api/v1/settings/profiles/{id}' satisfies keyof paths;
const applyPath = '/api/v1/settings/profiles/apply' satisfies keyof paths;
const profileRequest = { timeoutMs: 8000 };
type Failure = 'invalid' | 'conflict' | 'failed' | 'unknown';
type Change = Omit<ProfileMutation, 'expected_revision'>;
type Value = SettingsSnapshot['values'][string];
type Values = Record<string, Value>;

function validIndex(data: ProfileIndex) {
  return typeof data.revision === 'string' && data.revision.length > 0 && typeof data.can_manage === 'boolean'
    && Number.isSafeInteger(data.limit) && Number.isSafeInteger(data.name_limit)
    && Array.isArray(data.profiles) && data.profiles[0]?.id === '__default'
    && data.profiles.every(row => typeof row.id === 'string' && typeof row.name === 'string'
      && typeof row.matches === 'boolean' && typeof row.active === 'boolean' && typeof row.updated_at === 'string');
}

function validDetail(data: ProfileDetail, id: string) {
  const valid = (v: unknown) => Number.isSafeInteger(v) || typeof v === 'string';
  return data.id === id && typeof data.name === 'string' && typeof data.revision === 'string'
    && Number.isSafeInteger(data.skipped) && Object.entries(data.values)
      .every(([key, value]) => valid(value) && valid(data.current[key]));
}

class RevisionConflict extends Error {}

function failure(error: unknown, write: boolean): Failure {
  if (error instanceof RevisionConflict) return 'conflict';
  if (error instanceof HttpError) {
    if (error.status === 409 || error.status === 404) return 'conflict';
    if (error.status === 400) return 'invalid';
    if (error.status === 403) return 'failed';
  }
  return write ? 'unknown' : 'failed';
}

export type ProfileTools = ReturnType<typeof createProfileTools>;

export function createProfileTools(
  features: () => Capabilities | undefined, snapshot: () => SettingsSnapshot | undefined,
  sync: (signal: AbortSignal, options: typeof profileRequest) => Promise<SettingsSnapshot>,
  trackBatch: TrackBatch,
) {
  let session: object | undefined;
  let line: Promise<unknown> = Promise.resolve();
  let waiting = 0;
  const [busy, setBusy] = createSignal(false);
  const [index, setIndex] = createSignal<ProfileIndex>();
  const [detail, setDetail] = createSignal<ProfileDetail>();
  const [error, setError] = createSignal<Failure>();
  const [result, setResult] = createSignal<ApplyResult>();
  const enabled = createMemo(() => !!snapshot() && supportsFeature(features(), 'setting_profiles')
    && supportsFeature(features(), 'preview_setting_profile'));
  let pending: AbortController | undefined;
  let unsent: { id: string; values: Values; saved: Promise<boolean> } | undefined;

  function clear() {
    setDetail(undefined);
    setResult(undefined);
    setError(undefined);
  }

  function close() {
    session = undefined;
    pending?.abort();
    waiting = 0;
    unsent = undefined;
    setBusy(false);
    setIndex(undefined);
    clear();
  }
  createEffect(enabled, available => { if (!available) close(); });

  // Requests take turns, so an edit made during a read is saved right after it.
  function run(task: (signal: AbortSignal) => Promise<void>, write = false, timeoutMs = profileRequest.timeoutMs) {
    const visit = session;
    if (!visit) return Promise.resolve(false);
    waiting++;
    setBusy(true);
    const turn = line.then(async () => {
      if (visit !== session) return false;
      const controller = pending = new AbortController();
      // One budget covers the change and all the reads needed to verify it.
      const timer = setTimeout(() => controller.abort(new HttpError('timeout')), timeoutMs);
      setError(undefined);
      try {
        await task(controller.signal);
        return visit === session;
      } catch (err) {
        if (visit === session) setError(failure(err, write));
        return false;
      } finally {
        clearTimeout(timer);
        if (visit === session && !--waiting) setBusy(false);
      }
    });
    line = turn;
    return turn;
  }

  async function list(signal: AbortSignal, change?: ProfileMutation) {
    const options = { signal, ...profileRequest };
    const data = change ? await apiJson('post', listPath, { ...options, body: change })
      : await apiJson('get', listPath, options);
    signal.throwIfAborted();
    if (!validIndex(data)) throw new Error('Invalid profile index');
    if (!supportsFeature(features(), 'manage_setting_profile') || !supportsFeature(features(), 'apply_setting_profile'))
      data.can_manage = false;
    setIndex(data);
    return data;
  }

  async function readDetail(signal: AbortSignal, id: string, revision: string) {
    const data = await apiJson('get', detailPath, { signal, path: { id }, ...profileRequest });
    signal.throwIfAborted();
    if (!validDetail(data, id)) throw new Error('Invalid profile');
    if (data.revision !== revision) throw new RevisionConflict();
    setDetail(data);
    return data;
  }

  /** The new list, or nothing if it could not be read. */
  async function refresh() {
    const recover = !!error();
    let data: ProfileIndex | undefined;
    const done = await run(async signal => {
      clear();
      if (recover) await sync(signal, profileRequest);
      data = await list(signal);
    });
    return done ? data : undefined;
  }

  return {
    enabled, close, busy, error, result, index, detail, clear, refresh, clearResult: () => setResult(undefined),
    show() {
      if (!enabled() || session) return;
      session = {};
      void refresh();
    },
    preview(id: string) {
      return run(async signal => {
        const current = index();
        if (!current) throw new Error('No profiles');
        clear();
        await readDetail(signal, id, current.revision);
      });
    },
    /** Values changed while one save is on its way are saved together. */
    edit(id: string, name: string, value: Value) {
      if (unsent?.id === id) {
        unsent.values[name] = value;
        return unsent.saved;
      }
      const batch = { id, values: { [name]: value } as Values, saved: Promise.resolve(false) };
      unsent = batch;
      batch.saved = run(async signal => {
        if (unsent === batch) unsent = undefined;
        const current = index();
        if (!current?.can_manage) throw new Error('Profiles are read only');
        const { values } = batch;
        const { revision } = await list(signal, { action: 'edit', id, values, expected_revision: current.revision });
        await readDetail(signal, id, revision);
        await sync(signal, profileRequest).catch(() => undefined);
      }, true);
      return batch.saved;
    },
    async mutate(change: Change) {
      const current = index();
      if (!current?.can_manage) return false;
      return run(async signal => {
        await list(signal, { ...change, expected_revision: current.revision });
        // The page shows which profile is in use. An old name there is not a failed change.
        await sync(signal, profileRequest).catch(() => undefined);
      }, true);
    },
    /** Without differences there is nothing to write. The profile only becomes the one in use. */
    async apply(keys: string[]) {
      const before = detail();
      if (!before || !index()?.can_manage || error() || result()?.incomplete) return;
      let confirmed: ApplyResult | undefined;
      const done = await run(async signal => {
        // Never replay a request. An error can arrive after one or more keys were saved.
        let outcome: ApplyResult;
        try {
          const body = { id: before.id, keys, expected_revision: before.revision };
          const write = batchResult(apiJson('post', applyPath, { body, ...batchRequest }), keys, true);
          trackBatch(write, signal);
          outcome = await write;
        } finally {
          await sync(signal, profileRequest);
        }
        const current = await list(signal);
        const after = await readDetail(signal, before.id, current.revision);
        if (outcome.applied.some(key => after.current[key] !== before.values[key])) outcome.incomplete = true;
        setResult(outcome);
        if (outcome.incomplete) setError('unknown');
        else confirmed = outcome;
      }, true, batchRequest.timeoutMs);
      return done ? confirmed : undefined;
    },
  };
}
