import { createEffect, createMemo, createSignal } from 'solid-js';
import {
  supportsFeature, type ApiError, type ApplyProfile, type ApplyResult, type Capabilities, type paths,
  type ProfileDetail, type ProfileIndex, type ProfileMutation, type SettingsSnapshot,
} from '@carrot/protocol';

const listPath = '/api/v1/settings/profiles' satisfies keyof paths;
const detailPath = '/api/v1/settings/profiles/{id}' satisfies keyof paths;
const applyPath = '/api/v1/settings/profiles/apply' satisfies keyof paths;
type Failure = 'invalid' | 'conflict' | 'failed' | 'unknown';
type Change = Omit<ProfileMutation, 'expected_revision'>;

function validIndex(data: ProfileIndex) {
  return typeof data.revision === 'string' && data.revision.length > 0 && typeof data.can_manage === 'boolean'
    && Number.isSafeInteger(data.limit) && Number.isSafeInteger(data.name_limit)
    && Array.isArray(data.profiles) && data.profiles[0]?.id === '__default'
    && data.profiles.every(row => typeof row.id === 'string' && typeof row.name === 'string'
      && typeof row.matches === 'boolean' && typeof row.updated_at === 'string');
}

function validDetail(data: ProfileDetail, id: string) {
  const valid = (v: unknown) => Number.isSafeInteger(v) || typeof v === 'string';
  return data.id === id && typeof data.name === 'string' && typeof data.revision === 'string'
    && Number.isSafeInteger(data.skipped) && Object.entries(data.values)
      .every(([key, value]) => valid(value) && valid(data.current[key]));
}

function validResult(result: ApplyResult, keys: string[]) {
  if (!Array.isArray(result.applied) || !Array.isArray(result.failed)
    || typeof result.incomplete !== 'boolean') return false;
  const reported = [...result.applied, ...result.failed];
  return new Set(reported).size === reported.length && reported.every(key => keys.includes(key))
    && (result.incomplete || reported.length === keys.length);
}

class RequestError extends Error {
  constructor(readonly reason: Failure) { super(reason); }
}

async function request(path: string, signal: AbortSignal, body?: ProfileMutation | ApplyProfile) {
  const response = await fetch(new URL(path, location.origin), {
    method: body ? 'POST' : 'GET', mode: 'same-origin', credentials: 'omit', cache: 'no-store',
    redirect: 'error', referrerPolicy: 'no-referrer', signal,
    headers: body ? { 'Content-Type': 'application/json' } : undefined, body: JSON.stringify(body),
  });
  if (response.ok) return response.json();
  if (response.status === 500 && path === applyPath) {
    const problem: ApiError = await response.json();
    if (problem.code === 'PARTIAL_FAILURE' && problem.result) return problem.result;
  }
  throw new RequestError(response.status === 409 || response.status === 404 ? 'conflict'
    : response.status === 400 ? 'invalid' : response.status === 403 || !body ? 'failed' : 'unknown');
}

export type ProfileTools = ReturnType<typeof createProfileTools>;

export function createProfileTools(
  features: () => Capabilities | undefined, snapshot: () => SettingsSnapshot | undefined,
  sync: (signal: AbortSignal) => Promise<SettingsSnapshot>,
) {
  const [opened, setOpened] = createSignal(false);
  const [busy, setBusy] = createSignal(false);
  const [index, setIndex] = createSignal<ProfileIndex>();
  const [detail, setDetail] = createSignal<ProfileDetail>();
  const [error, setError] = createSignal<Failure>();
  const [result, setResult] = createSignal<ApplyResult>();
  const enabled = createMemo(() => !!snapshot() && supportsFeature(features(), 'setting_profiles')
    && supportsFeature(features(), 'preview_setting_profile'));
  let pending: AbortController | undefined;

  function clear() {
    setDetail(undefined);
    setResult(undefined);
    setError(undefined);
  }

  function close() {
    pending?.abort();
    pending = undefined;
    setBusy(false);
    setOpened(false);
    setIndex(undefined);
    clear();
  }
  createEffect(enabled, available => { if (!available) close(); });

  async function run(task: (signal: AbortSignal) => Promise<void>, write = false) {
    if (!opened() || pending) return false;
    const controller = pending = new AbortController();
    const timer = setTimeout(() => controller.abort(), 8000);
    setBusy(true);
    setError(undefined);
    try {
      await task(controller.signal);
      return controller === pending;
    } catch (err) {
      if (controller === pending) setError(err instanceof RequestError ? err.reason : write ? 'unknown' : 'failed');
      return false;
    } finally {
      clearTimeout(timer);
      if (pending === controller) {
        pending = undefined;
        setBusy(false);
      }
    }
  }

  async function list(signal: AbortSignal, change?: ProfileMutation) {
    const data: ProfileIndex = await request(listPath, signal, change);
    signal.throwIfAborted();
    if (!validIndex(data)) throw new Error('Invalid profile index');
    if (!supportsFeature(features(), 'manage_setting_profile') || !supportsFeature(features(), 'apply_setting_profile'))
      data.can_manage = false;
    setIndex(data);
    return data;
  }

  async function readDetail(signal: AbortSignal, id: string, revision: string) {
    const data: ProfileDetail = await request(detailPath.replace('{id}', encodeURIComponent(id)), signal);
    signal.throwIfAborted();
    if (!validDetail(data, id)) throw new Error('Invalid profile');
    if (data.revision !== revision) throw new RequestError('conflict');
    setDetail(data);
    return data;
  }

  async function refresh() {
    const recover = !!error();
    await run(async signal => {
      clear();
      if (recover) await sync(signal);
      await list(signal);
    });
  }

  createEffect(opened, visible => { if (visible) void refresh(); });

  return {
    enabled, opened, close, busy, error, result, index, detail, clear, refresh,
    show() {
      if (!enabled() || opened()) return;
      setOpened(true);
    },
    async preview(id: string) {
      const current = index();
      if (!current) return false;
      return run(async signal => {
        clear();
        await readDetail(signal, id, current.revision);
      });
    },
    async mutate(change: Change) {
      const current = index();
      if (!current?.can_manage) return false;
      return run(async signal => {
        await list(signal, { ...change, expected_revision: current.revision });
      }, true);
    },
    async apply(keys: string[]) {
      const before = detail();
      if (!before || !index()?.can_manage || !keys.length || error() || result()?.incomplete) return;
      await run(async signal => {
        // Never replay a request. An error can arrive after one or more keys were saved.
        let outcome: ApplyResult;
        try {
          outcome = await request(applyPath, signal, { id: before.id, keys, expected_revision: before.revision });
        } finally {
          await sync(signal);
        }
        if (!validResult(outcome, keys)) throw new Error('Invalid profile receipt');
        const current = await list(signal);
        const after = await readDetail(signal, before.id, current.revision);
        if (outcome.applied.some(key => after.current[key] !== before.values[key])) outcome.incomplete = true;
        setResult(outcome);
        if (outcome.incomplete) setError('unknown');
      }, true);
    },
  };
}
