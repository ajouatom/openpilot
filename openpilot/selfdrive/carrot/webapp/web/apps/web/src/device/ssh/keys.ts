import { createEffect, createSignal, onCleanup } from 'solid-js';
import {
  apiJson, HttpError, supportsFeature, type Capabilities, type SshKeyChange,
  type SshFingerprint, type SshKeyPreview, type SshKeyStatus,
} from '@carrot/protocol';

const path = '/api/v1/ssh-keys';
type Busy = 'loading' | 'checking' | 'saving' | 'removing';
type Result = 'saved' | 'unchanged' | 'removed' | 'invalid' | 'missing' | 'empty' | 'conflict' | 'denied'
  | 'limited' | 'github' | 'unavailable' | 'loadError' | 'unknown' | 'incomplete';

export function validName(name: string) {
  return /^[a-zA-Z0-9](?:[a-zA-Z0-9-]{0,37}[a-zA-Z0-9])?$/.test(name);
}

function validKeys(value: { key_count: number; fingerprints: SshFingerprint[] }) {
  return Array.isArray(value?.fingerprints) && value.fingerprints.length === value.key_count
    && value.fingerprints.every(key => key && /^[\w.@-]+$/.test(key.kind)
      && /^SHA256:[A-Za-z0-9+/]{43}$/.test(key.fingerprint));
}

function validStatus(value: SshKeyStatus) {
  return validKeys(value) && typeof value.username === 'string' && typeof value.configured === 'boolean'
    && typeof value.revision === 'string' && !!value.revision;
}

function failure(error: unknown, fallback: Result): Result {
  switch (error instanceof HttpError ? error.status : undefined) {
    case 400: return 'invalid';
    case 403: return 'denied';
    case 404: return 'missing';
    case 409: return 'conflict';
    case 422: return 'empty';
    case 429: return 'limited';
    case 502: case 504: return 'github';
    case 503: return 'unavailable';
    default: return fallback;
  }
}

export function createKeys(features: () => Capabilities) {
  const supported = () => supportsFeature(features(), 'read_ssh_keys');
  const writable = () => supportsFeature(features(), 'change_ssh_keys');
  const canPreview = () => writable() && supportsFeature(features(), 'preview_ssh_keys');
  const [current, setCurrent] = createSignal<SshKeyStatus>();
  const [candidate, setCandidate] = createSignal<SshKeyPreview>();
  const [name, setName] = createSignal('');
  const [busy, setBusy] = createSignal<Busy>();
  const [result, setResult] = createSignal<Result>();
  let request: AbortController | undefined;

  function begin(action: Busy) {
    request = new AbortController();
    setBusy(action);
    setResult(undefined);
    return request.signal;
  }

  function finish(message?: Result) {
    request = undefined;
    setBusy(undefined);
    setResult(message);
  }

  function edit(value: string) {
    if (request && busy() !== 'checking') return;
    request?.abort();
    setName(value);
    setCandidate(undefined);
    finish();
  }

  async function load(message?: Result) {
    if (request || !supported()) return;
    const signal = begin('loading');
    setCurrent(undefined);
    setCandidate(undefined);
    try {
      const data = await apiJson('get', path, { signal });
      if (signal.aborted) return;
      if (!validStatus(data)) return finish('loadError');
      setCurrent(data);
      if (!name() && validName(data.username)) setName(data.username);
      finish(message);
    } catch (error) {
      if (!signal.aborted) finish(failure(error, 'loadError'));
    }
  }

  async function preview(username: string) {
    if (request || !canPreview() || !current() || !validName(username)) return;
    edit(username);
    const signal = begin('checking');
    try {
      const data = await apiJson('post', '/api/v1/ssh-keys/preview', { signal, timeoutMs: 15000, body: { username } });
      if (signal.aborted) return;
      if (data?.key_count === 0) return finish('empty');
      if (!validKeys(data) || typeof data.digest !== 'string' || !data.digest
        || data.username?.toLowerCase() !== username.toLowerCase()) return finish('incomplete');
      const stored = current();
      if (stored?.configured && stored.username.toLowerCase() === data.username.toLowerCase()
        && stored.key_count === data.key_count
        && stored.fingerprints.every((key, i) => key.fingerprint === data.fingerprints[i]?.fingerprint)) return finish('unchanged');
      setCandidate(data);
      finish();
    } catch (error) {
      if (signal.aborted) return;
      const reason = failure(error, 'github');
      finish(reason);
      if (reason === 'conflict') await load(reason);
    }
  }

  async function check() {
    if (!validName(name())) return request ? undefined : finish('invalid');
    await preview(name());
  }

  async function change(remove: boolean) {
    const stored = current();
    const next = candidate();
    if (!stored || request || !writable()) return;
    let body: SshKeyChange;
    if (remove) {
      if (!stored.configured) return;
      body = { action: 'remove', expected: stored.revision };
    } else {
      if (!canPreview() || !next || next.username.toLowerCase() !== name().toLowerCase()) return;
      body = { action: 'save', expected: stored.revision, username: next.username, digest: next.digest };
    }
    const signal = begin(remove ? 'removing' : 'saving');
    try {
      const data = await apiJson('patch', path, { signal, timeoutMs: 18000, body });
      if (signal.aborted) return;
      if (!validStatus(data) || data.configured === remove || (!remove &&
        (data.username.toLowerCase() !== next?.username.toLowerCase() || data.key_count !== next?.key_count
          || data.fingerprints.some((key, i) => key.fingerprint !== next?.fingerprints[i]?.fingerprint)))) {
        throw new HttpError('invalid');
      }
      setCandidate(undefined);
      setCurrent(data);
      finish(remove ? 'removed' : data.revision === stored.revision ? 'unchanged' : 'saved');
    } catch (error) {
      if (signal.aborted) return;
      setCandidate(undefined);
      const reason = failure(error, 'unknown');
      finish(reason);
      // Reconcile a changed revision or missing receipt. Never replay a mutation.
      if (reason === 'conflict' || reason === 'unknown' || reason === 'unavailable') await load(reason);
    }
  }

  createEffect(() => [supported(), writable(), canPreview()], () => {
    request?.abort();
    finish();
    setCurrent(undefined);
    edit('');
    void load();
  });
  onCleanup(() => request?.abort());
  return { supported, writable, canPreview, current, candidate, busy, result, name, edit, check, preview, change, load };
}
