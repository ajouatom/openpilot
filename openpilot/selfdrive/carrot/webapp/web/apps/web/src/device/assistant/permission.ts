import { createEffect, createSignal } from 'solid-js';
import { apiJson, HttpError, type AssistantPermissionReply, type AssistantPermissionRequest } from '@carrot/protocol';
import { roleKey, type roles, sessionKey, validToken } from './session';

type Role = typeof roles[number];
type State = 'checking' | 'enabled' | 'disabled' | 'unknown';
type Failure = 'storageError' | 'permissionError' | 'grantError' | 'stationary';

export function createPermission(role: Role, active: () => boolean) {
  const key = roleKey(role);
  const path = `/api/v1/assistant/${role}` as const;
  const [state, setState] = createSignal<State>('checking');
  const [error, setError] = createSignal<Failure>();
  const [confirm, setConfirm] = createSignal(false);
  let owner: string | null = null;
  let request: AbortController | undefined;

  function read() {
    try { return localStorage.getItem(key); } catch { return undefined; }
  }

  function unavailable(reason: Failure) {
    setState('unknown');
    setError(reason);
  }

  function send(body: AssistantPermissionRequest, signal?: AbortSignal): Promise<AssistantPermissionReply> {
    return apiJson('post', path, { body, signal });
  }

  function discard(token: string) {
    // A late grant belongs to this request, never to the replacement in another tab.
    if (read() !== token) void send({ action: 'disable', token }).catch(() => {});
  }

  function save(token: string | null) {
    if (read() !== owner) {
      if (token) discard(token);
      return refresh();
    }
    try {
      if (token) localStorage.setItem(key, token);
      else localStorage.removeItem(key);
    } catch {
      // Don't leave a newly issued grant behind when storage is full.
      if (token) discard(token);
      return unavailable('storageError');
    }
    if (read() !== token) {
      if (token) discard(token);
      return unavailable('storageError');
    }
    owner = token;
    setState(token ? 'enabled' : 'disabled');
  }

  async function run(body: AssistantPermissionRequest) {
    if (!active() || document.hidden || request) return;
    if (read() !== owner) return refresh();
    request = new AbortController();
    const { signal } = request;
    setState('checking');
    setError(undefined);
    try {
      // Let an issued grant come back so we can revoke it after cancellation.
      const result = await send(body, body.action === 'enable' ? undefined : signal);
      if (signal.aborted) {
        if (body.action === 'enable' && result?.status === 'granted' && validToken(result.token)) discard(result.token);
        return;
      }
      if (body.action === 'enable') {
        if (result?.status !== 'granted' || !validToken(result.token)) throw new HttpError('invalid');
        save(result.token);
      } else if (result?.status === 'disabled') {
        save(null);
      } else if (body.action === 'inspect' && result?.status === 'enabled') {
        if (read() !== owner) return refresh();
        setState('enabled');
      } else throw new HttpError('invalid');
    } catch (reason) {
      if (signal.aborted) return;
      if (read() !== owner) return refresh();
      if (body.action !== 'enable') return unavailable('permissionError');
      setState('disabled');
      setError(reason instanceof HttpError && reason.status === 409 ? 'stationary' : 'grantError');
    } finally {
      if (!signal.aborted) request = undefined;
    }
  }

  function stop() {
    request?.abort();
    request = undefined;
    setConfirm(false);
    setState('checking');
    setError(undefined);
  }

  function refresh() {
    stop();
    if (!active() || document.hidden) return;
    const token = read();
    if (token === undefined) return unavailable('storageError');
    owner = token;
    if (validToken(token)) void run({ action: 'inspect', token });
    else if (token !== null) save(null);
    else setState('disabled');
  }

  function toggle(enabled: boolean) {
    if (request || !active() || document.hidden) return;
    if (read() !== owner) return refresh();
    if (enabled && state() === 'disabled') setConfirm(true);
    if (!enabled && owner && state() === 'enabled') void run({ action: 'disable', token: owner });
  }

  function enable() {
    if (!confirm()) return;
    setConfirm(false);
    void run({ action: 'enable', confirmed: true });
  }

  createEffect(active, enabled => {
    if (!enabled) return;
    const changed = (event: StorageEvent) => {
      if (event.key === key || event.key === null || (event.key === sessionKey && !event.newValue)) refresh();
    };
    document.addEventListener('visibilitychange', refresh);
    window.addEventListener('storage', changed);
    refresh();
    return () => {
      document.removeEventListener('visibilitychange', refresh);
      window.removeEventListener('storage', changed);
      stop();
    };
  });

  return { role, state, error, refresh, toggle, confirm, cancel: () => setConfirm(false), enable };
}
