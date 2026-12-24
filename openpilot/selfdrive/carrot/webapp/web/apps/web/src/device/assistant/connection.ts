import { createEffect, createSignal, onSettled } from 'solid-js';
import { apiJson, HttpError, type AssistantReply, type AssistantRequest } from '@carrot/protocol';
import { clearCredentials, clearSession, disconnectCredentials, restoredToken, sessionKey, storeSession, validToken } from './session';

type State = 'idle' | 'checking' | 'unknown' | 'pending' | 'linked' | 'screen' | 'expired' | 'disconnected';
type Action = 'code' | 'inspect' | 'disconnect';
type Failure = 'codeFailed' | 'checkFailed' | 'disconnectFailed' | 'limited' | 'denied' | 'storageError';
type Code = { value: string; issued: number; deadline: number };

function validDeadline(time: number) {
  return Number.isSafeInteger(time) && time > 0 && Number.isFinite(new Date(time).valueOf());
}

function failure(error: unknown, action: Action): Failure {
  if (error instanceof HttpError && error.status === 429) return 'limited';
  if (error instanceof HttpError && error.status === 403) return 'denied';
  return action === 'inspect' ? 'checkFailed' : action === 'disconnect' ? 'disconnectFailed' : 'codeFailed';
}

export function createConnection(disconnecting: (busy: boolean) => void, lost: () => string | undefined) {
  let saved = restoredToken();
  let token = saved;
  let request: { controller: AbortController; background: boolean } | undefined;
  let poll: number | undefined;
  let expiry: number | undefined;
  const [state, setState] = createSignal<State>(token ? 'checking' : 'idle');
  const [peer, setPeer] = createSignal(location.host);
  const [busy, setBusy] = createSignal<Action>();
  const [error, setError] = createSignal<Failure>();
  const [confirm, setConfirm] = createSignal(false);
  const [code, setCode] = createSignal<Code>();
  const [codeExpired, setCodeExpired] = createSignal(false);

  function resetCode(expired = false) {
    clearTimeout(expiry);
    setCode(undefined);
    setCodeExpired(expired);
  }

  function expireCode() {
    resetCode(true);
    if (!request && !confirm()) void run('inspect', true);
  }

  function stop() {
    request?.controller.abort();
    request = undefined;
    clearTimeout(poll);
    setBusy(undefined);
    setConfirm(false);
    resetCode();
  }

  function restore() {
    stop();
    const current = restoredToken();
    if (current !== saved) token = current;
    saved = current;
    setError(undefined);
    setPeer(location.host);
    setState(token ? 'checking' : 'idle');
    if (token && !document.hidden) void run('inspect');
  }

  function schedule() {
    clearTimeout(poll);
    if (token && !document.hidden) {
      // Read after Solid commits the previous reply, including restored sessions.
      poll = window.setTimeout(() => {
        if (!confirm() && !error() && (state() === 'pending' || code())) void run('inspect', true);
      }, 3000);
    }
  }

  function apply(reply: AssistantReply, action: Action) {
    if (!token) throw new HttpError('invalid');
    const status = reply?.status;
    if (status === 'expired' || (action === 'disconnect' && status === 'disconnected')) {
      clearSession();
      saved = restoredToken();
      token = undefined;
      resetCode();
      setState(status);
      setPeer(location.host);
      return;
    }
    if (action === 'code' && status === 'code' && typeof reply.account_code === 'string'
      && /^[A-F0-9]{20}$/.test(reply.account_code) && validDeadline(reply.expires_at)) {
      const delay = reply.expires_at - Date.now();
      if (delay <= 0) return resetCode(true);
      setCode({ value: reply.account_code, issued: Date.now(), deadline: reply.expires_at });
      expiry = window.setTimeout(expireCode, delay);
      return;
    }
    if (action !== 'inspect' || (status !== 'pending' && status !== 'linked' && status !== 'screen')
      || typeof reply.label !== 'string' || !reply.label.trim() || reply.label.length > 80
      || (status === 'pending' && !validDeadline(reply.expires_at))) throw new HttpError('invalid');
    // Issuing a fresh authorization code does not replace an existing link.
    if (status !== 'pending' && state() !== status) resetCode();
    setPeer(reply.label);
    setState(status);
    storeSession(token, status, status === 'pending' ? reply.expires_at : null);
    saved = restoredToken();
  }

  async function run(action: Action, background = false) {
    if (document.hidden || (action === 'disconnect' && !confirm()) || (!token && action !== 'code')) return;
    if (request && !request.background) return;
    if (action === 'disconnect') {
      setConfirm(false);
      disconnecting(true);
    }
    // Manual actions may supersede an in-flight read, never a mutation.
    request?.controller.abort();
    clearTimeout(poll);
    request = { controller: new AbortController(), background };
    const { signal } = request.controller;
    if (!background) {
      setBusy(action);
      setError(undefined);
    }
    if (action !== 'inspect') resetCode();

    async function send(body: AssistantRequest) {
      if (restoredToken() !== saved) return restore();
      const reply = await apiJson('post', '/api/v1/assistant/connection', { body, signal, timeoutMs: 15000 });
      if (signal.aborted || document.hidden) return;
      if (restoredToken() !== saved) return restore();
      return reply;
    }

    try {
      if (!token) {
        const created = await send({ action: 'create' });
        if (signal.aborted || document.hidden) return;
        if (created?.status !== 'created' || !validToken(created.browser_token)
          || !validDeadline(created.expires_at)) throw new HttpError('invalid');
        token = created.browser_token;
        setState('pending');
        storeSession(token, 'pending', created.expires_at);
        saved = restoredToken();
      }
      const credentials = action === 'disconnect' ? disconnectCredentials() : {};
      if (!credentials) {
        // An unreadable role is not proof that no local grant exists.
        setError('storageError');
        return;
      }
      const result = await send({ action, browser_token: token, ...(Object.keys(credentials).length && { credentials }) });
      if (signal.aborted || document.hidden) return;
      if (!result) throw new HttpError('invalid');
      apply(result, action);
      setError(undefined);
      if (action === 'disconnect' && result.status === 'disconnected') clearCredentials(credentials);
    } catch (reason) {
      if (signal.aborted || document.hidden) return;
      if (action !== 'code') setState('unknown');
      setError(failure(reason, action));
    } finally {
      // The device revokes local permissions before contacting the relay.
      // Even a failed disconnect can invalidate the browser's credentials.
      if (action === 'disconnect') disconnecting(false);
      if (!signal.aborted) {
        request = undefined;
        setBusy(undefined);
        schedule();
      }
    }
  }

  function askDisconnect(open: boolean) {
    setConfirm(open);
    if (open) {
      clearTimeout(poll);
      request?.controller.abort();
      request = undefined;
    } else schedule();
  }

  // A linked page asks nothing by itself. Check again once the relay forgot this browser.
  createEffect(lost, expired => {
    if (expired && expired === token && !confirm()) void run('inspect', true);
  });

  onSettled(() => {
    function visibility() {
      if (document.hidden) stop();
      else restore();
    }
    function changed(event: StorageEvent) {
      if (event.key !== null && event.key !== sessionKey) return;
      if (restoredToken() !== saved) restore();
    }
    document.addEventListener('visibilitychange', visibility);
    window.addEventListener('storage', changed);
    if (token) void run('inspect');
    return () => {
      document.removeEventListener('visibilitychange', visibility);
      window.removeEventListener('storage', changed);
      stop();
    };
  });

  return { state, peer, code, codeExpired, busy, error, confirm, askDisconnect, run };
}
