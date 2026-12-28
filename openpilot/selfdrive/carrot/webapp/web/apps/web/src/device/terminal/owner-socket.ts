import { createEffect, createMemo, createSignal } from 'solid-js';
import type { PreferencesSource } from '@carrot/device-entry';
import type { SupportError, SupportOwnerCommand, SupportOwnerEvent, SupportStep, WebPreferences } from '@carrot/protocol';
import { supportOptions } from '@/entities/terminal/options';
import { createDraft } from './draft';

type Active = Extract<SupportOwnerEvent, { type: 'active' }>;
type Starting = Extract<SupportOwnerEvent, { type: 'starting' }>;
type State = 'connecting' | 'disconnected' | 'idle' | 'starting' | 'active';

function validActive(event: Active) {
  return typeof event.session_id === 'string' && !!event.session_id
    && typeof event.guest_url === 'string' && typeof event.note === 'string'
    && typeof event.pin === 'string' && typeof event.notice === 'string'
    && (event.permission_mode === 'approve_each' || event.permission_mode === 'allow_all')
    && Number.isInteger(event.guest_count) && Number.isInteger(event.expires_in)
    && Array.isArray(event.pending) && event.pending.every(item =>
      typeof item?.request_id === 'string' && !!item.request_id && Number.isInteger(item.expires_in)
      && (item.request?.kind === 'key' || (item.request?.kind === 'run' && typeof item.request.command === 'string')));
}

/** What a guest wants to run, as the owner reads it. */
export function requested(item: Active['pending'][number]) {
  const { request } = item;
  return request.kind === 'run' ? request.command : request.key === 'ctrl_c' ? 'Ctrl+C' : 'clear';
}

// This tab may need a fresh snapshot after reload. Never persist the room,
// guest address, PIN or a command. A hint alone cannot start a session.
const hint = 'carrot.support.check';
function needsCheck() {
  try { return sessionStorage.getItem(hint) === '1'; } catch { return false; }
}

type Choices = Pick<WebPreferences, 'support_permission_mode' | 'support_ttl_seconds' | 'support_command_timeout_seconds'>;
const offered: Record<keyof Choices, readonly string[]> = {
  support_permission_mode: ['approve_each', 'allow_all'],
  support_ttl_seconds: supportOptions.minutes.map(n => String(n * 60)),
  support_command_timeout_seconds: supportOptions.seconds.map(String),
};

/** The next session starts from the choices for the last one. The device keeps them. */
function createChoices(source: Pick<PreferencesSource, 'data' | 'saveFields'>) {
  const [changed, setChanged] = createSignal<Partial<Choices>>({});
  const value = <K extends keyof Choices>(key: K, initial: Choices[K]): Choices[K] => {
    const stored = source.data()?.[key];
    return changed()[key] ?? (stored && offered[key].includes(stored) ? stored : initial);
  };
  return {
    mode: () => value('support_permission_mode', 'approve_each'),
    duration: () => value('support_ttl_seconds', '1800'),
    timeout: () => value('support_command_timeout_seconds', '30'),
    choose(key: keyof Choices, next: string) {
      if (offered[key].includes(next)) setChanged(before => ({ ...before, [key]: next }));
    },
    save() {
      const fields = changed();
      const stored = source.data();
      if (Object.entries(fields).some(([key, next]) => stored?.[key as keyof Choices] !== next)) void source.saveFields(fields);
    },
  };
}

export function createOwner(enabled: () => boolean, terminal: () => boolean, preferences: Parameters<typeof createChoices>[0]) {
  const [watching, setWatching] = createSignal(needsCheck());
  const attached = createMemo(() => enabled() && (terminal() || watching()));
  const [state, setState] = createSignal<State>('connecting');
  const [active, setActive] = createSignal<Active>();
  const [starting, setStarting] = createSignal<Starting>();
  const [failed, setFailed] = createSignal<SupportStep>();
  const [typing, setTyping] = createSignal('');
  const [error, setError] = createSignal<SupportError>();
  const [busy, setBusy] = createSignal(false);
  let socket: WebSocket | undefined;
  let request: SupportOwnerCommand | undefined;
  let received = 0;
  let watchdog: number | undefined;
  const draft = createDraft(text => {
    if (socket?.readyState === WebSocket.OPEN) socket.send(JSON.stringify({ type: 'typing', text } satisfies SupportOwnerCommand));
  });

  function remember(value: boolean) {
    if (watching() === value) return;
    setWatching(value);
    try {
      if (value) sessionStorage.setItem(hint, '1');
      else sessionStorage.removeItem(hint);
    } catch { /* The in-memory stream works without storage. */ }
  }

  function finish() {
    clearTimeout(watchdog);
    request = undefined;
    setBusy(false);
  }

  function disconnect() {
    finish();
    const previous = socket;
    socket = undefined;
    previous?.close();
    setState('disconnected');
    setActive(undefined);
    setStarting(undefined);
    setTyping('');
  }

  function update(event: SupportOwnerEvent) {
    if (event?.type === 'error') {
      if (request?.type === 'start' && !starting() && !active()) remember(false);
      finish();
      setError(event.code);
      if (state() === 'connecting') disconnect();
      return;
    }
    if (event?.type === 'idle') {
      finish();
      remember(false);
      setActive(undefined);
      setStarting(undefined);
      setTyping('');
      setFailed(event.failed ?? undefined);
      setState('idle');
      setError(undefined);
      return;
    }
    if (event?.type === 'typing' && typeof event.text === 'string') {
      setTyping(event.text);
      return;
    }
    if (event?.type === 'starting' && typeof event.session_id === 'string') {
      if (request?.type === 'start') finish();
      remember(true);
      setStarting(event);
      setState('starting');
      setError(undefined);
      return;
    }
    if (event?.type !== 'active' || !validActive(event)) return disconnect();
    const sent = request;
    if (sent?.type === 'start' || (sent && sent.type !== 'typing' && sent.session_id !== event.session_id)
      || (sent?.type === 'decide' && !event.pending.some(item => item.request_id === sent.request_id))) {
      finish();
    }
    remember(true);
    received = Date.now();
    setStarting(undefined);
    setActive(event);
    setState('active');
    setError(undefined);
  }

  function connect() {
    if (!attached() || socket) return;
    setState('connecting');
    setError(undefined);
    const url = new URL('/api/v1/support/stream', location.href);
    url.protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
    let current: WebSocket;
    try { current = new WebSocket(url); } catch { return disconnect(); }
    socket = current;
    watchdog = window.setTimeout(disconnect, 10000);
    current.onclose = current.onerror = () => {
      if (current === socket) disconnect();
    };
    current.onmessage = ({ data }) => {
      if (current !== socket) return;
      let event: SupportOwnerEvent;
      try { event = JSON.parse(data); } catch { return disconnect(); }
      if (state() === 'connecting') clearTimeout(watchdog);
      update(event);
    };
  }

  function send(command: SupportOwnerCommand) {
    if (request || socket?.readyState !== WebSocket.OPEN) return;
    const snapshot = active();
    if (command.type === 'start') {
      if (!terminal() || state() !== 'idle') return;
      remember(true);
    } else {
      if (command.type === 'typing' || command.session_id !== (snapshot ?? starting())?.session_id) return;
      if (command.type === 'decide') {
        if (!snapshot) return;
        const item = snapshot.pending.find(item => item.request_id === command.request_id);
        if (!item || Date.now() - received >= Math.min(item.expires_in, snapshot.expires_in) * 1000) return;
      }
    }
    request = command;
    setBusy(true);
    setError(undefined);
    watchdog = window.setTimeout(disconnect, 10000);
    try { socket.send(JSON.stringify(command)); } catch { disconnect(); }
  }

  // Only the terminal opens an idle owner stream. Keep that same socket for
  // active sessions across menu changes, and detach on stop or page disposal.
  createEffect(attached, available => {
    if (!available) return;
    connect();
    window.addEventListener('pagehide', disconnect);
    window.addEventListener('pageshow', connect);
    window.addEventListener('online', connect);
    return () => {
      window.removeEventListener('pagehide', disconnect);
      window.removeEventListener('pageshow', connect);
      window.removeEventListener('online', connect);
      draft.stop();
      disconnect();
    };
  });
  return {
    state, active, starting, failed, typing, error, busy, connect, send, attached,
    choices: createChoices(preferences),
    /** Keystrokes of this page. A guest who may type as well sees them coming. */
    wrote(data: string) {
      const session = active();
      if (session?.permission_mode === 'allow_all' && session.guest_count) draft.type(data);
    },
    left: (seconds: number, now: number) => Math.max(0, seconds - Math.max(0, Math.floor((now - received) / 1000))),
  };
}

export type Owner = ReturnType<typeof createOwner>;
