import { createEffect, createMemo, createSignal } from 'solid-js';
import type { SupportError, SupportOwnerCommand, SupportOwnerEvent } from '@carrot/protocol';

type Active = Extract<SupportOwnerEvent, { type: 'active' }>;
type State = 'connecting' | 'disconnected' | 'idle' | 'active';

function validActive(event: Active) {
  return typeof event.session_id === 'string' && !!event.session_id
    && typeof event.guest_url === 'string' && typeof event.note === 'string'
    && (!event.pin || typeof event.pin === 'string')
    && (event.permission_mode === 'approve_each' || event.permission_mode === 'allow_all')
    && Number.isInteger(event.guest_count) && Number.isInteger(event.expires_in)
    && Array.isArray(event.pending) && event.pending.every(item =>
      typeof item?.request_id === 'string' && !!item.request_id && Number.isInteger(item.expires_in)
      && (item.action === 'status' || item.action === 'size'));
}

// This tab may need a fresh snapshot after reload. Never persist the room,
// guest address, PIN or a command. A hint alone cannot start a session.
const hint = 'carrot.support.check';
function needsCheck() {
  try { return sessionStorage.getItem(hint) === '1'; } catch { return false; }
}

export function createOwner(enabled: () => boolean, terminal: () => boolean) {
  const [watching, setWatching] = createSignal(needsCheck());
  const attached = createMemo(() => enabled() && (terminal() || watching()));
  const [state, setState] = createSignal<State>('connecting');
  const [active, setActive] = createSignal<Active>();
  const [error, setError] = createSignal<SupportError>();
  const [busy, setBusy] = createSignal(false);
  let socket: WebSocket | undefined;
  let request: SupportOwnerCommand | undefined;
  let received = 0;
  let watchdog: number | undefined;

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
  }

  function update(event: SupportOwnerEvent) {
    if (event?.type === 'error') {
      if (request?.type === 'start' && !active()) remember(false);
      finish();
      setError(event.code);
      if (state() === 'connecting') disconnect();
      return;
    }
    if (event?.type === 'idle') {
      finish();
      remember(false);
      setActive(undefined);
      setState('idle');
      setError(undefined);
      return;
    }
    if (event?.type !== 'active' || !validActive(event)) return disconnect();
    const previous = active();
    const sent = request;
    if (sent?.type === 'start' || (sent && sent.session_id !== event.session_id)
      || (sent?.type === 'decide' && !event.pending.some(item => item.request_id === sent.request_id))) {
      finish();
    }
    // Only the starting tab receives a PIN. Never carry it into another session.
    const pin = terminal() ? event.pin ?? (previous?.session_id === event.session_id ? previous.pin : undefined) : undefined;
    remember(true);
    received = Date.now();
    setActive({ ...event, pin });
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
      if (!snapshot || command.session_id !== snapshot.session_id) return;
      if (command.type === 'decide') {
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
      disconnect();
    };
  });
  createEffect(terminal, visible => {
    if (!visible && active()?.pin) setActive(previous => previous && { ...previous, pin: undefined });
  });

  return {
    state, active, error, busy, connect, send, attached,
    left: (seconds: number, now: number) => Math.max(0, seconds - Math.max(0, Math.floor((now - received) / 1000))),
  };
}

export type Owner = ReturnType<typeof createOwner>;
