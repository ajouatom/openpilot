import { createEffect, createSignal } from 'solid-js';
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

// The owner stream remains attached while the dialog is closed. Leaving the
// terminal detaches the stream without ending a session or replaying decisions.
export function createOwner(enabled: () => boolean) {
  const [state, setState] = createSignal<State>('connecting');
  const [active, setActive] = createSignal<Active>();
  const [error, setError] = createSignal<SupportError>();
  const [busy, setBusy] = createSignal(false);
  const [elapsed, setElapsed] = createSignal(0);
  let socket: WebSocket | undefined;
  let request: SupportOwnerCommand | undefined;
  let received = 0;
  let tick: number | undefined;
  let watchdog: number | undefined;

  function finish() {
    clearTimeout(watchdog);
    request = undefined;
    setBusy(false);
  }

  function disconnect() {
    finish();
    clearInterval(tick);
    const previous = socket;
    socket = undefined;
    previous?.close();
    setState('disconnected');
    setActive(undefined);
  }

  function update(event: SupportOwnerEvent) {
    if (event?.type === 'error') {
      finish();
      setError(event.code);
      if (state() === 'connecting') disconnect();
      return;
    }
    if (event?.type === 'idle') {
      finish();
      clearInterval(tick);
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
    const pin = event.pin ?? (previous?.session_id === event.session_id ? previous.pin : undefined);
    setActive({ ...event, pin });
    setState('active');
    setError(undefined);
    received = Date.now();
    setElapsed(0);
    clearInterval(tick);
    tick = window.setInterval(() => setElapsed(Math.floor((Date.now() - received) / 1000)), 1000);
  }

  function connect() {
    if (!enabled() || socket) return;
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
      if (state() !== 'idle') return;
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

  createEffect(enabled, available => {
    if (available) connect();
    return disconnect;
  });

  return { state, active, error, busy, connect, send, left: (seconds: number) => Math.max(0, seconds - elapsed()) };
}

export type Owner = ReturnType<typeof createOwner>;
