import { createSignal, onCleanup } from 'solid-js';
import type { SupportAction, SupportClose, SupportError, SupportGuestCommand, SupportGuestEvent } from '@carrot/protocol';

type GuestEvent<T extends SupportGuestEvent['type']> = Extract<SupportGuestEvent, { type: T }>;
type Closed = SupportClose | 'disconnected' | 'left' | 'invalidLink';
const responseTimeout = 10_000;
const count = (value: unknown) => typeof value === 'number' && Number.isSafeInteger(value) && value >= 0;

// No device bootstrap, stored credentials, or reconnect. A new visit always needs a PIN.
export function createGuest() {
  const id = !location.search && !location.hash && /^\/support\/terminal\/([a-f0-9]{32})$/.exec(location.pathname)?.[1];
  const [closed, setClosed] = createSignal<Closed | undefined>(id ? undefined : 'invalidLink');
  const [joining, setJoining] = createSignal(false);
  const [error, setError] = createSignal<SupportError>();
  const [session, setSession] = createSignal<GuestEvent<'ready'>>();
  const [sending, setSending] = createSignal<SupportAction>();
  const [pending, setPending] = createSignal<GuestEvent<'pending'>>();
  const [result, setResult] = createSignal<GuestEvent<'result'>>();
  const [now, setNow] = createSignal(Date.now());
  let socket: WebSocket | undefined;
  let clock: number | undefined;
  let timeout: number | undefined;
  let end = 0;
  let deadline = 0;

  function release() {
    clearInterval(clock);
    clearTimeout(timeout);
    const current = socket;
    socket = undefined;
    current?.close();
  }
  function finish(reason: Closed) {
    release();
    setClosed(reason);
    setSession(undefined);
    setPending(undefined);
    setResult(undefined);
    setSending(undefined);
    setJoining(false);
    if (reason !== 'disconnected' || error() !== 'unavailable') setError(undefined);
  }
  function tick() {
    const time = Date.now();
    if (time >= end) return finish('expired');
    setNow(time);
  }
  function lost() { finish('disconnected'); }
  function expectReply(wait = 0) {
    clearTimeout(timeout);
    timeout = window.setTimeout(lost, wait + responseTimeout);
  }
  function send(command: SupportGuestCommand) {
    if (socket?.readyState !== WebSocket.OPEN) return lost();
    expectReply();
    socket.send(JSON.stringify(command));
  }

  function receive(event: SupportGuestEvent) {
    switch (event?.type) {
      case 'closed':
        return event.reason === 'expired' || event.reason === 'stopped' ? finish(event.reason) : lost();
      case 'error':
        if (!['invalid', 'conflict', 'busy', 'forbidden', 'unavailable'].includes(event.code)) return lost();
        clearTimeout(timeout);
        setJoining(false);
        setSending(undefined);
        setPending(undefined);
        setError(event.code);
        return;
      case 'ready':
        if ((!joining() && !session()) || !count(event.expires_in) || typeof event.control_granted !== 'boolean'
          || !['approve_each', 'allow_all'].includes(event.permission_mode)) return lost();
        if (!session()) {
          clearTimeout(timeout);
          clock = window.setInterval(tick, 1000);
        }
        end = Date.now() + event.expires_in * 1000;
        setSession(event);
        setError(undefined);
        setJoining(false);
        return tick();
      case 'pending':
        if (session()?.permission_mode !== 'approve_each' || !sending() || event.action !== sending()
          || !event.request_id || !count(event.expires_in)) return lost();
        deadline = Date.now() + event.expires_in * 1000;
        // Keep the controls locked until the server resolves this request.
        expectReply(event.expires_in * 1000);
        setSending(undefined);
        setPending(event);
        return tick();
      case 'result': {
        const waiting = pending();
        if (!session() || (!waiting && (!sending() || session()?.permission_mode !== 'allow_all'))
          || !event.request_id || event.action !== (waiting?.action ?? sending())
          || (waiting && waiting.request_id !== event.request_id)
          || !['approved', 'rejected', 'expired'].includes(event.outcome)) return lost();
        const reading = event.terminal;
        if (event.outcome === 'approved' && (event.action === 'status'
          ? typeof reading?.alive !== 'boolean' || !count(reading.clients)
          : !count(reading?.cols) || !count(reading?.rows))) return lost();
        clearTimeout(timeout);
        setSending(undefined);
        setPending(undefined);
        setResult(event);
        return;
      }
      default: lost();
    }
  }

  function join(pin: string) {
    if (!id || closed() || joining() || session() || !/^[0-9]{6}$/.test(pin)) return;
    setError(undefined);
    setJoining(true);
    if (socket) return send({ type: 'auth', pin });
    const url = new URL('/ws/support_terminal/' + id, location.origin);
    url.protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
    try { socket = new WebSocket(url); } catch { return lost(); }
    const current = socket;
    expectReply();
    current.onopen = () => {
      current.onopen = null;
      if (current === socket) send({ type: 'auth', pin });
      pin = '';
    };
    current.onerror = current.onclose = () => { if (current === socket) lost(); };
    current.onmessage = ({ data }) => {
      if (current !== socket) return;
      let event: SupportGuestEvent;
      try { event = JSON.parse(data); } catch { return lost(); }
      receive(event);
    };
  }

  function request(action: SupportAction) {
    if (!session()?.control_granted || sending() || pending()) return;
    if (Date.now() >= end) return finish('expired');
    setError(undefined);
    setResult(undefined);
    setSending(action);
    send({ type: 'request', action });
  }

  const leave = () => finish('left');
  window.addEventListener('pagehide', leave);
  onCleanup(() => {
    window.removeEventListener('pagehide', leave);
    release();
  });
  const remaining = (until: number) => Math.max(0, Math.ceil((until - now()) / 1000));
  return { closed, joining, error, session, sending, pending, result, join, request, leave,
    duration: () => remaining(end), approvalTime: () => remaining(deadline) };
}
