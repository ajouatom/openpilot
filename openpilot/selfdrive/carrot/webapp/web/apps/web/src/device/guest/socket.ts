import { createSignal, onCleanup } from 'solid-js';
import type { SupportClose, SupportError, SupportGuestCommand, SupportGuestEvent, SupportOutcome, SupportRequest } from '@carrot/protocol';
import { createDraft } from '../terminal/draft';

type GuestEvent<T extends SupportGuestEvent['type']> = Extract<SupportGuestEvent, { type: T }>;
type Closed = SupportClose | 'disconnected' | 'left' | 'invalidLink';
/** The owner's terminal as it reaches this page. */
export type Screen = {
  clear(cols: number, rows: number): void;
  resize(cols: number, rows: number): void;
  output(data: Uint8Array): void;
};
const responseTimeout = 15_000;
const hostIdle = 2200;
/** Escaped, this many letters still fit one message. */
const inputLimit = 4096;
const count = (value: unknown) => typeof value === 'number' && Number.isSafeInteger(value) && value >= 0;
const size = (cols: number, rows: number) => Number.isInteger(cols) && Number.isInteger(rows)
  && cols >= 20 && cols <= 400 && rows >= 8 && rows <= 200;

// No device bootstrap, stored credentials, or reconnect. A new visit always needs a PIN.
export function createGuest() {
  const id = !location.search && !location.hash && /^\/support\/terminal\/([a-f0-9]{32})$/.exec(location.pathname)?.[1];
  const [closed, setClosed] = createSignal<Closed | undefined>(id ? undefined : 'invalidLink');
  const [joining, setJoining] = createSignal(false);
  const [error, setError] = createSignal<SupportError>();
  const [session, setSession] = createSignal<GuestEvent<'ready'>>();
  const [tries, setTries] = createSignal(0);
  /** Requests the server has not answered yet, and those that wait for the owner. */
  const [sending, setSending] = createSignal(0);
  const [pending, setPending] = createSignal<readonly { id: string; until: number }[]>([]);
  const [host, setHost] = createSignal('');
  const [result, setResult] = createSignal<SupportOutcome>();
  const [now, setNow] = createSignal(Date.now());
  let socket: WebSocket | undefined;
  let clock: number | undefined;
  let timeout: number | undefined;
  let hiding: number | undefined;
  let end = 0;
  const draft = createDraft(text => { if (session()) send({ type: 'typing', text }); });
  let screen: Screen | undefined;
  let early: ((screen: Screen) => void)[] = [];

  function release() {
    clearInterval(clock);
    clearTimeout(timeout);
    clearTimeout(hiding);
    draft.stop();
    const current = socket;
    socket = undefined;
    current?.close();
  }
  function finish(reason: Closed) {
    release();
    setClosed(reason);
    setSession(undefined);
    setPending([]);
    setSending(0);
    setHost('');
    setJoining(false);
    if (reason !== 'disconnected' || error() !== 'unavailable') setError(undefined);
  }
  function tick() {
    const time = Date.now();
    if (time >= end) return finish('expired');
    setNow(time);
  }
  function lost() { finish('disconnected'); }
  function expectReply() {
    clearTimeout(timeout);
    timeout = window.setTimeout(lost, responseTimeout);
  }
  /** Every request ends with an answer, a waiting one after its approval time at the latest. */
  function answered(id?: string) {
    if (id && pending().some(item => item.id === id)) setPending(items => items.filter(item => item.id !== id));
    else setSending(count => Math.max(0, count - 1));
    watch();
  }
  function watch() {
    clearTimeout(timeout);
    const last = sending() ? Date.now() : Math.max(0, ...pending().map(item => item.until));
    if (last) timeout = window.setTimeout(lost, last - Date.now() + responseTimeout);
  }
  function send(command: SupportGuestCommand) {
    if (socket?.readyState !== WebSocket.OPEN) return lost();
    socket.send(JSON.stringify(command));
  }
  function draw(run: (screen: Screen) => void) {
    if (screen) run(screen);
    else early.push(run);
  }

  function receive(event: SupportGuestEvent) {
    switch (event?.type) {
      case 'closed':
        return event.reason === 'expired' || event.reason === 'stopped' ? finish(event.reason) : lost();
      case 'error':
        if (!['invalid', 'conflict', 'busy', 'forbidden', 'unavailable'].includes(event.code)) return lost();
        clearTimeout(timeout);
        setJoining(false);
        setTries(0);
        setError(event.code);
        if (session()) answered();
        return;
      case 'denied':
        if (!joining() || !count(event.remaining)) return lost();
        clearTimeout(timeout);
        setJoining(false);
        setTries(event.remaining);
        setError('forbidden');
        return;
      case 'typing':
        if (!session() || typeof event.text !== 'string') return lost();
        setHost(event.text);
        clearTimeout(hiding);
        hiding = window.setTimeout(() => setHost(''), hostIdle);
        return;
      case 'ready':
        if ((!joining() && !session()) || !count(event.expires_in) || typeof event.control_granted !== 'boolean'
          || typeof event.owner_present !== 'boolean' || !['approve_each', 'allow_all'].includes(event.permission_mode)) return lost();
        if (!session()) {
          clearTimeout(timeout);
          clock = window.setInterval(tick, 1000);
        }
        end = Date.now() + event.expires_in * 1000;
        setSession(event);
        setError(undefined);
        setJoining(false);
        return tick();
      case 'screen':
      case 'resize': {
        const { type, cols, rows } = event;
        if (!session() || !size(cols, rows)) return lost();
        return draw(target => type === 'screen' ? target.clear(cols, rows) : target.resize(cols, rows));
      }
      case 'pending':
        if (!sending() || !event.request_id || !count(event.expires_in)) return lost();
        setSending(count => count - 1);
        setPending(items => [...items, { id: event.request_id, until: Date.now() + event.expires_in * 1000 }]);
        watch();
        return tick();
      case 'result':
        if (!session() || (!sending() && !pending().some(item => item.id === event.request_id))
          || !['approved', 'rejected', 'expired', 'failed'].includes(event.outcome)) return lost();
        answered(event.request_id);
        setResult(event.outcome);
        return;
      default: lost();
    }
  }

  function join(pin: string) {
    if (!id || closed() || joining() || session() || !/^[0-9]{6}$/.test(pin)) return;
    setError(undefined);
    setJoining(true);
    expectReply();
    if (socket) return send({ type: 'auth', pin });
    const url = new URL('/ws/support_terminal/' + id, location.origin);
    url.protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
    try { socket = new WebSocket(url); } catch { return lost(); }
    const current = socket;
    current.binaryType = 'arraybuffer';
    current.onopen = () => {
      current.onopen = null;
      if (current === socket) send({ type: 'auth', pin });
      pin = '';
    };
    current.onerror = current.onclose = () => { if (current === socket) lost(); };
    current.onmessage = ({ data }) => {
      if (current !== socket) return;
      if (data instanceof ArrayBuffer) {
        if (!session()) return lost();
        return draw(target => target.output(new Uint8Array(data)));
      }
      let event: SupportGuestEvent;
      try { event = JSON.parse(data); } catch { return lost(); }
      receive(event);
    };
  }

  function request(value: SupportRequest) {
    const current = session();
    if (!current?.control_granted || !current.owner_present) return;
    setError(undefined);
    setResult(undefined);
    setSending(count => count + 1);
    watch();
    send({ type: 'request', request: value });
  }

  /** Keystrokes. Only a session that allows everything takes them. */
  function input(text: string) {
    if (error()) setError(undefined);
    draft.type(text);
    for (let from = 0; from < text.length;) {
      let to = Math.min(text.length, from + inputLimit);
      // Never split one letter over two messages.
      if (to < text.length && /[\ud800-\udbff]/.test(text[to - 1]!)) to--;
      send({ type: 'input', data: text.slice(from, to) });
      from = to;
    }
  }

  function show(target: Screen) {
    screen = target;
    const waiting = early;
    early = [];
    waiting.forEach(run => run(target));
    return () => { screen = undefined; };
  }

  const leave = () => finish('left');
  /** Ends the session for everyone. The server answers with its end. */
  const stop = () => send({ type: 'stop' });
  window.addEventListener('pagehide', leave);
  onCleanup(() => {
    window.removeEventListener('pagehide', leave);
    release();
  });
  const remaining = (until: number) => Math.max(0, Math.ceil((until - now()) / 1000));
  return { closed, joining, error, tries, session, sending, pending, result, host, join, request, input, show, lost, leave, stop,
    /** A line before it is asked for. */
    draft: draft.show,
    duration: () => remaining(end), approvalTime: () => remaining(Math.min(...pending().map(item => item.until))) };
}

export type Guest = ReturnType<typeof createGuest>;
