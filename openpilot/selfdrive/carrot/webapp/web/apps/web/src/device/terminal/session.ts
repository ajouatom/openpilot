import { Terminal } from '@xterm/xterm';
import { FitAddon } from '@xterm/addon-fit';
import type { TerminalKey } from '@/widgets/terminal/presentation';
import { openTerminal } from './socket';
import { writesText } from './typing';
import { attachView, ctrlCode, fitLetters, openView, press } from './view';

export type SessionState = 'connecting' | 'connected' | 'detached' | 'disconnected' | 'ending' | 'exited';
type InputLabels = { input: string; busy: string };

export function mountSession(host: HTMLElement, hint: string, options: {
  labels: () => InputLabels;
  state: (value: SessionState) => void;
  ctrl: (value: boolean) => void;
  path: (value: string) => void;
  typed: (data: string) => void;
}) {
  let terminal: Terminal;
  let fit: FitAddon;
  let socket: ReturnType<typeof openTerminal> | undefined;
  let state: SessionState;
  let ctrl = false;
  const screen = host.parentElement!;
  const style = getComputedStyle(screen);
  const modifier = (active: boolean) => {
    ctrl = active;
    options.ctrl(active);
  };

  function transition(next: SessionState) {
    state = next;
    modifier(false);
    terminal.options.disableStdin = state !== 'connected';
    if (terminal.textarea) terminal.textarea.tabIndex = state === 'connected' ? 0 : -1;
    options.state(next);
  }

  function localize(labels: InputLabels) {
    Terminal.strings.tooMuchOutput = labels.busy;
    terminal.textarea?.setAttribute('aria-label', labels.input);
  }

  // The PTY is shared. Reflect a peer's geometry without replying with our
  // own size until this viewport changes or someone types here.
  function resize() {
    fitLetters(terminal, style);
    const size = fit.proposeDimensions();
    if (!size) return;
    const cols = Math.max(20, Math.min(400, size.cols));
    const rows = Math.max(8, Math.min(200, size.rows));
    if (cols === terminal.cols && rows === terminal.rows) return;
    terminal.resize(cols, rows);
    if (state === 'connected') socket?.resize(cols, rows);
  }

  function disconnect(next: 'detached' | 'disconnected' | 'exited') {
    const active = socket;
    socket = undefined;
    if (next === 'detached') active?.detach();
    else active?.dispose();
    transition(next);
  }

  function connect() {
    socket?.dispose();
    socket = undefined;
    // A fresh parser also drops any outstanding async writes from the
    // previous subscription before the server replays its history.
    terminal?.dispose();
    const current = terminal = openView(host, style, hint);
    fit = new FitAddon();
    current.loadAddon(fit);
    transition('connecting');
    localize(options.labels());
    current.textarea!.addEventListener('focus', resize);
    current.attachCustomKeyEventHandler(event => {
      if (writesText(event)) return false;
      if (event.key === 'Tab' && event.shiftKey) return false;
      if (event.type === 'keydown' && event.key === 'F6') {
        event.preventDefault();
        screen.nextElementSibling?.querySelector<HTMLButtonElement>('button:enabled')?.focus();
        return false;
      }
      return !(event.ctrlKey && event.key === 'c' && current.hasSelection());
    });
    current.onData(data => {
      if (state !== 'connected' || current !== terminal) return;
      const text = ctrl ? ctrlCode(data) : data;
      socket?.send(text);
      options.typed(text);
      if (ctrl) modifier(false);
    });
    current.onBinary(data => {
      if (state === 'connected' && current === terminal) socket?.send(Uint8Array.from(data, char => char.charCodeAt(0)));
    });
    resize();
    let pending = 0;
    const connection = openTerminal({
      ready() {
        if (socket !== connection) return;
        transition('connected');
        resize();
        const active = document.activeElement;
        if (matchMedia('(pointer: fine)').matches && (active === document.body || active?.id === 'main-content')) current.focus();
      },
      resized(cols, rows) {
        if (socket === connection) current.resize(cols, rows);
      },
      moved: options.path,
      output(data) {
        if (socket !== connection) return;
        // Cap the local parser backlog even if a hidden tab stops rendering.
        pending += data.byteLength;
        if (pending > 1024 * 1024) return disconnect('disconnected');
        current.write(data, () => { pending -= data.byteLength; });
      },
      disconnected() { if (socket === connection) disconnect('disconnected'); },
      exited() { if (socket === connection) disconnect('exited'); },
    }, { cols: current.cols, rows: current.rows });
    socket = connection;
  }

  function key(id: TerminalKey) {
    if (state !== 'connected') return;
    if (id === 'detach') return disconnect('detached');
    if (id === 'ctrl' || !document.activeElement?.matches('.system-terminal__key:focus-visible')) terminal.focus();
    if (id === 'ctrl') return modifier(!ctrl);
    modifier(false);
    if (id === 'clear') return terminal.clear();
    press(terminal, id);
  }

  function end() {
    if (state !== 'connected') return;
    transition('ending');
    socket?.end();
  }

  connect();
  const release = attachView(screen, host, style, () => terminal);
  const size = new ResizeObserver(resize);
  size.observe(screen, { box: 'border-box' });
  const leave = () => { if (socket) disconnect('detached'); };
  window.addEventListener('pagehide', leave);

  return {
    connect, key, end, localize,
    dispose() {
      window.removeEventListener('pagehide', leave);
      size.disconnect();
      release();
      socket?.dispose();
      socket = undefined;
      terminal.dispose();
    },
  };
}
