import { Terminal } from '@xterm/xterm';
import { FitAddon } from '@xterm/addon-fit';
import type { TerminalKey } from '@/widgets/terminal/presentation';
import { openTerminal } from './socket';
import { touchScroll } from './touch-scroll';
import { acceptText, writesText } from './typing';
import '@xterm/xterm/css/xterm.css';

export type SessionState = 'connecting' | 'connected' | 'detached' | 'disconnected' | 'ending' | 'exited';
type InputLabels = { input: string; busy: string };
const controlKeys = {
  esc: '\x1b', tab: '\t', enter: '\r', ctrl_c: '\x03', ctrl_d: '\x04',
  page_up: '\x1b[5~', page_down: '\x1b[6~',
};
const cursors = { home: 'H', end: 'F', up: 'A', down: 'B', left: 'D', right: 'C' };

function ctrlCode(data: string) {
  if (data === ' ') return '\x00';
  if (data === '?') return '\x7f';
  const code = data.toUpperCase().charCodeAt(0);
  return data.length === 1 && code >= 64 && code <= 95 ? String.fromCharCode(code - 64) : data;
}

function theme(style: CSSStyleDeclaration) {
  const foreground = style.getPropertyValue('--cw-system-terminal-fg').trim();
  const background = style.getPropertyValue('--cw-system-terminal-bg').trim();
  return {
    foreground, background, cursor: style.getPropertyValue('--cw-system-terminal-key-focus').trim(), cursorAccent: background,
    selectionBackground: foreground, selectionForeground: background,
  };
}

/** The stylesheet sets the letters for each screen width. */
function letters(style: CSSStyleDeclaration) {
  const fontSize = Number.parseFloat(style.fontSize);
  return { fontFamily: style.fontFamily, fontSize, lineHeight: Number.parseFloat(style.lineHeight) / fontSize };
}

export function mountSession(host: HTMLElement, hint: string, options: {
  labels: () => InputLabels;
  state: (value: SessionState) => void;
  ctrl: (value: boolean) => void;
  path: (value: string) => void;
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
    const { fontSize } = letters(style);
    if (terminal.options.fontSize !== fontSize) terminal.options.fontSize = fontSize;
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
    const current = terminal = new Terminal({
      disableStdin: true, screenReaderMode: true, cursorInactiveStyle: 'none',
      theme: theme(style), minimumContrastRatio: 4.5, ...letters(style),
    });
    fit = new FitAddon();
    current.loadAddon(fit);
    // Keep OSC 8 link text as terminal output without opening a browser URL.
    current.parser.registerOscHandler(8, () => true);
    current.open(host);
    transition('connecting');
    localize(options.labels());
    const input = current.textarea!;
    input.setAttribute('aria-describedby', hint);
    input.enterKeyHint = 'send';
    input.autocomplete = 'off';
    input.addEventListener('focus', resize);
    acceptText(current, current.element!);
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
      socket?.send(ctrl ? ctrlCode(data) : data);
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
    if (id in cursors) {
      const prefix = terminal.modes.applicationCursorKeysMode ? '\x1bO' : '\x1b[';
      terminal.input(prefix + cursors[id as keyof typeof cursors]);
    } else terminal.input(controlKeys[id as keyof typeof controlKeys]);
  }

  function end() {
    if (state !== 'connected') return;
    transition('ending');
    socket?.end();
  }

  function scroll(lines: number) {
    if (terminal.buffer.active.type === 'normal') return terminal.scrollLines(lines);
    // A full-screen program keeps its own position. Let xterm tell it, as for a wheel.
    const target = host.querySelector('.xterm-screen');
    for (let i = Math.abs(lines); i > 0; i--) target?.dispatchEvent(new WheelEvent('wheel', {
      deltaY: Math.sign(lines), deltaMode: WheelEvent.DOM_DELTA_LINE, bubbles: true, cancelable: true,
    }));
  }

  connect();
  const releaseTouch = touchScroll(screen, () => (host.querySelector('.xterm-screen')?.clientHeight ?? 0) / terminal.rows, scroll);
  const size = new ResizeObserver(resize);
  size.observe(screen, { box: 'border-box' });
  const syncTheme = () => { terminal.options.theme = theme(style); };
  const contrast = matchMedia('(prefers-contrast: more)');
  const appearance = new MutationObserver(syncTheme);
  appearance.observe(document.documentElement, { attributeFilter: ['data-theme', 'data-contrast'] });
  contrast.addEventListener('change', syncTheme);
  const leave = () => { if (socket) disconnect('detached'); };
  window.addEventListener('pagehide', leave);

  return {
    connect, key, end, localize,
    dispose() {
      window.removeEventListener('pagehide', leave);
      contrast.removeEventListener('change', syncTheme);
      appearance.disconnect();
      size.disconnect();
      releaseTouch();
      socket?.dispose();
      socket = undefined;
      terminal.dispose();
    },
  };
}
