import { Terminal } from '@xterm/xterm';
import { FitAddon } from '@xterm/addon-fit';
import type { TerminalKey } from '@/widgets/terminal/presentation';
import { openTerminal } from './socket';
import { writesText } from './typing';
import { attachView, ctrlCode, fitLetters, openView, keepQuiet, press, readText } from './view';

export type SessionState = 'connecting' | 'connected' | 'detached' | 'disconnected' | 'ending' | 'exited';
/** The size of the pieces in crates/server/src/http/terminal.rs. */
const historyPiece = 16 * 1024;
/**
 * What a full reset does, which would blank the screen at once: end an interrupted sequence, hold the
 * drawing, leave the modes of the program that was running, and clear the screen and its history.
 */
const freshScreen = '\x18\x1b[!p\x1b[?2026h\x1b[?1049l\x1b[0m\x1b(B\x1b>\x1b[4l\x1b[?7h\x1b[?25h'
  + ['1', '9', '45', '66', '1000', '1002', '1003', '1004', '1005', '1006', '1015', '1016', '2004'].map(mode => `\x1b[?${mode}l`).join('')
  + '\x1b[H\x1b[2J\x1b[3J';
type InputLabels = { input: string; busy: string };

export function mountSession(host: HTMLElement, hint: string, options: {
  labels: () => InputLabels;
  state: (value: SessionState) => void;
  ctrl: (value: boolean) => void;
  path: (value: string) => void;
  typed: (data: string) => void;
}) {
  let socket: ReturnType<typeof openTerminal> | undefined;
  let state: SessionState;
  let ctrl = false;
  const screen = host.parentElement!;
  const style = getComputedStyle(screen);
  // One terminal for the whole visit, so a new connection keeps the last output, the focus and the keyboard.
  const terminal = openView(host, style, hint);
  const fit = new FitAddon();
  terminal.loadAddon(fit);
  let replaying = false;
  let replayTimer: number | undefined;
  let finishReplay = () => {};
  keepQuiet(terminal, () => replaying);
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
    // Another page is open. The size stays for the return.
    if (!screen.clientHeight) return;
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

  /**
   * The server starts with its history. Hold the screen until all of it is here, so that the text
   * neither blinks nor jumps, and do not answer what a program asked long ago.
   */
  function startReplay() {
    const { baseY, viewportY } = terminal.buffer.active;
    const above = baseY - viewportY;
    terminal.write(freshScreen);
    replaying = true;
    replayed(0);
    finishReplay = () => {
      clearTimeout(replayTimer);
      replaying = false;
      if (above) terminal.scrollLines(-above);
      terminal.write('\x1b[?2026l');
    };
  }
  /** History comes in full pieces. A shorter one is the last. */
  function replayed(size: number) {
    if (!replaying) return;
    clearTimeout(replayTimer);
    if (size && size < historyPiece) finishReplay();
    else replayTimer = window.setTimeout(() => { if (replaying) finishReplay(); }, 300);
  }

  function connect() {
    socket?.dispose();
    socket = undefined;
    transition('connecting');
    resize();
    let pending = 0;
    const connection = openTerminal({
      ready() {
        if (socket !== connection) return;
        startReplay();
        transition('connected');
        resize();
        focus();
      },
      resized(cols, rows) {
        if (socket === connection) terminal.resize(cols, rows);
      },
      moved: options.path,
      output(data) {
        if (socket !== connection) return;
        // Cap the local parser backlog even if a hidden tab stops rendering.
        pending += data.byteLength;
        if (pending > 1024 * 1024) return disconnect('disconnected');
        terminal.write(data, () => {
          pending -= data.byteLength;
          if (socket === connection) replayed(data.byteLength);
        });
      },
      disconnected() { if (socket === connection) disconnect('disconnected'); },
      exited() { if (socket === connection) disconnect('exited'); },
    }, { cols: terminal.cols, rows: terminal.rows });
    socket = connection;
  }

  /** A keyboard can type right away. A touch screen would open its own one. */
  function focus() {
    const active = document.activeElement;
    if (state === 'connected' && screen.clientHeight && matchMedia('(pointer: fine)').matches
      && (active === document.body || active?.id === 'main-content')) terminal.focus();
  }

  function key(id: Exclude<TerminalKey, 'copy' | 'paste'>) {
    if (state !== 'connected') return;
    if (id === 'detach') return disconnect('detached');
    // On a phone the focus opens the keyboard. Only Ctrl waits for a letter from it.
    if (id === 'ctrl' || (matchMedia('(pointer: fine)').matches
      && !document.activeElement?.matches('.system-terminal__key:focus-visible'))) terminal.focus();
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

  localize(options.labels());
  terminal.textarea!.addEventListener('focus', resize);
  terminal.attachCustomKeyEventHandler(event => {
    if (writesText(event)) return false;
    if (event.key === 'Tab' && event.shiftKey) return false;
    if (event.type === 'keydown' && event.key === 'F6') {
      event.preventDefault();
      screen.parentElement?.querySelector<HTMLButtonElement>('.system-terminal__key:enabled')?.focus();
      return false;
    }
    return !(event.ctrlKey && event.key === 'c' && terminal.hasSelection());
  });
  terminal.onData(data => {
    if (state !== 'connected') return;
    const text = ctrl ? ctrlCode(data) : data;
    socket?.send(text);
    options.typed(text);
    if (ctrl) modifier(false);
  });
  terminal.onBinary(data => {
    if (state === 'connected') socket?.send(Uint8Array.from(data, char => char.charCodeAt(0)));
  });
  connect();
  const release = attachView(screen, host, style, () => terminal);
  const size = new ResizeObserver(resize);
  size.observe(screen, { box: 'border-box' });
  // An open socket keeps the page out of the browser's back list. Only the detach key means to stay away.
  const leave = () => { if (socket) disconnect('disconnected'); };
  window.addEventListener('pagehide', leave);

  return {
    connect, key, end, localize, focus,
    /** Lets go of the shell. It keeps running, and the last output stays. */
    suspend: () => { if (socket) disconnect('disconnected'); },
    /** Several lines arrive as one entry, not as commands that run one by one. */
    paste(text: string, run: boolean) {
      if (state !== 'connected') return;
      if (text) terminal.paste(text);
      if (run) terminal.input('\r');
    },
    selected: () => terminal.getSelection(),
    text: () => readText(terminal),
    dispose() {
      window.removeEventListener('pagehide', leave);
      clearTimeout(replayTimer);
      size.disconnect();
      release();
      socket?.dispose();
      socket = undefined;
      terminal.dispose();
    },
  };
}
