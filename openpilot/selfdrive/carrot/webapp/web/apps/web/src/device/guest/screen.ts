import type { TerminalKey } from '@/widgets/terminal/presentation';
import { writesText } from '../terminal/typing';
import { attachView, ctrlCode, fitLetters, keepQuiet, openView, press } from '../terminal/view';
import { createLine } from './line';
import type { Screen } from './socket';

/** The owner's terminal keeps the owner's size. A wider one scrolls sideways. */
export function mountScreen(host: HTMLElement, hint: string, options: {
  input: (data: string) => void;
  ctrl: (value: boolean) => void;
  behind: () => void;
  /** Set when every line needs an approval. */
  line?: Parameters<typeof createLine>[1];
}) {
  const screen = host.parentElement!;
  const style = getComputedStyle(screen);
  const terminal = openView(host, style, hint);
  let ctrl = false;
  let waiting = 0;
  const modifier = (active: boolean) => {
    ctrl = active;
    options.ctrl(active);
  };
  // The owner's terminal answers a program. A second answer would be typed as text.
  keepQuiet(terminal);
  const line = options.line && createLine(terminal, options.line);
  terminal.attachCustomKeyEventHandler(event => {
    if (writesText(event) || (event.key === 'Tab' && event.shiftKey)) return false;
    return !(event.ctrlKey && event.key === 'c' && terminal.hasSelection());
  });
  terminal.onData(data => {
    // A program that follows the focus means the owner's window.
    if (data === '\x1b[I' || data === '\x1b[O') return;
    if (line) return line.input(data);
    options.input(ctrl ? ctrlCode(data) : data);
    if (ctrl) modifier(false);
  });
  const fit = new ResizeObserver(() => fitLetters(terminal, style));
  fit.observe(screen);
  const release = attachView(screen, host, style, () => terminal);

  const view: Screen = {
    // In line with the output before it.
    clear(cols, rows) {
      line?.restart();
      terminal.write('\x1bc', () => terminal.resize(cols, rows));
    },
    resize(cols, rows) {
      const apply = () => terminal.resize(cols, rows);
      if (line) line.output('', apply);
      else terminal.write('', apply);
    },
    output(data) {
      waiting += data.byteLength;
      if (waiting > 4 * 1024 * 1024) return options.behind();
      const done = () => { waiting -= data.byteLength; };
      if (line) line.output(data, done);
      else terminal.write(data, done);
    },
  };
  return {
    view,
    label: (text: string) => terminal.textarea?.setAttribute('aria-label', text),
    writable(value: boolean) {
      terminal.options.disableStdin = !value;
      if (terminal.textarea) terminal.textarea.tabIndex = value ? 0 : -1;
      if (!value) modifier(false);
      else if (matchMedia('(pointer: fine)').matches) terminal.focus();
    },
    key(id: TerminalKey) {
      if (id === 'detach') return;
      if (id === 'ctrl' || !document.activeElement?.matches('.system-terminal__key:focus-visible')) terminal.focus();
      if (id === 'ctrl') return modifier(!ctrl);
      modifier(false);
      if (id === 'clear') return terminal.clear();
      press(terminal, id);
    },
    dispose() {
      fit.disconnect();
      release();
      terminal.dispose();
    },
  };
}
