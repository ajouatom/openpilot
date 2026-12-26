import { Terminal } from '@xterm/xterm';
import type { TerminalKey } from '@/widgets/terminal/presentation';
import { touchScroll } from './touch-scroll';
import { acceptText } from './typing';
import '@xterm/xterm/css/xterm.css';

const controlKeys = {
  esc: '\x1b', tab: '\t', enter: '\r', ctrl_c: '\x03', ctrl_d: '\x04',
  page_up: '\x1b[5~', page_down: '\x1b[6~',
};
const cursors = { home: 'H', end: 'F', up: 'A', down: 'B', left: 'D', right: 'C' };

export function ctrlCode(data: string) {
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

/** An empty terminal in the page's letters and colors. It takes no input yet. */
export function openView(host: HTMLElement, style: CSSStyleDeclaration, hint: string) {
  const terminal = new Terminal({
    disableStdin: true, screenReaderMode: true, cursorInactiveStyle: 'none',
    theme: theme(style), minimumContrastRatio: 4.5, ...letters(style),
  });
  // Keep OSC 8 link text as terminal output without opening a browser URL.
  terminal.parser.registerOscHandler(8, () => true);
  terminal.open(host);
  const input = terminal.textarea!;
  input.setAttribute('aria-describedby', hint);
  input.enterKeyHint = 'send';
  input.autocomplete = 'off';
  acceptText(terminal, terminal.element!);
  return terminal;
}

export function fitLetters(terminal: Terminal, style: CSSStyleDeclaration) {
  const { fontSize } = letters(style);
  if (terminal.options.fontSize !== fontSize) terminal.options.fontSize = fontSize;
}

export function press(terminal: Terminal, id: Exclude<TerminalKey, 'ctrl' | 'clear' | 'detach'>) {
  if (id in cursors) {
    const prefix = terminal.modes.applicationCursorKeysMode ? '\x1bO' : '\x1b[';
    terminal.input(prefix + cursors[id as keyof typeof cursors]);
  } else terminal.input(controlKeys[id as keyof typeof controlKeys]);
}

/** Programs ask the terminal about itself. Leave those questions open while this holds. */
export function keepQuiet({ parser }: Terminal, quiet = () => true) {
  for (const id of [
    { final: 'c' }, { prefix: '>', final: 'c' }, { prefix: '=', final: 'c' }, { prefix: '>', final: 'q' },
    { final: 'n' }, { prefix: '?', final: 'n' }, { intermediates: '$', final: 'p' },
    { prefix: '?', intermediates: '$', final: 'p' }, { final: 't' },
  ]) parser.registerCsiHandler(id, quiet);
  parser.registerDcsHandler({ intermediates: '$', final: 'q' }, quiet);
  parser.registerEscHandler({ final: 'Z' }, quiet);
  for (const color of [4, 10, 11, 12]) parser.registerOscHandler(color, data => quiet() && data.includes('?'));
}

/** Everything the terminal still holds. A line that wraps at the edge stays one line. */
export function readText(terminal: Terminal) {
  const buffer = terminal.buffer.active;
  const lines: string[] = [];
  for (let i = 0; i < buffer.length; i++) {
    const line = buffer.getLine(i);
    if (!line) continue;
    const text = line.translateToString(!buffer.getLine(i + 1)?.isWrapped);
    if (line.isWrapped && lines.length) lines[lines.length - 1] += text;
    else lines.push(text);
  }
  return lines.join('\n').trimEnd();
}

/** One finger scrolls the terminal, and it follows the page's colors. */
export function attachView(screen: HTMLElement, host: HTMLElement, style: CSSStyleDeclaration, terminal: () => Terminal) {
  const surface = () => host.querySelector('.xterm-screen');
  const release = touchScroll(screen, () => (surface()?.clientHeight ?? 0) / terminal().rows, lines => {
    if (terminal().buffer.active.type === 'normal') return terminal().scrollLines(lines);
    // A full-screen program keeps its own position. Let xterm tell it, as for a wheel.
    for (let i = Math.abs(lines); i > 0; i--) surface()?.dispatchEvent(new WheelEvent('wheel', {
      deltaY: Math.sign(lines), deltaMode: WheelEvent.DOM_DELTA_LINE, bubbles: true, cancelable: true,
    }));
  });
  const recolor = () => { terminal().options.theme = theme(style); };
  const contrast = matchMedia('(prefers-contrast: more)');
  const appearance = new MutationObserver(recolor);
  appearance.observe(document.documentElement, { attributeFilter: ['data-theme', 'data-contrast'] });
  contrast.addEventListener('change', recolor);
  return () => {
    contrast.removeEventListener('change', recolor);
    appearance.disconnect();
    release();
  };
}
