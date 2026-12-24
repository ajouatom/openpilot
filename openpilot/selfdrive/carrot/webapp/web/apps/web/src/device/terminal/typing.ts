import type { Terminal } from '@xterm/xterm';
import { keystrokes } from './keystrokes.ts';

/**
 * Text from a keyboard app or an input method. Each app composes in its own way: Hangul can arrive
 * as a composition, or as a deletion and a new letter. xterm expects one of them and sends loose
 * letters for the other. Follow the text itself instead and send every change right away.
 */
export function acceptText(terminal: Terminal, host: HTMLElement) {
  const input = terminal.textarea!;
  let text = input.value;
  // xterm sends an ordinary key itself. The same key then also changes the text.
  let sent = false;
  const listen = <K extends keyof HTMLElementEventMap>(type: K, run: (event: HTMLElementEventMap[K]) => void) =>
    host.addEventListener(type, run, true);

  terminal.onKey(() => { sent = true; });
  for (const type of ['keydown', 'keyup', 'blur'] as const) listen(type, () => { sent = false; });
  for (const type of ['compositionstart', 'compositionupdate', 'compositionend'] as const) {
    listen(type, event => event.stopPropagation());
  }
  // xterm also clears and fills this field.
  listen('beforeinput', () => { text = input.value; });
  listen('input', event => {
    const before = text;
    text = input.value;
    const known = sent || (event as InputEvent).inputType === 'insertFromPaste';
    sent = false;
    if (known) return;
    const { erase, insert } = keystrokes(before, text, input.selectionEnd);
    if (erase) terminal.input('\x7f'.repeat(erase));
    if (insert === '\n') terminal.input('\r');
    // Several lines are a clipboard entry of the keyboard app. The shell must not run them one by one.
    else if (insert.includes('\n')) terminal.paste(insert);
    else if (insert) terminal.input(insert);
  });
}

/** Whether the text field gets this key, and not xterm. */
export function writesText({ key, keyCode, isComposing, ctrlKey, altKey, metaKey }: KeyboardEvent) {
  return isComposing || keyCode === 229
    || (!ctrlKey && !altKey && !metaKey && [...key].length === 1 && key.charCodeAt(0) > 0x7f);
}
