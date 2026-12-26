import type { Terminal } from '@xterm/xterm';

const longest = 4000;
/** With less room than this after the prompt, a longer line gets the next row. */
const cramped = 24;
const parts = /\x1b(?:\[[0-9;]*[A-Za-z~]|O[A-Z])|[\x00-\x1f\x7f]|[^\x00-\x1f\x7f]+/g;
const wide = /[\u1100-\u115f\u2329\u232a\u2e80-\ua4cf\uac00-\ud7a3\uf900-\ufaff\ufe10-\ufe6f\uff00-\uff60\uffe0-\uffe6]|[\u{1f300}-\u{1faff}]/u;

function width(letters: string[]) {
  return letters.reduce((sum, letter) => sum + (/\p{Mn}/u.test(letter) ? 0 : wide.test(letter) ? 2 : 1), 0);
}

/**
 * A line that waits for approval is written where it will run, but only on this screen. Nothing of it
 * reaches the shell before Enter. It steps aside for the owner's output and returns after it.
 */
export function createLine(terminal: Terminal, options: {
  submit: (line: string) => void;
  interrupt: () => void;
  draft: (text: string) => void;
}) {
  let letters: string[] = [];
  let cursor = 0;
  /** Columns between the owner's cursor and this one, and whether anything is on the screen. */
  let offset = 0;
  let drawn = false;
  /** The column where the owner's cursor stands, and whether this line has the row below it. */
  let home = 0;
  let below = false;
  let changed = false;
  let queued = 0;

  function put(data: string | Uint8Array, done?: () => void) {
    queued++;
    terminal.write(data, () => {
      queued--;
      done?.();
      if (changed && !queued) draw();
    });
  }
  function erase() {
    if (!drawn) return '';
    const back = below ? '\r\x1b[0K\x1b[A\x1b[' + (home + 1) + 'G' : offset ? '\x1b[' + offset + 'D' : '';
    offset = 0;
    drawn = false;
    below = false;
    return back + '\x1b[0K';
  }
  /** Needs the real cursor, so it waits until everything before it is on the screen. */
  function draw() {
    changed = false;
    if (!drawn) home = terminal.buffer.active.cursorX;
    const clear = erase();
    const beside = terminal.cols - home - 1;
    const next = beside >= 0 && beside < cramped && width(letters) > beside;
    const room = Math.max(1, next ? terminal.cols - 1 : beside);
    let start = 0;
    while (width(letters.slice(start, cursor)) > room) start++;
    let end = cursor;
    while (end < letters.length && width(letters.slice(start, end + 1)) <= room) end++;
    if (letters.length) {
      const back = width(letters.slice(cursor, end));
      offset = width(letters.slice(start, cursor));
      drawn = true;
      below = next;
      put(clear + (next ? '\r\n' : '') + letters.slice(start, end).join('') + (back ? '\x1b[' + back + 'D' : ''));
    } else if (clear) put(clear);
  }
  function refresh() {
    changed = true;
    options.draft(letters.join(''));
    if (!queued) draw();
  }
  function reset() {
    letters = [];
    cursor = 0;
    refresh();
  }

  function key(part: string) {
    switch (part) {
      case '\r':
      case '\n': {
        const line = letters.join('').trim();
        reset();
        if (line) options.submit(line);
        return;
      }
      case '\x03':
        reset();
        return options.interrupt();
      case '\x7f':
      case '\b':
        if (cursor) letters.splice(--cursor, 1);
        break;
      case '\x1b[3~':
        letters.splice(cursor, 1);
        break;
      case '\x15':
        letters.splice(0, cursor);
        cursor = 0;
        break;
      case '\x1b[D':
      case '\x1bOD':
        cursor = Math.max(0, cursor - 1);
        break;
      case '\x1b[C':
      case '\x1bOC':
        cursor = Math.min(letters.length, cursor + 1);
        break;
      case '\x01':
      case '\x1b[H':
      case '\x1bOH':
        cursor = 0;
        break;
      case '\x05':
      case '\x1b[F':
      case '\x1bOF':
        cursor = letters.length;
        break;
      default: {
        if (part < ' ') return;
        const added = [...part].slice(0, longest - letters.length);
        letters.splice(cursor, 0, ...added);
        cursor += added.length;
      }
    }
    refresh();
  }

  return {
    input(data: string) { data.match(parts)?.forEach(key); },
    /** The owner's output or a new size, with this line out of its way. */
    output(data: Uint8Array | '', done: () => void) {
      const clear = erase();
      if (clear) put(clear);
      if (letters.length) changed = true;
      put(data, done);
    },
    /** The screen starts over, and the line with it. */
    restart() {
      offset = 0;
      drawn = false;
      below = false;
      changed = letters.length > 0;
    },
  };
}
