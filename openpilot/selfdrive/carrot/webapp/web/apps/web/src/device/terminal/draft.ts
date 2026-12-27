const pause = 120;
const idle = 1400;
const longest = 160;
const sequences = /\x1b(?:\[[0-?]*[ -/]*[@-~]|\][^\x07\x1b]*(?:\x07|\x1b\\)|O?.)?/gs;

/** Follow a line from its keystrokes. The terminal itself cannot tell what belongs to it. */
export function follow(text: string, data: string) {
  let letters = [...text];
  for (const letter of data.replace(sequences, '')) {
    if (letter === '\r' || letter === '\n' || letter === '\x03' || letter === '\x15') letters = [];
    else if (letter === '\x7f' || letter === '\b') letters.pop();
    else if (letter >= ' ') letters.push(letter);
  }
  return letters.slice(-longest).join('');
}

/** Show the other side what is being written, until it is sent or left alone. */
export function createDraft(send: (text: string) => void) {
  let text = '';
  let shared = '';
  let sending: number | undefined;
  let leaving: number | undefined;
  function share() {
    sending = undefined;
    if (shared !== text) send(shared = text);
  }
  function hide() {
    clearTimeout(sending);
    clearTimeout(leaving);
    sending = undefined;
    if (shared) send(shared = '');
  }
  function show(next: string) {
    if (next === text) return;
    text = next;
    if (!text) return hide();
    sending ??= window.setTimeout(share, pause);
    clearTimeout(leaving);
    leaving = window.setTimeout(hide, idle);
  }
  return {
    show,
    type: (data: string) => show(follow(text, data)),
    stop() {
      clearTimeout(sending);
      clearTimeout(leaving);
    },
  };
}
