import type { SessionState } from './session';

/** A phone may cut a connection in the background without a word. After this long, do not trust it. */
const awayMs = 10_000;
/** How long the terminal stays attached behind another page. */
const behindMs = 60_000;
const pauses = [0, 500, 1000, 2000, 4000, 8000];

/** Runs when the page is back in view, with whether an open connection may have died meanwhile. */
export function onReturn(run: (stale: boolean) => void) {
  let left = document.hidden ? Date.now() : 0;
  const back = () => {
    if (document.hidden) {
      left ||= Date.now();
      return;
    }
    const stale = !!left && Date.now() - left >= awayMs;
    left = 0;
    run(stale);
  };
  const online = () => { if (!document.hidden) run(false); };
  document.addEventListener('visibilitychange', back);
  window.addEventListener('pageshow', back);
  window.addEventListener('online', online);
  return () => {
    document.removeEventListener('visibilitychange', back);
    window.removeEventListener('pageshow', back);
    window.removeEventListener('online', online);
  };
}

/**
 * Attaches again after every loss, at once when the user looks at the terminal. The shell on the
 * device goes on either way. Only the user's own detach or end leaves it alone.
 */
export function keepConnected(session: { connect: () => void; suspend: () => void }) {
  let state: SessionState | undefined;
  let lost = false;
  let shown = true;
  let gone = false;
  let tries = 0;
  let timer: number | undefined;
  let behind: number | undefined;

  function again() {
    clearTimeout(timer);
    if (!lost || !shown || gone || document.hidden) return;
    lost = false;
    tries++;
    session.connect();
  }
  function now() {
    tries = 0;
    again();
  }

  const leave = () => { gone = true; };
  const arrive = () => { gone = false; };
  window.addEventListener('pagehide', leave, true);
  window.addEventListener('pageshow', arrive, true);
  const release = onReturn(stale => {
    if (!stale || state !== 'connected') now();
    else if (shown) session.connect();
    else session.suspend();
  });

  return {
    changed(next: SessionState) {
      clearTimeout(timer);
      // An end without an answer may still have ended the shell. Do not start another one.
      lost = next === 'disconnected' && state !== 'ending';
      state = next;
      if (lost) timer = window.setTimeout(again, pauses[Math.min(tries, pauses.length - 1)]);
      else if (next === 'connected') timer = window.setTimeout(() => { tries = 0; }, 5000);
      return lost;
    },
    show(value: boolean) {
      clearTimeout(behind);
      shown = value;
      if (value) now();
      else behind = window.setTimeout(session.suspend, behindMs);
    },
    dispose() {
      clearTimeout(timer);
      clearTimeout(behind);
      window.removeEventListener('pagehide', leave, true);
      window.removeEventListener('pageshow', arrive, true);
      release();
    },
  };
}
