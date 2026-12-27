import { Show, createEffect, createSignal, onSettled } from 'solid-js';
import { TerminalKeys, useTerminalViewport } from '@/widgets/terminal/presentation';
import { TypingPill } from '../terminal/typing-pill';
import type { Labels } from './labels';
import { mountScreen } from './screen';
import type { Guest } from './socket';

export function clock(seconds: number) {
  return [Math.floor(seconds / 60), seconds % 60].map(value => String(value).padStart(2, '0')).join(':');
}

/** The owner's terminal, and what this guest may send to it. */
export function Session(props: { guest: Guest; labels: Labels }) {
  useTerminalViewport();
  const { guest } = props;
  const t = props.labels;
  const [ctrl, setCtrl] = createSignal(false);
  const session = () => guest.session();
  const present = () => !!session()?.owner_present;
  /** Keystrokes go straight through, or a line waits for its approval. */
  const direct = () => session()?.permission_mode === 'allow_all';
  const control = () => !!session()?.control_granted;
  const able = () => control() && present();
  let host!: HTMLDivElement;
  let screen: ReturnType<typeof mountScreen> | undefined;

  onSettled(() => {
    const mounted = screen = mountScreen(host, 'guest-hint', {
      input: guest.input, ctrl: setCtrl, behind: guest.lost,
      line: direct() ? undefined : {
        submit: command => guest.request({ kind: 'run', command }),
        interrupt: () => guest.request({ kind: 'key', key: 'ctrl_c' }),
        draft: guest.draft,
      },
    });
    mounted.label(t.title);
    const hide = guest.show(mounted.view);
    mounted.writable(able());
    return () => {
      hide();
      mounted.dispose();
      screen = undefined;
    };
  });
  createEffect(able, writable => screen?.writable(writable));

  const mode = () => !control() ? t.viewOnly : direct() ? t.allow_all : t.approve_each(session()?.command_timeout_seconds ?? 0);
  const status = () => {
    if (!present()) return { key: 'away', text: t.away };
    if (guest.pending().length) return { key: 'pending', text: t.pending + ' ' + clock(guest.approvalTime()) };
    if (guest.sending()) return { key: 'sending', text: t.sending };
    const code = guest.error();
    if (code) return { key: code, text: t.refused[code] };
    const outcome = guest.result();
    return outcome && !(direct() && outcome === 'approved') ? { key: outcome, text: t.outcomes[outcome] } : undefined;
  };

  return (
    <main class="guest-session system-terminal-shell" data-terminal="connected">
      <h1 class="cw-visually-hidden">{t.title}</h1>
      <div class="system-terminal__bar">
        <div class="system-terminal__meta">
          <span class="system-terminal__status" id="guest-mode" role="status" data-mode={session()?.permission_mode}
            data-control={String(control())}>
            <span class="system-terminal__dot" aria-hidden="true" />{mode()}
          </span>
        </div>
        <strong id="guest-time" role="timer" aria-label={t.remaining}>{clock(guest.duration())}</strong>
        <button type="button" class="system-terminal__reconnect guest-leave" onClick={guest.stop}>{t.end}</button>
      </div>
      <div class="terminal-screen" role="region" aria-label={t.title}>
        <div class="terminal-host" ref={host} />
        <span id="guest-hint" class="cw-visually-hidden">{t.hint}</span>
      </div>
      <div class="guest-line">
        <TypingPill who={t.host} text={guest.host()} />
        <p class="guest-state" role="status" data-state={status()?.key}>{status()?.text}</p>
      </div>
      <Show when={direct()} fallback={
        <div class="system-terminal__keys guest-keys">
          <button type="button" class="system-terminal__key" data-terminal-key="ctrl_c" disabled={!able()}
            onClick={() => guest.request({ kind: 'key', key: 'ctrl_c' })}>Ctrl+C</button>
          <button type="button" class="system-terminal__key" data-terminal-key="clear" disabled={!able()}
            onClick={() => guest.request({ kind: 'key', key: 'clear' })}>{t.clear}</button>
        </div>
      }>
        <TerminalKeys labels={{ ...t.keyNames, clear: t.clear, detach: t.leave }} enter={t.send} connected={able()}
          ctrl={ctrl()} onKey={id => id === 'detach' ? guest.leave() : screen?.key(id)} />
      </Show>
    </main>
  );
}
