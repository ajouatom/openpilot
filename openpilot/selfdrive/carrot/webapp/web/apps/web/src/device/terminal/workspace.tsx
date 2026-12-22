import { Show, createEffect, createSignal, createUniqueId, onSettled } from 'solid-js';
import { Button, Dialog } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { TerminalKeys, useTerminalViewport } from '@/widgets/terminal/presentation';
import { labels } from './labels';
import { mountSession, type SessionState } from './session';
import './terminal.css';

export default function Workspace(props: { locale: Locale }) {
  useTerminalViewport();
  const t = () => labels[props.locale];
  const [state, setState] = createSignal<SessionState>('connecting');
  const [ctrl, setCtrl] = createSignal(false);
  const [confirm, setConfirm] = createSignal(false);
  const connected = () => state() === 'connected';
  const hint = createUniqueId();
  const warning = createUniqueId();
  let host!: HTMLDivElement;
  let shell!: HTMLDivElement;
  let session: ReturnType<typeof mountSession> | undefined;

  function changeState(next: SessionState) {
    setState(next);
    if (next === 'connected' || next === 'connecting' || next === 'ending') return;
    setConfirm(false);
    const active = document.activeElement;
    if (active === document.body || shell.contains(active) || active?.closest('.terminal-dialog')) {
      requestAnimationFrame(() => {
        if (shell.isConnected && !connected()) shell.querySelector<HTMLButtonElement>('.terminal-reconnect')?.focus();
      });
    }
  }

  onSettled(() => {
    session = mountSession(host, hint, { labels: t, state: changeState, ctrl: setCtrl });
    return () => session?.dispose();
  });
  createEffect(t, text => session?.localize(text));

  return (
    <>
      <div ref={shell} class="system-terminal-shell" data-terminal={state()}>
        <div class="system-terminal__bar">
          <div class="system-terminal__meta">
            <h1 class="cw-visually-hidden">{t().title}</h1>
            <span class="system-terminal__status" role="status">
              <Show when={connected()}><span class="system-terminal__dot" aria-hidden="true" /></Show>
              {t()[state()]}
            </span>
          </div>
          <Button size="sm" class="terminal-end system-terminal__reconnect" aria-haspopup="dialog"
            disabled={!connected()} onClick={() => setConfirm(true)}>{t().end}</Button>
          <Button size="sm" class="terminal-reconnect system-terminal__reconnect"
            disabled={state() === 'connecting' || state() === 'ending'} onClick={() => session?.connect()}>{t().reconnect}</Button>
        </div>
        <div class="terminal-screen" role="region" aria-label={t().title}>
          <div class="terminal-host" ref={host} />
          <span id={hint} class="cw-visually-hidden">{t().hint}</span>
        </div>
        <TerminalKeys labels={t()} enter={t().enter} connected={connected()} ctrl={ctrl()} onKey={id => session?.key(id)} />
      </div>
      <Show when={confirm() && connected()}>
        <Dialog open class="terminal-dialog" title={t().confirm} closeLabel={t().close} describedBy={warning}
          onClose={() => setConfirm(false)} footer={<>
            <Button size="sm" class="terminal-cancel" onClick={() => setConfirm(false)}>{t().cancel}</Button>
            <Button size="sm" variant="danger" class="terminal-confirm" onClick={() => {
              setConfirm(false);
              session?.end();
            }}>{t().end}</Button>
          </>}>
          <p id={warning}>{t().warning}</p>
        </Dialog>
      </Show>
    </>
  );
}
