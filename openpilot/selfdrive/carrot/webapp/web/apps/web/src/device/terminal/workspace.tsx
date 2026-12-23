import { Show, createEffect, createSignal, createUniqueId, onSettled } from 'solid-js';
import { Button, Dialog, IconButton, IconReset } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { TerminalKeys, useTerminalViewport } from '@/widgets/terminal/presentation';
import { Commands } from './Commands';
import { commandLabels } from './command-labels';
import { labels } from './labels';
import { OwnerDialog, OwnerEntry } from './owner';
import type { Owner } from './owner-socket';
import { RecoveryActions } from './recovery';
import { recoveryLabels } from './recovery-labels';
import { mountSession, type SessionState } from './session';
import './terminal.css';

export default function Workspace(props: { locale: Locale; support: boolean; commands: boolean; owner: Owner }) {
  useTerminalViewport();
  const t = () => labels[props.locale];
  const [state, setState] = createSignal<SessionState>('connecting');
  const [ctrl, setCtrl] = createSignal(false);
  const [dialog, setDialog] = createSignal<'end' | 'support' | 'recovery' | 'commands'>();
  const { owner } = props;
  const connected = () => state() === 'connected';
  const hint = createUniqueId();
  const warning = createUniqueId();
  let host!: HTMLDivElement;
  let shell!: HTMLDivElement;
  let session: ReturnType<typeof mountSession> | undefined;

  function changeState(next: SessionState) {
    setState(next);
    if (next === 'connected' || next === 'connecting' || next === 'ending') return;
    if (dialog() === 'end') setDialog(undefined);
    if (dialog() && dialog() !== 'end') return;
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
          <Show when={props.commands}>
            <Button size="sm" class="terminal-commands-trigger system-terminal__reconnect" aria-haspopup="dialog"
              onClick={() => setDialog('commands')}>{commandLabels[props.locale].title}</Button>
          </Show>
          <Show when={props.support} fallback={
            <Button size="sm" class="terminal-recovery-trigger system-terminal__reconnect" aria-haspopup="dialog"
              onClick={() => setDialog('recovery')}>{recoveryLabels[props.locale].title}</Button>
          }>
            <OwnerEntry owner={owner} locale={props.locale} onOpen={() => setDialog('support')} />
          </Show>
          <Button size="sm" class="terminal-end system-terminal__reconnect" aria-haspopup="dialog"
            disabled={!connected()} onClick={() => setDialog('end')}>{t().end}</Button>
          <IconButton label={t().reconnect} class="terminal-reconnect system-terminal__reconnect"
            disabled={state() === 'connecting' || state() === 'ending'} onClick={() => session?.connect()}>
            <IconReset />
          </IconButton>
        </div>
        <div class="terminal-screen" role="region" aria-label={t().title}>
          <div class="terminal-host" ref={host} />
          <span id={hint} class="cw-visually-hidden">{t().hint}</span>
        </div>
        <TerminalKeys labels={t()} enter={t().enter} connected={connected()} ctrl={ctrl()} onKey={id => session?.key(id)} />
      </div>
      <Show when={props.commands && dialog() === 'commands'}>
        <Commands locale={props.locale} onClose={() => setDialog(undefined)} />
      </Show>
      <Show when={props.support && dialog() === 'support'}>
        <OwnerDialog owner={owner} locale={props.locale} onClose={() => setDialog(undefined)} />
      </Show>
      <Show when={dialog() === 'recovery'}>
        <Dialog open class="terminal-recovery-dialog" title={recoveryLabels[props.locale].title}
          closeLabel={t().close} onClose={() => setDialog(undefined)}>
          <RecoveryActions locale={props.locale} />
        </Dialog>
      </Show>
      <Show when={dialog() === 'end' && connected()}>
        <Dialog open class="terminal-dialog" title={t().confirm} closeLabel={t().close} describedBy={warning}
          onClose={() => setDialog(undefined)} footer={<>
            <Button size="sm" class="terminal-cancel" onClick={() => setDialog(undefined)}>{t().cancel}</Button>
            <Button size="sm" variant="danger" class="terminal-confirm" onClick={() => {
              setDialog(undefined);
              session?.end();
            }}>{t().end}</Button>
          </>}>
          <p id={warning}>{t().warning}</p>
        </Dialog>
      </Show>
    </>
  );
}
