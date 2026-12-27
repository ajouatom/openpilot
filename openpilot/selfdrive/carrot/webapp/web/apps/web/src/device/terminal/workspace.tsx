import { Show, createEffect, createSignal, createUniqueId, onSettled } from 'solid-js';
import type { Capabilities } from '@carrot/protocol';
import { Button, Toast } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { createToast } from '@/shared/lib/toast';
import { TerminalKeys, useTerminalViewport, type TerminalKey } from '@/widgets/terminal/presentation';
import { ConfirmDialog } from '../ConfirmDialog';
import { createClipboard } from './clipboard';
import { Commands } from './Commands';
import { commandLabels } from './command-labels';
import { GuestActivity } from './guest-activity';
import { keepConnected } from './keep-connected';
import { labels } from './labels';
import { OwnerDialog, OwnerEntry } from './owner';
import { ownerLabels } from './owner-labels';
import type { Owner } from './owner-socket';
import { mountSession, type SessionState } from './session';
import './terminal.css';

/** A short gap in the connection is not worth a change on the screen. */
const quietMs = 700;

export default function Workspace(props: {
  /** Another page can be open. The terminal then waits behind it. */
  shown: boolean;
  locale: Locale; features: Capabilities; support: boolean; commands: boolean; owner: Owner;
}) {
  useTerminalViewport(() => props.shown);
  const t = () => labels[props.locale];
  const toast = createToast();
  const [state, setState] = createSignal<SessionState | 'reconnecting'>('connecting');
  const [ctrl, setCtrl] = createSignal(false);
  const [path, setPath] = createSignal('');
  const [support, setSupport] = createSignal(false);
  const [dialog, setDialog] = createSignal<'end' | 'commands'>();
  const { owner } = props;
  const connected = () => state() === 'connected';
  const hint = createUniqueId();
  let host!: HTMLDivElement;
  let shell!: HTMLDivElement;
  let session: ReturnType<typeof mountSession> | undefined;
  let keeper: ReturnType<typeof keepConnected> | undefined;
  let requested = false;
  let gap: number | undefined;
  const clipboard = createClipboard(() => session, toast.show, () => props.locale);

  function changeState(next: SessionState) {
    const again = keeper!.changed(next);
    clearTimeout(gap);
    if (again || (next === 'connecting' && state() !== 'connecting' && !requested)) {
      const waiting = () => { setState('reconnecting'); };
      if (state() === 'connected') gap = window.setTimeout(waiting, quietMs);
      else waiting();
      return;
    }
    setState(next);
    if (next === 'connected' && requested) {
      requested = false;
      toast.show(t().reconnected);
      if (!support()) host.querySelector<HTMLElement>('.xterm-helper-textarea')?.focus({ preventScroll: true });
    }
    if (next === 'connected' || next === 'connecting' || next === 'ending') return;
    requested = false;
    if (dialog() === 'end') setDialog(undefined);
    if (support()) return;
    const active = document.activeElement;
    if (active === document.body || shell.contains(active)) {
      requestAnimationFrame(() => {
        if (shell.isConnected && !connected()) shell.querySelector<HTMLButtonElement>('.terminal-reconnect')?.focus();
      });
    }
  }

  onSettled(() => {
    keeper = keepConnected({ connect: () => session?.connect(), suspend: () => session?.suspend() });
    session = mountSession(host, hint, { labels: t, state: changeState, ctrl: setCtrl, path: setPath, typed: owner.wrote });
    return () => {
      clearTimeout(gap);
      keeper?.dispose();
      session?.dispose();
    };
  });
  createEffect(() => props.shown, shown => {
    keeper?.show(shown);
    if (!shown) {
      setSupport(false);
      setDialog(undefined);
      return;
    }
    // The page takes the focus first, as on every page.
    const frame = requestAnimationFrame(() => session?.focus());
    return () => cancelAnimationFrame(frame);
  });
  createEffect(t, text => session?.localize(text));

  function reconnect() {
    if (state() === 'connecting' || state() === 'ending') return;
    requested = true;
    setState('connecting');
    session?.connect();
  }
  function press(id: TerminalKey) {
    if (id === 'copy' || id === 'paste') return clipboard.press(id);
    session?.key(id);
    if (id === 'clear') toast.show(t().cleared);
    if (id === 'ctrl_c') toast.show(t().interrupted);
  }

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
            <Show when={connected() && path()}>
              <code class="system-terminal__path" title={path()}><span class="cw-visually-hidden">{t().path} </span>{path()}</code>
            </Show>
          </div>
          <OwnerEntry owner={owner} locale={props.locale} onOpen={() => setSupport(true)} />
          <button type="button" class="terminal-reconnect system-terminal__reconnect" onClick={reconnect}>{t().reconnect}</button>
        </div>
        <div class="terminal-screen" role="region" aria-label={t().title}>
          <div class="terminal-host" ref={host} />
          <span id={hint} class="cw-visually-hidden">{t().hint}</span>
        </div>
        <GuestActivity owner={owner} locale={props.locale} />
        <TerminalKeys labels={t()} enter={t().enter} connected={connected()} ctrl={ctrl()} onKey={press} />
      </div>
      <Show when={support()}>
        <OwnerDialog owner={owner} locale={props.locale} supported={props.support} onClose={() => setSupport(false)}
          onEnded={() => toast.show(ownerLabels[props.locale].stopped)}>
          <div class="support-actions">
            <Button variant="secondary" class="terminal-toggle" onClick={() => connected() ? press('detach') : reconnect()}>
              {connected() ? t().detach : t().reconnect}
            </Button>
            <Show when={connected()}>
              <Button variant="secondary" class="terminal-end" aria-haspopup="dialog" onClick={() => setDialog('end')}>{t().end}</Button>
            </Show>
            <Show when={props.commands}>
              <Button variant="secondary" class="terminal-open-commands" aria-haspopup="dialog"
                onClick={() => setDialog('commands')}>{commandLabels[props.locale].title}</Button>
            </Show>
          </div>
        </OwnerDialog>
      </Show>
      <Show when={props.commands && dialog() === 'commands'}>
        <Commands locale={props.locale} onClose={() => setDialog(undefined)} />
      </Show>
      <ConfirmDialog class="terminal-confirm-end" open={dialog() === 'end'} title={t().end} body={t().warning} confirmLabel={t().end}
        cancelLabel={t().cancel} closeLabel={t().close} disabled={!connected()} onClose={() => setDialog(undefined)}
        onConfirm={() => { setDialog(undefined); session?.end(); }} />
      <clipboard.View />
      <Toast message={toast.message()} />
    </>
  );
}
