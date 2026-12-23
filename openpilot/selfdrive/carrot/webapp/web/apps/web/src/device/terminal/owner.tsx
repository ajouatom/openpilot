import { For, Show, createEffect, createSignal, createUniqueId } from 'solid-js';
import type { SupportMode } from '@carrot/protocol';
import { Button, Dialog, SelectField } from '@carrot/ui';
import { supportOptions } from '@/entities/terminal/options';
import type { Locale } from '@/shared/lib/shell-copy';
import { labels } from './labels';
import { ownerLabels } from './owner-labels';
import type { Owner } from './owner-socket';
import './owner.css';

type Props = { owner: Owner; locale: Locale };
type CopyResult = 'copiedUrl' | 'copiedPin' | 'manual';

function clock(seconds: number) {
  return [Math.floor(seconds / 60), seconds % 60].map(n => String(n).padStart(2, '0')).join(':');
}

export function OwnerEntry(props: Props & { onOpen: () => void }) {
  const t = () => ownerLabels[props.locale];
  const count = () => props.owner.active()?.pending.length ?? 0;
  const caption = () => {
    if (props.owner.state() === 'disconnected') return t().check;
    if (count()) return t().pending(count());
    return props.owner.active() ? t().active : t().open;
  };
  return (
    <span class="support-open" data-state={props.owner.state()}>
      <Button class="system-terminal__reconnect" size="sm" aria-haspopup="dialog" onClick={props.onOpen}>
        <span aria-live="polite">{caption()}</span>
      </Button>
    </span>
  );
}

function ShareField(props: {
  kind: 'url' | 'pin'; value: string; label: string; action: string; feedback: (result: CopyResult) => void;
}) {
  let input!: HTMLInputElement;
  function copy() {
    // Plain HTTP may not provide the Async Clipboard API. Leave the field
    // selected for the native copy command when the browser blocks copying.
    const previous = document.activeElement;
    input.focus();
    input.select();
    let copied = false;
    try { copied = document.execCommand('copy'); } catch { /* manual selection */ }
    if (copied && previous instanceof HTMLElement) previous.focus({ preventScroll: true });
    props.feedback(copied ? (props.kind === 'url' ? 'copiedUrl' : 'copiedPin') : 'manual');
  }
  return (
    <div class="support-share">
      <label class="cw-manual-field">
        {props.label}
        <input ref={input} class={`support-${props.kind}`} type="text" readonly autocomplete="off"
          value={props.value} spellcheck={false} onFocus={e => e.currentTarget.select()} />
      </label>
      <Button size="sm" class={`support-copy-${props.kind}`} onClick={copy}>{props.action}</Button>
    </div>
  );
}

function ActiveSession(props: Props) {
  const { owner } = props;
  const t = () => ownerLabels[props.locale];
  const [feedback, setFeedback] = createSignal<CopyResult>();
  return (
    <Show when={owner.active()}>{session => <>
      <div class="support-actions">
        <strong role="timer">{t().left(clock(owner.left(session().expires_in)))}</strong>
        <span role="status">{t().guests(session().guest_count)}</span>
        <span>{t()[session().permission_mode]}</span>
      </div>
      <Show when={session().pending.length}>
        <section class="terminal-support support-pending">
          <h3 class="cw-section-label"><span role="status">{t().pending(session().pending.length)}</span></h3>
          <For each={session().pending} keyed={item => item.request_id}>{item => {
            const id = item().request_id;
            const sessionId = session().session_id;
            const seconds = () => owner.left(Math.min(session().expires_in, item().expires_in));
            const decide = (approve: boolean) => owner.send({ type: 'decide', session_id: sessionId, request_id: id, approve });
            return (
              <div class="support-decision" data-request-id={id}>
                <div class="support-actions">
                  <strong>{t()[item().action]}</strong>
                  <span role="timer">{t().seconds(seconds())}</span>
                </div>
                <Button class="support-reject" size="sm" disabled={owner.busy() || !seconds()} onClick={() => decide(false)}>
                  {t().reject}
                </Button>
                <Button class="support-approve" size="sm" variant="primary" disabled={owner.busy() || !seconds()} onClick={() => decide(true)}>
                  {t().approve}
                </Button>
              </div>
            );
          }}</For>
        </section>
      </Show>
      <Show when={session().note}><bdi>{session().note}</bdi></Show>
      <ShareField kind="url" label={t().url} value={session().guest_url} action={t().copyUrl} feedback={setFeedback} />
      <Show when={session().pin} fallback={<p class="cw-supporting-text">{t().missingPin}</p>}>{pin =>
        <ShareField kind="pin" label={t().pin} value={pin()} action={t().copyPin} feedback={setFeedback} />
      }</Show>
      <p class="cw-supporting-text" role="status"><Show when={feedback()} fallback={t().keep}>{key => t()[key()]}</Show></p>
    </>}</Show>
  );
}

export function OwnerDialog(props: Props & { onClose: () => void }) {
  const { owner } = props;
  const t = () => ownerLabels[props.locale];
  const scope = createUniqueId();
  const [minutes, setMinutes] = createSignal('30');
  const [seconds, setSeconds] = createSignal('30');
  const [mode, setMode] = createSignal<SupportMode>('approve_each');
  const [started, setStarted] = createSignal(false);
  let note!: HTMLInputElement;

  // A new session always starts from the restrictive default, even if the
  // previous one expired while the dialog was open.
  createEffect(owner.state, state => {
    if (state === 'active') {
      setStarted(true);
      setMode('approve_each');
    }
  });

  function start() {
    owner.send({
      type: 'start', ttl_seconds: Number(minutes()) * 60, command_timeout_seconds: Number(seconds()),
      permission_mode: mode(), note: note.value.trim(),
    });
  }

  return (
    <Dialog open class="support-dialog" title={t().title} closeLabel={labels[props.locale].close} onClose={props.onClose}
      describedBy={scope} footer={<>
        <Button class="support-close" size="sm" onClick={props.onClose}>{labels[props.locale].close}</Button>
        <Show when={owner.state() === 'disconnected'}>
          <Button class="support-retry" variant="primary" size="sm" onClick={owner.connect}>{t().retry}</Button>
        </Show>
        <Show when={owner.state() === 'idle'}>
          <Button class="support-start" variant="primary" size="sm" disabled={owner.busy()} onClick={start}>{t().start}</Button>
        </Show>
        <Show when={owner.active()}>{session =>
          <Button class="support-stop" variant="danger" size="sm" disabled={owner.busy()}
            onClick={() => owner.send({ type: 'stop', session_id: session().session_id })}>{t().stop}</Button>
        }</Show>
      </>}>
      <div class="terminal-support">
        <p id={scope} class="cw-supporting-text" tabindex="-1" data-autofocus>{t().scope}</p>
        <Show when={owner.error()}>{code => <p role="alert">{t()[code()]}</p>}</Show>
        <Show when={owner.state() === 'connecting'}><p role="status">{labels[props.locale].connecting}</p></Show>
        <Show when={owner.state() === 'disconnected'}><p role="status">{t().lost}</p></Show>
        <Show when={owner.state() === 'idle'}>
          <Show when={started()}><p role="status">{t().ended}</p></Show>
          <div class="support-settings">
            <label>{t().duration}
              <SelectField class="support-ttl" label={t().duration} value={minutes()} onChange={setMinutes} disabled={owner.busy()}
                options={supportOptions.minutes.map(n => ({ value: String(n), label: t().minutes(n) }))} />
            </label>
            <label>{t().mode}
              <SelectField class="support-mode" label={t().mode} value={mode()} disabled={owner.busy()}
                onChange={value => setMode(value === 'allow_all' ? 'allow_all' : 'approve_each')}
                options={[{ value: 'approve_each', label: t().approve_each }, { value: 'allow_all', label: t().allow_all }]} />
            </label>
            <Show when={mode() === 'approve_each'}>
              <label>{t().timeout}
                <SelectField class="support-timeout" label={t().timeout} value={seconds()} onChange={setSeconds} disabled={owner.busy()}
                  options={supportOptions.seconds.map(n => ({ value: String(n), label: t().seconds(n) }))} />
              </label>
            </Show>
          </div>
          <Show when={mode() === 'allow_all'}><p class="cw-supporting-text">{t().automatic}</p></Show>
          <label class="cw-manual-field">{t().note}
            <input ref={note} type="text" class="support-note" autocomplete="off" maxlength={160} disabled={owner.busy()} />
          </label>
        </Show>
        <ActiveSession owner={owner} locale={props.locale} />
      </div>
    </Dialog>
  );
}
