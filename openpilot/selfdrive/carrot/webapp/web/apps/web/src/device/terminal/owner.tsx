import { For, Show, createEffect, createSignal, createUniqueId } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { Button, Dialog, IconTerminal, SelectField, Spinner } from '@carrot/ui';
import { supportOptions } from '@/entities/terminal/options';
import type { Locale } from '@/shared/lib/shell-copy';
import { ShellCountBadge } from '@/shared/ui/shell';
// The shared support layout must also load after refreshing a non-terminal page.
import '@/widgets/terminal/presentation';
import { copyField } from '../copy-field';
import { labels } from './labels';
import { ownerLabels } from './owner-labels';
import { requested, type Owner } from './owner-socket';
import './owner.css';

type Props = { owner: Owner; locale: Locale };
type CopyResult = 'copiedUrl' | 'copiedPin' | 'manual';

export function clock(seconds: number) {
  return [Math.floor(seconds / 60), seconds % 60].map(n => String(n).padStart(2, '0')).join(':');
}

function supportIndicator(props: Props, terminal: boolean) {
  const t = () => ownerLabels[props.locale];
  const count = () => props.owner.active()?.pending.length ?? 0;
  const caption = () => {
    if (props.owner.state() === 'disconnected') return t().check;
    if (props.owner.starting()) return t().opening;
    return props.owner.active() ? t().active : terminal ? t().open : t().check;
  };
  const label = () => count() ? `${caption()} ${t().waiting(count())}` : caption();
  return { count, caption, label };
}

export function OwnerEntry(props: Props & { onOpen: () => void }) {
  // Keep the PTY dimensions stable as requests arrive and leave.
  const { count, caption, label } = supportIndicator(props, true);
  return (
    <span class="support-open" data-state={props.owner.state()}>
      <button type="button" class="system-terminal__reconnect" aria-haspopup="dialog"
        aria-label={label()} onClick={props.onOpen}>
        <span>{caption()} </span>
        <ShellCountBadge class="support-status__count" count={count()} />
      </button>
      <span class="cw-visually-hidden" role="status">{label()}</span>
    </span>
  );
}

// Return directly to approvals without attaching a PTY or opening a second stream.
export function OwnerStatus(props: Props & { terminal: boolean }) {
  const { owner } = props;
  const { count, caption, label } = supportIndicator(props, false);
  const [open, setOpen] = createSignal(false);
  const visible = () => !props.terminal && owner.attached();
  createEffect(visible, show => {
    if (show || !open()) return;
    setOpen(false);
    document.getElementById('main-content')?.focus({ preventScroll: true });
  });
  return (
    <Show when={visible()}>
      <Button class="support-status" size="sm" variant={owner.active() ? 'weak' : 'secondary'}
        title={label()} aria-label={label()} aria-haspopup="dialog" onClick={() => setOpen(true)}>
        <IconTerminal class="cw-icon cw-icon--sm" />
        <span class="support-status__text">{caption()} </span>
        <ShellCountBadge class="support-status__count" count={count()} />
      </Button>
      <span class="cw-visually-hidden" role="status">{label()}</span>
      <Show when={open()}>
        <OwnerDialog owner={owner} locale={props.locale} supported onClose={() => setOpen(false)} />
      </Show>
    </Show>
  );
}

export function ShareField(props: {
  kind: 'url' | 'pin'; value: string; label: string; action: string; feedback: (result: CopyResult) => void;
}) {
  let input!: HTMLInputElement;
  function copy() {
    const copied = copyField(input, props.value);
    props.feedback(copied ? (props.kind === 'url' ? 'copiedUrl' : 'copiedPin') : 'manual');
  }
  return (
    <div class="support-share">
      <label class="cw-manual-field">
        {props.label}
        <input ref={input} class={`support-${props.kind}`} type="text" readonly autocomplete="off"
          value={props.value} spellcheck={false} onFocus={e => e.currentTarget.select()} />
      </label>
      <Button variant="secondary" class={`support-copy-${props.kind}`} onClick={copy}>{props.action}</Button>
    </div>
  );
}

function ActiveSession(props: Props) {
  const { owner } = props;
  const t = () => ownerLabels[props.locale];
  const [feedback, setFeedback] = createSignal<CopyResult>();
  const [now, setNow] = createSignal(Date.now());
  createEffect(owner.active, session => {
    if (!session) return;
    setNow(Date.now());
    const tick = window.setInterval(() => setNow(Date.now()), 1000);
    return () => clearInterval(tick);
  });
  return (
    <Show when={owner.active()}>{session => <>
      <div class="support-actions">
        <strong role="timer">{t().left(clock(owner.left(session().expires_in, now())))}</strong>
        <span role="status">{t().guests(session().guest_count)}</span>
        <span>{t()[session().permission_mode]}</span>
      </div>
      <Show when={session().pending.length}>
        <section class="terminal-support support-pending">
          <h3 class="cw-section-label"><span role="status">{t().pending(session().pending.length)}</span></h3>
          <For each={session().pending} keyed={item => item.request_id}>{item => {
            const id = item().request_id;
            const sessionId = session().session_id;
            const seconds = () => owner.left(Math.min(session().expires_in, item().expires_in), now());
            const decide = (approve: boolean) => owner.send({ type: 'decide', session_id: sessionId, request_id: id, approve });
            return (
              <div class="support-decision" data-request-id={id}>
                <div class="support-actions">
                  <code class="support-command">{requested(item())}</code>
                  <span role="timer">{t().seconds(seconds())}</span>
                </div>
                <Button class="support-approve" variant="primary" disabled={owner.busy() || !seconds()} onClick={() => decide(true)}>
                  {t().approve}
                </Button>
                <Button class="support-reject" variant="secondary" disabled={owner.busy() || !seconds()} onClick={() => decide(false)}>
                  {t().reject}
                </Button>
              </div>
            );
          }}</For>
        </section>
      </Show>
      <Show when={session().note}><bdi>{session().note}</bdi></Show>
      <ShareField kind="url" label={t().url} value={session().guest_url} action={t().copyUrl} feedback={setFeedback} />
      <ShareField kind="pin" label={t().pin} value={session().pin} action={t().copyPin} feedback={setFeedback} />
      <Show when={session().notice !== 'off'}>
        <p class="cw-supporting-text" role="status" data-notice={session().notice}>{t().notices[session().notice]}</p>
      </Show>
      <p class="cw-supporting-text" role="status"><Show when={feedback()} fallback={t().keep}>{key => t()[key()]}</Show></p>
    </>}</Show>
  );
}

export function OwnerDialog(props: Props & {
  supported: boolean; onClose: () => void; onEnded?: () => void; children?: JSX.Element;
}) {
  const { owner } = props;
  const t = () => ownerLabels[props.locale];
  const scope = createUniqueId();
  const { choices } = owner;
  const [started, setStarted] = createSignal(false);
  let note!: HTMLInputElement;
  let stopping = false;

  createEffect(owner.state, state => {
    if (state === 'idle' && stopping) {
      props.onEnded?.();
      props.onClose();
    }
    if (state === 'starting' || state === 'active') setStarted(true);
    if (state !== 'connecting') stopping = false;
  });

  function start() {
    choices.save();
    owner.send({
      type: 'start', ttl_seconds: Number(choices.duration()), command_timeout_seconds: Number(choices.timeout()),
      permission_mode: choices.mode(), note: note.value.trim(),
    });
  }

  return (
    <Dialog open class="support-dialog" title={t().title} closeLabel={labels[props.locale].close} onClose={props.onClose}
      describedBy={scope} footer={props.supported ? <>
        <Show when={owner.state() === 'disconnected'}>
          <Button class="support-retry" variant="primary" onClick={owner.connect}>{t().retry}</Button>
        </Show>
        <Show when={owner.state() === 'idle'}>
          <Button class="support-start" variant="primary" disabled={owner.busy()} onClick={start}>{t().start}</Button>
        </Show>
        <Show when={owner.active() ?? owner.starting()}>{session =>
          <Button class="support-stop" variant="danger" disabled={owner.busy()} onClick={() => {
            stopping = true;
            owner.send({ type: 'stop', session_id: session().session_id });
          }}>{t().stop}</Button>
        }</Show>
      </> : undefined}>
      <div class="terminal-support">
        <p id={scope} class="cw-supporting-text">{props.supported ? t().scope : t().unsupported}</p>
        <Show when={props.supported}>
          <Show when={owner.error()}>{code => <p role="alert">{t()[code()]}</p>}</Show>
          <Show when={owner.state() === 'connecting'}><p role="status">{labels[props.locale].connecting}</p></Show>
          <Show when={owner.state() === 'disconnected'}><p role="status">{t().lost}</p></Show>
          <Show when={owner.state() === 'idle'}>
            <Show when={owner.failed()} fallback={<Show when={started()}><p role="status">{t().ended}</p></Show>}>{step =>
              <p role="alert" data-failed={step()}>{t().failures[step()]}</p>
            }</Show>
            <div class="support-settings">
              <label>{t().duration}
                <SelectField class="support-ttl" label={t().duration} value={choices.duration()} disabled={owner.busy()}
                  onChange={value => choices.choose('support_ttl_seconds', value)}
                  options={supportOptions.minutes.map(n => ({ value: String(n * 60), label: t().minutes(n) }))} />
              </label>
              <label>{t().mode}
                <SelectField class="support-mode" label={t().mode} value={choices.mode()} disabled={owner.busy()}
                  onChange={value => choices.choose('support_permission_mode', value)}
                  options={[{ value: 'approve_each', label: t().approve_each }, { value: 'allow_all', label: t().allow_all }]} />
              </label>
              <Show when={choices.mode() === 'approve_each'}>
                <label>{t().timeout}
                  <SelectField class="support-timeout" label={t().timeout} value={choices.timeout()} disabled={owner.busy()}
                    onChange={value => choices.choose('support_command_timeout_seconds', value)}
                    options={supportOptions.seconds.map(n => ({ value: String(n), label: t().seconds(n) }))} />
                </label>
              </Show>
            </div>
            <Show when={choices.mode() === 'allow_all'}><p class="cw-supporting-text">{t().automatic}</p></Show>
            <label class="cw-manual-field">{t().note}
              <input ref={note} type="text" class="support-note" autocomplete="off" maxlength={500} disabled={owner.busy()} />
            </label>
          </Show>
          <Show when={owner.starting()}>{start =>
            <p class="support-actions" role="status" data-step={start().step}>
              <Spinner size="sm" />{t().steps[start().step]}
              <Show when={start().percent != null}><span role="timer">{start().percent}%</span></Show>
            </p>
          }</Show>
          <ActiveSession owner={owner} locale={props.locale} />
        </Show>
        {props.children}
      </div>
    </Dialog>
  );
}
