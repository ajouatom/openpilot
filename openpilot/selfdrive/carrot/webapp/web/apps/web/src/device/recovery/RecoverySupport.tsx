import { For, Show, createEffect, createSignal } from 'solid-js';
import { Button, Dialog, SelectField, Toast } from '@carrot/ui';
import { supportOptions } from '@/entities/terminal/options';
import type { Locale } from '@/shared/lib/shell-copy';
import { ShareField } from '../terminal/owner';
import { ownerLabels } from '../terminal/owner-labels';
import type { Owner } from '../terminal/owner-socket';
import { labels } from './labels';

function clock(seconds: number) {
  const minutes = Math.floor(seconds / 60);
  return minutes ? minutes + ':' + String(seconds % 60).padStart(2, '0') : seconds + 's';
}

/** The support button and its panel. Closing the panel leaves the session running. */
export function RecoverySupport(props: {
  owner: Owner; locale: Locale; available: boolean; notice?: string;
  started: () => void; ended: () => void; onOpenChange: (open: boolean) => void;
}) {
  const { owner } = props;
  const { choices } = owner;
  const t = () => labels[props.locale];
  const words = () => ownerLabels[props.locale];
  const [open, setOpen] = createSignal(false);
  const [issue, setIssue] = createSignal('');
  const [note, setNote] = createSignal('');
  const [past, setPast] = createSignal<'stopped' | 'expired'>();
  const [now, setNow] = createSignal(Date.now());
  function show(next: boolean) {
    setOpen(next);
    props.onOpenChange(next);
  }

  const running = () => Boolean(owner.active() ?? owner.starting());
  createEffect(running, on => {
    if (!on) return;
    setNow(Date.now());
    const tick = window.setInterval(() => setNow(Date.now()), 1000);
    return () => clearInterval(tick);
  });
  const left = () => owner.left(owner.active()?.expires_in ?? 0, now());
  const time = () => clock(left());
  const guests = () => owner.active()?.guest_count ?? 0;
  const pending = () => owner.active()?.pending.length ?? 0;
  const all = () => owner.active()?.permission_mode === 'allow_all' && guests() > 0;

  // The stream only says that nothing runs any more. The clock tells why.
  let last: 'starting' | 'active' | undefined;
  let until = 0;
  createEffect(owner.active, session => { if (session) until = Date.now() + session.expires_in * 1000; });
  createEffect(owner.state, state => {
    if (state === 'active' && last !== 'active') props.started();
    if (state === 'idle' && last === 'active') {
      setPast(Date.now() + 1500 < until ? 'stopped' : 'expired');
      props.ended();
    }
    if (state === 'starting') setPast(undefined);
    if (state === 'starting' || state === 'active') last = state;
    else if (state === 'idle') last = undefined;
  });

  const button = () => {
    if (pending()) return t().support + ' ' + pending();
    if (owner.starting()) return t().waiting(clock(Number(choices.duration())));
    if (!owner.active()) return t().support;
    return (all() ? t().allowing : guests() ? t().joined : t().waiting)(time());
  };
  const status = () => {
    if (!props.available) return words().unsupported;
    const start = owner.starting();
    if (start) return t().steps[start.step] + (start.percent == null ? '' : ` ${start.percent}%`);
    const session = owner.active();
    if (session) {
      if (session.notice === 'sending') return t().noticing;
      if (pending()) return t().statusPending(time(), pending());
      return (all() ? t().statusAll : guests() ? t().statusJoined : t().statusWaiting)(time(), guests());
    }
    if (owner.state() === 'disconnected') return words().lost;
    if (owner.state() === 'connecting') return t().connecting;
    const step = owner.failed();
    return step ? words().failures[step] : past() ? t()[past()!] : t().idle;
  };

  function start() {
    choices.save();
    setPast(undefined);
    owner.send({
      type: 'start', ttl_seconds: Number(choices.duration()), command_timeout_seconds: Number(choices.timeout()),
      permission_mode: choices.mode(), note: issue().trim(),
    });
  }
  function stop() {
    const session = owner.active() ?? owner.starting();
    if (session) owner.send({ type: 'stop', session_id: session.session_id });
  }

  const options = [
    {
      id: 'support_ttl_seconds', label: () => t().duration, value: choices.duration,
      options: () => supportOptions.minutes.map(n => ({ value: String(n * 60), label: t().minutes(n) })),
    },
    {
      id: 'support_permission_mode', label: () => t().mode, value: choices.mode,
      options: () => (['approve_each', 'allow_all'] as const).map(value => ({ value, label: t()[value] })),
    },
    {
      id: 'support_command_timeout_seconds', label: () => t().timeout, value: choices.timeout,
      options: () => supportOptions.seconds.map(n => ({ value: String(n), label: t().seconds(n) })),
    },
  ] as const;
  const fixed = () => !props.available || owner.state() !== 'idle' || owner.busy();

  return <>
    <button type="button" class="system-terminal__reconnect recovery-support" aria-haspopup="dialog"
      data-state={pending() ? 'pending' : running() ? 'active' : undefined} onClick={() => show(true)}>{button()}</button>
    <Dialog open={open()} class="recovery-dialog" title={t().title} closeLabel={t().close} onClose={() => show(false)}
      footer={<Button variant="primary" size="sm" onClick={() => show(false)}>{t().close}</Button>}>
      <div class="recovery-support__session">
        <strong role="status">{status()}</strong>
        <Show when={running()} fallback={
          <Show when={owner.state() === 'disconnected'} fallback={
            <Button variant="primary" size="sm" disabled={fixed()} onClick={start}>{t().start}</Button>
          }>
            <Button variant="primary" size="sm" onClick={owner.connect}>{words().retry}</Button>
          </Show>
        }>
          <Button variant="secondary" size="sm" disabled={owner.busy()} onClick={stop}>{t().stop}</Button>
        </Show>
      </div>
      <Show when={owner.error()}>{code => <p role="alert">{words()[code()]}</p>}</Show>
      <Show when={owner.active()?.notice === 'failed' || owner.active()?.notice === 'off' ? owner.active() : undefined}>{session => <>
        <Show when={session().notice === 'failed'}><p role="alert">{words().notices.failed}</p></Show>
        <ShareField kind="url" label={words().url} value={session().guest_url} action={words().copyUrl}
          feedback={result => setNote(words()[result])} />
        <ShareField kind="pin" label={words().pin} value={session().pin} action={words().copyPin}
          feedback={result => setNote(words()[result])} />
        <p class="cw-supporting-text" role="status">{note()}</p>
      </>}</Show>
      <label class="cw-manual-field">
        {t().issue}
        <input type="text" name="issue" autocomplete="off" maxlength={500} placeholder={t().issueHint} value={issue()}
          disabled={fixed()} onInput={event => setIssue(event.currentTarget.value)} />
      </label>
      <div class="recovery-support__options">
        <For each={options}>{row => <div class="recovery-support__option">
          <span aria-hidden="true">{row.label()}</span>
          <SelectField label={row.label()} value={row.value()} onChange={value => choices.choose(row.id, value)}
            options={row.options()} disabled={fixed()} />
        </div>}</For>
      </div>
      <Show when={!running()}>
        <p class="cw-supporting-text">{choices.mode() === 'allow_all' ? words().scope + ' ' + words().automatic : words().scope}</p>
      </Show>
      <Show when={open()}><Toast message={props.notice} /></Show>
    </Dialog>
  </>;
}
