import { Show, createEffect, createSignal, onCleanup } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { Button, Dialog, SelectField } from '@carrot/ui';
import { supportOptions } from '@/entities/terminal';
import { t, type MessageKey } from '@/shared/i18n';

export function SupportPreview(props: {
  onClose: (active: boolean) => void;
  children?: JSX.Element;
  headerActions?: JSX.Element;
  output: string;
  connected: boolean;
  commands: string[];
  run: (command: string) => void;
}) {
  const [duration, setDuration] = createSignal('30');
  const [timeout, setTimeoutSeconds] = createSignal('30');
  const [mode, setMode] = createSignal('approve_each');
  const [remaining, setRemaining] = createSignal(0);
  const [guest, setGuest] = createSignal(false);
  const [command, setCommand] = createSignal('pwd');
  const [pending, setPending] = createSignal(0);
  const [message, setMessage] = createSignal<MessageKey>();
  let end = 0;
  let deadline = 0;
  let timer: number | undefined;
  const active = () => remaining() > 0;
  const each = () => mode() === 'approve_each';
  const clock = () => [Math.floor(remaining() / 60), remaining() % 60]
    .map((value) => String(value).padStart(2, '0')).join(':');

  let preview: HTMLPreElement | undefined;
  createEffect(() => guest() && props.output, () => {
    if (preview?.isConnected) preview.scrollTop = preview.scrollHeight;
  });

  // A pending command belongs to the terminal connection that received it.
  createEffect(() => props.connected, (connected) => {
    if (connected || !deadline) return;
    deadline = 0;
    setPending(0);
  });

  function leave() {
    setGuest(false);
    setMessage(undefined);
    deadline = 0;
    setPending(0);
  }
  function expire() {
    clearInterval(timer);
    leave();
    setRemaining(0);
    setMessage('termExpired');
  }
  function tick() {
    const now = Date.now();
    if (now >= end) return expire();
    setRemaining(Math.ceil((end - now) / 1000));
    if (deadline && deadline <= now) {
      deadline = 0;
      setMessage('termTimedOut');
    }
    setPending(Math.ceil(Math.max(0, deadline - now) / 1000));
  }
  function start() {
    leave();
    end = Date.now() + Number(duration()) * 60000;
    clearInterval(timer);
    timer = window.setInterval(tick, 1000);
    tick();
  }
  onCleanup(() => clearInterval(timer));

  function decide(approve: boolean) {
    if (Date.now() >= end || (each() && deadline <= Date.now())) return tick();
    deadline = 0;
    setPending(0);
    if (!approve) return setMessage('termRejected');
    if (!props.connected) return setMessage('termReconnectFirst');
    props.run(command());
    setMessage(undefined);
  }
  function request() {
    if (!each()) return decide(true);
    setMessage(undefined);
    deadline = Date.now() + Number(timeout()) * 1000;
    tick();
  }

  return (
    <Dialog open headerActions={props.headerActions} title={t('termSupport')} closeLabel={t('close')} onClose={() => props.onClose(active())}
      footer={<Show when={active()} fallback={
        <Button variant="primary" onClick={start}>{t('termStart')}</Button>
      }>
        <Button variant="danger" onClick={() => props.onClose(true)}>{t('systemSupportEnd')}</Button>
      </Show>}>
      <div class="terminal-support">
        <p class="cw-supporting-text">{t('systemSupportPreview')}</p>
        <section class="support-preview" aria-label={t('termGuest')}>
          <div class="support-settings" hidden={active()}>
            <label>{t('termDuration')}
              <SelectField label={t('termDuration')} disabled={active()} value={duration()} onChange={setDuration}
                options={supportOptions.minutes.map(n => ({ value: String(n), label: t('termMinutes', { n }) }))} />
            </label>
            <label>{t('termMode')}
              <SelectField label={t('termMode')} disabled={active()} value={mode()} onChange={setMode}
                options={[{ value: 'approve_each', label: t('termEach') }, { value: 'allow_all', label: t('termAll') }]} />
            </label>
            <Show when={each()}>
              <label>{t('termTimeout')}
                <SelectField label={t('termTimeout')} disabled={active()} value={timeout()} onChange={setTimeoutSeconds}
                  options={supportOptions.seconds.map(n => ({ value: String(n), label: t('termSeconds', { n }) }))} />
              </label>
            </Show>
          </div>
          <label class="cw-manual-field" hidden={active()}>
            {t('termIssue')}
            <input type="text" name="issue" autocomplete="off" disabled={active()} />
          </label>
          <Show when={active()}>
            <div class="support-actions">
              <strong role="timer">{t('termLeft', { time: clock() })}</strong>
              <Button variant="secondary" onClick={expire}>{t('termExpire')}</Button>
            </div>
            <strong>{t('termGuest')}</strong>
            <Show when={guest()} fallback={
              <Button variant="primary" onClick={() => {
                if (Date.now() >= end) return expire();
                setMessage(undefined);
                setGuest(true);
              }}>{t('termJoin')}</Button>
            }>
              <pre ref={(element: HTMLPreElement) => { preview = element; }} class="support-output" tabindex="0" aria-label={t('termGuest')}>{props.output}</pre>
              <div class="support-actions">
                <SelectField label={t('termGuestCommand')} disabled={pending() > 0} value={command()} onChange={setCommand}
                  options={props.commands.map(value => ({ value, label: value }))} />
                <Button variant="primary" disabled={pending() > 0 || !props.connected} onClick={request}>
                  {each() ? t('termSend') : t('termRun')}
                </Button>
                <Button variant="secondary" onClick={leave}>{t('termLeave')}</Button>
              </div>
              <Show when={!props.connected}><p role="status">{t('termReconnectFirst')}</p></Show>
              <Show when={pending() > 0}>
                <strong>{t('termPending')} · <code>{command()}</code> · {t('termSeconds', { n: pending() })}</strong>
                <div class="support-actions">
                  <Button variant="primary" disabled={!props.connected} onClick={() => decide(true)}>{t('termAllow')}</Button>
                  <Button variant="secondary" onClick={() => decide(false)}>{t('termReject')}</Button>
                </div>
              </Show>
            </Show>
          </Show>
          <Show when={message()}>{key => <span role="status">{t(key())}</span>}</Show>
        </section>
        {props.children}
      </div>
    </Dialog>
  );
}
