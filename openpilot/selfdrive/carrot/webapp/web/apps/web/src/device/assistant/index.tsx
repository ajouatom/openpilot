import { createEffect, createSignal, For, Show } from 'solid-js';
import { supportsFeature, type Capabilities } from '@carrot/protocol';
import { Button, Dialog, ProgressBar, Spinner, Switch } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { ConfirmDialog } from '../ConfirmDialog';
import { copyField } from '../copy-field';
import type { CommandSource } from './commands';
import { createConnection } from './connection';
import { labels } from './labels';
import { createPermission } from './permission';
import { accountAddress, phoneRelay } from './relay';
import { roles } from './session';
import './styles.css';

type Permission = ReturnType<typeof createPermission>;

function ApprovalCode(props: { locale: Locale; keep: boolean; code: { value: string; issued: number; deadline: number } }) {
  const t = () => labels[props.locale];
  const [feedback, setFeedback] = createSignal<'copied' | 'manual'>();
  const [now, setNow] = createSignal(Date.now());
  createEffect(() => props.code.deadline, () => {
    const timer = window.setInterval(() => setNow(Date.now()), 1000);
    return () => clearInterval(timer);
  });
  const seconds = () => Math.max(0, Math.ceil((props.code.deadline - now()) / 1000));
  const clock = () => Math.floor(seconds() / 60) + ':' + String(seconds() % 60).padStart(2, '0');
  let field!: HTMLInputElement;
  function copy() {
    if (Date.now() < props.code.deadline) setFeedback(copyField(field, props.code.value) ? 'copied' : 'manual');
  }
  return (
    <>
      <strong role="timer">{t().code} · {t().left(clock())}</strong>
      <ProgressBar ariaLabel={t().code} max={(props.code.deadline - props.code.issued) / 1000} value={seconds()} />
      <p class="cw-supporting-text" id="assistant-hint">{t().hint}{props.keep ? ' ' + t().keep : ''}</p>
      <div class="as-actions">
        <label class="cw-manual-field">
          <input id="assistant-code" ref={field} type="text" readonly autocomplete="off" spellcheck={false}
            aria-label={t().code} aria-describedby="assistant-hint" value={props.code.value} onFocus={e => e.currentTarget.select()} />
        </label>
        <Button class="assistant-copy" variant="secondary" onClick={copy}>{t().copy}</Button>
      </div>
      <p role="status" class="as-result"><Show when={feedback()}>{key => t()[key()]}</Show></p>
    </>
  );
}

function Setup(props: { locale: Locale }) {
  let address!: HTMLInputElement;
  const [copied, setCopied] = createSignal<boolean>();
  const t = () => labels[props.locale];
  return (
    <details>
      <summary>{t().setup}</summary>
      <div class="as-stack">
        <a href="https://chatgpt.com/plugins" rel="noopener noreferrer" target="_blank">{t().plugins}</a>
        <p class="cw-supporting-text">{t().guide}</p>
        <div class="as-actions">
          <label class="cw-manual-field"><input ref={address} readonly value={accountAddress}
            aria-label={t().address} onFocus={event => event.currentTarget.select()} /></label>
          <Button variant="secondary" onClick={() => setCopied(copyField(address, accountAddress))}>{t().address}</Button>
        </div>
        <p class="cw-supporting-text" role="status">{copied() === undefined ? '' : copied() ? t().copied : t().manual}</p>
        <p class="cw-supporting-text">{t().reconnect}</p>
        <a href="https://chatgpt.com/settings/plugins-settings" rel="noopener noreferrer" target="_blank">{t().access}</a>
        <a href="https://play.google.com/store/apps/details?id=com.openai.chatgpt" rel="noopener noreferrer" target="_blank">{t().install}</a>
      </div>
      <p class="cw-supporting-text">{t().approvals}</p>
    </details>
  );
}

function Connection(props: {
  locale: Locale; changing: boolean; disconnecting: (busy: boolean) => void;
  commands: CommandSource; onStatus: (text?: string) => void;
}) {
  const t = () => labels[props.locale];
  const model = createConnection(props.commands.direct(), props.disconnecting, props.commands.lost);
  const active = () => model.state() === 'linked' || model.state() === 'screen';
  const session = () => active() || model.state() === 'pending' || model.state() === 'unknown';
  // A tap while a request runs is ignored, so the button keeps the focus.
  const disabled = () => !model.busy() && model.state() === 'checking';
  createEffect(() => t()[model.state()], text => {
    props.onStatus(text);
    return () => props.onStatus(undefined);
  });
  return (
    <section class="as-panel assistant-connection" data-state={model.state()} aria-labelledby="as-connect">
      <h2 class="cw-section-title" id="as-connect">{t().pair}<Show when={model.busy()}> <Spinner size="sm" /></Show></h2>
      <Setup locale={props.locale} />
      <Show when={model.error()}>{key => <p role="alert">{t()[key()]}</p>}</Show>
      <div class="as-actions">
        <Button class="assistant-code" variant={model.code() ? 'secondary' : 'primary'}
          disabled={disabled() || model.state() === 'unknown'} onClick={() => void model.run('code')}>
          {model.code() ? t().renew : t().create}
        </Button>
        <Show when={session()}>
          <Button class="assistant-disconnect" variant="secondary" disabled={disabled() || props.changing}
            aria-haspopup="dialog" onClick={() => model.askDisconnect(true)}>{t().disconnect}</Button>
        </Show>
      </div>
      <Show keyed when={model.code()}>{code => <ApprovalCode locale={props.locale} keep={active()} code={code} />}</Show>
      <Show when={model.codeExpired()}><p class="assistant-code-expired" role="status">{t().codeExpired}</p></Show>
      <details class="assistant-details" open={model.state() === 'unknown'}>
        <summary>{t().details}</summary>
        <div class="as-stack">
          <strong>{t()[model.state()]}</strong>
          <span>{t().device} · <bdi id="assistant-peer">{model.peer()}</bdi></span>
          <Show when={session()}>
            <Button class="assistant-inspect" variant="secondary" disabled={disabled()} onClick={() => void model.run('inspect')}>{t().refresh}</Button>
          </Show>
        </div>
      </details>
      <ConfirmDialog class="assistant-confirm-disconnect" open={model.confirm()} title={t().disconnect} body={t().warning} confirmLabel={t().disconnect}
        cancelLabel={t().cancel} closeLabel={t().close} disabled={props.changing}
        onConfirm={() => void model.run('disconnect')} onClose={() => model.askDisconnect(false)} />
    </section>
  );
}

function Unsupported(props: { locale: Locale; onStatus: (text?: string) => void }) {
  const t = () => labels[props.locale];
  createEffect(() => t().idle, text => {
    props.onStatus(text);
    return () => props.onStatus(undefined);
  });
  return (
    <section class="as-panel assistant-connection" data-state="unsupported" aria-labelledby="as-connect">
      <h2 class="cw-section-title" id="as-connect">{t().pair}</h2>
      <p role="status">{t().unsupported}</p>
      <div class="as-actions"><Button class="assistant-code" variant="primary" disabled>{t().create}</Button></div>
    </section>
  );
}

function PermissionRow(props: { locale: Locale; model: Permission }) {
  const t = () => labels[props.locale];
  const model = props.model;
  const label = () => t()[model.role];
  const checking = () => model.state() === 'checking';
  return (
    <li class="as-row" data-permission={model.role} data-state={model.state()} aria-busy={checking() ? 'true' : 'false'}>
      <div class="as-row__copy">
        <span>{label()}</span>
        <Show when={model.role === 'drive'}><p class="cw-supporting-text">{t().shared.drive}</p></Show>
        <Show when={model.error()}>{key => <p class="cw-supporting-text" role="alert">{t()[key()]}</p>}</Show>
        <Show when={model.state() === 'unknown'}>
          <Button size="sm" variant="secondary" class="assistant-permission-retry" onClick={model.refresh}>{t().refresh}</Button>
        </Show>
      </div>
      <Switch label={label()} checked={model.state() === 'enabled'}
        disabled={model.state() === 'unknown'} onChange={model.toggle} />
      <Show when={model.confirm()}>
        <Dialog open title={t().allowTitle(label())} closeLabel={t().close} describedBy="assistant-permission-hint"
          onClose={model.cancel} footer={<>
            <Button variant="secondary" onClick={model.cancel}>{t().cancel}</Button>
            <Button class="assistant-confirm-enable" variant="primary" onClick={model.enable}>{t().allow}</Button>
          </>}>
          <p id="assistant-permission-hint">{t().shared[model.role]} {t().remember}</p>
        </Dialog>
      </Show>
    </li>
  );
}

function Voice(props: { locale: Locale; commands: CommandSource }) {
  const t = () => labels[props.locale];
  const app = /\bCarrotAssistPhone\/1\b/.test(navigator.userAgent);
  const samples = () => [
    { source: t().phone, lines: t().phoneSamples }, { source: t().chat, lines: t().chatSamples },
  ];
  const result = () => {
    const last = props.commands.received();
    if (!last) return;
    const text = t()[`${last.channel}${last.done ? 'Done' : 'Failed'}`];
    return { text, time: new Date(last.at).toLocaleTimeString(props.locale) };
  };
  return (
    <section class="as-panel" aria-labelledby="as-voice">
      <h2 class="cw-section-title" id="as-voice">{t().voice}</h2>
      <p class="cw-supporting-text">{t().voiceHint}</p>
      <div class="as-row">
        <span>{t().app}</span>
        <span class="cw-supporting-text">{app ? t().appOn : t().appOff}</span>
      </div>
      <For each={samples()} keyed={item => item.source}>{item =>
        <div class="as-sample">
          <h3 class="cw-section-label">{item().source}</h3>
          <ul><For each={item().lines}>{line => <li>“{line}”</li>}</For></ul>
        </div>
      }</For>
      <div role="status" class="as-result">
        <Show when={result()}>{last => <>
          <p class="cw-section-label">{t().last} · {last().time}</p>
          <p id="assistant-last">{last().text}</p>
        </>}</Show>
      </div>
    </section>
  );
}

export function AssistantView(props: { locale: Locale; features: Capabilities; commands: CommandSource; onStatus: (text?: string) => void }) {
  const [disconnecting, setDisconnecting] = createSignal(false);
  const permissions = roles.map(role => {
    const supported = () => supportsFeature(props.features, `assistant_${role}`);
    return { supported, model: createPermission(role, () => supported() && !disconnecting()) };
  });
  const visible = () => permissions.filter(item => item.supported());
  return (
    <div class="assistant-view as-layout">
      <div class="as-stack">
        <Show when={phoneRelay(props.features) || supportsFeature(props.features, 'assistant_connection')}
          fallback={<Unsupported locale={props.locale} onStatus={props.onStatus} />}>
          <Connection locale={props.locale} changing={visible().some(item => item.model.state() === 'checking')}
            disconnecting={setDisconnecting} commands={props.commands} onStatus={props.onStatus} />
        </Show>
        <section class="as-panel assistant-permissions" aria-labelledby="as-permissions">
          <h2 class="cw-section-title" id="as-permissions">{labels[props.locale].permissions}</h2>
          <Show when={visible().length} fallback={<p class="cw-supporting-text">{labels[props.locale].noAccess}</p>}>
            <ul><For each={visible()} keyed={item => item.model.role}>{item =>
              <PermissionRow locale={props.locale} model={item().model} />
            }</For></ul>
          </Show>
        </section>
      </div>
      <Voice locale={props.locale} commands={props.commands} />
    </div>
  );
}
