import { createSignal, For, Show } from 'solid-js';
import { supportsFeature, type Capabilities } from '@carrot/protocol';
import { Button, Dialog, Spinner, Switch } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { copyField } from '../copy-field';
import { createConnection } from './connection';
import { labels } from './labels';
import { createPermission } from './permission';
import { roles } from './session';
import './styles.css';

function ApprovalCode(props: { locale: Locale; code: { value: string; deadline: number } }) {
  const t = () => labels[props.locale];
  const [feedback, setFeedback] = createSignal<'copied' | 'manual'>();
  let field!: HTMLInputElement;
  const expires = () => new Date(props.code.deadline).toLocaleTimeString(props.locale);
  function copy() {
    if (Date.now() < props.code.deadline) setFeedback(copyField(field, props.code.value) ? 'copied' : 'manual');
  }
  return (
    <div class="app-prefs-group">
      <div class="app-prefs-group__actions">
        <label class="cw-manual-field">
          {t().code}
          <input id="assistant-code" ref={field} type="text" readonly autocomplete="off" spellcheck={false}
            aria-describedby="assistant-hint" value={props.code.value} onFocus={e => e.currentTarget.select()} />
        </label>
        <Button size="sm" class="assistant-copy" onClick={copy}>{t().copy}</Button>
      </div>
      <p role="status" class="cw-supporting-text">
        {t().expires(expires())}<Show when={feedback()}>{key => ' · ' + t()[key()]}</Show>
      </p>
    </div>
  );
}

function Connection(props: { locale: Locale; changing: boolean; disconnecting: (busy: boolean) => void }) {
  const t = () => labels[props.locale];
  const model = createConnection(props.disconnecting);
  const active = () => model.state() === 'linked' || model.state() === 'screen';
  const session = () => active() || model.state() === 'pending' || model.state() === 'unknown';
  const disabled = () => !!model.busy() || model.state() === 'checking';
  return (
    <section class="assistant-connection app-prefs-sheet" data-state={model.state()} aria-labelledby="assistant-status">
      <div class="app-prefs-group">
        <h2 class="cw-section-title" id="assistant-status">
          <span role="status"><Show when={model.busy()}><Spinner size="sm" /> </Show>{t()[model.state()]}</span>
        </h2>
        <p>{t().device} · <bdi id="assistant-peer">{model.peer()}</bdi></p>
        <p class="cw-supporting-text" id="assistant-hint">{t().hint} <Show when={active()}>{t().keep}</Show></p>
        <Show keyed when={model.code()}>{code => <ApprovalCode locale={props.locale} code={code} />}</Show>
        <Show when={model.codeExpired()}>
          <p class="assistant-code-expired" role="status">{t().codeExpired}</p>
        </Show>
      </div>
      <div class="app-prefs-group">
        <div class="app-prefs-group__actions">
          <Button size="sm" class="assistant-code" variant={active() || model.code() ? 'secondary' : 'primary'}
            disabled={disabled() || model.state() === 'unknown'} onClick={() => void model.run('code')}>
            {session() ? t().renew : t().create}
          </Button>
          <Show when={session()}>
            <Button size="sm" class="assistant-inspect" disabled={disabled()} onClick={() => void model.run('inspect')}>
              {t().refresh}
            </Button>
            <Button size="sm" class="assistant-disconnect" variant="ghost" disabled={disabled() || props.changing}
              aria-haspopup="dialog" onClick={() => model.askDisconnect(true)}>{t().disconnect}</Button>
          </Show>
        </div>
        <Show when={model.error()}>{key => <p role="alert">{t()[key()]}</p>}</Show>
      </div>
      <Show when={model.confirm()}>
        <Dialog open title={t().confirm} closeLabel={t().close} describedBy="assistant-warning"
          onClose={() => model.askDisconnect(false)} footer={<>
            <Button size="sm" onClick={() => model.askDisconnect(false)}>{t().cancel}</Button>
            <Button size="sm" class="assistant-confirm-disconnect" variant="danger" disabled={props.changing}
              onClick={() => void model.run('disconnect')}>{t().disconnect}</Button>
          </>}>
          <p id="assistant-warning"><bdi>{model.peer()}</bdi> · {t().warning}</p>
        </Dialog>
      </Show>
    </section>
  );
}

function PermissionRow(props: { locale: Locale; model: ReturnType<typeof createPermission> }) {
  const t = () => labels[props.locale];
  const model = props.model;
  const label = () => t()[model.role];
  const checking = () => model.state() === 'checking';
  return (
    <li class="system-row" data-permission={model.role} data-state={model.state()} aria-busy={checking() ? 'true' : 'false'}>
      <div class="system-row__copy">
        <strong class="system-row__title">{label()}</strong>
        <Show when={model.error()}>{key =>
          <p class="cw-supporting-text system-row__desc" role="alert">{t()[key()]}</p>
        }</Show>
        <Show when={model.state() === 'unknown'}>
          <div class="app-prefs-group__actions">
            <Button size="sm" class="assistant-permission-retry" onClick={model.refresh}>{t().refresh}</Button>
          </div>
        </Show>
      </div>
      <Show when={checking()}><Spinner size="sm" /></Show>
      <Switch label={label()} checked={model.state() === 'enabled'}
        disabled={checking() || model.state() === 'unknown'} onChange={model.toggle} />
      <Show when={model.confirm()}>
        <Dialog open title={t().allowTitle(label())} closeLabel={t().close} describedBy="assistant-permission-hint"
          onClose={model.cancel} footer={<>
            <Button size="sm" onClick={model.cancel}>{t().cancel}</Button>
            <Button size="sm" class="assistant-confirm-enable" variant="primary" onClick={model.enable}>{t().allow}</Button>
          </>}>
          <p id="assistant-permission-hint">{t().remember} {t().trial}</p>
        </Dialog>
      </Show>
    </li>
  );
}

export function AssistantView(props: { locale: Locale; features: Capabilities }) {
  const [disconnecting, setDisconnecting] = createSignal(false);
  const permissions = roles.map(role => {
    const supported = () => supportsFeature(props.features, `assistant_${role}`);
    return { supported, model: createPermission(role, () => supported() && !disconnecting()) };
  });
  const visible = () => permissions.filter(item => item.supported());
  return (
    <div class="assistant-view app-prefs-sheet">
      <Show when={supportsFeature(props.features, 'assistant_connection')} fallback={
        <p class="assistant-connection" data-state="unsupported" role="status">{labels[props.locale].unsupported}</p>
      }>
        <Connection locale={props.locale} changing={visible().some(item => item.model.state() === 'checking')}
          disconnecting={setDisconnecting} />
      </Show>
      <Show when={visible().length}>
        <section class="assistant-permissions app-prefs-group" aria-labelledby="assistant-permissions">
          <h2 class="cw-section-title" id="assistant-permissions">{labels[props.locale].permissions}</h2>
          <p class="cw-supporting-text">{labels[props.locale].trial}</p>
          <ul class="system-list preference-list">
            <For each={visible()} keyed={item => item.model.role}>{item =>
              <PermissionRow locale={props.locale} model={item().model} />
            }</For>
          </ul>
        </section>
      </Show>
    </div>
  );
}
