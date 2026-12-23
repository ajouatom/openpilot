import { createSignal, Show } from 'solid-js';
import { supportsFeature, type Capabilities } from '@carrot/protocol';
import { Button, Dialog, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { copyField } from '../copy-field';
import { createConnection } from './connection';
import { labels } from './labels';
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

function Connection(props: { locale: Locale }) {
  const t = () => labels[props.locale];
  const model = createConnection();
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
            <Button size="sm" class="assistant-disconnect" variant="ghost" disabled={disabled()}
              aria-haspopup="dialog" onClick={() => model.askDisconnect(true)}>{t().disconnect}</Button>
          </Show>
        </div>
        <Show when={model.error()}>{key => <p role="alert">{t()[key()]}</p>}</Show>
      </div>
      <Show when={model.confirm()}>
        <Dialog open title={t().confirm} closeLabel={t().close} describedBy="assistant-warning"
          onClose={() => model.askDisconnect(false)} footer={<>
            <Button size="sm" onClick={() => model.askDisconnect(false)}>{t().cancel}</Button>
            <Button size="sm" class="assistant-confirm-disconnect" variant="danger"
              onClick={() => void model.run('disconnect')}>{t().disconnect}</Button>
          </>}>
          <p id="assistant-warning"><bdi>{model.peer()}</bdi> · {t().warning}</p>
        </Dialog>
      </Show>
    </section>
  );
}

export function AssistantView(props: { locale: Locale; features: Capabilities }) {
  return (
    <Show when={supportsFeature(props.features, 'assistant_connection')} fallback={
      <p class="assistant-connection" data-state="unsupported" role="status">{labels[props.locale].unsupported}</p>
    }>
      <Connection locale={props.locale} />
    </Show>
  );
}
