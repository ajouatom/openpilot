import { For, Show, createSignal, createUniqueId } from 'solid-js';
import { Button, Dialog, Spinner } from '@carrot/ui';
import type { Capabilities, SshKeyPreview, SshKeyStatus } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { createKeys, validName } from './keys';
import { labels } from './labels';
import './styles.css';

function Fingerprints(props: { keys: SshKeyPreview | SshKeyStatus; locale: Locale }) {
  const t = () => labels[props.locale];
  return (
    <>
      <p class="cw-section-label">{validName(props.keys.username) ? props.keys.username : t().noUser} · {t().count(props.keys.key_count)}</p>
      <Show when={props.keys.fingerprints.length}>
        <ul class="ssh-fingerprints">
          <For each={props.keys.fingerprints}>{key =>
            <li><span class="cw-supporting-text">{key.kind}</span><code>{key.fingerprint}</code></li>
          }</For>
        </ul>
      </Show>
    </>
  );
}

export function SshKeysView(props: { locale: Locale; features: Capabilities }) {
  const keys = createKeys(() => props.features);
  const t = () => labels[props.locale];
  const [confirm, setConfirm] = createSignal(false);
  const messageId = createUniqueId();
  const warningId = createUniqueId();
  let username: HTMLInputElement | undefined;
  let previewHeading: HTMLHeadingElement | undefined;
  let feedback: HTMLParagraphElement | undefined;
  const checking = () => keys.busy() === 'checking';
  const locked = () => !!keys.busy() && !checking();
  const message = () => keys.busy() ?? keys.result();
  const notice = () => {
    const reason = message();
    return reason ? t()[reason] : '';
  };
  const error = () => !keys.busy() && !!keys.result() && !['saved', 'unchanged', 'removed'].includes(keys.result() ?? '');
  const updated = () => {
    const value = keys.current()?.updated_at;
    return value != null && Number.isFinite(new Date(value).valueOf()) ? new Date(value) : undefined;
  };
  const cancel = () => {
    if (locked()) return;
    keys.edit('');
    username?.focus();
  };
  const preview = async (name: string) => {
    const invoker = document.activeElement;
    await keys.preview(name);
    requestAnimationFrame(() => {
      if (document.activeElement !== invoker && document.activeElement !== document.body) return;
      if (keys.candidate()) {
        previewHeading?.parentElement?.scrollIntoView({ block: 'nearest' });
        previewHeading?.focus();
      } else if (error()) feedback?.focus();
    });
  };
  const apply = async (remove: boolean) => {
    if (keys.busy() || (remove && !confirm())) return;
    setConfirm(false);
    await keys.change(remove);
    requestAnimationFrame(() => {
      if (document.activeElement === document.body) feedback?.focus();
    });
  };

  return (
    <div class="device-ssh app-prefs-sheet" onKeyDown={event => {
      if (event.key === 'Escape' && !event.defaultPrevented && !event.isComposing && !confirm()
        && (checking() || keys.candidate())) cancel();
    }}>
      <Show when={keys.supported()} fallback={<p data-ssh="unsupported" role="status">{t().unsupported}</p>}>
        <Show when={keys.current()}>{stored => <>
          <section class="app-prefs-group" data-ssh="current" aria-label={t().current}>
            <h2 class="cw-section-title">{t().current}</h2>
            <Show when={stored().configured} fallback={<p class="cw-supporting-text">{t().none}</p>}>
              <Fingerprints keys={stored()} locale={props.locale} />
              <p class="cw-supporting-text">
                {t().updated}{' '}
                <Show when={updated()} fallback="—">{date =>
                  <time datetime={date().toISOString()}>{date().toLocaleString(props.locale)}</time>
                }</Show>
              </p>
            </Show>
            <Show when={keys.writable()} fallback={<p class="cw-supporting-text" data-ssh="readonly">{t().readonly}</p>}>
              <Show when={stored().configured}>
                <div class="app-prefs-group__actions">
                  <Show when={keys.canPreview() && validName(stored().username)}>
                    <Button size="sm" class="ssh-refresh" disabled={!!keys.busy()}
                      onClick={() => void preview(stored().username)}>{t().refresh}</Button>
                  </Show>
                  <Button size="sm" class="ssh-remove" aria-haspopup="dialog" disabled={!!keys.busy()}
                    onClick={() => { keys.edit(''); setConfirm(true); }}>{t().remove}</Button>
                </div>
              </Show>
              <Show when={!keys.canPreview()}><p class="cw-supporting-text">{t().noPreview}</p></Show>
            </Show>
          </section>
          <Show when={keys.canPreview()}>
            <div class="app-prefs-group">
              <label class="cw-manual-field">
                <span class="cw-section-label">{t().user}</span>
                <input ref={username} id="ssh-username" type="text" autocomplete="off" autocapitalize="none"
                  spellcheck={false} readonly={locked()} value={keys.name()} aria-describedby={messageId}
                  aria-invalid={keys.result() === 'invalid' ? 'true' : undefined}
                  onInput={event => keys.edit(event.currentTarget.value)}
                  onKeyDown={event => {
                    if (event.key === 'Enter' && !event.isComposing && !keys.busy() && validName(keys.name())) {
                      void preview(keys.name());
                    }
                  }} />
              </label>
              <div class="app-prefs-group__actions">
                <Button size="sm" class="ssh-preview" disabled={!!keys.busy() || !validName(keys.name())}
                  onClick={() => void preview(keys.name())}>{t().lookup}</Button>
                <Show when={checking()}><Button size="sm" class="ssh-cancel" onClick={cancel}>{t().cancel}</Button></Show>
              </div>
            </div>
            <Show when={keys.candidate()}>{next =>
              <section class="app-prefs-group" data-ssh="preview" aria-label={t().preview}>
                <h2 ref={previewHeading} class="cw-section-title" tabindex="-1">{t().preview}</h2>
                <Fingerprints keys={next()} locale={props.locale} />
                <p>{t().authorization} {stored().configured ? t().replacing : ''}</p>
                <div class="app-prefs-group__actions">
                  <Button size="sm" class="ssh-cancel" disabled={!!keys.busy()} onClick={cancel}>{t().cancel}</Button>
                  <Button size="sm" class="ssh-apply" variant="primary" disabled={!!keys.busy()} onClick={() => void apply(false)}>
                    {stored().configured ? t().replace : t().add}
                  </Button>
                </div>
              </section>
            }</Show>
          </Show>
          <Show when={confirm() && stored().configured && keys.writable()}>
            <Dialog open class="ssh-confirm" title={t().confirm} closeLabel={t().close} describedBy={warningId}
              onClose={() => setConfirm(false)} footer={<>
                <Button size="sm" onClick={() => setConfirm(false)}>{t().cancel}</Button>
                <Button size="sm" variant="danger" disabled={!!keys.busy()} onClick={() => void apply(true)}>{t().remove}</Button>
              </>}>
              <p class="cw-section-label">{validName(stored().username) ? stored().username : t().noUser} · {t().count(stored().key_count)}</p>
              <p id={warningId}>{t().warning}</p>
            </Dialog>
          </Show>
        </>}</Show>
        <div class="app-prefs-group__actions">
          <p ref={feedback} class="cw-supporting-text" id={messageId} tabindex="-1"
            data-ssh={error() ? 'error' : 'notice'} data-reason={message()} role={error() ? 'alert' : 'status'}>
            <Show when={keys.busy()}><Spinner size="sm" /> </Show>
            {notice()}
          </p>
          <Show when={!keys.current() && error()}>
            <Button size="sm" onClick={() => void keys.load()}>{t().retry}</Button>
          </Show>
        </div>
      </Show>
    </div>
  );
}
