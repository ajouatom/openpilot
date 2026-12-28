import { For, Show, createEffect, createSignal } from 'solid-js';
import { Button } from '@carrot/ui';
import type { Capabilities, SshKeyPreview, SshKeyStatus } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { ConfirmDialog } from '../ConfirmDialog';
import { createKeys, validName } from './keys';
import { labels } from './labels';
import '../diagnostics/depth.css';

const fingerprints = (keys: SshKeyPreview | SshKeyStatus) =>
  keys.fingerprints.map(key => key.kind.replace(/^ssh-/, '') + ' · ' + key.fingerprint);

export function SshKeysView(props: { locale: Locale; features: Capabilities; onChange?: (keys: number) => void }) {
  const keys = createKeys(() => props.features);
  createEffect(() => keys.current()?.key_count, count => {
    if (count !== undefined) props.onChange?.(count);
  });
  const t = () => labels[props.locale];
  const [confirm, setConfirm] = createSignal(false);
  const locked = () => !!keys.busy() && keys.busy() !== 'checking';
  const message = () => keys.busy() ?? keys.result() ?? (keys.candidate() ? 'valid' : undefined);
  const error = () => !keys.busy() && !!keys.result() && !['saved', 'unchanged', 'removed'].includes(keys.result()!);
  const notice = () => {
    const reason = message();
    if (reason !== 'valid') return reason ? t()[reason] : '';
    return t().valid(keys.candidate()!.key_count) + (keys.current()?.configured ? ' ' + t().replacing : '');
  };
  const account = (stored: SshKeyStatus) => stored.configured
    ? validName(stored.username) ? stored.username : t().noUser : t().none;

  return (
    <Show when={keys.supported()} fallback={<p data-ssh="unsupported" role="status">{t().unsupported}</p>}>
      <div class="diag-depth device-ssh" onKeyDown={event => {
        if (event.key === 'Escape' && !event.defaultPrevented && !event.isComposing && !locked() && !confirm()
          && (keys.busy() || keys.candidate())) keys.edit(keys.name());
      }}>
        <Show when={keys.current()}>{stored => <>
          <p class="cw-section-label" data-ssh="current">{t().current} · {account(stored())}</p>
          <p class="cw-supporting-text">{t().authorization}</p>
          <Show when={stored().configured}>
            <ul><For each={fingerprints(stored())}>{value => <li><code>{value}</code></li>}</For></ul>
            <Show when={keys.writable()}>
              <div class="diag-actions">
                <Show when={keys.canPreview() && validName(stored().username)}>
                  <Button size="sm" variant="secondary" onClick={() => void keys.preview(stored().username)}>{t().refresh}</Button>
                </Show>
                <Button size="sm" variant="secondary" aria-haspopup="dialog" aria-label={t().remove + ' · ' + account(stored())}
                  onClick={() => { if (!locked()) setConfirm(true); }}>{t().remove}</Button>
              </div>
            </Show>
          </Show>
          <Show when={keys.canPreview()} fallback={
            <p class="cw-supporting-text" data-ssh="readonly">{keys.writable() ? t().noPreview : t().readonly}</p>
          }>
            <label class="system-row__copy">
              <span class="cw-supporting-text">{t().user}</span>
              <input id="ssh-username" class="diag-field" type="text" autocomplete="off" autocapitalize="none"
                spellcheck={false} readonly={locked()} value={keys.name()}
                aria-invalid={keys.result() === 'invalid' ? 'true' : undefined}
                onInput={event => keys.edit(event.currentTarget.value)}
                onKeyDown={event => {
                  if (event.key === 'Enter' && !event.isComposing) void keys.check();
                }} />
            </label>
            <div class="diag-actions">
              <Button size="sm" variant="secondary" onClick={() => void keys.check()}>{t().lookup}</Button>
              <Button size="sm" variant="primary" disabled={!!keys.busy() || !keys.candidate()} onClick={() => void keys.change(false)}>
                {stored().configured ? t().replace : t().add}
              </Button>
            </div>
          </Show>
          <ConfirmDialog open={confirm() && stored().configured && keys.writable()} title={t().remove}
            body={t().confirm(account(stored())) + ' ' + t().warning} confirmLabel={t().remove} cancelLabel={t().cancel} closeLabel={t().close}
            disabled={!!keys.busy()} onClose={() => setConfirm(false)} onConfirm={() => {
              setConfirm(false);
              void keys.change(true);
            }} />
        </>}</Show>
        <Show when={message()}>{reason =>
          <p data-reason={reason()} role={error() ? 'alert' : 'status'}>{notice()}</p>
        }</Show>
        <Show when={keys.candidate()}>{next =>
          <p class="cw-supporting-text" data-ssh="preview">{fingerprints(next()).join(' / ')}</p>
        }</Show>
        <Show when={!keys.current() && error()}>
          <Button size="sm" variant="secondary" onClick={() => void keys.load()}>{t().retry}</Button>
        </Show>
      </div>
    </Show>
  );
}
