import { createEffect, createSignal, Show } from 'solid-js';
import { apiJson, supportsFeature, type Capabilities } from '@carrot/protocol';
import { Button, Dialog, Spinner } from '@carrot/ui';
import { PreferenceRow } from '@/shared/ui/preference-row';
import type { Locale } from '@/shared/lib/shell-copy';
import { preferenceLabels } from './labels';
import { UploadTargetPreference } from './upload-target';

const path = '/api/v1/web-settings/upload';

export function UploadPreference(props: { features: Capabilities; locale: Locale }) {
  return (
    <Show when={supportsFeature(props.features, 'read_upload_target')}
      fallback={<LegacyUploadPreference features={props.features} locale={props.locale} />}>
      <UploadTargetPreference features={props.features} locale={props.locale} />
    </Show>
  );
}

function LegacyUploadPreference(props: { features: Capabilities; locale: Locale }) {
  const t = () => preferenceLabels[props.locale];
  const supported = () => supportsFeature(props.features, 'read_upload_preference');
  const writable = () => supportsFeature(props.features, 'reset_upload_preference');
  const [stored, setStored] = createSignal<boolean>();
  const [status, setStatus] = createSignal<'loading' | 'ready' | 'error' | 'saving' | 'saved' | 'unknown'>('loading');
  const [confirm, setConfirm] = createSignal(false);
  const [attempt, setAttempt] = createSignal(0);
  let visit: AbortController | undefined;
  let summary: HTMLParagraphElement | undefined;

  async function load(signal: AbortSignal, reset = false) {
    const data = await apiJson('get', path, { signal }).catch(() => undefined);
    if (signal.aborted) return;
    const value = typeof data?.stored === 'boolean' ? data.stored : undefined;
    setStored(value);
    if (reset) setStatus(value === false ? 'saved' : 'unknown');
    else setStatus(value === undefined ? 'error' : 'ready');
    if (reset) summary?.focus({ preventScroll: true });
  }

  createEffect(() => [props.features, attempt()], () => {
    setConfirm(false);
    setStatus('loading');
    setStored(undefined);
    if (!supported()) return;
    const request = visit = new AbortController();
    void load(request.signal);
    return () => request.abort();
  });

  async function reset() {
    const signal = visit?.signal;
    if (!signal || signal.aborted || !writable() || !stored() || status() !== 'ready') return;
    setStatus('saving');
    setConfirm(false);
    // Re-read even if the receipt was lost. Never send a second deletion.
    await apiJson('delete', path, { signal, expectedStatus: 204 }).catch(() => undefined);
    if (!signal.aborted) await load(signal, true);
  }

  return (
    <Show when={supported()}>
      <section class="app-prefs-group" aria-label={t().upload}>
        <ul class="system-list preference-list">
          <PreferenceRow label={t().upload} help={stored() === undefined ? undefined : stored() ? t().stored : t().none}>
            <Show when={stored() && writable()}>
              <Button size="sm" disabled={status() !== 'ready'} onClick={() => setConfirm(true)}>{t().reset}</Button>
            </Show>
          </PreferenceRow>
        </ul>
        <p class="cw-supporting-text" role="status" tabindex="-1" ref={summary}>
          <Show when={status() === 'loading' || status() === 'saving'}>
            <Spinner size="sm" /> {status() === 'loading' ? t().loading : t().saving}
          </Show>
          <Show when={status() === 'saved'}>{t().cleared}</Show>
          <Show when={status() === 'ready' && !writable()}>{t().readOnly}</Show>
        </p>
        <Show when={status() === 'unknown' || status() === 'error'}>
          <div class="app-prefs-group__actions">
            <p role="alert">{status() === 'unknown' ? t().unknown : t().loadError}</p>
            <Button size="sm" onClick={() => setAttempt(n => n + 1)}>{t().retry}</Button>
          </div>
        </Show>
        <Dialog open={confirm()} title={t().confirm} closeLabel={t().close} onClose={() => setConfirm(false)}
          footer={<>
            <Button size="sm" onClick={() => setConfirm(false)}>{t().cancel}</Button>
            <Button size="sm" variant="danger" onClick={() => void reset()}>{t().reset}</Button>
          </>}>
          <p>{t().resetHelp}</p>
        </Dialog>
      </section>
    </Show>
  );
}
