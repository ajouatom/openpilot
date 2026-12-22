import { createEffect, createSignal, createUniqueId, Show } from 'solid-js';
import { apiJson, HttpError, supportsFeature, type Capabilities, type UploadTarget } from '@carrot/protocol';
import { Button, Dialog, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { PreferenceRow } from '@/shared/ui/preference-row';
import { uploadLabels } from './upload-labels';

const path = '/api/v1/web-settings/upload/target';
type Notice = 'connected' | 'unreachable' | 'saved' | 'cleared' | 'unknown' | 'conflict' | 'failed' | 'invalidAddress';

function origin(address: string) {
  if (!/^https?:\/\/[^/@]+(?:\/|$)/i.test(address) || /[\s?#\\]/.test(address)) return '';
  try {
    const url = new URL(address);
    return url.port === '0' ? '' : url.origin;
  } catch {
    return '';
  }
}

function valid(target: UploadTarget) {
  return typeof target?.revision === 'string' && !!target.revision && typeof target.stored === 'boolean'
    && typeof target.managed === 'boolean' && typeof target.origin === 'string' && typeof target.default_origin === 'string';
}

export function UploadTargetPreference(props: { features: Capabilities; locale: Locale }) {
  const t = () => uploadLabels[props.locale];
  const [target, setTarget] = createSignal<UploadTarget>();
  const [busy, setBusy] = createSignal<'loading' | 'checking' | 'saving' | undefined>('loading');
  const [notice, setNotice] = createSignal<Notice>();
  const [draft, setDraft] = createSignal<'empty' | 'invalid' | 'valid'>();
  const [confirm, setConfirm] = createSignal(false);
  const [attempt, setAttempt] = createSignal(0);
  const editable = () => !target()?.managed && supportsFeature(props.features, 'update_upload_target');
  const checkable = () => supportsFeature(props.features, 'test_upload_target');
  const helpId = createUniqueId();
  const statusId = createUniqueId();
  let visit: AbortController | undefined;
  let input: HTMLInputElement | undefined;
  let status: HTMLParagraphElement | undefined;

  // Keep the draft in the input only. The stored path is never supplied by the host.
  function close() {
    if (input) input.value = '';
    setDraft(undefined);
    setConfirm(false);
    setNotice(undefined);
  }

  function finish(result?: Notice) {
    setBusy(undefined);
    setNotice(result);
    if (result && document.activeElement === document.body) status?.focus({ preventScroll: true });
  }

  async function read(signal: AbortSignal, result?: Notice) {
    const data = await apiJson('get', path, { signal }).catch(() => undefined);
    if (signal.aborted) return;
    setTarget(data && valid(data) ? data : undefined);
    finish(result);
  }

  createEffect(() => [props.features, attempt()], () => {
    const request = visit = new AbortController();
    close();
    setTarget(undefined);
    setBusy('loading');
    window.addEventListener('pagehide', close, { signal: request.signal });
    void read(request.signal);
    return () => {
      request.abort();
      if (input) input.value = '';
    };
  });

  async function check() {
    const signal = visit?.signal;
    if (!signal || signal.aborted || !target() || busy() || !checkable() || draft() === 'invalid') return;
    const body = draft() && editable() && input ? { address: input.value.trim() } : {};
    setBusy('checking');
    try {
      await apiJson('post', '/api/v1/web-settings/upload/test', { signal, body, expectedStatus: 204, timeoutMs: 15000 });
      if (!signal.aborted) finish('connected');
    } catch (error) {
      if (!signal.aborted) finish(error instanceof HttpError && error.status === 400 ? 'invalidAddress' : 'unreachable');
    }
  }

  async function save() {
    const signal = visit?.signal;
    const current = target();
    if (!signal || signal.aborted || !current || busy() || !editable() || !input || !draft()) return;
    const address = input.value.trim();
    if (!address && (!current.stored || !confirm())) return;
    if (address && !origin(address)) return finish('invalidAddress');
    setConfirm(false);
    setBusy('saving');
    try {
      const data = await apiJson('patch', path, { signal, body: { address, revision: current.revision } });
      if (signal.aborted) return;
      if (!valid(data) || data.stored !== !!address) throw new HttpError('invalid');
      close();
      setTarget(data);
      finish(address ? 'saved' : 'cleared');
    } catch (error) {
      if (signal.aborted) return;
      const code = error instanceof HttpError ? error.status : undefined;
      if (code === 400) return finish('invalidAddress');
      // A revision conflict or missing receipt requires a fresh read, never a repeated write.
      close();
      await read(signal, code === 409 ? 'conflict' : code === 403 ? 'failed' : 'unknown');
    }
  }

  function description(current: UploadTarget) {
    const source = current.managed ? t().managed : current.stored ? t().stored : t().default;
    return [source, origin(current.origin) || t().unavailable, !editable() && !current.managed && t().readOnly]
      .filter(Boolean).join(' · ');
  }

  const feedback = () => {
    const key = busy() ?? (draft() === 'invalid' ? 'invalidAddress' : notice());
    return key ? t()[key] : '';
  };

  return (
    <section class="app-prefs-group" aria-label={t().upload}>
      <Show when={target()}>{current => <>
        <ul class="system-list preference-list">
          <PreferenceRow label={t().upload} help={description(current())}>
            <Show when={!draft()}>
              <div class="app-prefs-group__actions">
                <Show when={checkable() && origin(current().origin)}>
                  <Button size="sm" disabled={!!busy()} onClick={() => void check()}>{t().test}</Button>
                </Show>
                <Show when={editable()}>
                  <Button size="sm" disabled={!!busy()} onClick={() => {
                    setNotice(undefined);
                    setDraft('empty');
                    queueMicrotask(() => input?.focus());
                  }}>{t().edit}</Button>
                </Show>
              </div>
            </Show>
          </PreferenceRow>
        </ul>
        <Show when={draft() && editable()}>
          <label class="cw-manual-field">
            {t().address}
            <input ref={input} type="url" inputmode="url" autocomplete="off" spellcheck={false}
              readonly={!!busy()} aria-describedby={helpId + ' ' + statusId} aria-invalid={draft() === 'invalid' ? 'true' : undefined}
              onInput={event => {
                const value = event.currentTarget.value.trim();
                setDraft(!value ? 'empty' : origin(value) ? 'valid' : 'invalid');
                setNotice(undefined);
              }} />
          </label>
          <p class="cw-supporting-text" id={helpId}>{t().help} {origin(current().default_origin)}</p>
          <div class="app-prefs-group__actions">
            <Button size="sm" disabled={!!busy()} onClick={close}>{t().cancel}</Button>
            <Show when={checkable()}>
              <Button size="sm" disabled={!!busy() || draft() === 'invalid'} onClick={() => void check()}>
                {draft() === 'empty' ? t().testDefault : t().test}
              </Button>
            </Show>
            <Show when={draft() === 'empty' && current().stored} fallback={
              <Button size="sm" variant="primary" disabled={!!busy() || draft() !== 'valid'}
                onClick={() => void save()}>{t().save}</Button>
            }>
              <Button size="sm" aria-haspopup="dialog" disabled={!!busy()} onClick={() => setConfirm(true)}>{t().reset}</Button>
            </Show>
          </div>
        </Show>
      </>}</Show>
      <p ref={status} id={statusId} class="cw-supporting-text" role="status" tabindex="-1">
        <Show when={busy()}><Spinner size="sm" /> </Show>{feedback()}
      </p>
      <Show when={!busy() && !target()}>
        <div class="app-prefs-group__actions">
          <p role="alert">{t().loadError}</p>
          <Button size="sm" onClick={() => setAttempt(n => n + 1)}>{t().retry}</Button>
        </div>
      </Show>
      <Dialog open={confirm()} title={t().confirm} closeLabel={t().close} onClose={() => setConfirm(false)}
        footer={<>
          <Button size="sm" onClick={() => setConfirm(false)}>{t().cancel}</Button>
          <Button size="sm" variant="danger" onClick={() => void save()}>{t().reset}</Button>
        </>}>
        <p>{t().resetHelp}</p>
      </Dialog>
    </section>
  );
}
