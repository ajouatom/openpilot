import { createEffect, createSignal, createUniqueId, Show } from 'solid-js';
import { apiJson, HttpError, supportsFeature, type Capabilities, type UploadTarget } from '@carrot/protocol';
import { Button } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import '@/shared/ui/preference-row';
import '../diagnostics/depth.css';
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
  const [attempt, setAttempt] = createSignal(0);
  const editable = () => !target()?.managed && supportsFeature(props.features, 'update_upload_target');
  const checkable = () => supportsFeature(props.features, 'test_upload_target');
  // The host shows the server only. A stored path never comes back to the browser.
  const shown = () => origin(target()?.origin ?? '');
  const helpId = createUniqueId();
  const statusId = createUniqueId();
  let visit: AbortController | undefined;
  let input: HTMLInputElement | undefined;

  // Keep the draft in the input only.
  const show = (address: string) => { if (input) input.value = origin(address); };
  const restore = () => show(target()?.origin ?? '');
  const draft = () => {
    const value = input?.value.trim() ?? shown();
    return value === shown() ? undefined : value;
  };

  function finish(result?: Notice) {
    setBusy(undefined);
    setNotice(result);
  }

  async function read(signal: AbortSignal, result?: Notice) {
    const data = await apiJson('get', path, { signal }).catch(() => undefined);
    if (signal.aborted) return;
    setTarget(data && valid(data) ? data : undefined);
    finish(result);
    queueMicrotask(restore);
  }

  createEffect(() => [props.features, attempt()], () => {
    const request = visit = new AbortController();
    setTarget(undefined);
    setNotice(undefined);
    setBusy('loading');
    window.addEventListener('pagehide', restore, { signal: request.signal });
    void read(request.signal);
    return () => {
      request.abort();
      if (input) input.value = '';
    };
  });

  /** Saves a changed address. An empty field returns to the default one. */
  async function save() {
    const signal = visit?.signal;
    const current = target();
    const address = draft();
    if (!signal || signal.aborted || !current || busy() || !editable()) return false;
    if (address === undefined) return true;
    if (address && !origin(address)) {
      setNotice('invalidAddress');
      return false;
    }
    if (!address && !current.stored) {
      restore();
      return true;
    }
    setBusy('saving');
    setNotice(undefined);
    try {
      const data = await apiJson('patch', path, { signal, body: { address, revision: current.revision } });
      if (signal.aborted) return false;
      if (!valid(data) || data.stored !== !!address) throw new HttpError('invalid');
      setTarget(data);
      // The new target is readable only after this update, so show the answer itself.
      show(data.origin);
      finish(address ? 'saved' : 'cleared');
      return true;
    } catch (error) {
      if (signal.aborted) return false;
      const code = error instanceof HttpError ? error.status : undefined;
      if (code === 400) finish('invalidAddress');
      // A revision conflict or missing receipt requires a fresh read, never a repeated write.
      else await read(signal, code === 409 ? 'conflict' : code === 403 ? 'failed' : 'unknown');
      return false;
    }
  }

  async function check() {
    if (saving && !await saving) return;
    const signal = visit?.signal;
    if (!signal || signal.aborted || !target() || busy() || !checkable()) return;
    if (editable() && !await change()) return;
    if (signal.aborted) return;
    setBusy('checking');
    setNotice(undefined);
    try {
      // Allow both the host health check and session negotiation to finish.
      await apiJson('post', '/api/v1/web-settings/upload/test', { signal, body: {}, expectedStatus: 204, timeoutMs: 30_000 });
      if (!signal.aborted) finish('connected');
    } catch (error) {
      if (!signal.aborted) finish(error instanceof HttpError && error.status === 400 ? 'invalidAddress' : 'unreachable');
    }
  }

  // Leaving the field for the test button saves first. The test waits for that answer.
  let saving: Promise<boolean> | undefined;
  function change() {
    return saving ??= save().finally(() => { saving = undefined; });
  }

  const message = () => busy() ?? notice();
  const failed = () => !busy() && !['saved', 'cleared', 'connected'].includes(notice() ?? 'saved');
  return (
    <form class="diag-depth upload-preferences" novalidate onSubmit={event => {
      event.preventDefault();
      void check();
    }}>
      <Show when={target()}>{current => <>
        <label class="system-row__copy">
          <strong class="cw-section-label">{t().address}</strong>
          <span id={helpId} class="cw-supporting-text">
            {current().managed ? t().managed : editable() ? t().help : t().readOnly}
            {current().stored && editable() ? ' ' + t().pathHidden : ''}
          </span>
          <input ref={input} class="diag-field" type="url" inputmode="url" autocomplete="off" spellcheck={false}
            aria-label={t().address} aria-invalid={notice() === 'invalidAddress' ? 'true' : 'false'}
            aria-describedby={helpId + ' ' + statusId} readonly={!editable() || busy() === 'saving'}
            onChange={() => void change()} onInput={() => setNotice(undefined)} />
        </label>
        <div class="diag-actions">
          <Show when={checkable()}><Button size="sm" variant="secondary" type="submit">{t().test}</Button></Show>
          <span id={statusId} role={failed() ? 'alert' : 'status'}>{message() ? t()[message()!] : ''}</span>
        </div>
      </>}</Show>
      <Show when={!target() && busy()}><p role="status">{t().loading}</p></Show>
      <Show when={!busy() && !target()}>
        <p role="alert">{t().loadError}</p>
        <Button size="sm" variant="secondary" onClick={() => setAttempt(n => n + 1)}>{t().retry}</Button>
      </Show>
    </form>
  );
}
