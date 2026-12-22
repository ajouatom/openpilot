import { createEffect, createSignal, createUniqueId, onCleanup, Show } from 'solid-js';
import {
  apiJson, HttpError, supportsFeature, type Capabilities, type MapboxCheck, type MapboxKey,
  type MapboxKeys, type MapboxStatus,
} from '@carrot/protocol';
import { Button, Dialog, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { labels } from './labels';
import './styles.css';

const path = '/api/v1/mapbox/tokens';
const checks: readonly MapboxCheck[] = [
  'valid', 'format_only', 'missing', 'invalid', 'rejected', 'rate_limited', 'offline', 'unavailable',
];
type Props = { locale: Locale; features: Capabilities };
type Message = MapboxCheck | 'saved' | 'removed' | 'failed' | 'unknown' | 'conflict';

function usable(status: MapboxStatus) {
  return typeof status?.configured === 'boolean' && typeof status.revision === 'string' && !!status.revision;
}

async function read(signal: AbortSignal) {
  const keys = await apiJson('get', path, { signal }).catch(() => undefined);
  return keys && usable(keys.public) && usable(keys.secret) ? keys : undefined;
}

function TokenEditor(props: Props & { kind: MapboxKey; initial: MapboxStatus }) {
  const key = props.kind;
  const prefix = key === 'public' ? 'pk.' : 'sk.';
  const t = () => labels[props.locale];
  const writable = () => supportsFeature(props.features, 'save_mapbox');
  const checkable = () => supportsFeature(props.features, 'check_mapbox');
  const [stored, setStored] = createSignal<MapboxStatus | undefined>(props.initial);
  const [draft, setDraft] = createSignal<'empty' | 'invalid' | 'valid'>('empty');
  const [busy, setBusy] = createSignal<'saving' | 'removing' | 'checking' | 'loading'>();
  const [message, setMessage] = createSignal<Message>();
  const [confirm, setConfirm] = createSignal(false);
  const headingId = createUniqueId();
  const statusId = createUniqueId();
  const controller = new AbortController();
  const { signal } = controller;
  let input: HTMLInputElement | undefined;
  let feedback: HTMLParagraphElement | undefined;

  function summary(status: MapboxStatus) {
    if (!status.configured) return t().empty;
    const mask = status.masked;
    return typeof mask === 'string' && mask.startsWith(prefix) && /^[!-~]{8}…[!-~]{4}$/.test(mask)
      ? mask : t().configured;
  }

  // Only the password input retains the draft. Do not bind it to a value attribute.
  function format(value: string) {
    return !value ? 'empty' : value.startsWith(prefix) && /^[!-~]{20,2048}$/.test(value) ? 'valid' : 'invalid';
  }

  function clear() {
    if (input) input.value = '';
    setDraft('empty');
    setMessage(undefined);
  }
  window.addEventListener('pagehide', clear, { signal });
  onCleanup(() => {
    controller.abort();
    if (input) input.value = '';
  });

  function finish(result?: Message) {
    if (signal.aborted) return;
    setMessage(result);
    setBusy(undefined);
    if (document.activeElement === document.body) feedback?.focus({ preventScroll: true });
  }

  async function check() {
    if (!checkable() || busy() || !stored()) return;
    const token = input?.value;
    if (!token && !stored()?.configured) return;
    if (token && format(token) !== 'valid') return finish('invalid');
    setBusy('checking');
    try {
      const data = await apiJson('post', '/api/v1/mapbox/validate', {
        signal, timeoutMs: 12000, body: token ? { key, token } : { key },
      });
      finish(checks.includes(data?.result) ? data.result : 'unavailable');
    } catch {
      finish('unavailable');
    }
  }

  async function refresh(reason?: Message) {
    setBusy('loading');
    const keys = await read(signal);
    if (signal.aborted) return;
    setStored(keys?.[key]);
    finish(reason);
  }

  async function save(remove = false) {
    const current = stored();
    if (busy() || !current || !writable() || (remove && (!current.configured || !confirm()))) return;
    const token = remove ? null : input?.value ?? '';
    if (token !== null && format(token) !== 'valid') return finish('invalid');
    setConfirm(false);
    setBusy(remove ? 'removing' : 'saving');
    try {
      const result = await apiJson('patch', path, { signal, body: { key, expected: current.revision, token } });
      if (signal.aborted) return;
      if (!usable(result) || result.configured !== !remove) throw new HttpError('invalid');
      clear();
      setStored(result);
      finish(remove ? 'removed' : 'saved');
    } catch (error) {
      if (signal.aborted) return;
      const status = error instanceof HttpError ? error.status : undefined;
      if (status === 400 || status === 403) return finish('failed');
      // Never retry a mutation after a conflict or a lost receipt.
      clear();
      await refresh(status === 409 ? 'conflict' : 'unknown');
    }
  }

  function notice() {
    const result = busy() ?? message();
    return result ? t()[result].replace('{prefix}', prefix) : '';
  }

  return (
    <section class="app-prefs-group" data-mapbox-key={key} aria-labelledby={headingId}>
      <h2 class="cw-section-title" id={headingId}>{t()[key]}</h2>
      <Show when={stored()} fallback={
        <div class="app-prefs-group__actions">
          <p role="alert">{t().loadError}</p>
          <Button size="sm" disabled={!!busy()} onClick={() => void refresh()}>{t().retry}</Button>
        </div>
      }>{status => <>
        <p class="cw-supporting-text">{summary(status())}</p>
        <Show when={writable()}>
          <div class="cw-manual-field">
            <input type="password" ref={input} autocomplete="off" spellcheck={false} placeholder={prefix + '…'}
              aria-labelledby={headingId} aria-describedby={statusId} readonly={!!busy()}
              aria-invalid={draft() === 'invalid' ? 'true' : undefined}
              onInput={event => {
                const state = format(event.currentTarget.value);
                setDraft(state);
                setMessage(state === 'invalid' ? 'invalid' : undefined);
              }}
              onKeyDown={event => {
                if (event.key === 'Enter' && !event.isComposing && draft() === 'valid') void save();
              }} />
          </div>
        </Show>
        <div class="app-prefs-group__actions">
          <Show when={checkable()}>
            <Button class="mapbox-check" size="sm"
              disabled={!!busy() || draft() === 'invalid' || (draft() === 'empty' && !status().configured)}
              onClick={() => void check()}>{draft() === 'empty' && status().configured ? t().checkStored : t().check}</Button>
          </Show>
          <Show when={writable()}>
            <Button class="mapbox-save" size="sm" variant="primary" disabled={!!busy() || draft() !== 'valid'}
              onClick={() => void save()}>{status().configured ? t().replace : t().save}</Button>
            <Show when={status().configured}>
              <Button class="mapbox-delete" size="sm" aria-haspopup="dialog" disabled={!!busy()}
                onClick={() => setConfirm(true)}>{t().remove}</Button>
            </Show>
          </Show>
        </div>
      </>}</Show>
      <p class="cw-supporting-text" id={statusId} ref={feedback} role="status" tabindex="-1">
        <Show when={busy()}><Spinner size="sm" /> </Show>{notice()}
      </p>
      <Dialog open={confirm()} title={t().confirm.replace('{key}', t()[key].toLowerCase())}
        closeLabel={t().close} onClose={() => setConfirm(false)}
        footer={<>
          <Button size="sm" onClick={() => setConfirm(false)}>{t().cancel}</Button>
          <Button size="sm" variant="danger" onClick={() => void save(true)}>{t().remove}</Button>
        </>}>
        <p>{t().warning}</p>
      </Dialog>
    </section>
  );
}

export function MapboxView(props: Props) {
  const t = () => labels[props.locale];
  const supported = () => supportsFeature(props.features, 'read_mapbox');
  const [keys, setKeys] = createSignal<MapboxKeys>();
  const [failed, setFailed] = createSignal(false);
  const [attempt, setAttempt] = createSignal(0);
  createEffect(() => [props.features, attempt()], () => {
    setFailed(false);
    setKeys(undefined);
    if (!supported()) return;
    const controller = new AbortController();
    void read(controller.signal).then(data => {
      if (controller.signal.aborted) return;
      if (data) setKeys(data);
      else setFailed(true);
    });
    return () => controller.abort();
  });

  return (
    <Show when={supported()} fallback={<p role="status">{t().unsupported}</p>}>
      <Show when={failed()}>
        <div class="app-prefs-group__actions">
          <p role="alert">{t().loadError}</p>
          <Button size="sm" onClick={() => setAttempt(n => n + 1)}>{t().retry}</Button>
        </div>
      </Show>
      <Show when={!failed() && !keys()}><p role="status"><Spinner size="sm" /> {t().loading}</p></Show>
      <Show keyed when={keys()}>{data => <>
        <p class="cw-supporting-text">
          <Show when={supportsFeature(props.features, 'check_mapbox')}>{t().hint} </Show>
          {supportsFeature(props.features, 'save_mapbox') ? t().manual : t().readOnly}
        </p>
        <div class="device-mapbox">
          <TokenEditor {...props} kind="public" initial={data.public} />
          <TokenEditor {...props} kind="secret" initial={data.secret} />
        </div>
      </>}</Show>
    </Show>
  );
}
