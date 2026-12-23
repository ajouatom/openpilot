import { Show, createSignal, createUniqueId } from 'solid-js';
import { apiJson, HttpError, readSavedTmux, supportsFeature, type TmuxPreview } from '@carrot/protocol';
import { Button, Dialog, IconDownload, IconSend } from '@carrot/ui';
import { downloadText } from '../download';
import { labels } from './labels';
import { createAction, Download, Feedback, textOf, type PanelProps } from './shared';

function validOrigin(target: string | null) {
  if (target === null) return true;
  if (typeof target !== 'string') return false;
  const url = new URL(target);
  return (url.protocol === 'https:' || url.protocol === 'http:') && url.origin === target;
}

export function Tmux(props: PanelProps) {
  const t = () => labels[props.locale];
  const action = createAction();
  const file = createAction();
  const [preview, setPreview] = createSignal<TmuxPreview>();
  const [confirm, setConfirm] = createSignal(false);
  const [saveUsed, setSaveUsed] = createSignal(false);
  const [sendUsed, setSendUsed] = createSignal(false);
  const canSave = () => supportsFeature(props.features, 'save_tmux');
  const canSend = () => supportsFeature(props.features, 'send_tmux');
  const canDownload = () => supportsFeature(props.features, 'download_tmux');
  const busy = () => !!action.busy() || !!file.busy();
  const blocked = () => busy() || action.result() === 'stale';
  const description = createUniqueId();
  let section: HTMLElement | undefined;

  function cancel() {
    if (action.locked() || confirm()) return;
    if (file.busy()) {
      file.cancel();
      requestAnimationFrame(() => section?.querySelector<HTMLButtonElement>('.diag-download-saved')?.focus());
      return;
    }
    action.cancel();
    setPreview(undefined);
    requestAnimationFrame(() => section?.querySelector<HTMLButtonElement>('.diag-capture')?.focus());
  }

  function downloadSaved() {
    if (!canDownload() || busy() || confirm()) return;
    // Reading the file must not clear a stale preview or consume its ticket.
    void file.run('readingSaved', readSavedTmux, text => {
      downloadText('tmux.log', text, 'text/plain');
      return 'downloadStarted';
    });
  }

  function capture() {
    if (busy() || preview() || !supportsFeature(props.features, 'capture_tmux')) return;
    file.setResult(undefined);
    void action.run('capturing', signal => apiJson('post', '/api/v1/diagnostics/tmux', { signal }), data => {
      textOf(data);
      if (typeof data.ticket !== 'string' || !data.ticket.trim() || !validOrigin(data.target)) throw new HttpError('invalid');
      setSaveUsed(false);
      setSendUsed(false);
      setPreview(data);
      requestAnimationFrame(() => {
        if (document.activeElement === document.body) section?.querySelector<HTMLElement>('.diag-preview')?.focus();
      });
      return 'ready';
    });
  }

  function transfer(send: boolean) {
    const snapshot = preview();
    if (!snapshot || blocked()) return;
    // An interrupted write might have succeeded. Never reuse that operation on the same ticket.
    if (send) {
      if (!canSend() || !snapshot.target || !confirm() || sendUsed()) return;
      setConfirm(false);
      setSendUsed(true);
    } else {
      if (!canSave() || confirm() || saveUsed()) return;
      file.setResult(undefined);
      setSaveUsed(true);
    }
    const body = { ticket: snapshot.ticket };
    void action.run(send ? 'sending' : 'saving', signal => send
      ? apiJson('post', '/api/v1/diagnostics/tmux/send', { signal, body, timeoutMs: 50_000 })
      : apiJson('post', '/api/v1/diagnostics/tmux/save', { signal, body }), receipt => {
      if (receipt?.sent !== send || receipt.bytes !== new TextEncoder().encode(snapshot.content).length) {
        throw new HttpError('invalid');
      }
      return send ? 'sent' : 'saved';
    });
  }

  return (
    <section ref={section} class="app-prefs-group" aria-label={t().capture} onKeyDown={e => {
      if (e.key === 'Escape' && !e.defaultPrevented && !e.isComposing && (preview() || busy())) cancel();
    }}>
      <p class="cw-supporting-text">{t().review}</p>
      <Show when={preview()} fallback={
        <div class="app-prefs-group__actions">
          <Button size="sm" class="diag-capture" variant="primary" disabled={busy()} onClick={capture}>{t().capture}</Button>
          <Show when={action.busy()}>
            <Button size="sm" class="diag-cancel" onClick={cancel}>{t().cancel}</Button>
          </Show>
        </div>
      }>{current => <>
        <h2 class="cw-section-title">{t().masked}</h2>
        <pre tabindex={0} class="diag-preview" role="region" aria-label={t().masked}>{current().content}</pre>
        <div class="app-prefs-group__actions">
          <Show when={canSave()}>
            <Button size="sm" class="diag-save" disabled={blocked() || saveUsed()} onClick={() => transfer(false)}>{t().save}</Button>
          </Show>
          <Download text={current().content} locale={props.locale} filename="carrot-tmux.txt" label={t().downloadPreview} disabled={busy()} />
          <Show when={canSend()}>
            <Show when={current().target} fallback={<p class="cw-supporting-text">{t().noTarget}</p>}>
              <Button size="sm" class="diag-send" aria-haspopup="dialog" variant="primary"
                disabled={blocked() || sendUsed()} onClick={() => setConfirm(true)}>
                <IconSend class="cw-icon cw-icon--sm" />{t().send}
              </Button>
            </Show>
          </Show>
          <Button size="sm" class="diag-cancel" variant="ghost" disabled={busy()} onClick={cancel}>{t().close}</Button>
        </div>
        <Show when={confirm() && canSend() && current().target}>
          <Dialog open class="diag-confirm" title={t().confirm} closeLabel={t().close} describedBy={description}
            onClose={() => setConfirm(false)} footer={<>
              <Button size="sm" class="diag-back" onClick={() => setConfirm(false)}>{t().cancel}</Button>
              <Button size="sm" class="diag-submit" variant="primary" disabled={blocked() || sendUsed()}
                onClick={() => transfer(true)}>{t().send}</Button>
            </>}>
            <p id={description}>{t().target} <bdi>{current().target}</bdi></p>
          </Dialog>
        </Show>
      </>}</Show>
      <Feedback action={action} locale={props.locale} />
      <Show when={canDownload()}>
        <div class="app-prefs-group__actions">
          <Button size="sm" class="diag-download-saved" disabled={busy()} onClick={downloadSaved}>
            <IconDownload class="cw-icon cw-icon--sm" />{t().downloadSaved}
          </Button>
          <Show when={file.busy()}>
            <Button size="sm" onClick={cancel}>{t().cancel}</Button>
          </Show>
        </div>
        <Feedback action={file} locale={props.locale} />
      </Show>
    </section>
  );
}
