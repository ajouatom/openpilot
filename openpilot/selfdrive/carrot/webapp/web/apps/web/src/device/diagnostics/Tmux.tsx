import { Show, createSignal, createUniqueId, onSettled } from 'solid-js';
import { apiJson, HttpError, supportsFeature, type TmuxPreview } from '@carrot/protocol';
import { Button, Dialog } from '@carrot/ui';
import { downloadText } from '../download';
import { labels } from './labels';
import { createAction, Feedback, textOf, type PanelProps } from './shared';

function validOrigin(target: string | null) {
  if (target === null) return true;
  if (typeof target !== 'string') return false;
  const url = new URL(target);
  return (url.protocol === 'https:' || url.protocol === 'http:') && url.origin === target;
}

// Capture saves the shown log in the browser. Send offers the same log for a confirmed upload.
export function Tmux(props: PanelProps & { send: boolean }) {
  const t = () => labels[props.locale];
  const action = createAction();
  const [preview, setPreview] = createSignal<TmuxPreview>();
  const [confirm, setConfirm] = createSignal(false);
  const [used, setUsed] = createSignal(false);
  const description = createUniqueId();
  const canSend = () => supportsFeature(props.features, 'send_tmux') && !!preview()?.target;

  async function capture() {
    if (action.busy()) return;
    await action.run('capturing', signal => apiJson('post', '/api/v1/diagnostics/tmux', { signal }), data => {
      textOf(data);
      if (typeof data.ticket !== 'string' || !data.ticket.trim() || !validOrigin(data.target)) throw new HttpError('invalid');
      setPreview(data);
      setUsed(false);
      return 'ready';
    });
  }
  onSettled(() => { void capture(); });

  async function review() {
    if (action.busy()) return;
    // A ticket sends one log once. Sending again starts from a new capture.
    if (used() || action.result() === 'stale') await capture();
    if (canSend() && !used() && action.result() !== 'failed') setConfirm(true);
  }

  function send() {
    const snapshot = preview();
    if (!snapshot || !canSend() || !confirm() || used() || action.busy()) return;
    setConfirm(false);
    setUsed(true);
    // An interrupted upload might have arrived. Never reuse its ticket.
    void action.run('sending', signal =>
      apiJson('post', '/api/v1/diagnostics/tmux/send', { signal, body: { ticket: snapshot.ticket }, timeoutMs: 50_000 }), receipt => {
      if (receipt?.sent !== true || receipt.bytes !== new TextEncoder().encode(snapshot.content).length) throw new HttpError('invalid');
      return 'sent';
    });
  }

  function save() {
    const text = preview()?.content;
    if (!text) return;
    try {
      downloadText('carrot-tmux.txt', text, 'text/plain');
    } catch {
      action.setResult('downloadFailed');
    }
  }

  return <>
    <p class="cw-supporting-text">{props.send ? t().reviewSend : t().review}</p>
    <div class="diag-depth">
      <Show when={preview()}>{current => <>
        <p class="cw-section-label">{t().captured(current().content.trimEnd().split('\n').length)}</p>
        <pre tabindex={0} role="region" aria-label={t().preview}>{current().content.trimEnd()}</pre>
      </>}</Show>
      <div class="diag-actions">
        <Button size="sm" variant="secondary" disabled={!preview()} onClick={save}>{t().download}</Button>
        <Show when={props.send} fallback={
          <Button size="sm" variant="primary" onClick={() => void capture()}>{t().recapture}</Button>
        }>
          <Button size="sm" variant="primary" aria-haspopup="dialog" disabled={!canSend() || action.locked()}
            onClick={() => void review()}>{t().send}</Button>
        </Show>
      </div>
      <Show when={props.send && preview() && !preview()?.target}><p>{t().noTarget}</p></Show>
      <Feedback action={action} locale={props.locale} />
      <Dialog open={confirm()} title={t().sendTitle} closeLabel={t().close} describedBy={description} onClose={() => setConfirm(false)}
        footer={<>
          <Button size="sm" variant="secondary" onClick={() => setConfirm(false)}>{t().cancel}</Button>
          <Button size="sm" variant="primary" onClick={send}>{t().send}</Button>
        </>}>
        <p id={description}>{t().target} <bdi>{preview()?.target}</bdi></p>
      </Dialog>
    </div>
  </>;
}
