import { createSignal, onCleanup, Show } from 'solid-js';
import { ConfirmDialog } from '../confirm';
import { downloadText } from '../download';
import type { Labels } from './labels';
import { steeringFailure, steeringSummary } from './source';

/** Saves the pooled result of the voluntary steering study to this browser. */
export function SteeringDialog(props: { t: Labels; saved: () => void; close: () => void }) {
  const [busy, setBusy] = createSignal(false);
  const [problem, setProblem] = createSignal<ReturnType<typeof steeringFailure>>();
  const request = new AbortController();
  onCleanup(() => request.abort());
  async function save() {
    if (busy()) return;
    setBusy(true);
    setProblem(undefined);
    try {
      const text = await steeringSummary(request.signal);
      if (request.signal.aborted) return;
      downloadText('carrot-steering.json', text, 'application/json');
      props.saved();
      props.close();
    } catch (error) {
      if (!request.signal.aborted) setProblem(steeringFailure(error));
    } finally {
      if (!request.signal.aborted) setBusy(false);
    }
  }
  return (
    <ConfirmDialog title={props.t.rows.steering[0]} body={props.t.steering.save} variant="primary"
      confirmLabel={props.t.steering.confirm} cancelLabel={props.t.steering.cancel} closeLabel={props.t.close}
      disabled={busy()} onConfirm={() => void save()} onClose={props.close}>
      <Show when={problem()}>{reason => <p role="alert" data-backup="steering-error">{props.t.steering[reason()]}</p>}</Show>
    </ConfirmDialog>
  );
}
