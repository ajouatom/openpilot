import { Show } from 'solid-js';
import type { Capabilities } from '@carrot/protocol';
import { Button, Dialog, SelectField } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { labels } from '../models/labels';
import { chosen, nameOf } from '../models/presentation';
import { createModelSource } from '../models/source';

/** Load only when opened. A missing catalog must not stop the recovery terminal. */
export function RecoveryModels(props: { locale: Locale; features: Capabilities | undefined; close: () => void }) {
  const source = createModelSource(() => props.features, () => 'library', true);
  const t = () => labels[props.locale];
  const proposed = () => {
    const change = source.preview();
    return change?.kind === 'internal' ? change.choice : undefined;
  };
  function choose(id: string) {
    const data = source.snapshot();
    if (!data) return;
    source.cancel();
    if (id === data.internal.pending) return;
    const model = chosen(data.internal, id);
    if (model) source.ask({ kind: 'internal', choice: model, expected: data.internal.pending });
  }
  return (
    <Dialog open class="recovery-dialog" title={t().internal} closeLabel={t().close}
      onClose={() => { if (!source.busy()) props.close(); }}
      footer={<>
        <Button variant="secondary" size="sm" disabled={source.busy()} onClick={props.close}>{t().close}</Button>
        <Button variant="primary" size="sm" disabled={!proposed() || source.busy() || !source.canSelect()}
          onClick={() => void source.confirm()}>{t().use}</Button>
      </>}>
      <Show when={source.status() === 'loading'}><p role="status">{t().loading}</p></Show>
      <Show when={source.status() === 'unsupported'}><p role="alert">{t().unsupported}</p></Show>
      <Show when={source.status() === 'error'}>
        <p role="alert">{source.result()?.state === 'saved' ? t().savedRefreshFailed : t().error}</p>
        <Button size="sm" onClick={source.reload}>{t().retry}</Button>
      </Show>
      <Show when={source.snapshot()}>{data => <>
        <p>{t().current} · {nameOf(data().internal, data().internal.current) ?? t().unknown}</p>
        <p>{t().pending} · {nameOf(data().internal, data().internal.pending)}</p>
        <SelectField label={t().internal} disabled={!source.canSelect() || source.busy()}
          value={proposed()?.id ?? data().internal.pending}
          onChange={choose}
          options={data().internal.options.map(item => ({ value: item.id, label: item.name }))} />
        <Show when={data().internal_failed}><p role="alert">{t().internalFailed}</p></Show>
      </>}</Show>
      <Show when={source.busy()}><p role="status">{t().saving}</p></Show>
      <Show when={source.status() === 'ready' && !proposed() && source.result()}>{result => <p role="status">{t()[result().state]}</p>}</Show>
    </Dialog>
  );
}
