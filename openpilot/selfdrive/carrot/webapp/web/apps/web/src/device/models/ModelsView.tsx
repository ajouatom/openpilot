import { Show } from 'solid-js';
import type { Capabilities } from '@carrot/protocol';
import { Button, Skeleton, TabPanel, Tabs } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { ConfirmDialog } from '../confirm';
import { VisionPanel } from '../vision';
import { GpuPanel } from './GpuPanel';
import { labels } from './labels';
import { LibraryPanel } from './LibraryPanel';
import { createModelSource, type ModelSource } from './source';
import './models.css';

type Panel = 'library' | 'gpu' | 'onnx';
type Props = { locale: Locale; features: Capabilities | undefined; panel: Panel; open: (href: string) => void };

function Confirmation(props: { source: ModelSource; locale: Locale }) {
  const t = () => labels[props.locale];
  const { source } = props;
  return (
    <Show keyed when={source.preview()}>{change =>
      <ConfirmDialog variant="primary" title={change.kind === 'retry' ? t().verify : t().use}
        lead={change.kind === 'retry' ? source.snapshot()?.gpu?.model ?? undefined : change.choice.name}
        body={change.kind === 'retry' ? t().verifyHint : change.choice.jetson_only ? t().experimental : t().hint}
        confirmLabel={t().confirm} cancelLabel={t().cancel} closeLabel={t().close} disabled={source.busy()}
        onConfirm={() => void source.confirm()} onClose={source.cancel} />
    }</Show>
  );
}

export function ModelsView(props: Props) {
  const t = () => labels[props.locale];
  const source = createModelSource(() => props.features, () => props.panel === 'onnx' ? undefined : props.panel);
  const failure = () => {
    const state = source.result()?.state;
    return state && state !== 'saved' ? t()[state] : undefined;
  };
  const Notices = () => <>
    <Show when={source.status() === 'loading'}>
      <div role="status" class="device-models__group">
        <span class="cw-supporting-text">{t().loading}</span>
        <Skeleton shape="text" />
      </div>
    </Show>
    <Show when={source.status() === 'unsupported'}><p role="status">{t().unsupported}</p></Show>
    <Show when={source.status() === 'error'}>
      <div class="app-prefs-group__actions" data-action="refresh">
        <p role="alert">{source.result()?.state === 'saved' && source.result()?.kind !== 'retry' ? t().savedRefreshFailed : t().error}</p>
        <Button size="sm" onClick={source.reload}>{t().retry}</Button>
      </div>
    </Show>
    <p role="status" class="cw-visually-hidden">{source.busy() ? t().saving : ''}</p>
    <Show when={failure()}>{message => <p role="alert">{message()}</p>}</Show>
  </>;
  return (
    <section class="device-models" aria-label={t().title}>
      <Tabs idPrefix="models" class="device-models__tabs" ariaLabel={t().title} value={props.panel}
        items={[{ value: 'library', label: t().library }, { value: 'gpu', label: 'eGPU' }, { value: 'onnx', label: 'ONNX' }]}
        onChange={panel => props.open('/system/models?panel=' + panel)} />
      <TabPanel idPrefix="models" class="device-models__panel" value="library" active={props.panel === 'library'}>
        <Show when={props.panel === 'library'}>
          <Notices />
          <Show when={source.snapshot()}>{data => <>
            <Show when={!source.canSelect()}><p class="cw-supporting-text">{t().readOnly}</p></Show>
            <LibraryPanel data={data()} t={t()} source={source} />
          </>}</Show>
        </Show>
      </TabPanel>
      <TabPanel idPrefix="models" class="device-models__panel" value="gpu" active={props.panel === 'gpu'}>
        <Show when={props.panel === 'gpu'}>
          <Notices />
          <Show when={source.snapshot()}>{data =>
            <GpuPanel data={data()} t={t()} source={source} locale={props.locale} features={props.features} />
          }</Show>
        </Show>
      </TabPanel>
      <TabPanel idPrefix="models" class="device-models__panel" value="onnx" active={props.panel === 'onnx'}>
        <Show when={props.panel === 'onnx'}><VisionPanel locale={props.locale} features={props.features} /></Show>
      </TabPanel>
      <Confirmation source={source} locale={props.locale} />
    </section>
  );
}
