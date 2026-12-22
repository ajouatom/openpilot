import { createSignal, createUniqueId, For, onCleanup, Show } from 'solid-js';
import { apiJson, HttpError } from '@carrot/protocol';
import { downloadText } from '../download';
import { CompileRestart } from '../power';
import type { Capabilities, GpuStatus, ModelChoice, ModelGroup, ModelSnapshot } from '@carrot/protocol';
import { Button, Dialog, IconButton, IconCheck, IconReset, ProgressBar, Skeleton } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { labels, type Labels } from './labels';
import { createModelSource, retryKey, type Kind } from './source';
import './models.css';

type Source = ReturnType<typeof createModelSource>;
type PanelProps = { data: ModelSnapshot; t: Labels; source: Source };
const name = (group: ModelGroup, id?: string | null) => group.options.find(choice => choice.id === id)?.name ?? id;
const size = (n: number) => n < 1000 ? n + '\u00a0B' : n < 1e6 ? (n / 1000).toFixed(1) + '\u00a0kB' : (n / 1e6).toFixed(1) + '\u00a0MB';

function description(item: ModelChoice, external: boolean, fresh: boolean, t: Labels) {
  const details = [item.noo ? t.noo : t.noNav];
  if (external) {
    if (item.size != null) details.push(size(item.size));
    if (item.downloaded) details.push(t.downloaded);
    if (item.partial_bytes) details.push(t.partial + ' ' + size(item.partial_bytes));
    else if (!item.downloaded) details.push(t.missing);
    if (fresh && item.jetson_bytes != null) details.push('Jetson ' + size(item.jetson_bytes));
  }
  return details.join(' · ');
}

function LibraryGroup(props: PanelProps & { kind: Kind }) {
  const group = () => props.data[props.kind];
  const external = () => props.kind === 'external';
  const title = createUniqueId();
  return (
    <section class="app-prefs-group" data-kind={props.kind} aria-labelledby={title}>
      <h2 id={title} class="cw-section-title">{props.t[props.kind]}</h2>
      <dl class="device-models__facts">
        <dt>{props.t.current}</dt>
        <dd data-boot="current">{name(group(), group().current) || props.t.unknown}</dd>
        <dt>{props.t.pending}</dt>
        <dd data-boot="pending"><strong>{name(group(), group().pending)}</strong></dd>
      </dl>
      <Show when={!external() && props.data.internal_failed}>
        <p role="status">{props.t.internalFailed}</p>
      </Show>
      <ul class="app-sheet-list app-sheet-list--compact" aria-label={props.t[props.kind] + ' · ' + props.t.pending}>
        <For each={group().options} fallback={<li class="app-sheet-empty">{props.t.empty}</li>}>{choice => {
          const selected = () => group().pending === choice.id;
          return (
            <li>
              <button type="button" class="app-sheet-option" data-model={choice.id} aria-haspopup="dialog"
                aria-pressed={selected() ? 'true' : 'false'}
                disabled={selected() || !props.source.canSelect() || props.source.busy()}
                onClick={() => props.source.ask({ kind: props.kind, choice, expected: group().pending })}>
                <span class="app-sheet-option__copy">
                  <span class="app-sheet-option__title">{choice.name}</span>
                  <span class="app-sheet-option__meta">
                    {description(choice, external(), props.data.jetson_fresh, props.t)}
                  </span>
                </span>
                <Show when={selected()}><IconCheck class="cw-icon cw-icon--sm" /></Show>
              </button>
            </li>
          );
        }}</For>
      </ul>
      <Show when={external() && !props.data.jetson_fresh}>
        <p class="cw-supporting-text">{props.t.stale}</p>
      </Show>
    </section>
  );
}

function GpuReport(props: { t: Labels }) {
  const [status, setStatus] = createSignal<'busy' | 'noReport' | 'reportFailed'>();
  const controller = new AbortController();
  onCleanup(() => controller.abort());
  async function download() {
    if (status() === 'busy') return;
    setStatus('busy');
    try {
      const report = await apiJson('get', '/api/v1/diagnostics/egpu', { signal: controller.signal });
      if (controller.signal.aborted) return;
      if (!report || typeof report !== 'object' || !('failure' in report)) throw new HttpError('invalid');
      downloadText('egpu-diagnostics.json', JSON.stringify(report, null, 2), 'application/json');
      setStatus(undefined);
    } catch (error) {
      if (!controller.signal.aborted) setStatus(error instanceof HttpError && error.status === 404 ? 'noReport' : 'reportFailed');
    }
  }
  return <>
    <div class="app-prefs-group__actions">
      <Button size="sm" disabled={status() === 'busy'} onClick={() => void download()}>{props.t.report}</Button>
    </div>
    <Show when={status() && status() !== 'busy'}>
      <p role="status" class="cw-supporting-text">{status() === 'noReport' ? props.t.noReport : props.t.reportFailed}</p>
    </Show>
  </>;
}

function GpuPanel(props: { source: Source; t: Labels; gpu: GpuStatus }) {
  const flag = (value?: boolean | null) => value == null ? props.t.unknown : value ? props.t.yes : props.t.no;
  const phase = (value?: string | null) => value && Object.hasOwn(props.t.phases, value)
    ? props.t.phases[value as keyof Labels['phases']] : value || props.t.unknown;
  const progress = () => {
    const { downloaded_bytes: done, total_bytes: total } = props.gpu;
    if (done == null) return;
    if (!total) return { text: size(done) };
    const percent = Math.min(100, Math.floor(done * 100 / total));
    return { percent, text: size(done) + ' / ' + size(total) + ' (' + percent + '%)' };
  };
  return (
    <section class="app-prefs-group" aria-label="eGPU">
      <dl class="device-models__facts">
        <dt>{props.t.hardware}</dt><dd>{flag(props.gpu.seen)}</dd>
        <dt>{props.t.active}</dt><dd>{flag(props.gpu.active)}</dd>
        <dt>{props.t.loadingGpu}</dt><dd>{flag(props.gpu.loading)}</dd>
        <dt>{props.t.model}</dt>
        <dd>{props.gpu.model || props.t.unknown}</dd>
        <dt>{props.t.phase}</dt><dd>{phase(props.gpu.phase)}</dd>
        <Show when={props.gpu.failure_phase}>
          <dt>{props.t.failure}</dt><dd>{phase(props.gpu.failure_phase)}</dd>
        </Show>
        <Show when={progress()}>{value => <>
          <dt>{props.t.download}</dt><dd>{value().text}</dd>
        </>}</Show>
      </dl>
      <Show when={progress()?.percent != null}>
        <ProgressBar ariaLabel={props.t.download} value={progress()?.percent ?? 0} />
      </Show>
      <Show when={props.gpu.blocked}><p>{props.t.blocked}</p></Show>
      <Show when={props.source.canReport()}><GpuReport t={props.t} /></Show>
      <Show when={props.gpu.retry_pending}><p role="status">{props.t.queued}</p></Show>
      <Show when={props.gpu.blocked && !props.gpu.retry_pending}>
        <Show when={props.source.canRetry() && retryKey(props.gpu)}
          fallback={<p class="cw-supporting-text">{props.t.notReady}</p>}>{key =>
          <div data-action="retry-model">
            <Button variant="primary" aria-haspopup="dialog" disabled={props.source.busy()}
              onClick={() => props.source.ask({ kind: 'retry', key: key() })}>{props.t.tryOnce}</Button>
          </div>
        }</Show>
      </Show>
    </section>
  );
}

export function ModelsView(props: {
  locale: Locale; features: Capabilities | undefined; panel: 'library' | 'gpu';
}) {
  const t = () => labels[props.locale];
  const gpu = () => props.panel === 'gpu';
  const source = createModelSource(() => props.features, gpu);
  const descriptionId = createUniqueId();
  const failure = () => {
    const result = source.result();
    return result && result !== 'saved' && result !== 'retrySaved' ? t()[result] : '';
  };
  const feedback = () => {
    const result = source.result();
    return source.busy() ? t().saving : result && !failure() ? t()[result] : '';
  };
  return (
    <section class="device-models" aria-label={t().title}>
      <div class="device-models__nav">
        <nav class="cw-tabs" aria-label={t().title}>
          <a class="cw-tabs__tab" href="/system/models" aria-current={!gpu() ? 'page' : undefined}>{t().library}</a>
          <a class="cw-tabs__tab" href="/system/models?panel=gpu" aria-current={gpu() ? 'page' : undefined}>eGPU</a>
          <a class="cw-tabs__tab" href="/xiaoge/">ONNX</a>
        </nav>
        <Show when={source.status() === 'ready'}>
          <span data-action="refresh">
            <IconButton label={t().refresh} onClick={source.reload} disabled={source.busy()}><IconReset /></IconButton>
          </span>
        </Show>
      </div>
      <Show when={source.status() === 'loading'}>
        <div role="status" class="app-prefs-group">
          <span class="cw-supporting-text">{t().loading}</span>
          <Skeleton shape="text" />
        </div>
      </Show>
      <Show when={source.status() === 'unsupported'}><p role="status">{t().unsupported}</p></Show>
      <Show when={source.status() === 'error'}>
        <div class="app-prefs-group__actions" data-action="refresh">
          <p role="alert">{t().error}</p>
          <Button size="sm" onClick={source.reload}>{t().retry}</Button>
        </div>
      </Show>
      <p role="status" class={feedback() ? 'cw-supporting-text' : 'cw-visually-hidden'}>{feedback()}</p>
      <Show when={failure()}><p role="alert">{failure()}</p></Show>
      <Show when={source.snapshot()}>{data =>
        <Show when={gpu()} fallback={<>
          <Show when={!source.canSelect()}><p class="cw-supporting-text">{t().readOnly}</p></Show>
          <div class="device-models__library">
            <LibraryGroup data={data()} t={t()} kind="external" source={source} />
            <LibraryGroup data={data()} t={t()} kind="internal" source={source} />
          </div>
        </>}>
          <Show when={data().gpu} fallback={<p role="status">{t().unavailable}</p>}>{status =>
            <GpuPanel gpu={status()} t={t()} source={source} />
          }</Show>
        </Show>
      }</Show>
      <Show when={gpu() && source.snapshot()?.gpu}>{status =>
        <CompileRestart locale={props.locale} features={props.features}
          disabled={source.busy() || !status().seen || status().blocked || status().retry_pending} />
      }</Show>
      <Show keyed when={source.preview()}>{change =>
        <Dialog open title={change.kind === 'retry' ? t().retryTitle : t().choose}
          describedBy={descriptionId} closeLabel={t().close} onClose={source.cancel}
          footer={<>
            <Button onClick={source.cancel}>{t().cancel}</Button>
            <Button variant="primary" disabled={source.busy()} onClick={source.confirm}>{t().confirm}</Button>
          </>}>
          <div id={descriptionId} class="app-prefs-group">
            {change.kind === 'retry' ? <>
              <Show when={source.snapshot()?.gpu?.model}>{model => <strong>{model()}</strong>}</Show>
              <p>{t().retryHint}</p>
            </> : <>
              <strong>{t()[change.kind]} · {change.choice.name}</strong>
              <Show when={change.kind === 'external' && change.choice.jetson_only}><p>{t().experimental}</p></Show>
              <p>{t().hint}</p>
              <Show when={change.kind === 'external' && !change.choice.downloaded}>
                <p class="cw-supporting-text">{t().prepare}</p>
              </Show>
            </>}
          </div>
        </Dialog>
      }</Show>
    </section>
  );
}
