import { createSignal, createUniqueId, For, onCleanup, Show } from 'solid-js';
import { apiJson, HttpError, type Capabilities, type GpuStatus, type JetlinkStatus, type ModelSnapshot } from '@carrot/protocol';
import { Button, ProgressBar } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { DisclosureRow } from '@/shared/ui/disclosure-row';
import { downloadText } from '../download';
import { GpuActions } from '../power';
import type { Labels } from './labels';
import { chosen, size } from './presentation';
import { retryKey, type ModelSource } from './source';

const copy = <T extends Record<string, string>>(texts: T, key?: string | null): string | undefined =>
  key && Object.hasOwn(texts, key) ? texts[key] : undefined;

// One state at a time, most urgent first. An unknown signal never reads as healthy.
function describe(gpu: GpuStatus, t: Labels): { state: string; notes: (string | undefined)[] } {
  const { recovery, phase } = gpu;
  if (gpu.active) return { state: t.states.active, notes: [] };
  if (gpu.blocked) return { state: t.states.blocked, notes: [
    gpu.retry_pending ? t.queued : copy(t.blocks, gpu.block) ?? t.blocks.unknown,
  ] };
  if (recovery?.state === 'stopped') return { state: t.states.stopped, notes: [copy(t.details, recovery.reason) ?? t.details.stopped] };
  if (recovery) return {
    state: recovery.state === 'ready' ? t.states.recovered : t.states.recovering,
    notes: recovery.state === 'ready' ? [t.details.recovered] : [
      t.details.recovering,
      recovery.attempts != null && recovery.limit ? t.attempts(recovery.attempts, recovery.limit) : undefined,
      recovery.state === 'waiting' && recovery.retry_seconds != null ? t.retryIn(recovery.retry_seconds) : undefined,
    ],
  };
  const error = gpu.error ? copy(t.errors, gpu.error) ?? t.errors.other : undefined;
  if (phase === 'waiting_for_network') return {
    state: t.states.waiting_for_network,
    notes: [error, gpu.retry_seconds != null ? t.retryIn(gpu.retry_seconds) : undefined],
  };
  if (gpu.error && ['runtime', 'pcie', 'timeout', 'usb'].includes(gpu.error)) return { state: t.states.failed, notes: [error, t.details.stopped] };
  if (phase === 'error') return { state: t.states.error, notes: [error ?? t.errors.other] };
  if (gpu.loading) return { state: t.states.loading, notes: [] };
  const known = copy(t.states, phase);
  if (known) return { state: known, notes: [copy(t.details, phase)] };
  if (gpu.seen === false) return { state: t.states.absent, notes: [] };
  return { state: gpu.active === false ? t.states.idle : t.unknown, notes: [] };
}

const hosts: Partial<Record<JetlinkStatus['host'], string>> = { jetson: 'Jetson', mac: 'Mac', ios: 'iOS', android: 'Android' };

function connection(link: JetlinkStatus, t: Labels): { state: string; note?: string } {
  const text = t.link;
  if (link.usb_block) return { state: text.usb, note: copy(text.blocks, link.usb_block) ?? text.blocks.other };
  if (link.update) {
    const fraction = link.update.fraction;
    return {
      state: text.updating,
      note: (copy(text.updates, link.update.state) ?? text.updates.checking) + (fraction == null ? '' : ' ' + Math.floor(fraction * 100) + '%'),
    };
  }
  if (link.severity === 'error') return { state: link.state === 'disconnected' || link.state === 'stopped' ? text.disconnected : text.failed };
  if (link.severity === 'warning') return { state: text.hot };
  if (link.state === 'waiting') return { state: text.waiting };
  const stage = copy(text.stages, link.stage);
  if (link.active) return { state: text.active };
  if (stage) return { state: stage };
  return { state: link.severity === 'ok' ? text.connected : text.unknown };
}

const linkName = (link: JetlinkStatus, t: Labels) => 'JetLink · ' + (hosts[link.host] ?? t.link.other);

/** What the external host last reported about itself. */
function Connection(props: { link: JetlinkStatus; t: Labels; locale: Locale }) {
  const text = () => props.t.link;
  const state = () => connection(props.link, props.t);
  const facts = () => [
    { key: 'status', name: text().status, value: state().state },
    ...props.link.temperature != null ? [{
      key: 'temperature', name: text().temperature,
      value: props.link.temperature.toLocaleString(props.locale, { maximumFractionDigits: 1 }) + ' °C',
    }] : [],
    ...props.link.addresses.length ? [{ key: 'address', name: text().address, value: props.link.addresses.join(', ') }] : [],
  ];
  return (
    <section class="device-models__group" data-jetlink={props.link.severity} aria-label="JetLink">
      <strong>{linkName(props.link, props.t)}</strong>
      <ul class="system-list">
        <For each={facts()} keyed={fact => fact.key}>{fact =>
          <li class="system-row" data-fact={fact().key}>
            <span class="system-row__copy"><span class="system-row__title">{fact().name}</span></span>
            <span class="system-row__side">{fact().value}</span>
          </li>
        }</For>
      </ul>
      <Show when={state().note}>{note => <p>{note()}</p>}</Show>
      <Show when={props.link.severity !== 'ok' && !props.link.usb_block && props.link.detail}>{detail =>
        <details>
          <DisclosureRow label={text().detail} />
          <p class="cw-supporting-text">{detail()}</p>
        </details>
      }</Show>
    </section>
  );
}

function Report(props: { t: Labels }) {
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
    <Button disabled={status() === 'busy'} onClick={() => void download()}>{props.t.report}</Button>
    <Show when={status() && status() !== 'busy'}>
      <span role="status" class="cw-supporting-text">{status() === 'noReport' ? props.t.noReport : props.t.reportFailed}</span>
    </Show>
  </>;
}

export function GpuPanel(props: {
  data: ModelSnapshot; source: ModelSource; t: Labels; locale: Locale; features: Capabilities | undefined;
}) {
  const heading = createUniqueId();
  const gpu = () => props.data.gpu;
  // Delivery may already be preparing the next model, so its own name comes first.
  const jetsonBytes = () => props.data.jetson_fresh ? chosen(props.data.external, props.data.external.current)?.jetson_bytes : undefined;
  const model = () => gpu()?.model ?? chosen(props.data.external, props.data.external.current)?.name ?? props.t.unknown;
  const progress = () => {
    const { downloaded_bytes: done, total_bytes: total, phase } = gpu() ?? {};
    if (phase !== 'downloading' || done == null || !total) return;
    const percent = Math.min(100, Math.floor(done * 100 / total));
    return { percent, text: size(done) + ' / ' + size(total) + ' (' + percent + '%)' };
  };
  const troubled = (status: GpuStatus) => status.blocked || !!status.error || status.phase === 'error' || !!status.failure_phase;
  return (
    <div class="device-models__stack">
      <Show when={gpu()} fallback={<p role="status">{props.t.unavailable}</p>}>{status => {
        const summary = () => describe(status(), props.t);
        return (
          <section class="device-models__group" aria-labelledby={heading} data-gpu={status().blocked ? 'blocked' : status().active ? 'active' : 'idle'}>
            <strong id={heading}>eGPU · {model()}<Show when={status().total_bytes ?? chosen(props.data.external, props.data.external.current)?.size}>{bytes => <> · {size(bytes())}</>}</Show></strong>
            <Show when={props.data.jetlink}>{link =>
              <p>{linkName(link(), props.t)}<Show when={jetsonBytes()}>{bytes => <> · {size(bytes())}</>}</Show></p>
            }</Show>
            <p role="status">{summary().state}</p>
            <For each={summary().notes.filter(note => note !== undefined)} keyed={false}>{note =>
              <p class="cw-supporting-text">{note()}</p>
            }</For>
            <Show when={progress()}>{value => <>
              <ProgressBar ariaLabel={props.t.download} value={value().percent} />
              <span class="cw-supporting-text">{value().text}</span>
            </>}</Show>
            <Show when={copy(props.t.phases, status().failure_phase)}>{stage =>
              <p class="cw-supporting-text">{props.t.stage} · {stage()}</p>
            }</Show>
            <Show when={troubled(status())}>
              <div class="app-prefs-group__actions">
                <Show when={props.source.canReport()}><Report t={props.t} /></Show>
                <Show when={status().blocked && !status().retry_pending && props.source.canRetry() && retryKey(status())}>{key =>
                  <span data-action="retry-model">
                    <Button aria-haspopup="dialog" disabled={props.source.busy()}
                      onClick={() => props.source.ask({ kind: 'retry', key: key() })}>{props.t.verify}</Button>
                  </span>
                }</Show>
              </div>
              <Show when={status().blocked && status().block !== 'unknown' && !status().retry_pending && !(props.source.canRetry() && retryKey(status()))}>
                <p class="cw-supporting-text">{props.t.notReady}</p>
              </Show>
            </Show>
            <GpuActions locale={props.locale} features={props.features} subject={model()}
              disabled={action => props.source.busy() || (action === 'restart_gpu'
                ? !status().seen && !props.data.jetlink || !!props.data.jetlink?.update
                : !status().seen || status().blocked || status().retry_pending)} />
          </section>
        );
      }}</Show>
      <Show when={props.data.jetlink}>{link =>
        <Connection link={link()} t={props.t} locale={props.locale} />
      }</Show>
    </div>
  );
}
