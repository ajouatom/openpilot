import { createSignal, For, Show } from 'solid-js';
import type { VisionStatus } from '@carrot/protocol';
import { Button, Dialog, ProgressBar, SegmentedControl, Skeleton, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { DisclosureRow } from '@/shared/ui/disclosure-row';
import { VisionEditor } from './editor';
import { VisionTuning } from './tuning';
import { labels } from './labels';
import { createVisionSource } from './source';
import './vision.css';

type Panel = 'editor' | 'tuning' | 'zoom' | 'raw';
const sides = ['left', 'right'] as const;

function Results(props: { status: VisionStatus; wide: boolean; locale: Locale; raw: () => void }) {
  const t = () => labels[props.locale];
  const model = () => props.wide ? props.status.model : props.status.lane;
  const stats = () => props.wide ? props.status.inference : props.status.lane.inference;
  const age = () => props.wide ? props.status.camera.lastFrameAgeSeconds : props.status.lane.lastFrameAgeSeconds;
  const reason = () => {
    const data = props.status;
    if (props.wide ? !data.bsdEnabled : !data.lane.enabled) return t().paused;
    if (!model().loaded) return model().error ? t().failed : t().preparing;
    if (props.wide && data.camera.available && !data.gate.active) return t().idle;
  };
  function reading(side: typeof sides[number]) {
    const data = props.status;
    if (props.wide && !data.configuredSides.includes(side)) return { label: t().unset };
    const unknown = { label: t().unknown };
    if (reason()) return unknown;
    if (props.wide) {
      const value = data.vehicleSide[side];
      if (!data.camera.available || !value.valid) return unknown;
      return { label: value.active ? t().detected : t().clear, confidence: value.confidence };
    }
    const { result, resultFresh, cameraAvailable } = data.lane;
    const line = side === 'left' ? result.leftLine : result.rightLine;
    if (!cameraAvailable || !resultFresh || !result.valid || (line !== 1 && line !== 0)) return unknown;
    return { label: line === 1 ? t().solid : t().dashed, confidence: side === 'left' ? result.leftConf : result.rightConf };
  }

  return (
    <div class="device-vision__results">
      <h2 class="cw-section-title">{t().results}</h2>
      <Show when={reason()}>{message => <span role="status" class="cw-supporting-text">{message()}</span>}</Show>
      <ul class="system-list">
        <For each={sides}>{side => {
          const result = () => reading(side);
          const confidence = () => result().confidence;
          const percent = () => Math.round((confidence() ?? 0) * 1000) / 10;
          return <li class="system-row device-vision__side">
            <div><span>{t()[side]}</span><strong>{result().label}</strong></div>
            <Show when={confidence() != null}>
              <div><ProgressBar ariaLabel={t()[side] + ' · ' + result().label} value={percent()} /><span>{percent()}%</span></div>
            </Show>
          </li>;
        }}</For>
      </ul>
      <details>
        <DisclosureRow label={t().details} count={stats().fps.toFixed(1) + ' Hz'} />
        <dl class="device-vision__metrics">
          <dt>{t().count}</dt><dd>{stats().count.toLocaleString(props.locale)}</dd>
          <dt>{t().latency}</dt><dd>{stats().latencyMs} ms</dd>
          <dt>{t().cpu}</dt><dd>{stats().threadCpuMs} ms</dd>
          <dt>{t().age}</dt><dd>{age() == null ? '—' : age()!.toFixed(1) + ' s'}</dd>
          <Show when={!props.wide}>
            <dt>{t().candidates}</dt><dd>{props.status.lane.result.candidatesCount}</dd>
          </Show>
        </dl>
        <Button variant="ghost" size="sm" aria-haspopup="dialog" onClick={props.raw}>{t().raw}</Button>
      </details>
    </div>
  );
}

export function VisionView(props: { locale: Locale }) {
  const source = createVisionSource();
  const t = () => labels[props.locale];
  const wide = () => source.camera() === 'wide';
  const alt = () => wide() ? t().widePhoto : t().roadPhoto;
  const [panel, setPanel] = createSignal<Panel>();
  const [saved, setSaved] = createSignal(false);
  function open(value: Panel) {
    source.pause(true);
    setSaved(false);
    setPanel(value);
  }
  function close() {
    setPanel(undefined);
    source.pause(false);
  }
  const state = () => source.error() ?? (source.status() ? 'ready' : 'loading');
  return (
    <section class="device-vision" data-state={state()}>
      <Show when={source.error()}>{error =>
        <div class="system-list">
          <div class="system-row device-vision__offline">
            <span role="status" class="system-row__copy">{t()[error()]}</span>
            <Button size="sm" onClick={source.retry}>{t().retry}</Button>
          </div>
        </div>
      }</Show>
      <Show when={state() === 'loading'}>
        <span role="status" class="cw-supporting-text">{t().loading}</span>
        <Skeleton shape="text" />
      </Show>
      <Show when={source.status()}>{data => <>
        <div class="device-vision__tools">
          <SegmentedControl ariaLabel={t().camera} appearance="inset" size="sm"
            options={[{ value: 'wide', label: t().wide }, { value: 'road', label: t().road }]}
            value={source.camera()} onChange={source.select} />
          <Button class="device-vision__tune" size="sm" aria-haspopup="dialog" onClick={() => open('tuning')}>{t().tune}</Button>
        </div>
        <Show when={saved()}><span class="cw-supporting-text" role="status">{t().saved}</span></Show>
        <div class="device-vision__grid">
          <section class="device-vision__camera" aria-label={alt()}>
            <div class="device-vision__frame">
              <Show keyed when={source.photo()} fallback={
                <span role="status" class="cw-supporting-text">
                  <Show when={source.loading()} fallback={t()[source.photoError() ?? 'frame']}>
                    <Spinner size="sm" /> {t().capture}
                  </Show>
                </span>
              }>{url =>
                <button type="button" aria-haspopup="dialog" aria-label={alt() + ' · ' + t().enlarge} onClick={() => open('zoom')}>
                  <img src={url} alt={alt()} onError={() => source.invalidPhoto(url)} />
                </button>
              }</Show>
            </div>
            <div class="device-vision__actions">
              <Button class="device-vision__refresh" size="sm" disabled={source.loading() || !source.available()}
                onClick={source.refresh}>{source.photoError() ? t().retry : t().refresh}</Button>
              <Show when={wide()}>
                <Button class="device-vision__edit" size="sm" disabled={!source.photo()} aria-haspopup="dialog"
                  onClick={() => open('editor')}>{t().edit}</Button>
              </Show>
            </div>
          </section>
          <Results status={data()} locale={props.locale} wide={wide()} raw={() => open('raw')} />
        </div>
        <Show when={panel() === 'tuning'}>
          <VisionTuning locale={props.locale} status={data()} onClose={close}
            onSaved={value => { source.accept(value); setSaved(true); }} />
        </Show>
        <Show when={panel() === 'editor' && source.photo()}>{url =>
          <VisionEditor locale={props.locale} src={url()} onClose={close} />
        }</Show>
        <Show when={panel() === 'raw' || panel() === 'zoom'}>
          <Dialog open wide focusableBody title={panel() === 'raw' ? t().raw : alt()} closeLabel={t().close} onClose={close}>
            <Show when={panel() === 'raw'} fallback={<img class="device-vision__zoom" src={source.photo()} alt={alt()} />}>
              <pre class="device-vision__json">{JSON.stringify(data(), null, 2)}</pre>
            </Show>
          </Dialog>
        </Show>
      </>}</Show>
    </section>
  );
}
