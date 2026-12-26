import { createSignal, For, onCleanup, onSettled, Show, untrack } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { saveVisionSettings, visionFailure, type Capabilities, type VisionSettings, type VisionStatus } from '@carrot/protocol';
import { Button, Checkbox, Dialog, NumberField, ProgressBar } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { copy } from '../../settings/labels';
import { labels as readings } from '../labels';
import { reading, reason, sides, type Kind } from '../reading';
import { readEnabled, saveEnabled, type Enabled } from './enabled';
import { labels } from './labels';

// The device persists whole percentages and milliseconds. Only the wire format uses ratios and seconds.
const threshold = { label: 'threshold', unit: '%', min: 0, max: 100, step: 1 } as const;
const fields = {
  bsd: [
    { key: 'threshold', ...threshold },
    { key: 'baseIntervalSeconds', label: 'interval', unit: 'ms', min: 50, max: 1000, step: 50 },
    { key: 'smoothingSeconds', label: 'smoothing', unit: 'ms', min: 100, max: 500, step: 100 },
  ],
  lane: [
    { key: 'laneThreshold', ...threshold },
    { key: 'laneIntervalSeconds', label: 'interval', unit: 'ms', min: 50, max: 2000, step: 50 },
  ],
} as const;

type Field = typeof fields[Kind][number];

function settings(status: VisionStatus): VisionSettings {
  return {
    threshold: status.threshold,
    smoothingSeconds: status.smoothingSeconds,
    baseIntervalSeconds: status.baseIntervalSeconds,
    laneThreshold: status.lane.threshold,
    laneIntervalSeconds: status.lane.intervalSeconds,
  };
}

function Readings(props: { kind: Kind; status: VisionStatus; locale: Locale; children?: JSX.Element }) {
  const t = () => readings[props.locale];
  const bsd = () => props.kind === 'bsd';
  const stats = () => bsd() ? props.status.inference : props.status.lane.inference;
  return <>
      <span class="cw-supporting-text">
        {bsd() ? t().widePhoto : t().roadPhoto} · {t().count} {stats().count.toLocaleString(props.locale)}
        {' · '}{stats().fps.toFixed(1)} fps · {stats().latencyMs} ms
      </span>
      <Show when={bsd()} fallback={<span>{t().candidates} {props.status.lane.result.candidatesCount}</span>}>
        {props.children}
        <span>{t().gate} · {t()[reason(props.status, 'bsd') ?? 'active']}</span>
      </Show>
      <Show when={!bsd() || props.status.bsdEnabled}><For each={sides}>{side => {
        const result = () => reading(props.status, props.kind, side);
        const percent = () => Math.round((result().confidence ?? 0) * 1000) / 10;
        const name = () => t()[side] + ' · ' + t()[result().label];
        return (
          <Show when={result().confidence !== undefined} fallback={<span>{name()}</span>}>
            <div class="device-vision__group">
              <span>{name()} · {percent()}%</span>
              <ProgressBar ariaLabel={t()[props.kind] + ' ' + name()} value={percent()} />
            </div>
          </Show>
        );
      }}</For></Show>
  </>;
}

export function VisionTuning(props: {
  kind: Kind;
  locale: Locale;
  status: VisionStatus;
  features: Capabilities | undefined;
  onClose: () => void;
  onSaved: (updated: VisionStatus) => void;
}) {
  const t = () => labels[props.locale];
  const common = () => copy[props.locale];
  const initial = untrack(() => settings(props.status));
  const [changes, setChanges] = createSignal<Partial<VisionSettings>>({});
  // Null means the device cannot change it here.
  const [enabled, setEnabled] = createSignal<Enabled | null>();
  const [wanted, setWanted] = createSignal<boolean>();
  const [pending, setPending] = createSignal(false);
  const [error, setError] = createSignal<'mismatch' | 'unavailable' | 'rejected' | 'unknown'>();
  const message = () => {
    const reason = error();
    return reason === 'unknown' ? common().unknown : reason && t()[reason];
  };
  const on = () => wanted() ?? enabled()?.value ?? props.status.bsdEnabled;
  const request = new AbortController();
  onCleanup(() => request.abort());
  const reread = () => readEnabled(props.features, request.signal).then(value => {
    if (!request.signal.aborted) setEnabled(value ?? null);
    return value;
  }, () => {
    if (!request.signal.aborted) setEnabled(null);
  });
  let read: ReturnType<typeof reread> | undefined;
  onSettled(() => { if (props.kind === 'bsd') read = reread(); });
  const close = () => {
    request.abort();
    props.onClose();
  };

  const save = async () => {
    if (pending() || request.signal.aborted) return;
    const patch = changes();
    const next = wanted();
    const tuned = Object.keys(patch).length > 0;
    if (next === undefined && !tuned) return close();
    setPending(true);
    setError(undefined);
    const before = next === undefined ? undefined : await read;
    if (request.signal.aborted) return;
    if (before && next !== undefined && next !== before.value) {
      const reason = await saveEnabled(next, before);
      if (request.signal.aborted) return;
      // Show what the device keeps now, also when the answer was lost.
      const after = await (read = reread());
      if (request.signal.aborted) return;
      if (after?.value !== next) {
        setPending(false);
        setWanted(undefined);
        setError(reason === 'failed' ? 'rejected' : 'unknown');
        return;
      }
    }
    if (!tuned) return close();
    let updated: VisionStatus;
    try {
      updated = await saveVisionSettings(patch, request.signal);
    } catch (cause) {
      if (request.signal.aborted) return;
      const reason = visionFailure(cause);
      setPending(false);
      setError(reason === 'unavailable' || reason === 'rejected' ? reason : 'unknown');
      return;
    }
    if (request.signal.aborted) return;
    const actual = settings(updated);
    const keys = Object.keys(patch) as (keyof VisionSettings)[];
    if (keys.some(key => actual[key] !== patch[key])) {
      setPending(false);
      setError('mismatch');
      return;
    }
    props.onSaved(updated);
    close();
  };

  const row = (field: Field) => {
    const { key, unit, min, max, step, label } = field;
    const scale = unit === '%' ? 100 : 1000;
    const title = () => `${readings[props.locale][props.kind]} · ${t()[label]}`;
    const [invalid, setInvalid] = createSignal(false);
    const change = (value: number) => {
      if (pending()) return;
      const valid = Number.isSafeInteger(value) && value >= min && value <= max;
      setInvalid(!valid);
      if (!valid) return;
      setError(undefined);
      setChanges(previous => {
        const next = { ...previous };
        if (value === Math.round(initial[key] * scale)) delete next[key];
        else next[key] = value / scale;
        return next;
      });
    };
    return (
      <div class="system-action-group" data-field={key}>
        <span>{t()[label]}</span>
        <NumberField label={title()} min={min} max={max} step={step} unit={unit}
          value={Math.round((changes()[key] ?? initial[key]) * scale)} disabled={pending()} onChange={change}
          decreaseLabel={t().step(title(), 'decrease')} increaseLabel={t().step(title(), 'increase')}
          cancelLabel={common().cancel} applyLabel={t().apply} closeLabel={common().close} invalidLabel={common().invalid} />
        <Show when={invalid()}><p role="alert">{common().invalid}</p></Show>
      </div>
    );
  };

  return (
    <Dialog open class="vision-tuning" title={readings[props.locale].tasks[props.kind]} closeLabel={common().close} onClose={close}
      footer={<>
        <Show when={message()}>{text => <p role="alert">{text()}</p>}</Show>
        <Button variant="primary" disabled={pending()} onClick={save}>{pending() ? common().saving : t().apply}</Button>
      </>}>
      <div class="system-action-group">
        <Readings kind={props.kind} status={props.status} locale={props.locale}>
          <Checkbox label={readings[props.locale].bsd} checked={on()} disabled={enabled() === null || pending()} onChange={setWanted} />
        </Readings>
        <For each={fields[props.kind] as readonly Field[]}>{row}</For>
      </div>
    </Dialog>
  );
}
