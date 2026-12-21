import { createSignal, For, onCleanup, Show, untrack } from 'solid-js';
import { saveVisionSettings, visionFailure, type VisionSettings, type VisionStatus } from '@carrot/protocol';
import { Button, Dialog, NumberField } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { PreferenceRow } from '@/shared/ui/preference-row';
import { copy } from '../../settings/labels';
import { labels } from './labels';

// The device persists whole percentages and milliseconds. Only the wire format uses ratios and seconds.
const threshold = { label: 'threshold', unit: '%', min: 0, max: 100, step: 1 } as const;
const groups = [
  { name: 'bsd', fields: [
    { key: 'threshold', ...threshold },
    { key: 'smoothingSeconds', label: 'smoothing', unit: 'ms', min: 100, max: 500, step: 100 },
    { key: 'baseIntervalSeconds', label: 'baseInterval', unit: 'ms', min: 50, max: 1000, step: 50 },
  ] },
  { name: 'lane', fields: [
    { key: 'laneThreshold', ...threshold },
    { key: 'laneIntervalSeconds', label: 'interval', unit: 'ms', min: 50, max: 2000, step: 50 },
  ] },
] as const;

type Group = typeof groups[number];

function settings(status: VisionStatus): VisionSettings {
  return {
    threshold: status.threshold,
    smoothingSeconds: status.smoothingSeconds,
    baseIntervalSeconds: status.baseIntervalSeconds,
    laneThreshold: status.lane.threshold,
    laneIntervalSeconds: status.lane.intervalSeconds,
  };
}

export function VisionTuning(props: {
  locale: Locale;
  status: VisionStatus;
  onClose: () => void;
  onSaved: (updated: VisionStatus) => void;
}) {
  const t = () => labels[props.locale];
  const common = () => copy[props.locale];
  const initial = untrack(() => settings(props.status));
  const [changes, setChanges] = createSignal<Partial<VisionSettings>>({});
  const [pending, setPending] = createSignal(false);
  const [error, setError] = createSignal<'mismatch' | 'unavailable' | 'rejected' | 'unknown'>();
  const message = () => {
    const reason = error();
    return reason === 'unknown' ? common().unknown : reason && t()[reason];
  };
  const disabled = () => pending() || !Object.keys(changes()).length;
  const request = new AbortController();
  onCleanup(() => request.abort());
  const close = () => {
    request.abort();
    props.onClose();
  };

  const save = async () => {
    if (disabled() || request.signal.aborted) return;
    const patch = changes();
    setPending(true);
    setError(undefined);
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

  const row = (group: Group, field: Group['fields'][number]) => {
    const { key, unit, min, max, step, label } = field;
    const scale = unit === '%' ? 100 : 1000;
    const title = () => `${t()[group.name]} · ${t()[label]}`;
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
      <PreferenceRow label={t()[label]}>
        <NumberField label={title()} min={min} max={max} step={step} unit={unit}
          value={Math.round((changes()[key] ?? initial[key]) * scale)} disabled={pending()} onChange={change}
          decreaseLabel={`${title()} · ${common().decrease}`} increaseLabel={`${title()} · ${common().increase}`}
          cancelLabel={common().cancel} applyLabel={common().apply} closeLabel={common().close} invalidLabel={common().invalid} />
        <Show when={invalid()}><p role="alert">{common().invalid}</p></Show>
      </PreferenceRow>
    );
  };

  return (
    <Dialog open class="vision-tuning" title={t().title} closeLabel={common().close} onClose={close}
      footer={<>
        <Show when={message()}>{text => <p role="alert">{text()}</p>}</Show>
        <Button onClick={close}>{pending() ? common().close : common().cancel}</Button>
        <Button variant="primary" disabled={disabled()} onClick={save}>
          {pending() ? common().saving : common().save}
        </Button>
      </>}>
      <For each={groups}>{group =>
        <section class="app-prefs-group" aria-label={t()[group.name]}>
          <h3 class="cw-section-title">{t()[group.name]}</h3>
          <ul class="system-list preference-list">
            <For each={group.fields}>{field => row(group, field)}</For>
          </ul>
        </section>
      }</For>
    </Dialog>
  );
}
