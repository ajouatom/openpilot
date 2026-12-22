import { createMemo, createSignal, Show } from 'solid-js';
import type { SettingsSnapshot } from '@carrot/protocol';
import { NumberField, SegmentedControl, SelectField, Switch } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { fitsSettingSegments } from '@/shared/lib/setting-controls';
import { copy } from './labels';
import { settingUnits, settingValue, zeroLabel } from './queries';

export type Value = SettingsSnapshot['values'][string];
type Item = SettingsSnapshot['items'][string];

function languages(original: Value) {
  return ['auto', 'en', 'ko', original === 'zh-Hans' ? 'zh-Hans' : 'zh-CHS'];
}

function choices(item: Item) {
  return !!item.options || item.control === 'select';
}

// Suggestions and direct input must obey the same domain as the controls.
// A numeric step is a button increment, not a restriction on integer input.
export function validValue(item: Item, name: string, value: Value) {
  if (name === 'SoundLanguageSetting') return typeof value === 'string' && languages(value).includes(value);
  const { min, max, unit, nonzero_min } = item;
  if (typeof value !== 'number' || typeof item.default !== 'number' || min == null || max == null || unit == null
    || ![value, min, max, unit].every(Number.isSafeInteger) || min >= max || unit <= 0) return false;
  if (choices(item)) return value >= min && value <= max && (value - min) % unit === 0;
  return value === item.default || item.unit_sentinels.includes(value)
    || (value >= min && value <= max && (value === 0 || nonzero_min == null || value >= nonzero_min));
}

export function isSettingSwitch(item: Item) {
  return !choices(item) && (item.control === 'toggle' || (item.min === 0 && item.max === 1));
}

export function ValueField(props: {
  name: string; label: string; snapshot: SettingsSnapshot; locale: Locale; disabled: boolean;
  value: Value; original: Value; change: (value: Value) => void;
  detail?: boolean; inline?: boolean; onMultiplierChange?: (index: number) => void;
}) {
  const item = props.snapshot.items[props.name];
  const { min, max, nonzero_min } = item;
  const step = item.unit || 1;
  const t = () => copy[props.locale];
  const language = props.name === 'SoundLanguageSetting';
  const shortRange = props.detail && !item.display_unit && min != null && max != null && step === 1
    && max - min >= 2 && max - min <= 3 && typeof item.default === 'number' && item.default >= min;
  if (language || choices(item) || shortRange) {
    const values = language ? languages(props.original)
      : Array.from({ length: 1 + ((max ?? 0) - (min ?? 0)) / step }, (_, i) => (min ?? 0) + i * step);
    const options = createMemo(() => values.map(value => ({
      value: String(value), label: settingValue(props.snapshot, props.name, props.locale, value),
    })));
    // Keep long labels in a listbox, including after changing the page language.
    const compact = props.detail && !language && values.length >= 2
      && (item.options ? fitsSettingSegments(Object.values(item.options)) : values.length <= 3);
    const change = (value: string) => props.change(language ? value : Number(value));
    const selected = () => language && (props.value === 'zh-CHS' || props.value === 'zh-Hans')
      ? String(values.at(-1)) : String(props.value);
    return (
      <Show when={compact} fallback={
        <SelectField label={props.label} options={options()} value={selected()} disabled={props.disabled}
          onChange={change} />
      }>
        <SegmentedControl size="sm" ariaLabel={props.label} options={options()} value={String(props.value)}
          disabled={props.disabled} onChange={change} />
      </Show>
    );
  }
  if (isSettingSwitch(item)) {
    return <Switch label={props.label} checked={props.value === 1} disabled={props.disabled}
      onChange={checked => props.change(checked ? 1 : 0)} />;
  }
  if (min == null || max == null) return null;
  const units = createMemo(() => settingUnits(item, props.snapshot.is_metric));
  const lower = typeof item.default === 'number' ? Math.min(min, item.default) : min;
  const [invalid, setInvalid] = createSignal(false);
  const change = (value: number) => {
    const raw = units().raw(value);
    // A zero default is adjacent to the first permitted nonzero value.
    const nonzero = nonzero_min ?? (lower === 0 ? min : 0);
    const next = Number.isSafeInteger(raw) && raw > 0 && raw < nonzero ? (props.value === nonzero ? 0 : nonzero) : raw;
    if (props.detail) return props.change(next);
    const valid = validValue(item, props.name, next);
    setInvalid(!valid);
    if (valid) props.change(next);
  };
  const noUnit = () => units().sentinel(Number(props.value))
    || (props.value === 0 && zeroLabel(item, props.name, props.locale));
  const action = (label: string) => props.inline ? props.label + ' · ' + label : label;
  return (
    <>
      <NumberField label={props.label} size="sm" disabled={props.disabled} onChange={change}
        value={units().display(Number(props.value))} min={units().display(lower)} max={units().display(max)}
        step={units().converted ? units().step : step} unit={noUnit() ? undefined : units().unit}
        multipliers={props.onMultiplierChange ? props.snapshot.unit_cycle ?? undefined : undefined}
        multiplierIndex={props.onMultiplierChange ? props.snapshot.unit_indices?.[props.name] ?? 0 : undefined}
        multiplierLabel={action(t().multiplier)} onMultiplierChange={props.onMultiplierChange}
        decreaseLabel={action(t().decrease)} increaseLabel={action(t().increase)} invalidLabel={t().invalid}
        cancelLabel={t().cancel} applyLabel={t().apply} closeLabel={t().close} />
      <Show when={invalid()}><p role="alert">{t().invalid}</p></Show>
    </>
  );
}
